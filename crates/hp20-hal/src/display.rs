//! GC9307 320×172 RGB565 SPI display driver (`SPI1` on `PB1`/`PB2`, `PB7`=DC, `PB9`=CS).

use core::convert::Infallible;
use embedded_graphics::{
    pixelcolor::{Rgb565, raw::RawU16},
    prelude::*,
    primitives::Rectangle,
};

use crate::{
    clock,
    gpio::{self, Level, PCR_HIGH_DRIVE, PCR_OUT_ENABLE, Port},
    regs::{self, fcg, spi1},
};

const WIDTH: u16 = 320;
const HEIGHT: u16 = 172;
const ROW_OFFSET: u16 = 0x22; // +34 pixels for 172-row panel inside 240-row controller RAM

/// Driver for the HP20 1.47" 320×172 IPS LCD (`GC9307`).
pub struct Gc9307Display {
    _private: (),
}

impl Gc9307Display {
    /// Initializes `SPI1`, control GPIOs (`PB7` DC, `PB9` CS), and sends the verbatim V1.8 GC9307 init sequence.
    pub fn init() -> Self {
        // Configure DC (PB7) and CS (PB9) as outputs, idle HIGH
        gpio::write_pin(Port::B, 7, Level::High);
        gpio::write_pin(Port::B, 9, Level::High);
        gpio::set_func(Port::B, 7, 0);
        gpio::set_func(Port::B, 9, 0);
        gpio::configure_pin(Port::B, 7, PCR_OUT_ENABLE);
        gpio::configure_pin(Port::B, 9, PCR_OUT_ENABLE);

        // Configure SPI1 pins: PB1 = SCK (func 0x2B), PB2 = MOSI (func 0x28)
        gpio::configure_pin(Port::B, 1, PCR_HIGH_DRIVE);
        gpio::configure_pin(Port::B, 2, PCR_HIGH_DRIVE);
        gpio::set_func(Port::B, 1, 0x2B);
        gpio::set_func(Port::B, 2, 0x28);

        // SAFETY: Verified SPI1 clock gate and register setup from stock V1.8 (`FUN_0000FD34`).
        unsafe {
            // Enable SPI1 clock (FCG1 bit 16 -> clear to enable)
            let fcg1 = regs::read_u32(fcg::FCG1);
            regs::write_u32(fcg::FCG1, fcg1 & !0x0001_0000);

            // CR1: 3-wire + TX-only + Master (1 | 2 | 8 = 0x0B)
            regs::write_u32(spi1::CR1, 0x0000_000B);
            // CFG1: clear frame count bits [1:0]
            let cfg1 = regs::read_u32(spi1::CFG1);
            regs::write_u32(spi1::CFG1, cfg1 & !0x03);
            // CFG2: Mode 3 (CPOL=1, CPHA=1 = 3), DIV4 (4), 8-bit data (0x400) -> 0x407
            regs::write_u32(spi1::CFG2, 0x0000_0407);
            // Enable SPI1 (SPE = bit 6 = 0x40)
            regs::write_u32(spi1::CR1, 0x0000_004B);
        }

        let disp = Self { _private: () };
        Self::run_init_sequence();
        disp
    }

    #[inline]
    fn write_spi_byte(byte: u8) {
        gpio::write_pin(Port::B, 9, Level::Low);
        // SAFETY: SPI1 is enabled and configured for 8-bit TX-only master mode.
        unsafe {
            regs::write_u32(spi1::DR, u32::from(byte));
            while (regs::read_u32(spi1::SR) & 0x02) != 0 {
                core::hint::spin_loop();
            }
        }
        gpio::write_pin(Port::B, 9, Level::High);
    }

    #[inline]
    fn write_cmd(cmd: u8) {
        gpio::write_pin(Port::B, 7, Level::Low);
        Self::write_spi_byte(cmd);
        gpio::write_pin(Port::B, 7, Level::High);
    }

    #[inline]
    fn write_data(data: u8) {
        Self::write_spi_byte(data);
    }

    #[inline]
    fn write_u16(val: u16) {
        gpio::write_pin(Port::B, 7, Level::High);
        Self::write_spi_byte((val >> 8) as u8);
        Self::write_spi_byte((val & 0xFF) as u8);
    }

    fn write_cmd_data(cmd: u8, data: &[u8]) {
        Self::write_cmd(cmd);
        for &b in data {
            Self::write_data(b);
        }
    }

    fn set_window(x0: u16, y0: u16, x1: u16, y1: u16) {
        Self::write_cmd(0x2A);
        Self::write_u16(x0);
        Self::write_u16(x1);
        Self::write_cmd(0x2B);
        Self::write_u16(y0 + ROW_OFFSET);
        Self::write_u16(y1 + ROW_OFFSET);
        Self::write_cmd(0x2C);
    }

    /// Streams `count` copies of a single RGB565 pixel inside the active RAMWR window.
    fn push_solid_pixels(color: Rgb565, count: u32) {
        let raw = RawU16::from(color).into_inner();
        let hi = u32::from(raw >> 8);
        let lo = u32::from(raw & 0xFF);
        gpio::write_pin(Port::B, 7, Level::High);
        gpio::write_pin(Port::B, 9, Level::Low);
        // SAFETY: SPI1 is enabled in 8-bit TX-only master mode; TDEF (bit 5) pipelines bytes
        // back-to-back and IDLNF (bit 1) guarantees shift completion before CS rises.
        unsafe {
            for _ in 0..count {
                while (regs::read_u32(spi1::SR) & 0x20) == 0 {
                    core::hint::spin_loop();
                }
                regs::write_u32(spi1::DR, hi);
                while (regs::read_u32(spi1::SR) & 0x20) == 0 {
                    core::hint::spin_loop();
                }
                regs::write_u32(spi1::DR, lo);
            }
            while (regs::read_u32(spi1::SR) & 0x02) != 0 {
                core::hint::spin_loop();
            }
        }
        gpio::write_pin(Port::B, 9, Level::High);
    }

    fn run_init_sequence() {
        // Verbatim GC9307 initialization sequence from stock HP20 V1.8 (`FUN_00010588`).
        Self::write_cmd(0xFE);
        Self::write_cmd(0xEF);
        Self::write_cmd_data(0x36, &[0xE8]);
        Self::write_cmd_data(0x3A, &[0x05]);
        Self::write_cmd_data(0x85, &[0xC0]);
        Self::write_cmd_data(0x86, &[0x98]);
        Self::write_cmd_data(0x87, &[0x28]);
        Self::write_cmd_data(0x89, &[0x33]);
        Self::write_cmd_data(0x8B, &[0x84]);
        Self::write_cmd_data(0x8D, &[0x3B]);
        Self::write_cmd_data(0x8E, &[0x0F]);
        Self::write_cmd_data(0x8F, &[0x70]);
        Self::write_cmd_data(0xE8, &[0x13, 0x17]);
        Self::write_cmd_data(0xEC, &[0x57, 0x07, 0xFF]);
        Self::write_cmd_data(0xED, &[0x18, 0x09]);
        Self::write_cmd_data(0xC9, &[0x10]);
        Self::write_cmd_data(0xFF, &[0x61]);
        Self::write_cmd_data(0x99, &[0x3A]);
        Self::write_cmd_data(0x9D, &[0x43]);
        Self::write_cmd_data(0x98, &[0x3E]);
        Self::write_cmd_data(0x9C, &[0x4B]);
        Self::write_cmd_data(0xF0, &[0x06, 0x08, 0x08, 0x06, 0x05, 0x1D]);
        Self::write_cmd_data(0xF2, &[0x00, 0x01, 0x09, 0x07, 0x04, 0x23]);
        Self::write_cmd_data(0xF1, &[0x3B, 0x68, 0x66, 0x36, 0x35, 0x2F]);
        Self::write_cmd_data(0xF3, &[0x37, 0x6A, 0x66, 0x37, 0x35, 0x35]);
        Self::write_cmd_data(0xFA, &[0x80, 0x0F]);
        Self::write_cmd_data(0xBE, &[0x11]);
        Self::write_cmd_data(0xCB, &[0x02]);
        Self::write_cmd_data(0xCD, &[0x22]);
        Self::write_cmd_data(0x9B, &[0xFF]);
        Self::write_cmd_data(0x35, &[0x00]);
        Self::write_cmd_data(0x44, &[0x00, 0x0A]);
        Self::write_cmd(0x11);
        clock::delay_ms(200);
        Self::write_cmd(0x29);
        Self::write_cmd(0x2C);
    }
}

impl OriginDimensions for Gc9307Display {
    fn size(&self) -> Size {
        Size::new(u32::from(WIDTH), u32::from(HEIGHT))
    }
}

impl DrawTarget for Gc9307Display {
    type Color = Rgb565;
    type Error = Infallible;

    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Pixel<Self::Color>>,
    {
        for Pixel(pt, color) in pixels {
            if pt.x >= 0 && pt.y >= 0 && pt.x < i32::from(WIDTH) && pt.y < i32::from(HEIGHT) {
                let x = pt.x as u16;
                let y = pt.y as u16;
                Self::set_window(x, y, x, y);
                Self::write_u16(RawU16::from(color).into_inner());
            }
        }
        Ok(())
    }

    fn fill_solid(&mut self, area: &Rectangle, color: Self::Color) -> Result<(), Self::Error> {
        let clipped = area.intersection(&self.bounding_box());
        if clipped.size.width == 0 || clipped.size.height == 0 {
            return Ok(());
        }
        let x0 = clipped.top_left.x as u16;
        let y0 = clipped.top_left.y as u16;
        let x1 = x0 + (clipped.size.width as u16) - 1;
        let y1 = y0 + (clipped.size.height as u16) - 1;
        Self::set_window(x0, y0, x1, y1);
        Self::push_solid_pixels(color, clipped.size.width * clipped.size.height);
        Ok(())
    }

    fn fill_contiguous<I>(&mut self, area: &Rectangle, colors: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Self::Color>,
    {
        let bounds = self.bounding_box();
        if area.intersection(&bounds) == *area && area.size.width > 0 && area.size.height > 0 {
            let x0 = area.top_left.x as u16;
            let y0 = area.top_left.y as u16;
            let x1 = x0 + (area.size.width as u16) - 1;
            let y1 = y0 + (area.size.height as u16) - 1;
            Self::set_window(x0, y0, x1, y1);
            gpio::write_pin(Port::B, 7, Level::High);
            gpio::write_pin(Port::B, 9, Level::Low);
            // SAFETY: SPI1 is enabled in 8-bit TX-only master mode; pipeline via TDEF (bit 5).
            unsafe {
                for color in colors {
                    let raw = RawU16::from(color).into_inner();
                    while (regs::read_u32(spi1::SR) & 0x20) == 0 {
                        core::hint::spin_loop();
                    }
                    regs::write_u32(spi1::DR, u32::from(raw >> 8));
                    while (regs::read_u32(spi1::SR) & 0x20) == 0 {
                        core::hint::spin_loop();
                    }
                    regs::write_u32(spi1::DR, u32::from(raw & 0xFF));
                }
                while (regs::read_u32(spi1::SR) & 0x02) != 0 {
                    core::hint::spin_loop();
                }
            }
            gpio::write_pin(Port::B, 9, Level::High);
            return Ok(());
        }
        self.draw_iter(area.points().zip(colors).map(|(p, c)| Pixel(p, c)))
    }
}
