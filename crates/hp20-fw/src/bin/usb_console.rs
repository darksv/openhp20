//! Ultra-lean USB CDC-ACM console and bootloader dumper (`< 16 KB` flash footprint).
//!
//! Avoids linking `embedded-graphics` fonts and `core::fmt` tables so the entire
//! image fits well inside the first two 8 KB app flash sectors while we dump and
//! analyze the 40 KB factory bootloader (`0x0000_0000..0x0000_9FFF`).
//!
//! Visual status bar on the IPS LCD:
//! - Dark blue: booted, USBFS waiting for host
//! - Yellow: USB `Default` or `Addressed`
//! - Green: USB `Configured` (`/dev/ttyACM0` ready)
//! - Red: panic handler entered (heater locked OFF)

#![no_std]
#![no_main]

use core::panic::PanicInfo;
use cortex_m::singleton;
use cortex_m_rt::entry;
use embedded_graphics::{
    pixelcolor::Rgb565,
    prelude::{DrawTarget, Point, RgbColor, Size},
    primitives::Rectangle,
};
use hp20_hal::{
    backlight, clock,
    display::Gc9307Display,
    gpio, regs,
    usb::{self, Hp20UsbBus},
};
use usb_device::{
    device::UsbDeviceState,
    prelude::{StringDescriptors, UsbDevice, UsbDeviceBuilder, UsbError, UsbVidPid},
};
use usbd_serial::{SerialPort, USB_CLASS_CDC};

const APP_BASE_ADDR: u32 = 0x0000_A000;
const SCB_VTOR: usize = 0xE000_ED08;

const BOOTLOADER_BASE: usize = 0x0000_0000;
const BOOTLOADER_LEN: usize = 0xA000;

const HEX_CHARS: &[u8; 16] = b"0123456789ABCDEF";

#[entry]
fn main() -> ! {
    gpio::force_heater_safe_off();

    // SAFETY: Application vector table is linked at `APP_BASE_ADDR` (256-byte aligned).
    unsafe {
        regs::write_u32(SCB_VTOR, APP_BASE_ADDR);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
    }

    clock::init_200mhz();
    gpio::force_heater_safe_off();

    let mut display = Gc9307Display::init();
    set_status_color(&mut display, Rgb565::BLUE);
    backlight::init(60);

    let ep_memory = singleton!(: [u32; 512] = [0; 512]).expect("USB EP memory singleton");
    let usb_bus = usb::new_bus(ep_memory);
    let mut serial = SerialPort::new(&usb_bus);
    let mut usb_dev = UsbDeviceBuilder::new(&usb_bus, UsbVidPid(0x1209, 0x4850))
        .strings(&[StringDescriptors::default()
            .manufacturer("OpenHP20")
            .product("HP20 Boot Dumper")
            .serial_number("OPENHP20-01")])
        .expect("USB string descriptors")
        .device_class(USB_CLASS_CDC)
        .max_packet_size_0(64)
        .expect("valid EP0 packet size")
        .build();
    usb::post_init_hc32f460();

    let mut last_state = UsbDeviceState::Suspend;
    let mut cmd_buf = [0u8; 64];
    let mut cmd_len: usize = 0;
    let mut rx_buf = [0u8; 64];

    loop {
        for _ in 0..8 {
            let polled = usb_dev.poll(&mut [&mut serial]);
            usb::ensure_out_endpoints_armed();
            if !polled {
                break;
            }
            if let Ok(count) = serial.read(&mut rx_buf) {
                for &b in &rx_buf[..count] {
                    match b {
                        b'\r' | b'\n' => {
                            if cmd_len > 0 {
                                handle_command(&cmd_buf[..cmd_len], &mut usb_dev, &mut serial);
                                cmd_len = 0;
                            }
                        }
                        0x08 | 0x7F => {
                            cmd_len = cmd_len.saturating_sub(1);
                        }
                        0x20..=0x7E if cmd_len < cmd_buf.len() => {
                            cmd_buf[cmd_len] = b;
                            cmd_len += 1;
                        }
                        _ => {}
                    }
                }
            }
        }

        let state = usb_dev.state();
        if state != last_state {
            last_state = state;
            let color = match state {
                UsbDeviceState::Configured => Rgb565::GREEN,
                UsbDeviceState::Default | UsbDeviceState::Addressed => Rgb565::YELLOW,
                UsbDeviceState::Suspend => Rgb565::BLUE,
            };
            set_status_color(&mut display, color);
        }

        clock::delay_us(200);
    }
}

fn set_status_color(display: &mut Gc9307Display, color: Rgb565) {
    let _ = display.fill_solid(
        &Rectangle::new(Point::new(0, 0), Size::new(320, 172)),
        color,
    );
}

fn handle_command(
    raw: &[u8],
    usb_dev: &mut UsbDevice<'_, Hp20UsbBus>,
    serial: &mut SerialPort<'_, Hp20UsbBus>,
) {
    let cmd = trim_ascii(raw);
    if cmd == b"help" {
        usb_write_all(
            usb_dev,
            serial,
            b"OpenHP20 USB Dumper (heater LOCKED OFF)\r\n\
              \x20 help      - list commands\r\n\
              \x20 status    - print USBFS CID & flash info\r\n\
              \x20 dumpboot  - dump 40 KB bootloader (0x00000000..0x00009FFF) + CRC32\r\n\
              \x20 peek <8h> - read 32-bit word at hex address\r\n\
              \x20 boot      - reboot directly into factory WinUSB bootloader\r\n\
              \x20 reboot    - trigger system reset\r\n",
        );
    } else if cmd == b"status" {
        let mut buf = [0u8; 64];
        let mut n = 0;
        n = push_bytes(&mut buf, n, b"hw_cid=0x");
        n = push_hex32(&mut buf, n, usb::hardware_core_id());
        n = push_bytes(&mut buf, n, b" cid=0x");
        n = push_hex32(&mut buf, n, usb::core_id());
        n = push_bytes(&mut buf, n, b"\r\n");
        usb_write_all(usb_dev, serial, &buf[..n]);
    } else if cmd == b"dumpboot" {
        dump_bootloader(usb_dev, serial);
    } else if cmd.len() >= 13 && &cmd[..5] == b"peek " {
        if let Some(addr) = parse_hex32(trim_ascii(&cmd[5..])) {
            let aligned = (addr as usize) & !3;
            // SAFETY: Diagnostic peek requested explicitly by operator over USB.
            let val = unsafe { regs::read_u32(aligned) };
            let mut buf = [0u8; 32];
            let mut n = 0;
            n = push_bytes(&mut buf, n, b"0x");
            n = push_hex32(&mut buf, n, aligned as u32);
            n = push_bytes(&mut buf, n, b"=0x");
            n = push_hex32(&mut buf, n, val);
            n = push_bytes(&mut buf, n, b"\r\n");
            usb_write_all(usb_dev, serial, &buf[..n]);
        } else {
            usb_write_all(usb_dev, serial, b"ERR peek <8-hex-digits>\r\n");
        }
    } else if cmd == b"boot" || cmd == b"bootloader" {
        usb_write_all(usb_dev, serial, b"Entering USB bootloader...\r\n");
        for _ in 0..40 {
            let _ = usb_dev.poll(&mut [serial]);
            usb::ensure_out_endpoints_armed();
            clock::delay_ms(2);
        }
        clock::enter_usb_bootloader();
    } else if cmd == b"reboot" {
        usb_write_all(usb_dev, serial, b"Rebooting...\r\n");
        for _ in 0..40 {
            let _ = usb_dev.poll(&mut [serial]);
            usb::ensure_out_endpoints_armed();
            clock::delay_ms(2);
        }
        clock::system_reset();
    } else {
        usb_write_all(usb_dev, serial, b"ERR unknown command (try 'help')\r\n");
    }
}

fn dump_bootloader(
    usb_dev: &mut UsbDevice<'_, Hp20UsbBus>,
    serial: &mut SerialPort<'_, Hp20UsbBus>,
) {
    usb_write_all(usb_dev, serial, b"BOOT_BEGIN 00000000 0000A000\r\n");

    let mut crc: u32 = 0xFFFF_FFFF;
    let mut line = [0u8; 74];

    for offset in (0..BOOTLOADER_LEN).step_by(32) {
        let mut n = 0;
        n = push_hex16(&mut line, n, offset as u16);
        line[n] = b':';
        n += 1;
        for i in 0..32 {
            // SAFETY: `0x0000_0000..0x0000_A000` is valid readable internal flash.
            let byte = unsafe { regs::read_u8(BOOTLOADER_BASE + offset + i) };
            crc = crc32_update(crc, byte);
            line[n] = HEX_CHARS[usize::from(byte >> 4)];
            line[n + 1] = HEX_CHARS[usize::from(byte & 0x0F)];
            n += 2;
        }
        line[n] = b'\r';
        line[n + 1] = b'\n';
        n += 2;
        usb_write_all(usb_dev, serial, &line[..n]);
    }

    let mut end_buf = [0u8; 24];
    let mut n = push_bytes(&mut end_buf, 0, b"BOOT_END ");
    n = push_hex32(&mut end_buf, n, !crc);
    n = push_bytes(&mut end_buf, n, b"\r\n");
    usb_write_all(usb_dev, serial, &end_buf[..n]);
}

fn crc32_update(mut crc: u32, byte: u8) -> u32 {
    crc ^= u32::from(byte);
    for _ in 0..8 {
        let mask = (crc & 1).wrapping_neg();
        crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
    }
    crc
}

fn usb_write_all(
    usb_dev: &mut UsbDevice<'_, Hp20UsbBus>,
    serial: &mut SerialPort<'_, Hp20UsbBus>,
    mut data: &[u8],
) {
    let mut retries: u32 = 0;
    while !data.is_empty() {
        let _ = usb_dev.poll(&mut [serial]);
        usb::ensure_out_endpoints_armed();
        let chunk = &data[..data.len().min(60)];
        match serial.write(chunk) {
            Ok(0) | Err(UsbError::WouldBlock) => {
                retries += 1;
                if retries > 4_000 {
                    break;
                }
                clock::delay_us(250);
            }
            Ok(written) => {
                data = &data[written..];
                retries = 0;
            }
            Err(_) => break,
        }
    }
}

fn trim_ascii(mut s: &[u8]) -> &[u8] {
    while let Some((&b, rest)) = s.split_first() {
        if b == b' ' || b == b'\t' {
            s = rest;
        } else {
            break;
        }
    }
    while let Some((&b, rest)) = s.split_last() {
        if b == b' ' || b == b'\t' {
            s = rest;
        } else {
            break;
        }
    }
    s
}

fn push_bytes(dst: &mut [u8], pos: usize, src: &[u8]) -> usize {
    let end = (pos + src.len()).min(dst.len());
    dst[pos..end].copy_from_slice(&src[..end - pos]);
    end
}

fn push_hex16(dst: &mut [u8], mut pos: usize, val: u16) -> usize {
    for shift in [12, 8, 4, 0] {
        if pos < dst.len() {
            dst[pos] = HEX_CHARS[usize::from((val >> shift) & 0x0F)];
            pos += 1;
        }
    }
    pos
}

fn push_hex32(dst: &mut [u8], mut pos: usize, val: u32) -> usize {
    for shift in [28, 24, 20, 16, 12, 8, 4, 0] {
        if pos < dst.len() {
            dst[pos] = HEX_CHARS[((val >> shift) & 0x0F) as usize];
            pos += 1;
        }
    }
    pos
}

fn parse_hex32(s: &[u8]) -> Option<u32> {
    if s.is_empty() || s.len() > 8 {
        return None;
    }
    let mut acc: u32 = 0;
    for &b in s {
        let digit = match b {
            b'0'..=b'9' => b - b'0',
            b'a'..=b'f' => b - b'a' + 10,
            b'A'..=b'F' => b - b'A' + 10,
            _ => return None,
        };
        acc = (acc << 4) | u32::from(digit);
    }
    Some(acc)
}

#[panic_handler]
fn panic(_info: &PanicInfo<'_>) -> ! {
    gpio::force_heater_safe_off();
    let mut display = Gc9307Display::init();
    set_status_color(&mut display, Rgb565::RED);
    backlight::init(80);
    loop {
        cortex_m::asm::wfi();
    }
}
