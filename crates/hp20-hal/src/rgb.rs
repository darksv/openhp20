//! Single-LED WS2812B RGB status driver on `PA8`.
//!
//! Uses the ARM Cortex-M4 `DWT->CYCCNT` cycle counter at 200 MHz (5 ns/tick)
//! with direct `POSRA`/`PORRA` writes for deterministic, compiler-independent
//! WS2812B 800 kHz bit timing (`~30 us` per frame with interrupts masked).

use crate::{
    gpio::{self, Level, PCR_HIGH_DRIVE, PCR_OUT_ENABLE, Port},
    regs,
};

const DEMCR: usize = 0xE000_EDFC;
const DEMCR_TRCENA: u32 = 1 << 24;
const DWT_CTRL: usize = 0xE000_1000;
const DWT_CYCCNT: usize = 0xE000_1004;

const PORTA_POSR: usize = regs::gpio::PORT_DATA_BASE + 0x08;
const PORTA_PORR: usize = regs::gpio::PORT_DATA_BASE + 0x0A;
const PA8_MASK: u16 = 1 << 8;

/// Exact 200 MHz cycle counts (5 ns/tick) matching WS2812B datasheet timing:
/// - Bit 0: 300 ns HIGH (60 ticks), 900 ns LOW (180 ticks) -> 1.20 us
/// - Bit 1: 720 ns HIGH (144 ticks), 580 ns LOW (116 ticks) -> 1.30 us
const T0H_TICKS: u32 = 60;
const T0L_TICKS: u32 = 180;
const T1H_TICKS: u32 = 144;
const T1L_TICKS: u32 = 116;
/// Reset latch time: > 80 us LOW (16,000 ticks at 200 MHz).
const RESET_TICKS: u32 = 20_000;

/// 24-bit RGB color for the HP20 front-panel WS2812 status LED.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Rgb {
    /// Red channel (`0..=255`).
    pub r: u8,
    /// Green channel (`0..=255`).
    pub g: u8,
    /// Blue channel (`0..=255`).
    pub b: u8,
}

impl Rgb {
    /// LED turned off.
    pub const OFF: Self = Self { r: 0, g: 0, b: 0 };

    /// Creates an RGB color triplet.
    #[must_use]
    pub const fn new(r: u8, g: u8, b: u8) -> Self {
        Self { r, g, b }
    }
}

/// Enables the Cortex-M4 `DWT->CYCCNT` cycle counter, configures `PA8`, and turns the LED off.
pub fn init() {
    // SAFETY: Standard Cortex-M4 DEMCR/DWT cycle counter enable.
    unsafe {
        let demcr = regs::read_u32(DEMCR);
        regs::write_u32(DEMCR, demcr | DEMCR_TRCENA);
        regs::write_u32(DWT_CYCCNT, 0);
        let ctrl = regs::read_u32(DWT_CTRL);
        regs::write_u32(DWT_CTRL, ctrl | 1);
    }

    gpio::write_pin(Port::A, 8, Level::Low);
    gpio::set_func(Port::A, 8, 0);
    gpio::configure_pin(Port::A, 8, PCR_OUT_ENABLE | PCR_HIGH_DRIVE);
    set_color(Rgb::OFF);
}

/// Writes a single RGB color to the HP20 WS2812B status LED (`GRB` wire order, verified in `V1.8`).
pub fn set_color(color: Rgb) {
    let bytes = [color.g, color.r, color.b];
    cortex_m::interrupt::free(|_| {
        // SAFETY: `PA8` is configured as push-pull output and `DWT_CYCCNT` is running at 200 MHz.
        unsafe {
            for byte in bytes {
                for bit in (0..8).rev() {
                    let (t_high, t_low) = if ((byte >> bit) & 1) != 0 {
                        (T1H_TICKS, T1L_TICKS)
                    } else {
                        (T0H_TICKS, T0L_TICKS)
                    };
                    let start = regs::read_u32(DWT_CYCCNT);
                    regs::write_u16(PORTA_POSR, PA8_MASK);
                    while regs::read_u32(DWT_CYCCNT).wrapping_sub(start) < t_high {}
                    let mid = regs::read_u32(DWT_CYCCNT);
                    regs::write_u16(PORTA_PORR, PA8_MASK);
                    while regs::read_u32(DWT_CYCCNT).wrapping_sub(mid) < t_low {}
                }
            }
        }
    });

    // Hold data line LOW for 100 us so WS2812 latches the new frame.
    // SAFETY: Reading `DWT_CYCCNT` has no side effects.
    unsafe {
        let start = regs::read_u32(DWT_CYCCNT);
        while regs::read_u32(DWT_CYCCNT).wrapping_sub(start) < RESET_TICKS {}
    }
}
