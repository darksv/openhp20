//! Single-LED WS2812B RGB status driver on `PA8`.
//!
//! Uses cycle-timed GPIO bit-banging at `200 MHz` (`~30 us` per frame with
//! interrupts briefly masked so USB/SysTick cannot distort bit timing).

use crate::gpio::{self, Level, PCR_HIGH_DRIVE, PCR_OUT_ENABLE, Port};

/// Cycle counts at 200 MHz (5 ns/cycle) for WS2812B 800 kHz timing, accounting
/// for ~15-20 cycles of `write_pin` GPIO overhead per edge.
/// - Bit 0: ~280 ns HIGH, ~920 ns LOW
/// - Bit 1: ~750 ns HIGH, ~450 ns LOW
const T0H_CYCLES: u32 = 30;
const T0L_CYCLES: u32 = 175;
const T1H_CYCLES: u32 = 130;
const T1L_CYCLES: u32 = 85;
/// Reset latch pulse (> 50 us LOW = 10,000+ cycles at 200 MHz).
const RESET_CYCLES: u32 = 16_000;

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

/// Initializes `PA8` as a high-drive push-pull GPIO output and sets the LED off.
pub fn init() {
    gpio::write_pin(Port::A, 8, Level::Low);
    gpio::set_func(Port::A, 8, 0);
    gpio::configure_pin(Port::A, 8, PCR_OUT_ENABLE | PCR_HIGH_DRIVE);
    set_color(Rgb::OFF);
}

/// Writes a single RGB color to the HP20 WS2812B status LED (`GRB` wire order).
pub fn set_color(color: Rgb) {
    let bytes = [color.g, color.r, color.b];
    cortex_m::interrupt::free(|_| {
        for byte in bytes {
            for bit in (0..8).rev() {
                if ((byte >> bit) & 1) != 0 {
                    gpio::write_pin(Port::A, 8, Level::High);
                    cortex_m::asm::delay(T1H_CYCLES);
                    gpio::write_pin(Port::A, 8, Level::Low);
                    cortex_m::asm::delay(T1L_CYCLES);
                } else {
                    gpio::write_pin(Port::A, 8, Level::High);
                    cortex_m::asm::delay(T0H_CYCLES);
                    gpio::write_pin(Port::A, 8, Level::Low);
                    cortex_m::asm::delay(T0L_CYCLES);
                }
            }
        }
    });
    // Hold data line LOW for > 80 us so the WS2812 latches the new color.
    cortex_m::asm::delay(RESET_CYCLES);
}
