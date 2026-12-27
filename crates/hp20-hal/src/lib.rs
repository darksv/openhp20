//! Minimal, verified HC32F460 hardware abstraction layer for Alientek HP20.

#![no_std]

pub mod adc;
pub mod backlight;
pub mod bt;
pub mod buttons;
pub mod buzzer;
pub mod ch224q;
pub mod clock;
pub mod display;
pub mod fan;
pub mod flash;
pub mod gpio;
pub mod heater;
pub mod regs;
pub mod rgb;
pub mod usb;
pub mod wdt;
