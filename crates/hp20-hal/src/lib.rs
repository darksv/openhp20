//! Minimal, verified HC32F460 hardware abstraction layer for Alientek HP20.

#![no_std]

pub mod adc;
pub mod backlight;
pub mod buttons;
pub mod ch224q;
pub mod clock;
pub mod display;
pub mod fan;
pub mod gpio;
pub mod regs;
pub mod rgb;
pub mod usb;
