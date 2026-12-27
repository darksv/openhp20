//! HC32F460 hardware watchdog timer (`M4_WDT`, `0x4004_9000`).
//!
//! Configured for a ~2.68-second hardware reset timeout (`PCLK3 = 50 MHz / 2048`,
//! `65536` cycles, 0–100% refresh window) so any firmware hang automatically
//! resets the MCU and forces all heater outputs safely OFF.

use crate::regs::{self, wdt};

/// `WDT.CR`: `ITS = 1` (reset on underflow, bit 31), `SLPOFF = 0` (count in sleep),
/// `WDPT = 0xF` (0–100% refresh window, bits `[11:8]`),
/// `CKS = 0xB` (`PCLK3 / 2048`, bits `[7:4]`),
/// `PERI = 3` (`65536` cycles, bits `[1:0]`).
/// At `PCLK3 = 50 MHz`, timeout = `65536 / (50_000_000 / 2048) ~= 2.68 s`.
const WDT_CR_2680MS_RESET: u32 = (1 << 31) | (0xF << 8) | (0xB << 4) | 0x3;

const WDT_REFRESH_KEY1: u32 = 0x0123;
const WDT_REFRESH_KEY2: u32 = 0x3210;

/// Configures and starts the ~2.68-second hardware reset watchdog.
///
/// Once started, [`feed`] must be called at least once every ~2.5 seconds or
/// the MCU will trigger a hardware reset.
pub fn init_2680ms() {
    // SAFETY: Verified `M4_WDT->CR` encoding from official HDSC `hc32f460_wdt.c`.
    unsafe {
        regs::write_u32(wdt::CR, WDT_CR_2680MS_RESET);
    }
    feed();
}

/// Reloads the hardware watchdog countdown counter (`0x0123`, then `0x3210`).
#[inline]
pub fn feed() {
    // SAFETY: Standard HC32F460 `M4_WDT->RR` two-step refresh sequence.
    unsafe {
        regs::write_u32(wdt::RR, WDT_REFRESH_KEY1);
        regs::write_u32(wdt::RR, WDT_REFRESH_KEY2);
    }
}

/// Returns the current 16-bit WDT down-counter value (`M4_WDT->SR[15:0]`).
#[must_use]
pub fn counter() -> u16 {
    // SAFETY: Reading `M4_WDT->SR` has no side effects.
    (unsafe { regs::read_u32(wdt::SR) } & 0xFFFF) as u16
}
