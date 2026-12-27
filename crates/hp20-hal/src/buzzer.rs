//! Non-blocking piezo buzzer PWM driver on `PA15` (`M4_TMRA2` CH1, `0x4001_5400`).
//!
//! Uses stock HP20 V1.8's verified 2.7 kHz resonant piezo configuration (`FUN_00018508`)
//! with variable frequency support and a 1 kHz `SysTick`-driven auto-shutoff timer.

use core::sync::atomic::{AtomicU16, Ordering};

use crate::{
    gpio::{self, Port},
    regs::{self, fcg, tmra_buzzer},
};

/// `PCLK1` input clock to `TMRA_2` (100 MHz at 200 MHz `SYSCLK`).
const PCLK1_HZ: u32 = 100_000_000;
/// `FCG2` bit 3 enables `TMRA_2` clock (0 = enabled).
const FCG2_TMRA2_BIT: u32 = 1 << 3;
/// Default resonant period (`100 MHz / 37037 ~= 2700 Hz`), matching stock `V1.8`.
const DEFAULT_PERIOD: u16 = 0x90AD;

static REMAINING_MS: AtomicU16 = AtomicU16::new(0);
static CURRENT_PERIOD: AtomicU16 = AtomicU16::new(DEFAULT_PERIOD);

/// Piezo buzzer loudness level.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Volume {
    /// Subtle key-click (~5% duty).
    Quiet,
    /// Moderate alert tone (~20% duty).
    Medium,
    /// Maximum piezo output (50% square wave).
    Loud,
}

/// Initializes `TMRA_2` CH1 on `PA15` (`func 4`) in silent state.
pub fn init() {
    // SAFETY: Verified TMRA_2 CH1 (`0x4001_5400`, `PA15`, func 4) from stock V1.8 (`FUN_00018508`).
    unsafe {
        let fcg2 = regs::read_u32(fcg::FCG2);
        regs::write_u32(fcg::FCG2, fcg2 & !FCG2_TMRA2_BIT);

        regs::write_u8(tmra_buzzer::BCSTR, 0x02);
        regs::write_u16(tmra_buzzer::PERAR, DEFAULT_PERIOD);
        // Compare == period keeps output silent.
        regs::write_u16(tmra_buzzer::CMPAR1, DEFAULT_PERIOD);

        gpio::set_func(Port::A, 15, 4);

        let pconr = regs::read_u16(tmra_buzzer::PCONR1);
        regs::write_u16(tmra_buzzer::PCONR1, (pconr & 0xFF00) | 0x1014);

        let bcstr = regs::read_u8(tmra_buzzer::BCSTR);
        regs::write_u8(tmra_buzzer::BCSTR, bcstr | 0x01);
    }
    CURRENT_PERIOD.store(DEFAULT_PERIOD, Ordering::Relaxed);
    REMAINING_MS.store(0, Ordering::Relaxed);
}

/// Starts a non-blocking tone at `freq_hz` (`1600..=8000` Hz) for `duration_ms` milliseconds.
///
/// Requires [`on_systick_1ms`] to be called from the 1 kHz `SysTick` handler to auto-stop.
pub fn beep(freq_hz: u16, duration_ms: u16, volume: Volume) {
    if duration_ms == 0 {
        silence();
        return;
    }
    let clamped_hz = u32::from(freq_hz.clamp(1_600, 8_000));
    let period = (PCLK1_HZ / clamped_hz).min(u32::from(u16::MAX)) as u16;
    let duty_pct: u32 = match volume {
        Volume::Quiet => 5,
        Volume::Medium => 20,
        Volume::Loud => 50,
    };
    let cmp = ((u32::from(period) * (100 - duty_pct)) / 100) as u16;

    CURRENT_PERIOD.store(period, Ordering::Relaxed);
    REMAINING_MS.store(duration_ms, Ordering::Relaxed);

    // SAFETY: `TMRA_2` is initialized and running; updating `PERAR` and `CMPAR1` is safe.
    unsafe {
        regs::write_u16(tmra_buzzer::PERAR, period);
        regs::write_u16(tmra_buzzer::CMPAR1, cmp);
    }
}

/// Immediately silences the buzzer.
pub fn silence() {
    REMAINING_MS.store(0, Ordering::Relaxed);
    let period = CURRENT_PERIOD.load(Ordering::Relaxed);
    // SAFETY: Setting `CMPAR1 = PERAR` holds the PWM output inactive.
    unsafe {
        regs::write_u16(tmra_buzzer::CMPAR1, period);
    }
}

/// Decrements the active beep timer and silences the buzzer when it reaches zero.
///
/// Must be called at 1 kHz from the `SysTick` exception handler.
pub fn on_systick_1ms() {
    let rem = REMAINING_MS.load(Ordering::Relaxed);
    if rem == 0 {
        return;
    }
    let next = rem - 1;
    REMAINING_MS.store(next, Ordering::Relaxed);
    if next == 0 {
        let period = CURRENT_PERIOD.load(Ordering::Relaxed);
        // SAFETY: `TMRA_2` is initialized; silencing compare register is safe from ISR.
        unsafe {
            regs::write_u16(tmra_buzzer::CMPAR1, period);
        }
    }
}
