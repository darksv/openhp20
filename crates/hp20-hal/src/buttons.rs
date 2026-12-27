//! 1 kHz `SysTick` monotonic clock and debounced front-panel button sampler.
//!
//! Sampling `PC13` (`L`) and `PH2` (`R`) inside the 1 kHz `SysTick` ISR catches
//! every short tap regardless of LCD redraw or USB latency while rejecting
//! mechanical switch bounce via a 20 ms saturating integrator.

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use crate::{
    clock::SYSCLK_HZ,
    gpio::{self, Level, Port},
    regs,
};

const SYST_CSR: usize = 0xE000_E010;
const SYST_RVR: usize = 0xE000_E014;
const SYST_CVR: usize = 0xE000_E018;

const DEBOUNCE_MS: u32 = 20;

static MILLIS: AtomicU32 = AtomicU32::new(0);
static L_INTEGRATOR: AtomicU32 = AtomicU32::new(0);
static R_INTEGRATOR: AtomicU32 = AtomicU32::new(0);
static L_PRESSED: AtomicBool = AtomicBool::new(false);
static R_PRESSED: AtomicBool = AtomicBool::new(false);
static L_CLICKS: AtomicU32 = AtomicU32::new(0);
static R_CLICKS: AtomicU32 = AtomicU32::new(0);
static L_HOLD_MS: AtomicU32 = AtomicU32::new(0);
static R_HOLD_MS: AtomicU32 = AtomicU32::new(0);
static BOTH_HOLD_MS: AtomicU32 = AtomicU32::new(0);

/// Snapshot of debounced button levels, hold durations, and latched press events.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ButtonSnapshot {
    /// Debounced state of Left (`PC13`): `true` when currently held down.
    pub left_pressed: bool,
    /// Debounced state of Right (`PH2`): `true` when currently held down.
    pub right_pressed: bool,
    /// Number of newly latched Left presses since the previous poll.
    pub left_clicks: u32,
    /// Number of newly latched Right presses since the previous poll.
    pub right_clicks: u32,
    /// Continuous duration in milliseconds that `L` alone has been held.
    pub left_hold_ms: u32,
    /// Continuous duration in milliseconds that `R` alone has been held.
    pub right_hold_ms: u32,
    /// Continuous duration in milliseconds that both `L` and `R` have been held.
    pub both_hold_ms: u32,
}

/// Configures front-panel buttons (`PC13`, `PH2`) and starts the 1 kHz `SysTick` timer.
pub fn init_systick_1khz() {
    gpio::init_buttons();
    let reload = (SYSCLK_HZ / 1_000) - 1;
    // SAFETY: Standard Cortex-M4 SysTick registers; handler `SysTick` is linked in vector table.
    unsafe {
        regs::write_u32(SYST_CSR, 0);
        regs::write_u32(SYST_RVR, reload);
        regs::write_u32(SYST_CVR, 0);
        // ENABLE (bit 0) | TICKINT (bit 1) | CLKSOURCE=HCLK (bit 2)
        regs::write_u32(SYST_CSR, 0x07);
    }
}

/// Advances the 1 ms monotonic clock and debounces both buttons.
///
/// Must be called from the Cortex-M `SysTick` exception handler at 1 kHz.
pub fn on_systick_1ms() {
    MILLIS.fetch_add(1, Ordering::Relaxed);

    let raw_l = gpio::read_pin(Port::C, 13) == Level::Low;
    let raw_r = gpio::read_pin(Port::H, 2) == Level::Low;

    let l_now = debounce_channel(raw_l, &L_INTEGRATOR, &L_PRESSED, &L_CLICKS);
    let r_now = debounce_channel(raw_r, &R_INTEGRATOR, &R_PRESSED, &R_CLICKS);

    if l_now && r_now {
        let prev = BOTH_HOLD_MS.load(Ordering::Relaxed);
        BOTH_HOLD_MS.store(prev.saturating_add(1), Ordering::Relaxed);
        L_HOLD_MS.store(0, Ordering::Relaxed);
        R_HOLD_MS.store(0, Ordering::Relaxed);
    } else {
        BOTH_HOLD_MS.store(0, Ordering::Relaxed);
        update_hold_counter(l_now, &L_HOLD_MS);
        update_hold_counter(r_now, &R_HOLD_MS);
    }
}

fn update_hold_counter(pressed: bool, counter: &AtomicU32) {
    if pressed {
        let prev = counter.load(Ordering::Relaxed);
        counter.store(prev.saturating_add(1), Ordering::Relaxed);
    } else {
        counter.store(0, Ordering::Relaxed);
    }
}

/// Returns milliseconds elapsed since [`init_systick_1khz`].
#[must_use]
pub fn millis() -> u32 {
    MILLIS.load(Ordering::Relaxed)
}

/// Reads current debounced button states and drains any latched click counts.
#[must_use]
pub fn take_snapshot() -> ButtonSnapshot {
    ButtonSnapshot {
        left_pressed: L_PRESSED.load(Ordering::Relaxed),
        right_pressed: R_PRESSED.load(Ordering::Relaxed),
        left_clicks: L_CLICKS.swap(0, Ordering::Relaxed),
        right_clicks: R_CLICKS.swap(0, Ordering::Relaxed),
        left_hold_ms: L_HOLD_MS.load(Ordering::Relaxed),
        right_hold_ms: R_HOLD_MS.load(Ordering::Relaxed),
        both_hold_ms: BOTH_HOLD_MS.load(Ordering::Relaxed),
    }
}

fn debounce_channel(
    raw_pressed: bool,
    integrator: &AtomicU32,
    state: &AtomicBool,
    clicks: &AtomicU32,
) -> bool {
    let cur = integrator.load(Ordering::Relaxed);
    let next = if raw_pressed {
        (cur + 1).min(DEBOUNCE_MS)
    } else {
        cur.saturating_sub(1)
    };
    integrator.store(next, Ordering::Relaxed);

    let was_pressed = state.load(Ordering::Relaxed);
    if !was_pressed && next >= DEBOUNCE_MS {
        state.store(true, Ordering::Relaxed);
        clicks.fetch_add(1, Ordering::Relaxed);
        true
    } else if was_pressed && next == 0 {
        state.store(false, Ordering::Relaxed);
        false
    } else {
        was_pressed
    }
}
