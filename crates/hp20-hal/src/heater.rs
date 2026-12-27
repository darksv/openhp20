//! Heater MOSFET gate & PWM hardware driver (`PA6` + `PC15` enables, `PB8` `M4_TMRA4` CH3).
//!
//! Safety architecture (`docs/design-v1.md` Sections 4.1 & 4.4):
//! - `PA6` (enable) and `PB8` (`TMRA4` CH3 PWM) are **active-LOW** (`HIGH` = OFF).
//! - `PC15` (stage enable) is **active-HIGH** (`LOW` = OFF) and is NEVER raised in
//!   Stage 2 firmware (remains strictly `LOW` until Stage 3's dedicated 5 V test build).
//! - [`trigger_emergency_stop_from_isr`] sets the atomic `STOP_LATCH` and immediately
//!   drives `PA6 = HIGH`, `PB8 = HIGH`, `PC15 = LOW` via atomic `POSR`/`PORR` registers
//!   inside the 1 kHz `SysTick` ISR.
//! - [`Heater::set_power_permille`] checks `STOP_LATCH` and writes the pins inside **one**
//!   interrupt-disabled critical section so an ISR STOP can never be overwritten by the main loop.

use core::sync::atomic::{AtomicBool, Ordering};

use crate::{
    gpio::{self, Level, PCR_OUT_ENABLE, Port},
    regs::{self, fcg, tmra_heater},
};

/// `FCG2` bit 5 enables `M4_TMRA4` (`0x4001_5C00`, 0 = enabled).
const FCG2_TMRA4_BIT: u32 = 1 << 5;
/// Stock V1.8 heater PWM period (`0x681 = 1665`, ~60 kHz at `PCLK1 = 100 MHz`).
const PERIOD: u16 = 0x681;
/// Compare value for 0% duty (output stays HIGH = heater OFF).
const MAX_CMP: u32 = 0x680;

static STOP_LATCH: AtomicBool = AtomicBool::new(false);

/// Immediately latches emergency STOP and cuts all heater pins OFF from the 1 kHz `SysTick` ISR.
///
/// Uses atomic `POSR`/`PORR` writes (`PA6 = HIGH`, `PC15 = LOW`, `PB8 = HIGH` GPIO) so
/// heater power is cut within `< 1 ms` of button debounce without waiting for the main loop.
pub fn trigger_emergency_stop_from_isr() {
    STOP_LATCH.store(true, Ordering::SeqCst);
    gpio::write_pin(Port::A, 6, Level::High);
    gpio::write_pin(Port::C, 15, Level::Low);
    gpio::write_pin(Port::B, 8, Level::High);
    gpio::set_func(Port::B, 8, 0);
    // SAFETY: `TMRA_4` is initialized before interrupts trigger STOP; holding `CMPAR3 = PERIOD` keeps PWM inactive.
    unsafe {
        regs::write_u16(tmra_heater::CMPAR3, PERIOD);
    }
}

/// Returns `true` if the ISR emergency-STOP latch is currently set.
#[must_use]
pub fn is_stop_latched() -> bool {
    STOP_LATCH.load(Ordering::SeqCst)
}

/// Hardware handle for the HP20 200 W heater stage (`PA6` + `PB8` + `PC15`).
#[derive(Debug)]
pub struct Heater {
    armed: bool,
    power_permille: u16,
}

impl Heater {
    /// Initializes `PA6` and `PB8` as static `HIGH` and `PC15` as static `LOW` (all OFF),
    /// and prepares `TMRA_4` CH3 at `0%` duty, starting strictly disarmed.
    #[must_use]
    pub fn new_safe_off() -> Self {
        STOP_LATCH.store(false, Ordering::SeqCst);
        force_pins_static_off();

        // SAFETY: Verified `M4_TMRA4` CH3 (`0x4001_5C00`) from stock V1.8 (`FUN_00049690`).
        unsafe {
            let fcg2 = regs::read_u32(fcg::FCG2);
            regs::write_u32(fcg::FCG2, fcg2 & !FCG2_TMRA4_BIT);

            regs::write_u8(tmra_heater::BCSTR, 0x02);
            regs::write_u16(tmra_heater::PERAR, PERIOD);
            regs::write_u16(tmra_heater::CMPAR3, PERIOD);

            let pconr = regs::read_u16(tmra_heater::PCONR3);
            regs::write_u16(tmra_heater::PCONR3, (pconr & 0xFF00) | 0x1014);

            let bcstr = regs::read_u8(tmra_heater::BCSTR);
            regs::write_u8(tmra_heater::BCSTR, bcstr | 0x01);
        }

        Self {
            armed: false,
            power_permille: 0,
        }
    }

    /// Clears `STOP_LATCH` and arms the heater for a brand-new user-authorized heating run.
    ///
    /// Duty remains `0%` until [`set_power_permille`](Self::set_power_permille) is called.
    pub fn arm(&mut self) {
        cortex_m::interrupt::free(|_| {
            STOP_LATCH.store(false, Ordering::SeqCst);
            self.armed = true;
            self.power_permille = 0;
        });
    }

    /// Immediately disarms the heater, forcing `PA6 = HIGH`, `PB8 = HIGH`, `PC15 = LOW`, and PWM duty to `0%`.
    pub fn disarm(&mut self) {
        cortex_m::interrupt::free(|_| {
            self.armed = false;
            self.power_permille = 0;
            force_pins_static_off();
            // SAFETY: `TMRA_4` is initialized; setting `CMPAR3 = PERIOD` holds timer output inactive.
            unsafe {
                regs::write_u16(tmra_heater::CMPAR3, PERIOD);
            }
        });
    }

    /// Sets heater duty in permille (`0..=980`), checking `STOP_LATCH` and writing the pins
    /// inside a single interrupt-disabled critical section (Section 4.4 `[Δ]`).
    ///
    /// Returns `true` if non-zero power was applied, or `false` if disarmed, zero, or blocked by `STOP_LATCH`.
    pub fn set_power_permille(&mut self, permille: u16) -> bool {
        cortex_m::interrupt::free(|_| {
            if !self.armed || permille == 0 || STOP_LATCH.load(Ordering::SeqCst) {
                if STOP_LATCH.load(Ordering::SeqCst) {
                    self.armed = false;
                }
                self.power_permille = 0;
                force_pins_static_off();
                // SAFETY: `TMRA_4` is initialized; setting `CMPAR3 = PERIOD` holds PWM inactive.
                unsafe {
                    regs::write_u16(tmra_heater::CMPAR3, PERIOD);
                }
                return false;
            }

            let clamped = u32::from(permille.min(980));
            #[expect(clippy::cast_possible_truncation, reason = "clamped <= 980")]
            let clamped_u16 = clamped as u16;
            self.power_permille = clamped_u16;
            #[expect(clippy::cast_possible_truncation, reason = "cmp <= MAX_CMP (0x680)")]
            let cmp = (((1_000 - clamped) * MAX_CMP) / 1_000) as u16;
            // SAFETY: `TMRA_4` is initialized; `PC15` remains strictly LOW in Stage 2.
            unsafe {
                regs::write_u16(tmra_heater::CMPAR3, cmp);
            }
            gpio::write_pin(Port::C, 15, Level::Low);
            gpio::set_func(Port::B, 8, 4);
            gpio::write_pin(Port::A, 6, Level::Low);
            true
        })
    }

    /// Returns whether the heater is currently armed and not stopped by ISR latch.
    #[must_use]
    pub fn is_armed(&self) -> bool {
        self.armed && !STOP_LATCH.load(Ordering::SeqCst)
    }

    /// Returns the last commanded heater duty in permille (`0..=980`).
    #[must_use]
    pub const fn power_permille(&self) -> u16 {
        self.power_permille
    }

    /// Reads the live physical logic levels of `(PA6, PB8, PC15)`.
    ///
    /// The OFF state reads `(High, High, Low)`.
    #[must_use]
    pub fn pin_levels(&self) -> (Level, Level, Level) {
        (
            gpio::read_pin(Port::A, 6),
            gpio::read_pin(Port::B, 8),
            gpio::read_pin(Port::C, 15),
        )
    }

    /// Returns `true` when all three heater pins read back in their static OFF state.
    #[must_use]
    pub fn pins_all_off(&self) -> bool {
        self.pin_levels() == (Level::High, Level::High, Level::Low)
    }
}

impl Drop for Heater {
    fn drop(&mut self) {
        self.disarm();
    }
}

fn force_pins_static_off() {
    gpio::write_pin(Port::A, 6, Level::High);
    gpio::write_pin(Port::B, 8, Level::High);
    gpio::write_pin(Port::C, 15, Level::Low);
    gpio::set_func(Port::A, 6, 0);
    gpio::set_func(Port::B, 8, 0);
    gpio::set_func(Port::C, 15, 0);
    gpio::configure_pin(Port::A, 6, PCR_OUT_ENABLE);
    gpio::configure_pin(Port::B, 8, PCR_OUT_ENABLE);
    gpio::configure_pin(Port::C, 15, PCR_OUT_ENABLE);
    gpio::write_pin(Port::A, 6, Level::High);
    gpio::write_pin(Port::B, 8, Level::High);
    gpio::write_pin(Port::C, 15, Level::Low);
}
