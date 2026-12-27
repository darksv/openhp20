//! Heater MOSFET gate & PWM hardware driver (`PA6` + `PC15` enables, `PB8` `M4_TMRA4` CH3).
//!
//! Both `PA6` (enable) and `PB8` (PWM) are **active-LOW**:
//! - `PA6 = HIGH` is the stock OFF level (independence from PWM not yet measured).
//! - `PB8` stays static GPIO `HIGH` while disarmed or at `0%` power; when armed
//!   and active, `M4_TMRA4` CH3 (`func 4`) drives PWM (`CMPAR3 = 0x680` -> ~0%,
//!   `0` -> 100%).
//!
//! `PC15` is a third, **active-HIGH** enable (`LOW` = OFF), verified in stock V1.8
//! (`FUN_00019724`, `FUN_00025C78`). Every OFF path drives it `LOW`. Nothing in this
//! driver raises it yet, so the plate is not expected to heat even when armed until
//! the pin's role has been measured on real hardware.
//!
//! The driver starts strictly disarmed (`OFF`), refuses to apply non-zero power
//! until explicitly armed via [`Heater::arm`], and automatically disarms on [`Drop`].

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

    /// Arms the heater driver so subsequent [`set_power_permille`](Self::set_power_permille)
    /// calls may energize the plate. Duty remains `0%` until explicitly raised.
    pub fn arm(&mut self) {
        self.armed = true;
    }

    /// Immediately disarms the heater, forcing `PA6 = HIGH`, `PB8 = HIGH`, `PC15 = LOW`, and PWM duty to `0%`.
    pub fn disarm(&mut self) {
        self.armed = false;
        self.power_permille = 0;
        force_pins_static_off();
        // SAFETY: `TMRA_4` is initialized; setting `CMPAR3 = PERIOD` holds timer output inactive.
        unsafe {
            regs::write_u16(tmra_heater::CMPAR3, PERIOD);
        }
    }

    /// Sets heater duty in permille (`0..=1000`, where `1000` = 100%).
    ///
    /// If disarmed or `permille == 0`, `PA6` and `PB8` stay `HIGH` and `PC15` stays `LOW` (OFF).
    pub fn set_power_permille(&mut self, permille: u16) {
        if !self.armed || permille == 0 {
            self.power_permille = 0;
            force_pins_static_off();
            // SAFETY: `TMRA_4` is initialized; setting `CMPAR3 = PERIOD` holds PWM inactive.
            unsafe {
                regs::write_u16(tmra_heater::CMPAR3, PERIOD);
            }
            return;
        }

        let clamped = u32::from(permille.min(1_000));
        self.power_permille = clamped as u16;
        let cmp = (((1_000 - clamped) * MAX_CMP) / 1_000) as u16;
        // SAFETY: `TMRA_4` is initialized; update compare and route `PB8` before asserting active-LOW `PA6`.
        unsafe {
            regs::write_u16(tmra_heater::CMPAR3, cmp);
        }
        gpio::set_func(Port::B, 8, 4);
        gpio::write_pin(Port::A, 6, Level::Low);
    }

    /// Returns whether the heater is currently armed.
    #[must_use]
    pub const fn is_armed(&self) -> bool {
        self.armed
    }

    /// Returns the last commanded heater duty in permille (`0..=1000`).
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
