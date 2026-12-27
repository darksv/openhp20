//! Cooling fan PWM driver on `PA5` (`TMRA_3` channel index 5, active-LOW)
//! and auxiliary power rail enable on `PA9`.

use crate::{
    gpio::{self, Level, PCR_OUT_ENABLE, Port},
    regs::{self, fcg, tmra2},
};

const PERIOD: u16 = 0x90AD;
const MAX_CMP: u32 = 0x90AC;

/// State of the `PA9` auxiliary power / fan rail pin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AuxRail {
    /// `PA9` driven LOW.
    Disabled,
    /// `PA9` driven HIGH (stock V1.8 boot default in `FUN_00025C78`).
    Enabled,
}

/// Initializes `PA9` (aux rail HIGH) and `TMRA_3` PWM output on `PA5` with fan initially OFF (`0%`).
pub fn init() {
    // Stock V1.8 (`FUN_00025C78`) configures PA9 as output and drives it HIGH.
    set_aux_rail(AuxRail::Enabled);

    // SAFETY: Verified TMRA_3 CH6 (`0x4001_5800`, `PA5`, func 5) sequence from stock V1.8 (`FUN_000229E0`).
    unsafe {
        // Enable TMRA_3 clock (FCG2 bit 4 -> clear to enable)
        let fcg2 = regs::read_u32(fcg::FCG2);
        regs::write_u32(fcg::FCG2, fcg2 & !0x10);

        // Configure TMRA_3: up-counting sawtooth, period 0x90AD
        regs::write_u8(tmra2::BCSTR, 0x02);
        regs::write_u16(tmra2::PERAR, PERIOD);

        // Compare = MAX_CMP -> 0% duty (active-LOW output stays HIGH = fan OFF)
        regs::write_u16(tmra2::CMPAR6, MAX_CMP as u16);

        // Route PA5 to TIMA_3_PWM6 (func 5)
        gpio::set_func(Port::A, 5, 5);

        // Configure PWM channel polarity (0x0014) + enable output (bit 12 = 0x1000)
        let pconr = regs::read_u16(tmra2::PCONR6);
        regs::write_u16(tmra2::PCONR6, (pconr & 0xFF00) | 0x1014);

        // Start TMRA_3 counter
        let bcstr = regs::read_u8(tmra2::BCSTR);
        regs::write_u8(tmra2::BCSTR, bcstr | 0x01);
    }
}

/// Sets the `PA9` auxiliary power rail pin level.
pub fn set_aux_rail(rail: AuxRail) {
    let level = match rail {
        AuxRail::Disabled => Level::Low,
        AuxRail::Enabled => Level::High,
    };
    gpio::write_pin(Port::A, 9, level);
    gpio::set_func(Port::A, 9, 0);
    gpio::configure_pin(Port::A, 9, PCR_OUT_ENABLE);
}

/// Sets cooling fan PWM duty cycle in percent (`0..=100`).
pub fn set_percent(percent: u8) {
    let clamped = u32::from(percent.min(100));
    let cmp = (((100 - clamped) * MAX_CMP) / 100) as u16;
    // SAFETY: `CMPAR6` is a 16-bit compare register on initialized `TMRA_3`.
    unsafe {
        regs::write_u16(tmra2::CMPAR6, cmp);
    }
}
