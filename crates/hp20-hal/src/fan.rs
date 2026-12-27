//! Cooling fan PWM driver on `PA5` (`TMRA_2` channel index 5, active-LOW).

use crate::{
    gpio::{self, Port},
    regs::{self, fcg, tmra2},
};

const PERIOD: u16 = 0x90AD;
const MAX_CMP: u32 = 0x90AC;

/// Initializes `TMRA_2` PWM output on `PA5` with fan initially OFF (`0%`).
pub fn init() {
    // SAFETY: Verified TMRA_2 CH6 (`PA5`, func 5) sequence from stock V1.8 (`FUN_000229E0`).
    unsafe {
        // Enable TMRA_2 clock (FCG2 bit 4 -> clear to enable)
        let fcg2 = regs::read_u32(fcg::FCG2);
        regs::write_u32(fcg::FCG2, fcg2 & !0x10);

        // Configure TMRA_2: up-counting sawtooth, period 0x90AD
        regs::write_u8(tmra2::BCSTR, 0x02);
        regs::write_u16(tmra2::PERAR, PERIOD);

        // Compare = MAX_CMP -> 0% duty (active-LOW output stays HIGH = fan OFF)
        regs::write_u16(tmra2::CMPAR6, MAX_CMP as u16);

        // Route PA5 to TIMA_2_PWM6 (func 5)
        gpio::set_func(Port::A, 5, 5);

        // Configure PWM channel polarity (0x0014) + enable output (bit 12 = 0x1000)
        let pconr = regs::read_u16(tmra2::PCONR6);
        regs::write_u16(tmra2::PCONR6, (pconr & 0xFF00) | 0x1014);

        // Start TMRA_2 counter
        let bcstr = regs::read_u8(tmra2::BCSTR);
        regs::write_u8(tmra2::BCSTR, bcstr | 0x01);
    }
}

/// Sets cooling fan PWM duty cycle in percent (`0..=100`).
pub fn set_percent(percent: u8) {
    let clamped = u32::from(percent.min(100));
    let cmp = (((100 - clamped) * MAX_CMP) / 100) as u16;
    // SAFETY: `CMPAR6` is a 16-bit compare register on initialized `TMRA_2`.
    unsafe {
        regs::write_u16(tmra2::CMPAR6, cmp);
    }
}
