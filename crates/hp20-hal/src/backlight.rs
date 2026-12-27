//! LCD backlight PWM driver on `PB3` (`TMRA_5` channel index 4).

use crate::{
    gpio::{self, Port},
    regs::{self, fcg, tmra5},
};

const PERIOD: u16 = 0x90AD;
const MAX_CMP: u32 = 0x90AC;

/// Initializes `TMRA_5` PWM output on `PB3` and sets initial brightness (`0..=100`).
pub fn init(percent: u8) {
    // SAFETY: Verified TMRA_5 CH5 (`PB3`, func 5) sequence from stock V1.8 (`FUN_00049690`).
    unsafe {
        // Enable TMRA_5 peripheral clock (FCG2 bit 7 -> clear bit to enable)
        let fcg2 = regs::read_u32(fcg::FCG2);
        regs::write_u32(fcg::FCG2, fcg2 & !0x80);

        // Configure TMRA_5: sync up-counting sawtooth mode, period 0x90AD
        regs::write_u8(tmra5::BCSTR, 0x02);
        regs::write_u16(tmra5::PERAR, PERIOD);

        // Configure PB3 alternate function 5 (TIMA_5_PWM5)
        gpio::set_func(Port::B, 3, 5);

        // Configure PWM channel polarity (0x0014) + enable output (bit 12 = 0x1000)
        regs::write_u16(tmra5::CMPAR5, 0);
        let pconr = regs::read_u16(tmra5::PCONR5);
        regs::write_u16(tmra5::PCONR5, (pconr & 0xFF00) | 0x1014);

        // Start TMRA_5 counter
        let bcstr = regs::read_u8(tmra5::BCSTR);
        regs::write_u8(tmra5::BCSTR, bcstr | 0x01);
    }

    set_percent(percent);
}

/// Sets LCD backlight brightness percentage (`0..=100`).
pub fn set_percent(percent: u8) {
    let clamped = u32::from(percent.min(100));
    let cmp = ((clamped * MAX_CMP) / 100) as u16;
    // SAFETY: `CMPAR5` is a 16-bit compare register on initialized `TMRA_5`.
    unsafe {
        regs::write_u16(tmra5::CMPAR5, cmp);
    }
}
