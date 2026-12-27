//! `OpenHP20` Milestone 2 hardware diagnostic firmware for Alientek HP20 (HC32F460).
//!
//! Safety invariant: heater outputs (`PA6` enable and `PB8` PWM) are locked
//! HIGH (inactive) immediately at reset and inside the panic handler.

#![no_std]
#![no_main]

use core::panic::PanicInfo;
use cortex_m_rt::entry;
use hp20_core::{
    sensors,
    ui::{self, ButtonState, DiagState},
};
use hp20_hal::{
    adc::Adc1,
    backlight, ch224q, clock,
    display::Gc9307Display,
    fan,
    gpio::{self, Level, Port},
    regs,
};

const APP_BASE_ADDR: u32 = 0x0000_A000;
const SCB_VTOR: usize = 0xE000_ED08;

#[entry]
fn main() -> ! {
    // 1. Lock all power outputs OFF before touching any clock or peripheral.
    gpio::force_heater_safe_off();

    // 2. Point vector table at our application base (0x0000A000).
    // SAFETY: Application vector table is linked at `APP_BASE_ADDR` (256-byte aligned).
    unsafe {
        regs::write_u32(SCB_VTOR, APP_BASE_ADDR);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
    }

    // 3. Configure 200 MHz PLL clock tree and release JTAG pins for PB3 backlight.
    clock::init_200mhz();
    gpio::force_heater_safe_off();

    // 4. Bring up buttons, ADC1, CH224Q I2C, Fan PWM (0% initially), Display, and Backlight.
    gpio::init_buttons();
    let mut adc = Adc1::init();
    ch224q::init();
    fan::init();

    let mut display = Gc9307Display::init();
    let _ = ui::draw_diag_static(&mut display);
    backlight::init(80);

    let mut fan_pct: u8 = 0;
    let mut prev_l = ButtonState::Released;
    let mut prev_r = ButtonState::Released;
    let mut both_hold_ticks: u8 = 0;
    let mut pd_poll_div: u8 = 0;
    let mut pd_info = ch224q::read_pd_info();
    let flash_last_written = find_last_written_flash_offset();

    loop {
        let btn_l = read_button(Port::C, 13);
        let btn_r = read_button(Port::H, 2);

        // Hold L + R for ~1.2s to reset cleanly into the factory USB bootloader
        // (keep R held for ~2s during reset so the bootloader sees R pressed).
        if btn_l == ButtonState::Pressed && btn_r == ButtonState::Pressed {
            both_hold_ticks = both_hold_ticks.saturating_add(1);
            if both_hold_ticks >= 15 {
                fan::set_percent(0);
                clock::system_reset();
            }
        } else {
            both_hold_ticks = 0;
            if btn_l == ButtonState::Pressed && prev_l == ButtonState::Released {
                fan_pct = fan_pct.saturating_sub(25);
                fan::set_percent(fan_pct);
            }
            if btn_r == ButtonState::Pressed && prev_r == ButtonState::Released {
                fan_pct = (fan_pct + 25).min(100);
                fan::set_percent(fan_pct);
            }
        }
        prev_l = btn_l;
        prev_r = btn_r;

        let raw = adc.read_averaged();
        let tc_mv = sensors::adc_to_mv(raw.tc_raw);
        let ntc_deci_c = sensors::ntc_raw_to_deci_c(raw.ntc_raw);
        let vin_mv = sensors::adc_to_vin_mv(raw.vin_raw);
        let fan_sense_mv = sensors::adc_to_mv(raw.fan_raw);
        // Stock V1.8 CJC formula: plate = tc(mv) + (ntc - 25 C)
        let tc_deci_c = sensors::thermocouple_mv_to_deci_c(tc_mv);
        let cjc_delta = ntc_deci_c.map_or(0, |ntc| ntc - 250);
        let plate_deci_c = tc_deci_c + cjc_delta;

        pd_poll_div = pd_poll_div.wrapping_add(1);
        if pd_poll_div >= 10 {
            pd_poll_div = 0;
            pd_info = ch224q::read_pd_info();
        }

        let _ = ui::draw_diag_dynamic(
            &mut display,
            DiagState {
                plate_deci_c,
                tc_mv,
                ntc_deci_c,
                ntc_raw: raw.ntc_raw,
                vin_mv,
                curr_raw: raw.current_raw,
                fan_sense_mv,
                pd_max_ma: pd_info.map(|p| p.max_current_ma),
                pd_status: pd_info.map_or(0, |p| p.status_reg),
                fan_pct,
                btn_l,
                btn_r,
                flash_last_written,
            },
        );

        clock::delay_ms(80);
    }
}

fn read_button(port: Port, pin: u8) -> ButtonState {
    match gpio::read_pin(port, pin) {
        Level::Low => ButtonState::Pressed,
        Level::High => ButtonState::Released,
    }
}

/// Scans `0x0000A000..0x00012000` backwards to locate the last non-erased (`!= 0xFF`) byte.
fn find_last_written_flash_offset() -> u32 {
    for off in (0..0x8000usize).rev() {
        // SAFETY: `0x0000A000..0x00012000` is valid readable internal flash on HC32F460.
        let b = unsafe { regs::read_u8((APP_BASE_ADDR as usize) + off) };
        if b != 0xFF {
            return (off + 1) as u32;
        }
    }
    0
}

#[panic_handler]
fn panic(_info: &PanicInfo<'_>) -> ! {
    gpio::force_heater_safe_off();
    loop {
        cortex_m::asm::wfi();
    }
}
