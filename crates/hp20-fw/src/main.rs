//! `OpenHP20` Hello World bring-up firmware for Alientek HP20 (HC32F460).
//!
//! Safety invariant: the heater outputs (`PA6` enable and `PB8` PWM) are locked
//! HIGH (inactive) immediately at reset and inside the panic handler.

#![no_std]
#![no_main]

use core::panic::PanicInfo;
use cortex_m_rt::entry;
use hp20_core::ui::{self, ButtonState, PocState};
use hp20_hal::{
    backlight, clock,
    display::Gc9307Display,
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
    // Re-assert safe OFF states after clock/JTAG config.
    gpio::force_heater_safe_off();

    // 4. Bring up front-panel buttons, GC9307 320x172 display, and backlight.
    gpio::init_buttons();
    let mut display = Gc9307Display::init();
    let _ = ui::draw_poc_static(&mut display);
    backlight::init(80);

    let mut ticks: u32 = 0;
    loop {
        let ph2 = match gpio::read_pin(Port::H, 2) {
            Level::Low => ButtonState::Pressed,
            Level::High => ButtonState::Released,
        };
        let pc13 = match gpio::read_pin(Port::C, 13) {
            Level::Low => ButtonState::Pressed,
            Level::High => ButtonState::Released,
        };

        let _ = ui::draw_poc_dynamic(&mut display, PocState { ph2, pc13, ticks });
        ticks = ticks.wrapping_add(1);
        clock::delay_ms(50);
    }
}

#[panic_handler]
fn panic(_info: &PanicInfo<'_>) -> ! {
    gpio::force_heater_safe_off();
    loop {
        cortex_m::asm::wfi();
    }
}
