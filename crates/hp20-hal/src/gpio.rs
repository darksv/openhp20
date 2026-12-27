//! Safe GPIO helpers and hardware heater safety cutoff for HC32F460.

use crate::regs::{self, gpio};

/// HC32F460 GPIO port index matching `hc32_ll_gpio.c`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(usize)]
pub enum Port {
    /// Port A (`PA0..PA15`).
    A = 0,
    /// Port B (`PB0..PB15`).
    B = 1,
    /// Port C (`PC0..PC15`).
    C = 2,
    /// Port H (`PH0..PH2`).
    H = 5,
}

/// Digital logic level for GPIO output operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Level {
    /// Logic low (0 V).
    Low,
    /// Logic high (3.3 V).
    High,
}

/// Pin configuration mask bits for HC32F460 `PCR` register (verified in `FUN_0000C9C4`).
pub const PCR_OUT_ENABLE: u16 = 0x0002;
/// High drive strength (`PIN_DRV_HIGH`).
pub const PCR_HIGH_DRIVE: u16 = 0x0020;
/// Internal pull-up enabled (`PIN_PU_ON`).
pub const PCR_PULL_UP: u16 = 0x0040;
/// Open-drain output driver (`PIN_OUT_TYPE_NMOS`).
pub const PCR_OPEN_DRAIN: u16 = 0x0004;
/// Analog input mode (`PIN_ATTR_ANALOG`, disconnects digital input buffer).
pub const PCR_ANALOG: u16 = 0x8000;

/// Writable config bits in `PCR`, explicitly excluding bit 0 (`POUT`) so
/// [`configure_pin`] never clobbers a pin's pre-latched output level.
const PCR_WRITABLE_MASK: u16 = 0xD276;

/// Immediately locks heater, fan, and buzzer outputs to their safe OFF states.
///
/// Must be called as the very first hardware action on boot and inside the
/// panic handler:
/// - `PA6` (active-LOW heater enable) -> output `HIGH` (OFF)
/// - `PB8` (active-LOW heater PWM) -> output `HIGH` (OFF)
/// - `PC15` (active-HIGH heater stage enable) -> output `LOW` (OFF)
/// - `PA5` (active-LOW fan PWM) -> output `HIGH` (OFF)
/// - `PA15` (buzzer PWM) -> output `HIGH` (silent)
pub fn force_heater_safe_off() {
    // SAFETY: Unlocks GPIO and drives verified power-control pins to their safe inactive states.
    unsafe {
        regs::write_u16(gpio::PWPR, 0xA501);
        // Release JTAG TDI so PA15 can be driven safely too.
        let pspcr = regs::read_u16(gpio::PSPCR);
        regs::write_u16(gpio::PSPCR, pspcr & !0x001C);
    }

    // Latch inactive output levels *before* enabling output drivers to avoid a glitch pulse.
    write_pin(Port::A, 6, Level::High);
    write_pin(Port::B, 8, Level::High);
    write_pin(Port::C, 15, Level::Low);
    write_pin(Port::A, 5, Level::High);
    write_pin(Port::A, 15, Level::High);

    // Clear alternate function (GPIO = 0) and enable push-pull outputs.
    set_func(Port::A, 6, 0);
    set_func(Port::B, 8, 0);
    set_func(Port::C, 15, 0);
    set_func(Port::A, 5, 0);
    set_func(Port::A, 15, 0);

    configure_pin(Port::A, 6, PCR_OUT_ENABLE);
    configure_pin(Port::B, 8, PCR_OUT_ENABLE);
    configure_pin(Port::C, 15, PCR_OUT_ENABLE);
    configure_pin(Port::A, 5, PCR_OUT_ENABLE);
    configure_pin(Port::A, 15, PCR_OUT_ENABLE);

    // Re-assert inactive levels after enabling drivers as defense-in-depth.
    write_pin(Port::A, 6, Level::High);
    write_pin(Port::B, 8, Level::High);
    write_pin(Port::C, 15, Level::Low);
    write_pin(Port::A, 5, Level::High);
    write_pin(Port::A, 15, Level::High);
}

/// Configures a single pin's `PCR` register (masked to writable bits `0xD276`, preserving `POUT`).
pub fn configure_pin(port: Port, pin: u8, pcr_bits: u16) {
    let addr = gpio::PIN_CFG_BASE + (port as usize) * 0x40 + usize::from(pin) * 4;
    // SAFETY: `port` and `pin` select a valid HC32F460 PCR register; GPIO is unlocked.
    unsafe {
        let cur = regs::read_u16(addr);
        regs::write_u16(
            addr,
            (cur & !PCR_WRITABLE_MASK) | (pcr_bits & PCR_WRITABLE_MASK),
        );
    }
}

/// Sets a single pin's alternate function (`PFSR`, 6-bit function code `0..=63`).
pub fn set_func(port: Port, pin: u8, func: u8) {
    let addr = gpio::PIN_CFG_BASE + (port as usize) * 0x40 + usize::from(pin) * 4 + 2;
    // SAFETY: `port` and `pin` select a valid HC32F460 PFSR register; GPIO is unlocked.
    unsafe {
        let cur = regs::read_u16(addr);
        regs::write_u16(addr, (cur & 0xFFC0) | u16::from(func & 0x3F));
    }
}

/// Sets or clears a single GPIO output pin via atomic `POSR` (`+0x08`) / `PORR` (`+0x0A`).
#[inline]
pub fn write_pin(port: Port, pin: u8, level: Level) {
    let base = gpio::PORT_DATA_BASE + (port as usize) * 0x10;
    let offset = match level {
        Level::High => 0x08, // POSR (set)
        Level::Low => 0x0A,  // PORR (reset)
    };
    // SAFETY: `POSR` and `PORR` are atomic write-1-to-set/reset registers on HC32F460.
    unsafe {
        regs::write_u16(base + offset, 1u16 << pin);
    }
}

/// Reads the current digital input state of a pin from `PIDR` (`+0x00`).
#[inline]
pub fn read_pin(port: Port, pin: u8) -> Level {
    let addr = gpio::PORT_DATA_BASE + (port as usize) * 0x10;
    // SAFETY: Reading `PIDR` has no side effects.
    let raw = unsafe { regs::read_u16(addr) };
    if (raw & (1u16 << pin)) != 0 {
        Level::High
    } else {
        Level::Low
    }
}

/// Configures the two physical front-panel buttons (`PH2` and `PC13`) as pull-up inputs.
pub fn init_buttons() {
    set_func(Port::H, 2, 0);
    set_func(Port::C, 13, 0);
    configure_pin(Port::H, 2, PCR_PULL_UP);
    configure_pin(Port::C, 13, PCR_PULL_UP);
}
