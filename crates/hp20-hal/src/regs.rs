//! Verified HC32F460 MMIO register addresses and low-level volatile accessors.
//!
//! Every address and magic unlock value in this module was verified against
//! the stock HP20 V1.8 firmware binary.

use core::ptr::{read_volatile, write_volatile};

/// Flash controller (`CM_EFM`) register addresses.
pub mod efm {
    /// Flash access protection register (`FAPRT`): write `0x0123`, then `0x3210` to unlock.
    pub const FAPRT: usize = 0x4001_0400;
    /// Flash read wait-cycle & cache register (`FRMC`).
    pub const FRMC: usize = 0x4001_0408;
    /// Flash write/erase mode control register (`FWMC`).
    pub const FWMC: usize = 0x4001_040C;
    /// Flash status register (`FSR`): bit 4 = `OPTEND`, bit 8 = `RDY`.
    pub const FSR: usize = 0x4001_0410;
    /// Flash status clear register (`FSCLR`): write `0x13F` to clear flags.
    pub const FSCLR: usize = 0x4001_0414;
}

/// SRAM controller (`CM_SRAMC`) register addresses.
pub mod sramc {
    /// SRAM wait-cycle register (`WTCR`).
    pub const WTCR: usize = 0x4005_0800;
    /// SRAM wait-cycle protection register (`WTPR`): write `0x77` to unlock.
    pub const WTPR: usize = 0x4005_0804;
    /// SRAM check protection register (`CKPR`): write `0x77` to unlock.
    pub const CKPR: usize = 0x4005_080C;
}

/// Peripheral clock gating (`CM_PWC` / `FCG`) registers.
pub mod fcg {
    /// FCG0 clock gate register (bit `0` = enabled, `1` = gated).
    pub const FCG0: usize = 0x4004_8000;
    /// FCG1 clock gate register (SPI1 = bit 16, I2C3 = bit 6, USART1 = bit 24, USART4 = bit 27).
    pub const FCG1: usize = 0x4004_8004;
    /// FCG2 clock gate register (`TMRA_1..6` = bits 2..7).
    pub const FCG2: usize = 0x4004_8008;
    /// FCG3 clock gate register (ADC1 = bit 0).
    pub const FCG3: usize = 0x4004_800C;
    /// FCG0 protection register (`FCG0PC`): write `0xA5A5_0001` to unlock.
    pub const FCG0PC: usize = 0x4004_8010;
}

/// Clock management & power control (`CM_CMU` / `CM_PWC`) registers.
pub mod cmu {
    /// Peripheral ADC/TRNG clock source select (`PERICKSEL`, u16): `0` = PCLK2/PCLK4.
    pub const PERICKSEL: usize = 0x4005_4010;
    /// System clock divider register (`SCFGR`).
    pub const SCFGR: usize = 0x4005_4020;
    /// USBFS clock source select register (`UFSCKCFGR`, u8): `0xB0` = UPLLP (48 MHz).
    pub const UFSCKCFGR: usize = 0x4005_4024;
    /// System clock source register (`CKSWR`, u8): `5` = MPLL.
    pub const CKSWR: usize = 0x4005_4026;
    /// Main PLL control register (`PLLCR`, u8): `0` = ON, `1` = OFF.
    pub const PLLCR: usize = 0x4005_402A;
    /// USB PLL control register (`UPLLCR`, u8): `0` = ON, `1` = OFF.
    pub const UPLLCR: usize = 0x4005_402E;
    /// XTAL control register (`XTALCR`, u8): `0` = ON, `1` = OFF.
    pub const XTALCR: usize = 0x4005_4032;
    /// Oscillator stabilization status (`OSCSTBSR`, u8): bit 3 = XTAL, bit 5 = MPLL, bit 6 = UPLL.
    pub const OSCSTBSR: usize = 0x4005_403C;
    /// Reset flag status register (`RMU_RSTF0`, u16): hardware reset cause hint.
    pub const RMU_RSTF0: usize = 0x4005_40A0;
    /// XTAL stabilization wait register (`XTALSTBCR`, u8).
    pub const XTALSTBCR: usize = 0x4005_40A2;
    /// Main PLL configuration register (`PLLCFGR`, u32).
    pub const PLLCFGR: usize = 0x4005_4100;
    /// USB PLL configuration register (`UPLLCFGR`, u32).
    pub const UPLLCFGR: usize = 0x4005_4104;
    /// Power/clock write-protection register (`FPRC`, u16): write `0xA50B` to unlock CMU/PWC.
    pub const FPRC: usize = 0x4005_43FE;
    /// High-speed driver register (`PWRC0`, u8).
    pub const PWRC0: usize = 0x4005_4402;
    /// High-speed driver mode register (`PWRC2`, u8).
    pub const PWRC2: usize = 0x4005_440F;
    /// XTAL mode/drive configuration (`XTALCFGR`, u8).
    pub const XTALCFGR: usize = 0x4005_4410;
    /// Peripheral clock unlock register (`PERICKSEL` / `PWC` aux, u16): `0x96A5`.
    pub const PWC_UNLOCK: usize = 0x4005_008C;
}

/// GPIO (`CM_GPIO`) base and control register addresses.
pub mod gpio {
    /// Port data registers base (`port * 0x10`: `+0x00 PIDR`, `+0x08 POSR`, `+0x0A PORR`).
    pub const PORT_DATA_BASE: usize = 0x4005_3800;
    /// Debug port (JTAG/SWD) pin enable register (`PSPCR`, u16).
    pub const PSPCR: usize = 0x4005_3BF4;
    /// Port read wait-cycle control register (`PCCR`, u16).
    pub const PCCR: usize = 0x4005_3BF8;
    /// Port write-protection register (`PWPR`, u16): write `0xA501` to unlock.
    pub const PWPR: usize = 0x4005_3BFC;
    /// Per-pin control (`PCR`, `+0`) and alt-function (`PFSR`, `+2`) base (`port * 0x40 + pin * 4`).
    pub const PIN_CFG_BASE: usize = 0x4005_3C00;
}

/// `SPI1` (`0x4001_C000`) register addresses (GC9307 LCD bus).
pub mod spi1 {
    /// Base address of `CM_SPI1`.
    pub const BASE: usize = 0x4001_C000;
    /// Data register (`DR`, u32).
    pub const DR: usize = BASE;
    /// Control register 1 (`CR1`, u32).
    pub const CR1: usize = BASE + 0x04;
    /// Config register 1 (`CFG1`, u32).
    pub const CFG1: usize = BASE + 0x0C;
    /// Status register (`SR`, u32): bit 1 = `IDLNF` (`1` = busy, `0` = idle).
    pub const SR: usize = BASE + 0x14;
    /// Config register 2 (`CFG2`, u32).
    pub const CFG2: usize = BASE + 0x18;
}

/// `TMRA_2` (`0x4001_5800`) register addresses (fan PWM on `PA5`, ch index 5).
pub mod tmra2 {
    /// Base address of `CM_TMRA_2`.
    pub const BASE: usize = 0x4001_5800;
    /// Period register (`PERAR`, u16).
    pub const PERAR: usize = BASE + 0x04;
    /// Channel 6 (index 5) compare register (`CMPAR6`, u16).
    pub const CMPAR6: usize = BASE + 0x40 + 5 * 4;
    /// Base control register (`BCSTR`, u8): bit 0 = START, bit 1 = DIR (count up).
    pub const BCSTR: usize = BASE + 0x80;
    /// Channel 6 (index 5) PWM control register (`PCONR6`, u16): bit 12 = `OUTEN`.
    pub const PCONR6: usize = BASE + 0x140 + 5 * 4;
}

/// `ADC1` (`0x4004_0000`) register addresses (`PA0..PA4` -> CH0..CH4).
pub mod adc1 {
    /// Base address of `CM_ADC1`.
    pub const BASE: usize = 0x4004_0000;
    /// Conversion start register (`STR`, u8): write `1` to start Sequence A.
    pub const STR: usize = BASE;
    /// Control register 0 (`CR0`, u16): `0` = 12-bit, right-aligned, single-shot.
    pub const CR0: usize = BASE + 0x02;
    /// Sequence A channel select register (`CHSELRA0`, u32): bit `n` enables CH`n`.
    pub const CHSELRA0: usize = BASE + 0x0C;
    /// Sampling time registers (`SSTR0..15`, u8 per channel).
    pub const SSTR_BASE: usize = BASE + 0x20;
    /// Interrupt/EOC status register (`ISR`, u8): bit 0 = EOCA (write `0x02` to clear).
    pub const ISR: usize = BASE + 0x46;
    /// Data registers (`DR0..15`, u16 per channel at `BASE + 0x50 + ch * 2`).
    pub const DR_BASE: usize = BASE + 0x50;
}

/// `TMRA_5` (`0x4001_6400`) register addresses (LCD backlight PWM on `PB3`, ch index 4).
pub mod tmra5 {
    /// Base address of `CM_TMRA_5`.
    pub const BASE: usize = 0x4001_6400;
    /// Period register (`PERAR`, u16).
    pub const PERAR: usize = BASE + 0x04;
    /// Channel 5 (index 4) compare register (`CMPAR5`, u16).
    pub const CMPAR5: usize = BASE + 0x40 + 4 * 4;
    /// Base control register (`BCSTR`, u8): bit 0 = START, bit 1 = DIR (count up).
    pub const BCSTR: usize = BASE + 0x80;
    /// Channel 5 (index 4) PWM control register (`PCONR5`, u16): bit 12 = `OUTEN`.
    pub const PCONR5: usize = BASE + 0x140 + 4 * 4;
}

/// `TMRA_2` (`0x4001_5400`) register addresses (piezo buzzer PWM on `PA15`, ch index 0).
pub mod tmra_buzzer {
    /// Base address of `M4_TMRA2`.
    pub const BASE: usize = 0x4001_5400;
    /// Period register (`PERAR`, u16).
    pub const PERAR: usize = BASE + 0x04;
    /// Channel 1 (index 0) compare register (`CMPAR1`, u16).
    pub const CMPAR1: usize = BASE + 0x40;
    /// Base control register (`BCSTR`, u8): bit 0 = START, bit 1 = DIR (count up).
    pub const BCSTR: usize = BASE + 0x80;
    /// Channel 1 (index 0) PWM control register (`PCONR1`, u16): bit 12 = `OUTEN`.
    pub const PCONR1: usize = BASE + 0x140;
}

/// `TMRA_4` (`0x4001_5C00`) register addresses (heater PWM on `PB8`, ch index 2, active-LOW).
pub mod tmra_heater {
    /// Base address of `M4_TMRA4`.
    pub const BASE: usize = 0x4001_5C00;
    /// Period register (`PERAR`, u16).
    pub const PERAR: usize = BASE + 0x04;
    /// Channel 3 (index 2) compare register (`CMPAR3`, u16).
    pub const CMPAR3: usize = BASE + 0x40 + 2 * 4;
    /// Base control register (`BCSTR`, u8): bit 0 = START, bit 1 = DIR (count up).
    pub const BCSTR: usize = BASE + 0x80;
    /// Channel 3 (index 2) PWM control register (`PCONR3`, u16): bit 12 = `OUTEN`.
    pub const PCONR3: usize = BASE + 0x140 + 2 * 4;
}

/// Watchdog timer (`M4_WDT`, `0x4004_9000`) register addresses.
pub mod wdt {
    /// Base address of `M4_WDT`.
    pub const BASE: usize = 0x4004_9000;
    /// Control register (`CR`, u32, write-once after reset).
    pub const CR: usize = BASE;
    /// Status register (`SR`, u32): bits `[15:0]` = current countdown `CNT`.
    pub const SR: usize = BASE + 0x04;
    /// Refresh register (`RR`, u32): write `0x0123`, then `0x3210` to reload.
    pub const RR: usize = BASE + 0x08;
}

/// `USBFS` (`0x400C_0000`) Synopsys DWC2 OTG FS register addresses.
pub mod usbfs {
    /// Base address of `M4_USBFS`.
    pub const BASE: usize = 0x400C_0000;
    /// VBUS override configuration (`GVBUSCFG`): bit 6 = `VBUSOVEN`, bit 7 = `VBUSVAL`.
    pub const GVBUSCFG: usize = BASE;
    /// Core USB configuration (`GUSBCFG`): bit 6 = `PHYSEL`, bit 30 = `FDMOD`.
    pub const GUSBCFG: usize = BASE + 0x00C;
    /// Core ID register (`CID`).
    pub const CID: usize = BASE + 0x03C;
    /// Device control register (`DCTL`): bit 1 = `SDIS` (soft disconnect).
    pub const DCTL: usize = BASE + 0x804;
    /// Device OUT endpoint control registers (`DOEPCTL0..5`, stride `0x20`).
    pub const DOEPCTL_BASE: usize = BASE + 0xB00;
    /// Device OUT endpoint 0 transfer size register (`DOEPTSIZ0`).
    pub const DOEPTSIZ0: usize = BASE + 0xB10;
}

/// `USART4` (`0x4002_1400`) register addresses (strictly TX-only Bluetooth telemetry on `PB4`).
pub mod usart4 {
    /// Base address of `M4_USART4` (verified in stock V1.8 `0x12224`, `0x2837C`).
    pub const BASE: usize = 0x4002_1400;
    /// Status register (`SR`, u32): bit 7 = `TXE`, bit 6 = `TC`.
    pub const SR: usize = BASE;
    /// Data register (`DR`, low u16 = `TDR`).
    pub const DR: usize = BASE + 0x04;
    /// Baud rate register (`BRR`, u32): `[15:8]` = `DIV_INTEGER`, `[6:0]` = `DIV_FRACTION`.
    pub const BRR: usize = BASE + 0x08;
    /// Control register 1 (`CR1`, u32): bit 3 = `TE`, bit 2 = `RE` (always kept `0`).
    pub const CR1: usize = BASE + 0x0C;
    /// Control register 2 (`CR2`, u32): `0x0800` = 1 stop bit, internal clock.
    pub const CR2: usize = BASE + 0x10;
    /// Control register 3 (`CR3`, u32): `0` = no hardware flow control.
    pub const CR3: usize = BASE + 0x14;
    /// Prescaler register (`PR`, u32): `0` = `PCLK1 / 1`.
    pub const PR: usize = BASE + 0x18;
}

/// Retention SRAM (`SRAM_RET`, 4 KB at `0x200F_0000`) for crash/fault breadcrumbs.
pub mod sram_ret {
    /// Start address of `SRAM_RET` (survives WDT and software resets while powered).
    pub const BREADCRUMB_BASE: usize = 0x200F_0000;
}

/// Reads an 8-bit MMIO register.
///
/// # Safety
///
/// `addr` must be a valid, readable HC32F460 peripheral register address.
#[inline]
pub unsafe fn read_u8(addr: usize) -> u8 {
    // SAFETY: Caller guarantees `addr` is a valid readable MMIO register.
    unsafe { read_volatile(addr as *const u8) }
}

/// Writes an 8-bit MMIO register.
///
/// # Safety
///
/// `addr` must be a valid, writable HC32F460 peripheral register address.
#[inline]
pub unsafe fn write_u8(addr: usize, val: u8) {
    // SAFETY: Caller guarantees `addr` is a valid writable MMIO register.
    unsafe { write_volatile(addr as *mut u8, val) }
}

/// Reads a 16-bit MMIO register.
///
/// # Safety
///
/// `addr` must be a valid, 2-byte aligned readable MMIO register address.
#[inline]
pub unsafe fn read_u16(addr: usize) -> u16 {
    // SAFETY: Caller guarantees `addr` is a valid aligned readable MMIO register.
    unsafe { read_volatile(addr as *const u16) }
}

/// Writes a 16-bit MMIO register.
///
/// # Safety
///
/// `addr` must be a valid, 2-byte aligned writable MMIO register address.
#[inline]
pub unsafe fn write_u16(addr: usize, val: u16) {
    // SAFETY: Caller guarantees `addr` is a valid aligned writable MMIO register.
    unsafe { write_volatile(addr as *mut u16, val) }
}

/// Reads a 32-bit MMIO register.
///
/// # Safety
///
/// `addr` must be a valid, 4-byte aligned readable MMIO register address.
#[inline]
pub unsafe fn read_u32(addr: usize) -> u32 {
    // SAFETY: Caller guarantees `addr` is a valid aligned readable MMIO register.
    unsafe { read_volatile(addr as *const u32) }
}

/// Writes a 32-bit MMIO register.
///
/// # Safety
///
/// `addr` must be a valid, 4-byte aligned writable MMIO register address.
#[inline]
pub unsafe fn write_u32(addr: usize, val: u32) {
    // SAFETY: Caller guarantees `addr` is a valid aligned writable MMIO register.
    unsafe { write_volatile(addr as *mut u32, val) }
}
