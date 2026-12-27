//! HC32F460 200 MHz PLL clock tree setup and busy-wait delays.

use crate::regs::{self, cmu, efm, fcg, gpio, sram_ret, sramc};

/// System core clock frequency after [`init_200mhz`].
pub const SYSCLK_HZ: u32 = 200_000_000;

const BREADCRUMB_MAGIC: u32 = 0x4850_3230; // "HP20"

/// Reason code stored in `SRAM_RET` crash/fault breadcrumbs (`0x200F_0000`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum BreadcrumbReason {
    /// Panic handler executed.
    Panic = 1,
    /// `HardFault` exception handler executed.
    HardFault = 2,
    /// Critical latched safety fault recorded before reset.
    SafetyFault = 3,
}

/// Crash and latched-fault breadcrumbs persisted across WDT/SW resets in `SRAM_RET`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CrashBreadcrumbs {
    /// Reason code (`1` = `Panic`, `2` = `HardFault`, `3` = `SafetyFault`).
    pub reason: u32,
    /// Active/latched safety fault bitmask (`FaultFlags`).
    pub fault_bits: u16,
    /// Last measured plate temperature (`0.1 °C`).
    pub plate_deci_c: i16,
    /// Last measured supply voltage (`mV`).
    pub vin_mv: u16,
    /// Uptime in whole seconds when the breadcrumb was written.
    pub uptime_s: u32,
}

/// Reads and clears the HC32F460 `RMU_RSTF0` reset cause hint register.
///
/// Note: per `docs/design-v1.md` Section 4.3, the factory bootloader performs its own
/// software reset before jumping to the app, so `RSTF0` is advisory; [`read_breadcrumbs`]
/// is the primary post-mortem evidence.
#[must_use]
pub fn read_and_clear_reset_cause() -> u16 {
    // SAFETY: `RMU_RSTF0` (`0x4005_40A0`) is a valid HC32F460 RMU status register.
    unsafe {
        let flags = regs::read_u16(cmu::RMU_RSTF0);
        // Bit 15 (`CLRF`) clears latched reset status bits.
        regs::write_u16(cmu::RMU_RSTF0, 0x8000);
        flags
    }
}

/// Writes CRC-32-protected crash/fault breadcrumbs into `SRAM_RET` (`0x200F_0000`).
pub fn write_breadcrumbs(bc: CrashBreadcrumbs) {
    let w0 = BREADCRUMB_MAGIC;
    let w1 = bc.reason;
    let w2 = u32::from(bc.fault_bits) | (u32::from(bc.plate_deci_c.cast_unsigned()) << 16);
    let w3 = u32::from(bc.vin_mv);
    let w4 = bc.uptime_s;
    let crc = breadcrumb_crc(&[w0, w1, w2, w3, w4]);
    let words = [w0, w1, w2, w3, w4, crc];

    // SAFETY: `0x200F_0000` is the 4 KB `SRAM_RET` region mapped on HC32F460.
    unsafe {
        for (i, &w) in words.iter().enumerate() {
            regs::write_u32(sram_ret::BREADCRUMB_BASE + i * 4, w);
        }
        cortex_m::asm::dsb();
    }
}

/// Reads and validates `SRAM_RET` breadcrumbs (`None` on cold power-up or invalid CRC).
#[must_use]
pub fn read_breadcrumbs() -> Option<CrashBreadcrumbs> {
    let mut words = [0u32; 6];
    // SAFETY: Reading `SRAM_RET` (`0x200F_0000`) has no side effects.
    unsafe {
        for (i, slot) in words.iter_mut().enumerate() {
            *slot = regs::read_u32(sram_ret::BREADCRUMB_BASE + i * 4);
        }
    }
    if words[0] != BREADCRUMB_MAGIC {
        return None;
    }
    if breadcrumb_crc(&words[..5]) != words[5] {
        return None;
    }
    #[expect(
        clippy::cast_possible_truncation,
        reason = "lower/upper 16-bit packed fields"
    )]
    let fault_bits = words[2] as u16;
    let plate_deci_c = ((words[2] >> 16) as u16).cast_signed();
    #[expect(
        clippy::cast_possible_truncation,
        reason = "vin_mv stored in low 16 bits"
    )]
    let vin_mv = words[3] as u16;
    Some(CrashBreadcrumbs {
        reason: words[1],
        fault_bits,
        plate_deci_c,
        vin_mv,
        uptime_s: words[4],
    })
}

/// Clears stored `SRAM_RET` breadcrumbs.
pub fn clear_breadcrumbs() {
    // SAFETY: Zeroing the magic word in `SRAM_RET` invalidates old breadcrumbs.
    unsafe {
        regs::write_u32(sram_ret::BREADCRUMB_BASE, 0);
        cortex_m::asm::dsb();
    }
}

fn breadcrumb_crc(words: &[u32]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &w in words {
        for b in w.to_le_bytes() {
            crc ^= u32::from(b);
            for _ in 0..8 {
                let mask = (crc & 1).wrapping_neg();
                crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
            }
        }
    }
    !crc
}

/// Unlocks EFM, FCG, GPIO, CMU/PWC, and SRAM configuration registers.
pub fn unlock_peripherals() {
    // SAFETY: Verified HC32F460 unlock sequences from stock V1.8 (`FUN_0000FE68`).
    unsafe {
        // EFM unlock: 0x0123 then 0x3210 (only if currently locked; writing KEY1 when unlocked locks EFM)
        if regs::read_u32(efm::FAPRT) == 0 {
            regs::write_u32(efm::FAPRT, 0x0123);
            regs::write_u32(efm::FAPRT, 0x3210);
        }
        // FCG unlock
        regs::write_u32(fcg::FCG0PC, 0xA5A5_0001);
        // GPIO unlock
        regs::write_u16(gpio::PWPR, 0xA501);
        // PWC / CMU unlock
        regs::write_u16(cmu::PWC_UNLOCK, 0x96A5);
        let fprc = regs::read_u16(cmu::FPRC);
        regs::write_u16(cmu::FPRC, fprc | 0xA508);
        let fprc = regs::read_u16(cmu::FPRC);
        regs::write_u16(cmu::FPRC, fprc | 0xA503);
        // SRAM unlock
        regs::write_u32(sramc::WTPR, 0x77);
        regs::write_u32(sramc::CKPR, 0x77);
    }
}

/// Initializes the HC32F460 clock tree to 200 MHz from the 8 MHz external crystal.
///
/// Mirrors stock V1.8 (`FUN_0000AFE4` + `FUN_00048BEC`):
/// - `HCLK = PCLK0 = 200 MHz`
/// - `EXCLK = PCLK1 = PCLK4 = 100 MHz`
/// - `PCLK2 = PCLK3 = 50 MHz`
/// - Disables JTAG `TDI`/`TDO`/`TRST` so `PB3` (backlight) and `PA15` (buzzer) work as GPIO/PWM.
pub fn init_200mhz() {
    unlock_peripherals();

    // SAFETY: Verified register values and sequencing from stock V1.8 `FUN_0000AFE4`.
    unsafe {
        // 1. Configure bus dividers before switching to 200 MHz: 0x0011_2210
        set_clock_div(0x0011_2210);

        // 2. SRAM wait cycles: 1 read/write wait for SRAM1/2/3/H, 0 for SRAMB
        regs::write_u32(sramc::WTCR, 0x1100_1111);

        // 3. Flash wait cycles = 5 (bits [7:4] = 0x50)
        let frmc = regs::read_u32(efm::FRMC);
        regs::write_u32(efm::FRMC, (frmc & !0xF0) | 0x50);

        // 4. Start 8 MHz XTAL and wait until stable (OSCSTBSR bit 3)
        regs::write_u8(cmu::XTALSTBCR, 5);
        regs::write_u8(cmu::XTALCFGR, 0);
        regs::write_u8(cmu::XTALCR, 0);
        wait_osc_stable(0x08);

        // 5. Configure MPLL: XTAL(8 MHz) / M(1) * N(50) = 400 MHz VCO; P=Q=R=2 -> 200 MHz.
        // If the bootloader already selected MPLL with a different config, switch to HRC (0) first.
        let already_200mhz =
            (regs::read_u8(cmu::CKSWR) & 0x07) == 5 && regs::read_u32(cmu::PLLCFGR) == 0x1110_3100;
        if !already_200mhz {
            if (regs::read_u8(cmu::CKSWR) & 0x07) == 5 {
                set_sysclk_src(0);
                regs::write_u8(cmu::PLLCR, 1);
                spin_cycles(6_000);
            }
            regs::write_u32(cmu::PLLCFGR, 0x1110_3100);
            regs::write_u8(cmu::PLLCR, 0);
            wait_osc_stable(0x20);
        }

        // 6. GPIO read wait cycle = 3 cycles (0xC000) for 200 MHz HCLK
        let pccr = regs::read_u16(gpio::PCCR);
        regs::write_u16(gpio::PCCR, (pccr & 0x3FFF) | 0xC000);

        // 7. Switch power regulator to high-speed drive mode
        let pwrc0 = regs::read_u8(cmu::PWRC0);
        regs::write_u8(cmu::PWRC0, (pwrc0 & 0xC0) | 0x0F);
        regs::write_u8(cmu::PWRC2, 0x10);
        spin_cycles(6_000);

        // 8. Select MPLL (5) as system clock source
        set_sysclk_src(5);

        // 9. Release JTAG TDI/TDO/TRST pins (keep SWDIO/SWCLK intact)
        let pspcr = regs::read_u16(gpio::PSPCR);
        regs::write_u16(gpio::PSPCR, pspcr & !0x001C);

        // 10. Enable Cortex-M4 DWT cycle counter for cycle-accurate microsecond delays.
        enable_dwt_cycle_counter();
    }
}

const DEMCR: usize = 0xE000_EDFC;
const DWT_CTRL: usize = 0xE000_1000;
const DWT_CYCCNT: usize = 0xE000_1004;

unsafe fn enable_dwt_cycle_counter() {
    // SAFETY: Standard ARMv7-M CoreDebug DEMCR and DWT registers.
    unsafe {
        let demcr = regs::read_u32(DEMCR);
        regs::write_u32(DEMCR, demcr | (1 << 24));
        regs::write_u32(DWT_CYCCNT, 0);
        let ctrl = regs::read_u32(DWT_CTRL);
        regs::write_u32(DWT_CTRL, ctrl | 1);
    }
}

/// Busy-waits for `ms` milliseconds using the 200 MHz hardware `DWT->CYCCNT` timer.
pub fn delay_ms(ms: u32) {
    for _ in 0..ms {
        delay_us(1_000);
    }
}

/// Busy-waits for `us` microseconds using the 200 MHz hardware `DWT->CYCCNT` timer.
pub fn delay_us(us: u32) {
    // Chunk into 10 ms slices so `cycles` never approaches `u32::MAX` (21.4 s).
    let mut rem = us;
    while rem > 0 {
        let slice = rem.min(10_000);
        let target_cycles = slice * (SYSCLK_HZ / 1_000_000);
        // SAFETY: `DWT->CYCCNT` is enabled during `init_200mhz()`.
        let start = unsafe { regs::read_u32(DWT_CYCCNT) };
        while unsafe { regs::read_u32(DWT_CYCCNT) }.wrapping_sub(start) < target_cycles {
            core::hint::spin_loop();
        }
        rem -= slice;
    }
}

/// Factory bootloader shared SRAM3 mailbox (`0x2002_6FFC`, last word of SRAM3).
/// Verified in bootloader `FUN_0000330C` and `FUN_000064D8`:
/// - `0xA5A5_A5A5`: enter `"USB Connection"` `WinUSB` bootloader immediately on reset.
/// - `0xB5B5_B5B5`: jump directly to `0x0000_A000` app without checking `PH2`.
const BOOT_MAILBOX_ADDR: usize = 0x2002_6FFC;
const BOOT_MAGIC_ENTER_USB: u32 = 0xA5A5_A5A5;

/// Triggers an ARM Cortex-M system reset (`SCB->AIRCR` `SYSRESETREQ`).
pub fn system_reset() -> ! {
    crate::gpio::force_heater_safe_off();
    // SAFETY: Standard Cortex-M4 SCB->AIRCR SYSRESETREQ sequence.
    unsafe {
        cortex_m::asm::dsb();
        regs::write_u32(0xE000_ED0C, 0x05FA_0004);
        cortex_m::asm::dsb();
    }
    loop {
        cortex_m::asm::nop();
    }
}

/// Reboots directly into the factory `"USB Connection"` `WinUSB` bootloader.
///
/// Writes the verified `0xA5A5_A5A5` magic flag to `0x2002_6FFC` before
/// triggering `SYSRESETREQ`, requiring no button press or USB-C cable replug.
pub fn enter_usb_bootloader() -> ! {
    crate::gpio::force_heater_safe_off();
    // SAFETY: `0x2002_6FFC` is the factory bootloader's SRAM3 mode-select mailbox.
    unsafe {
        regs::write_u32(BOOT_MAILBOX_ADDR, BOOT_MAGIC_ENTER_USB);
    }
    system_reset();
}

unsafe fn set_clock_div(div: u32) {
    // SAFETY: Caller unlocked FCG and CMU registers.
    unsafe {
        let on_mpll = (regs::read_u8(cmu::CKSWR) & 0x07) == 5;
        if on_mpll {
            let f0 = regs::read_u32(fcg::FCG0);
            let f1 = regs::read_u32(fcg::FCG1);
            let f2 = regs::read_u32(fcg::FCG2);
            let f3 = regs::read_u32(fcg::FCG3);
            regs::write_u32(fcg::FCG0, 0xFFFF_FAEE);
            regs::write_u32(fcg::FCG1, 0xFFFF_FFFF);
            regs::write_u32(fcg::FCG2, 0xFFFF_FFFF);
            regs::write_u32(fcg::FCG3, 0xFFFF_FFFF);
            spin_cycles(6_000);
            regs::write_u32(cmu::SCFGR, div);
            spin_cycles(6_000);
            regs::write_u32(fcg::FCG0, f0);
            regs::write_u32(fcg::FCG1, f1);
            regs::write_u32(fcg::FCG2, f2);
            regs::write_u32(fcg::FCG3, f3);
        } else {
            regs::write_u32(cmu::SCFGR, div);
        }
        spin_cycles(6_000);
    }
}

unsafe fn set_sysclk_src(src: u8) {
    // SAFETY: Caller unlocked FCG and CMU registers and ensured `src` oscillator is stable.
    unsafe {
        let f0 = regs::read_u32(fcg::FCG0);
        let f1 = regs::read_u32(fcg::FCG1);
        let f2 = regs::read_u32(fcg::FCG2);
        let f3 = regs::read_u32(fcg::FCG3);
        regs::write_u32(fcg::FCG0, 0xFFFF_FAEE);
        regs::write_u32(fcg::FCG1, 0xFFFF_FFFF);
        regs::write_u32(fcg::FCG2, 0xFFFF_FFFF);
        regs::write_u32(fcg::FCG3, 0xFFFF_FFFF);
        spin_cycles(6_000);
        regs::write_u8(cmu::CKSWR, src);
        spin_cycles(6_000);
        regs::write_u32(fcg::FCG0, f0);
        regs::write_u32(fcg::FCG1, f1);
        regs::write_u32(fcg::FCG2, f2);
        regs::write_u32(fcg::FCG3, f3);
        spin_cycles(6_000);
    }
}

unsafe fn wait_osc_stable(mask: u8) {
    for _ in 0..100_000u32 {
        // SAFETY: Reading oscillator status register has no side effects.
        if (unsafe { regs::read_u8(cmu::OSCSTBSR) } & mask) != 0 {
            return;
        }
        cortex_m::asm::nop();
    }
}

fn spin_cycles(n: u32) {
    cortex_m::asm::delay(n);
}
