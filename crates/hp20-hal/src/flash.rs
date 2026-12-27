//! Bounds-checked HC32F460 `EFM` internal flash driver for NV settings storage.
//!
//! Strictly restricts all erase and program operations to the 16 KB NV
//! partition (`0x0007_A000..0x0007_E000`, sectors 61–62), which the factory
//! bootloader preserves across firmware updates (`0x0000_A000..0x0007_9FFF`)
//! and which avoids the hardware-protected top sector (`0x0007_E000`).

use core::fmt;

use crate::regs::{self, efm};

/// First byte of the allowed non-volatile settings flash partition (Sector 61).
pub const NV_BASE_ADDR: usize = 0x0007_A000;
/// Exclusive end of the allowed NV partition (end of Sector 62; Sector 63 is reserved).
pub const NV_END_ADDR: usize = 0x0007_E000;
/// HC32F460 flash erase sector size (8 KB).
pub const SECTOR_SIZE: usize = 0x2000;

/// Dedicated `OpenHP20` reflow profile storage sector (`Sector 61`, 8 KB).
pub const NV_PROFILES_SECTOR: usize = 0x0007_A000;
/// Dedicated `OpenHP20` user configuration sector (`Sector 62`, 8 KB).
pub const NV_CONFIG_SECTOR: usize = 0x0007_C000;

const EFM_FAPRT_KEY1: u32 = 0x0123;
const EFM_FAPRT_KEY2: u32 = 0x3210;
const EFM_FSR_OPTEND: u32 = 1 << 4;
const EFM_FSR_RDY: u32 = 1 << 8;
/// Error status bits in `EFM.FSR`: `PEWERR | PEPRTERR | PGSZERR | PGMISMTCH | COLERR` (excludes bit 4 `OPTEND`).
const EFM_FSR_ERR_MASK: u32 = (1 << 0) | (1 << 1) | (1 << 2) | (1 << 3) | (1 << 5);
const EFM_FSCLR_ALL: u32 = 0x13F;
const EFM_FRMC_CACHE_MASK: u32 = 0x0101_0000;
const EFM_FWMC_PEMODE: u32 = 1 << 0;
const EFM_FWMC_PEMOD_MASK: u32 = 0x70;
const EFM_FWMC_PEMOD_PROGRAM: u32 = 0x10;
const EFM_FWMC_PEMOD_SECTOR_ERASE: u32 = 0x40;

/// Errors returned by [`erase_sector`], [`write_words`], and [`read_words`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlashError {
    /// Target address range falls outside `0x0007_A000..0x0007_E000`.
    OutOfBounds,
    /// Sector address is not 8 KB aligned, or word address is not 4-byte aligned.
    Unaligned,
    /// `EFM` controller timed out or reported a program/erase hardware fault.
    HardwareFault,
    /// Readback after programming did not match the requested word.
    VerifyFailed,
}

impl fmt::Display for FlashError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::OutOfBounds => f.write_str("flash address outside NV partition"),
            Self::Unaligned => f.write_str("flash address not properly aligned"),
            Self::HardwareFault => f.write_str("EFM program/erase hardware fault"),
            Self::VerifyFailed => f.write_str("flash readback verification mismatch"),
        }
    }
}

impl core::error::Error for FlashError {}

/// Reads 32-bit words from the NV flash partition into `dst`.
///
/// # Errors
///
/// Returns [`FlashError::OutOfBounds`] or [`FlashError::Unaligned`] if the
/// target range is invalid.
pub fn read_words(addr: usize, dst: &mut [u32]) -> Result<(), FlashError> {
    validate_word_range(addr, dst.len())?;
    for (i, slot) in dst.iter_mut().enumerate() {
        // SAFETY: `validate_word_range` guarantees 4-byte alignment inside valid flash.
        *slot = unsafe { regs::read_u32(addr + i * 4) };
    }
    Ok(())
}

/// Erases a single 8 KB flash sector inside `0x0007_A000..0x0007_E000`.
///
/// # Errors
///
/// Returns [`FlashError::OutOfBounds`], [`FlashError::Unaligned`], or
/// [`FlashError::HardwareFault`] if the `EFM` sector erase fails.
pub fn erase_sector(sector_addr: usize) -> Result<(), FlashError> {
    if !(NV_BASE_ADDR..NV_END_ADDR).contains(&sector_addr) {
        return Err(FlashError::OutOfBounds);
    }
    if (sector_addr & (SECTOR_SIZE - 1)) != 0 {
        return Err(FlashError::Unaligned);
    }

    cortex_m::interrupt::free(|_| {
        // SAFETY: Verified HC32F460 EFM sector-erase sequence from stock V1.8 (`FUN_0000C5E8`).
        unsafe {
            unlock_and_enable_pe()?;
            let saved_frmc = regs::read_u32(efm::FRMC);
            regs::write_u32(efm::FRMC, saved_frmc & !EFM_FRMC_CACHE_MASK);
            regs::write_u32(efm::FSCLR, EFM_FSCLR_ALL);

            let fwmc = regs::read_u32(efm::FWMC);
            regs::write_u32(
                efm::FWMC,
                (fwmc & !EFM_FWMC_PEMOD_MASK) | EFM_FWMC_PEMOD_SECTOR_ERASE,
            );
            regs::write_u32(sector_addr, 0);
            cortex_m::asm::dsb();

            let res = wait_op_done();
            regs::write_u32(efm::FSCLR, EFM_FSCLR_ALL);

            let fwmc = regs::read_u32(efm::FWMC);
            regs::write_u32(efm::FWMC, fwmc & !EFM_FWMC_PEMOD_MASK);
            let cur_frmc = regs::read_u32(efm::FRMC);
            regs::write_u32(
                efm::FRMC,
                (cur_frmc & !EFM_FRMC_CACHE_MASK) | (saved_frmc & EFM_FRMC_CACHE_MASK),
            );
            disable_pe();
            res
        }
    })
}

/// Programs 32-bit words into an erased NV flash region and verifies readback.
///
/// # Errors
///
/// Returns [`FlashError::OutOfBounds`], [`FlashError::Unaligned`],
/// [`FlashError::HardwareFault`], or [`FlashError::VerifyFailed`].
pub fn write_words(addr: usize, words: &[u32]) -> Result<(), FlashError> {
    validate_word_range(addr, words.len())?;
    if words.is_empty() {
        return Ok(());
    }

    cortex_m::interrupt::free(|_| {
        // SAFETY: Verified HC32F460 EFM word-program sequence from stock V1.8 (`FUN_0000C4D4`).
        unsafe {
            unlock_and_enable_pe()?;
            let saved_frmc = regs::read_u32(efm::FRMC);
            regs::write_u32(efm::FRMC, saved_frmc & !EFM_FRMC_CACHE_MASK);

            let mut result = Ok(());
            for (i, &word) in words.iter().enumerate() {
                regs::write_u32(efm::FSCLR, EFM_FSCLR_ALL);
                let fwmc = regs::read_u32(efm::FWMC);
                regs::write_u32(
                    efm::FWMC,
                    (fwmc & !EFM_FWMC_PEMOD_MASK) | EFM_FWMC_PEMOD_PROGRAM,
                );
                let target = addr + i * 4;
                regs::write_u32(target, word);
                cortex_m::asm::dsb();
                if let Err(err) = wait_op_done() {
                    result = Err(err);
                    break;
                }
                regs::write_u32(efm::FSCLR, EFM_FSCLR_ALL);
                let fwmc = regs::read_u32(efm::FWMC);
                regs::write_u32(efm::FWMC, fwmc & !EFM_FWMC_PEMOD_MASK);
                if regs::read_u32(target) != word {
                    result = Err(FlashError::VerifyFailed);
                    break;
                }
            }

            let fwmc = regs::read_u32(efm::FWMC);
            regs::write_u32(efm::FWMC, fwmc & !EFM_FWMC_PEMOD_MASK);
            let cur_frmc = regs::read_u32(efm::FRMC);
            regs::write_u32(
                efm::FRMC,
                (cur_frmc & !EFM_FRMC_CACHE_MASK) | (saved_frmc & EFM_FRMC_CACHE_MASK),
            );
            disable_pe();
            result
        }
    })
}

/// Returns the raw `EFM.FSR` hardware status register for diagnostics.
#[must_use]
pub fn status_reg() -> u32 {
    // SAFETY: Reading `EFM.FSR` has no side effects.
    unsafe { regs::read_u32(efm::FSR) }
}

fn validate_word_range(addr: usize, word_count: usize) -> Result<(), FlashError> {
    if (addr & 3) != 0 {
        return Err(FlashError::Unaligned);
    }
    let byte_len = word_count.checked_mul(4).ok_or(FlashError::OutOfBounds)?;
    let end = addr.checked_add(byte_len).ok_or(FlashError::OutOfBounds)?;
    if addr < NV_BASE_ADDR || end > NV_END_ADDR {
        return Err(FlashError::OutOfBounds);
    }
    Ok(())
}

unsafe fn unlock_and_enable_pe() -> Result<(), FlashError> {
    // SAFETY: Caller runs inside critical section with valid EFM register addresses.
    unsafe {
        // Writing KEY1 while FAPRT is already unlocked (1) locks EFM on HC32F460,
        // so only emit the unlock key sequence when currently locked (0).
        if regs::read_u32(efm::FAPRT) == 0 {
            regs::write_u32(efm::FAPRT, EFM_FAPRT_KEY1);
            regs::write_u32(efm::FAPRT, EFM_FAPRT_KEY2);
        }
        if regs::read_u32(efm::FAPRT) == 0 {
            return Err(FlashError::HardwareFault);
        }
        wait_ready()?;
        let fwmc = regs::read_u32(efm::FWMC);
        // Enable PEMODE (bit 0) and keep BUSHLDCTL (bit 8) = 0 (bus hold during P/E).
        regs::write_u32(efm::FWMC, (fwmc | EFM_FWMC_PEMODE) & !(1 << 8));
        Ok(())
    }
}

unsafe fn disable_pe() {
    // SAFETY: Disabling PEMODE returns EFM to normal read-only mode.
    unsafe {
        let fwmc = regs::read_u32(efm::FWMC);
        regs::write_u32(efm::FWMC, fwmc & !EFM_FWMC_PEMODE);
    }
}

unsafe fn wait_ready() -> Result<(), FlashError> {
    for _ in 0..2_000_000u32 {
        // SAFETY: Reading EFM.FSR has no side effects.
        if (unsafe { regs::read_u32(efm::FSR) } & EFM_FSR_RDY) != 0 {
            return Ok(());
        }
        cortex_m::asm::nop();
    }
    Err(FlashError::HardwareFault)
}

unsafe fn wait_op_done() -> Result<(), FlashError> {
    for _ in 0..4_000_000u32 {
        // SAFETY: Reading EFM.FSR has no side effects.
        let fsr = unsafe { regs::read_u32(efm::FSR) };
        if (fsr & EFM_FSR_ERR_MASK) != 0 {
            return Err(FlashError::HardwareFault);
        }
        if (fsr & EFM_FSR_OPTEND) != 0 && (fsr & EFM_FSR_RDY) != 0 {
            return Ok(());
        }
        cortex_m::asm::nop();
    }
    Err(FlashError::HardwareFault)
}
