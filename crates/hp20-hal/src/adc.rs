//! `ADC1` polling driver for HP20 analog channels `PA0..PA4` (`CH0..CH4`).

use core::fmt;

use crate::{
    gpio::{self, PCR_ANALOG, Port},
    regs::{self, adc1, cmu, fcg},
};

/// Errors returned by [`Adc1`] conversion methods.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AdcError {
    /// `ADC1` failed to assert `EOCA` within the polling deadline.
    Timeout,
}

impl fmt::Display for AdcError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Timeout => f.write_str("ADC1 end-of-conversion timeout"),
        }
    }
}

impl core::error::Error for AdcError {}

/// Raw 12-bit readings from the five HP20 `ADC1` channels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AdcRawSample {
    /// `CH0` (`PA0`): plate thermocouple amplifier output.
    pub tc_raw: u16,
    /// `CH1` (`PA1`): case NTC thermistor divider.
    pub ntc_raw: u16,
    /// `CH2` (`PA2`): heater current sense.
    pub current_raw: u16,
    /// `CH3` (`PA3`): input supply voltage divider.
    pub vin_raw: u16,
    /// `CH4` (`PA4`): cooling fan current/tach sense.
    pub fan_raw: u16,
}

/// Polling driver for `CM_ADC1` (`0x4004_0000`).
pub struct Adc1 {
    _private: (),
}

impl Adc1 {
    /// Enables `ADC1` clock, configures `PA0..PA4` as analog inputs, and enables `CH0..CH4`.
    #[must_use]
    pub fn init() -> Self {
        for pin in 0..5u8 {
            gpio::set_func(Port::A, pin, 0);
            gpio::configure_pin(Port::A, pin, PCR_ANALOG);
        }

        // SAFETY: Verified ADC1 register sequence from stock V1.8 (`FUN_00017978`, `FUN_000265C8`).
        unsafe {
            // Select PCLK2/PCLK4 as ADC peripheral clock source
            regs::write_u16(cmu::PERICKSEL, 0);
            // Enable ADC1 clock (FCG3 bit 0 -> clear to enable)
            let fcg3 = regs::read_u32(fcg::FCG3);
            regs::write_u32(fcg::FCG3, fcg3 & !0x01);

            // 12-bit resolution, right-aligned, single-shot Sequence A
            regs::write_u16(adc1::CR0, 0x0000);
            // Generous sampling time (0x80 ADC cycles) for CH0..CH4
            for ch in 0..5usize {
                regs::write_u8(adc1::SSTR_BASE + ch, 0x80);
            }
            // Enable CH0..CH4 in Sequence A
            regs::write_u32(adc1::CHSELRA0, 0x0000_001F);
            // Clear any stale EOCA flag (write-0-to-clear bit 0, preserve bit 1)
            regs::write_u8(adc1::ISR, 0x02);
        }

        Self { _private: () }
    }

    /// Performs a single conversion scan of `CH0..CH4` and returns the raw 12-bit values.
    ///
    /// # Errors
    ///
    /// Returns [`AdcError::Timeout`] if `EOCA` does not assert before the poll budget expires.
    pub fn read_once(&mut self) -> Result<AdcRawSample, AdcError> {
        // SAFETY: ADC1 is initialized and configured for single-shot Sequence A on CH0..CH4.
        unsafe {
            regs::write_u8(adc1::ISR, 0x02);
            regs::write_u8(adc1::STR, 1);
            let mut completed = false;
            for _ in 0..50_000u32 {
                if (regs::read_u8(adc1::ISR) & 0x01) != 0 {
                    regs::write_u8(adc1::ISR, 0x02);
                    completed = true;
                    break;
                }
                core::hint::spin_loop();
            }
            if !completed {
                return Err(AdcError::Timeout);
            }
            Ok(AdcRawSample {
                tc_raw: regs::read_u16(adc1::DR_BASE) & 0x0FFF,
                ntc_raw: regs::read_u16(adc1::DR_BASE + 2) & 0x0FFF,
                current_raw: regs::read_u16(adc1::DR_BASE + 4) & 0x0FFF,
                vin_raw: regs::read_u16(adc1::DR_BASE + 6) & 0x0FFF,
                fan_raw: regs::read_u16(adc1::DR_BASE + 8) & 0x0FFF,
            })
        }
    }

    /// Averages `8` consecutive scans for stable display and telemetry readings.
    ///
    /// # Errors
    ///
    /// Returns [`AdcError::Timeout`] if any of the 8 scans times out.
    pub fn read_averaged(&mut self) -> Result<AdcRawSample, AdcError> {
        let mut acc = [0u32; 5];
        for _ in 0..8 {
            let s = self.read_once()?;
            acc[0] += u32::from(s.tc_raw);
            acc[1] += u32::from(s.ntc_raw);
            acc[2] += u32::from(s.current_raw);
            acc[3] += u32::from(s.vin_raw);
            acc[4] += u32::from(s.fan_raw);
        }
        Ok(AdcRawSample {
            tc_raw: ((acc[0] + 4) / 8) as u16,
            ntc_raw: ((acc[1] + 4) / 8) as u16,
            current_raw: ((acc[2] + 4) / 8) as u16,
            vin_raw: ((acc[3] + 4) / 8) as u16,
            fan_raw: ((acc[4] + 4) / 8) as u16,
        })
    }
}
