//! NMEA-style CSV telemetry frame formatter for USB CDC-ACM (25 Hz) and TX-only BT (2 Hz).
//!
//! Frame format (`docs/design-v1.md` Section 6):
//! ```text
//! $HP20,1,<up_s>,<st>,<plate_dC>,<tgt_dC>,<case_dC>,<vin_mV>,<cur_mA>,<duty_pm>,<fan_pct>,<act_hex>,<lat_hex>*<xor>\r\n
//! ```

use core::fmt::Write;
use heapless::String;

use crate::safety::{FaultFlags, SupervisorState};

/// Snapshot of runtime telemetry fields serialized into one CSV line.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TelemetryFrame {
    /// Monotonic uptime in whole seconds.
    pub uptime_s: u32,
    /// Current safety supervisor state.
    pub state: SupervisorState,
    /// Raw un-offset plate temperature (`0.1 °C`).
    pub plate_deci_c: i16,
    /// Active target temperature (`0.1 °C`, `0` when disarmed).
    pub target_deci_c: i16,
    /// Case NTC temperature (`0.1 °C`, `-999` emitted if NTC faulted).
    pub case_deci_c: Option<i16>,
    /// Input supply voltage (`mV`).
    pub vin_mv: u16,
    /// Measured heater current (`mA`).
    pub curr_ma: u16,
    /// Commanded heater PWM duty (`0..=1000‰`).
    pub duty_permille: u16,
    /// Commanded cooling fan PWM duty (`0..=100%`).
    pub fan_pct: u8,
    /// Active (live) safety fault bitmask.
    pub active_faults: FaultFlags,
    /// Latched safety fault bitmask.
    pub latched_faults: FaultFlags,
}

/// Compact numeric state code used in `<st>` of the `$HP20,1,...` frame.
#[must_use]
pub const fn state_code(state: SupervisorState) -> u8 {
    match state {
        SupervisorState::BootSafeOff => 0,
        SupervisorState::Idle => 1,
        SupervisorState::Inhibited => 2,
        SupervisorState::Heating => 3,
        SupervisorState::Cooldown => 4,
        SupervisorState::FaultLatched => 5,
    }
}

/// Formats one telemetry snapshot into a checksummed NMEA-style CSV line (`<= 96 B`).
#[must_use]
pub fn format_frame(frame: TelemetryFrame) -> String<96> {
    let mut payload: String<86> = String::new();
    let case_val = frame.case_deci_c.unwrap_or(-999);
    let _ = write!(
        payload,
        "HP20,1,{},{},{},{},{},{},{},{},{},{:X},{:X}",
        frame.uptime_s,
        state_code(frame.state),
        frame.plate_deci_c,
        frame.target_deci_c,
        case_val,
        frame.vin_mv,
        frame.curr_ma,
        frame.duty_permille,
        frame.fan_pct,
        frame.active_faults.bits(),
        frame.latched_faults.bits(),
    );

    let xor = payload.as_bytes().iter().fold(0u8, |acc, &b| acc ^ b);

    let mut line: String<96> = String::new();
    let _ = write!(line, "${payload}*{xor:02X}\r\n");
    line
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn formats_valid_nmea_csv_frame_with_xor_checksum() {
        let line = format_frame(TelemetryFrame {
            uptime_s: 123,
            state: SupervisorState::Heating,
            plate_deci_c: 2175,
            target_deci_c: 2520,
            case_deci_c: Some(342),
            vin_mv: 28_000,
            curr_ma: 4_520,
            duty_permille: 325,
            fan_pct: 50,
            active_faults: FaultFlags::NONE,
            latched_faults: FaultFlags::NONE,
        });

        assert!(line.starts_with("$HP20,1,123,3,2175,2520,342,28000,4520,325,50,0,0*"));
        assert!(line.ends_with("\r\n"));
        assert!(line.len() <= 80, "frame unexpectedly long: {}", line.len());

        // Independently verify XOR checksum between '$' and '*'.
        let star = line.find('*').expect("checksum delimiter");
        let body = &line.as_bytes()[1..star];
        let calc = body.iter().fold(0u8, |acc, &b| acc ^ b);
        let parsed = u8::from_str_radix(&line[star + 1..star + 3], 16).expect("hex xor");
        assert_eq!(parsed, calc);
    }

    #[test]
    fn encodes_missing_ntc_and_fault_hex() {
        let line = format_frame(TelemetryFrame {
            uptime_s: 5,
            state: SupervisorState::FaultLatched,
            plate_deci_c: 310,
            target_deci_c: 0,
            case_deci_c: None,
            vin_mv: 5_100,
            curr_ma: 0,
            duty_permille: 0,
            fan_pct: 100,
            active_faults: FaultFlags::NTC_FAULT,
            latched_faults: FaultFlags::ADC_OR_GATE_FAULT,
        });

        assert!(line.contains(",5,5,310,0,-999,5100,0,0,100,10,400*"));
    }
}
