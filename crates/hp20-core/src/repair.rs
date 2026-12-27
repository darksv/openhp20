//! Timed constant-temperature rework controller for `REPAIR` mode.
//!
//! Supports the four editable presets (`Debonding`, `Delamination`, `Lamination`, `Reballing`)
//! with ramp-rate limiting, at-temperature countdown trigger (`T_plate >= target - 3.0 °C`),
//! 10-second warning cue, completion cue, and automatic cooldown.

use crate::config::RepairPreset;

/// Active state of a `REPAIR` session.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RepairPhase {
    /// Disarmed standby.
    Idle,
    /// Ramping toward `preset.target_deci_c` at `preset.ramp_rate_deci_c_s`.
    Ramping,
    /// Holding at target temperature while counting down `remaining_s`.
    Holding,
    /// Countdown reached zero; heater OFF, cooling to safe-touch `<= 50.0 °C`.
    Cooldown,
    /// Session finished and cooled down.
    Complete,
}

/// Optional one-shot audio/UI event emitted by [`RepairEngine::step`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RepairEvent {
    /// No transition event on this tick.
    None,
    /// Target temperature reached; countdown timer started.
    HoldStarted,
    /// Ten seconds remaining in the hold timer.
    TenSecondsLeft,
    /// Timer expired; heater turned OFF and cooldown started.
    TimerFinished,
}

/// Output of one [`RepairEngine::step`] update.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RepairStepOutput {
    /// Current phase.
    pub phase: RepairPhase,
    /// Active setpoint (`0.1 °C`, `0` when heater is OFF).
    pub target_deci_c: i16,
    /// Instantaneous setpoint ramp slope (`°C/s`) for PID feed-forward.
    pub sp_rate_c_per_s: f32,
    /// `true` while heater should be energized.
    pub heater_active: bool,
    /// Remaining countdown seconds (`preset.duration_s` while ramping).
    pub remaining_s: u16,
    /// One-shot milestone event for buzzer/UI.
    pub event: RepairEvent,
}

/// Stateful `REPAIR` mode controller.
#[derive(Debug, Clone, Copy)]
pub struct RepairEngine {
    preset: RepairPreset,
    phase: RepairPhase,
    sp_c: f32,
    remaining_ms: u32,
    warned_10s: bool,
}

impl RepairEngine {
    /// Creates an idle repair engine for `preset`.
    #[must_use]
    pub const fn new(preset: RepairPreset) -> Self {
        Self {
            preset,
            phase: RepairPhase::Idle,
            sp_c: 25.0,
            remaining_ms: 0,
            warned_10s: false,
        }
    }

    /// Starts a timed repair session from current `plate_deci_c`.
    pub fn start(&mut self, preset: RepairPreset, plate_deci_c: i16) {
        self.preset = preset.validated();
        let plate_c = (f32::from(plate_deci_c) / 10.0).max(25.0);
        let target_c = f32::from(self.preset.target_deci_c) / 10.0;
        self.sp_c = plate_c.min(target_c);
        self.remaining_ms = u32::from(self.preset.duration_s) * 1_000;
        self.warned_10s = self.preset.duration_s <= 10;
        self.phase = if plate_deci_c >= self.preset.target_deci_c - 30 {
            self.sp_c = target_c;
            RepairPhase::Holding
        } else {
            RepairPhase::Ramping
        };
    }

    /// Extends an active or holding timer by `30 s` (clamped at `1800 s`).
    pub fn extend_30s(&mut self) {
        if matches!(self.phase, RepairPhase::Ramping | RepairPhase::Holding) {
            self.remaining_ms = self.remaining_ms.saturating_add(30_000).min(1_800_000);
            if self.remaining_ms > 10_000 {
                self.warned_10s = false;
            }
        }
    }

    /// Stops the session immediately and returns to [`RepairPhase::Idle`].
    pub fn stop(&mut self) {
        self.phase = RepairPhase::Idle;
        self.sp_c = 25.0;
    }

    /// Returns the current [`RepairPhase`].
    #[must_use]
    pub const fn phase(&self) -> RepairPhase {
        self.phase
    }

    /// Advances the repair session by `dt_ms` (nominally `40 ms`).
    pub fn step(&mut self, plate_deci_c: i16, dt_ms: u16) -> RepairStepOutput {
        let clamped_ms = dt_ms.clamp(1, 200);
        let dt_u32 = u32::from(clamped_ms);
        let step_s = f32::from(clamped_ms) / 1_000.0;
        let plate_c = f32::from(plate_deci_c) / 10.0;
        let target_c = f32::from(self.preset.target_deci_c) / 10.0;

        let mut sp_rate = 0.0f32;
        let mut event = RepairEvent::None;

        match self.phase {
            RepairPhase::Idle | RepairPhase::Complete => {}
            RepairPhase::Ramping => {
                let max_rate = (f32::from(self.preset.ramp_rate_deci_c_s) / 10.0).min(3.0);
                let max_sp = (plate_c + 8.0).min(target_c);
                if self.sp_c < max_sp {
                    let next_sp = (self.sp_c + max_rate * step_s).min(max_sp);
                    sp_rate = ((next_sp - self.sp_c) / step_s).clamp(0.0, max_rate);
                    self.sp_c = next_sp;
                }
                if plate_deci_c >= self.preset.target_deci_c - 30 {
                    self.sp_c = target_c;
                    self.phase = RepairPhase::Holding;
                    event = RepairEvent::HoldStarted;
                }
            }
            RepairPhase::Holding => {
                self.sp_c = target_c;
                self.remaining_ms = self.remaining_ms.saturating_sub(dt_u32);
                if !self.warned_10s && self.remaining_ms <= 10_000 && self.remaining_ms > 0 {
                    self.warned_10s = true;
                    event = RepairEvent::TenSecondsLeft;
                }
                if self.remaining_ms == 0 {
                    self.phase = RepairPhase::Cooldown;
                    self.sp_c = 0.0;
                    event = RepairEvent::TimerFinished;
                }
            }
            RepairPhase::Cooldown => {
                self.sp_c = 0.0;
                if plate_deci_c <= 500 {
                    self.phase = RepairPhase::Complete;
                }
            }
        }

        let heater_active = matches!(self.phase, RepairPhase::Ramping | RepairPhase::Holding);
        RepairStepOutput {
            phase: self.phase,
            target_deci_c: if heater_active {
                (self.sp_c * 10.0) as i16
            } else {
                0
            },
            sp_rate_c_per_s: sp_rate,
            heater_active,
            remaining_s: self.remaining_ms.div_ceil(1_000) as u16,
            event,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn countdown_starts_only_at_target_minus_3c_and_emits_cues() {
        let preset = RepairPreset {
            target_deci_c: 1_000, // 100 C
            duration_s: 30,
            ramp_rate_deci_c_s: 20,
        };
        let mut eng = RepairEngine::new(preset);
        eng.start(preset, 300);

        // Still ramping at 80 C -> timer stays at full 30 s.
        let out = eng.step(800, 100);
        assert_eq!(out.phase, RepairPhase::Ramping);
        assert_eq!(out.remaining_s, 30);

        // Reach 97.0 C (target - 3.0 C) -> HoldStarted!
        let out = eng.step(970, 40);
        assert_eq!(out.phase, RepairPhase::Holding);
        assert_eq!(out.event, RepairEvent::HoldStarted);

        let mut saw_10s = false;
        let mut saw_done = false;
        for _ in 0..800 {
            let s = eng.step(1_000, 40);
            if s.event == RepairEvent::TenSecondsLeft {
                saw_10s = true;
            }
            if s.event == RepairEvent::TimerFinished {
                saw_done = true;
                assert_eq!(s.phase, RepairPhase::Cooldown);
                assert!(!s.heater_active);
                break;
            }
        }
        assert!(saw_10s && saw_done);

        // Cool below 50 C -> Complete.
        let done = eng.step(490, 40);
        assert_eq!(done.phase, RepairPhase::Complete);
    }
}
