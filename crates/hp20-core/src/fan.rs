//! Priority cooling fan arbiter (`PA5` PWM + `PA9` rail).
//!
//! Implements Section 3.2 of `docs/design-v1.md`:
//! - Minimum non-zero duty `30%` with a `500 ms` `100%` kickstart pulse on `0% -> >0%`.
//! - Priority 1 (Chassis safety): `SafetyOverride::ForceFull`, missing NTC, or `T_ntc >= 50 °C` -> `100%`;
//!   proactive linear ramp `35% @ 38 °C -> 100% @ 48 °C` with `<= 36 °C` off hysteresis.
//! - Priority 2 (Active heating): `0%` while chassis is cool (`< 38 °C`), plus optional `60%`
//!   step-down assist when `T_plate > T_sp + 15 °C`.
//! - Priority 3 (Reflow cooldown): `50%` while `T_plate > liquidus - 10 °C` or during the first `5 s`,
//!   then `100%` down to `50 °C`, throttling back to `50%` if cooling slope exceeds `-4.5 °C/s`
//!   (respecting the IPC J-STD-020 `-6 °C/s` thermal-shock limit).
//! - Priority 4 (Post-heat safe-touch, including boot onto a hot plate): `>= 80 °C -> 100%`,
//!   `50..80 °C -> 60%`, off at `<= 46 °C` hysteresis.

use crate::safety::FanOverride;

/// Minimum non-zero fan duty (`%`) to overcome brushless fan stiction.
pub const MIN_NONZERO_DUTY_PCT: u8 = 30;
/// Duration (`ms`) of the `100%` kickstart pulse on `0% -> >0%` transitions.
pub const KICKSTART_MS: u16 = 500;

/// Case NTC temperature (`0.1 °C`) where proactive chassis cooling begins (`38.0 °C`).
const CASE_RAMP_START_DECI_C: i16 = 380;
/// Case NTC temperature (`0.1 °C`) where proactive chassis cooling turns off (`36.0 °C`).
const CASE_RAMP_OFF_DECI_C: i16 = 360;
/// Case NTC temperature (`0.1 °C`) where proactive chassis cooling reaches `100%` (`48.0 °C`).
const CASE_RAMP_FULL_DECI_C: i16 = 480;
/// Case NTC critical overtemperature threshold (`50.0 °C`).
const CASE_CRITICAL_DECI_C: i16 = 500;

/// Plate temperature (`0.1 °C`) for `100%` safe-touch cooling (`80.0 °C`).
const SAFE_TOUCH_HIGH_DECI_C: i16 = 800;
/// Plate temperature (`0.1 °C`) for `60%` safe-touch cooling (`50.0 °C`).
const SAFE_TOUCH_START_DECI_C: i16 = 500;
/// Plate temperature (`0.1 °C`) where safe-touch cooling turns off (`46.0 °C`).
const SAFE_TOUCH_OFF_DECI_C: i16 = 460;

/// Plate overshoot (`0.1 °C`) above setpoint that triggers `60%` step-down assist (`15.0 °C`).
const STEP_DOWN_START_DECI_C: i16 = 150;
/// Overshoot (`0.1 °C`) where step-down assist disengages (`8.0 °C`).
const STEP_DOWN_OFF_DECI_C: i16 = 80;

/// Reflow cooldown gentle-start duration (`ms`).
const REFLOW_GENTLE_MS: u32 = 5_000;
/// Reflow cooldown thermal-shock throttle threshold (`°C/s`, negative = cooling).
const REFLOW_SHOCK_LIMIT_C_S: f32 = -4.5;
/// Reflow cooldown slope (`°C/s`) to exit thermal-shock throttle.
const REFLOW_SHOCK_RELEASE_C_S: f32 = -3.5;
/// First-order cooling-rate filter time constant (`s`).
const RATE_FILTER_TAU_S: f32 = 0.5;

/// Operating context supplied to [`FanArbiter::step`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FanMode {
    /// Idle, sleep, or post-heat cooldown (safe-touch policy active).
    Standby,
    /// Pre-arming fan spin check (commands `100%` unconditionally).
    PreArmTest,
    /// Active heating (`HEAT`, `REFLOW` ramp/soak/peak, or `REPAIR`).
    ActiveHeating {
        /// Optional target temperature (`0.1 °C`) enabling `60%` step-down assist
        /// when `T_plate > target + 15.0 °C` (`Some` in `HEAT`/`REPAIR`, `None` in `REFLOW`).
        step_down_target_deci_c: Option<i16>,
    },
    /// Active reflow cooldown with liquidus guard and `-4.5 °C/s` shock throttling.
    ReflowCooldown {
        /// Alloy liquidus temperature (`0.1 °C`).
        liquidus_deci_c: i16,
        /// Milliseconds elapsed since entering reflow cooldown.
        elapsed_ms: u32,
    },
}

/// Dominant priority reason driving the current fan command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FanReason {
    /// Fan off (`0%`).
    Off,
    /// Safety supervisor forced `100%` (critical plate/TC/case fault).
    SafetyOverride,
    /// Pre-arming spin test (`100%`).
    PreArmTest,
    /// Chassis NTC safety ramp or critical case overtemperature.
    ChassisThermal,
    /// Active reflow cooldown (gentle above liquidus or full below).
    ReflowCooldown,
    /// Active reflow cooldown throttled to `50%` due to `dT/dt < -4.5 °C/s`.
    ReflowShockThrottle,
    /// Optional `60%` step-down assist during `HEAT`/`REPAIR`.
    StepDownAssist,
    /// Post-heat / hot-boot safe-touch cooling (`>= 50 °C` down to `<= 46 °C`).
    SafeTouchCooldown,
}

/// Inputs sampled on each fan arbitration tick (nominally `40 ms`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FanInput {
    /// Elapsed milliseconds since previous tick (`1..=500`).
    pub dt_ms: u16,
    /// Raw un-offset plate temperature (`0.1 °C`).
    pub plate_deci_c: i16,
    /// Case NTC temperature (`0.1 °C`), `None` if NTC is faulted.
    pub ntc_deci_c: Option<i16>,
    /// Override emitted by [`crate::safety::SafetySupervisor`].
    pub safety_override: FanOverride,
    /// Current application operating mode.
    pub mode: FanMode,
}

/// Result emitted by [`FanArbiter::step`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FanOutput {
    /// Commanded PWM duty (`0` or `30..=100%`), including any active kickstart pulse.
    pub duty_pct: u8,
    /// Priority reason controlling the fan.
    pub reason: FanReason,
    /// Filtered plate temperature slope (`0.1 °C/s`, negative while cooling).
    pub plate_rate_deci_c_s: i16,
}

/// Stateful cooling fan priority arbiter.
#[derive(Debug, Clone, Copy)]
pub struct FanArbiter {
    kickstart_rem_ms: u16,
    flags: u8,
    prev_plate_deci_c: Option<i16>,
    filtered_rate_c_s: f32,
}

const FLAG_PREV_NONZERO: u8 = 1 << 0;
const FLAG_CHASSIS_ACTIVE: u8 = 1 << 1;
const FLAG_SAFE_TOUCH_ACTIVE: u8 = 1 << 2;
const FLAG_STEP_DOWN_ACTIVE: u8 = 1 << 3;
const FLAG_SHOCK_THROTTLED: u8 = 1 << 4;

impl Default for FanArbiter {
    fn default() -> Self {
        Self::new()
    }
}

impl FanArbiter {
    /// Creates a new fan arbiter initialized to `0%` (stopped).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            kickstart_rem_ms: 0,
            flags: 0,
            prev_plate_deci_c: None,
            filtered_rate_c_s: 0.0,
        }
    }

    const fn has_flag(&self, bit: u8) -> bool {
        (self.flags & bit) != 0
    }

    fn set_flag(&mut self, bit: u8, active: bool) {
        if active {
            self.flags |= bit;
        } else {
            self.flags &= !bit;
        }
    }

    /// Computes the next fan duty command using the Section 3.2 priority stack.
    pub fn step(&mut self, input: FanInput) -> FanOutput {
        let dt_ms = input.dt_ms.clamp(1, 500);
        self.update_plate_rate(input.plate_deci_c, dt_ms);

        let (raw_duty, reason) = self.arbitrate(input);

        // Enforce 30% minimum non-zero floor.
        let floored = if raw_duty == 0 {
            0
        } else {
            raw_duty.clamp(MIN_NONZERO_DUTY_PCT, 100)
        };

        // 500 ms 100% kickstart pulse on 0% -> >0% transitions.
        if floored > 0 && !self.has_flag(FLAG_PREV_NONZERO) {
            self.kickstart_rem_ms = KICKSTART_MS;
        }
        self.set_flag(FLAG_PREV_NONZERO, floored > 0);

        let final_duty = if floored == 0 {
            self.kickstart_rem_ms = 0;
            0
        } else if self.kickstart_rem_ms > 0 {
            self.kickstart_rem_ms = self.kickstart_rem_ms.saturating_sub(dt_ms);
            100
        } else {
            floored
        };

        FanOutput {
            duty_pct: final_duty,
            reason,
            plate_rate_deci_c_s: rate_to_deci_c_s(self.filtered_rate_c_s),
        }
    }

    fn update_plate_rate(&mut self, plate_deci_c: i16, dt_ms: u16) {
        if let Some(prev) = self.prev_plate_deci_c {
            let step_s = f32::from(dt_ms) / 1_000.0;
            let inst_rate =
                ((f32::from(plate_deci_c) - f32::from(prev)) / (10.0 * step_s)).clamp(-20.0, 20.0);
            let alpha = step_s / (RATE_FILTER_TAU_S + step_s);
            self.filtered_rate_c_s += alpha * (inst_rate - self.filtered_rate_c_s);
        } else {
            self.filtered_rate_c_s = 0.0;
        }
        self.prev_plate_deci_c = Some(plate_deci_c);
    }

    fn arbitrate(&mut self, input: FanInput) -> (u8, FanReason) {
        // Priority 1a: Safety supervisor force-full override or faulted NTC.
        if input.safety_override == FanOverride::ForceFull {
            return (100, FanReason::SafetyOverride);
        }

        let chassis_duty = self.eval_chassis(input.ntc_deci_c);
        if chassis_duty == 100 {
            return (100, FanReason::ChassisThermal);
        }

        // Pre-arm spin check demands 100%.
        if matches!(input.mode, FanMode::PreArmTest) {
            return (100, FanReason::PreArmTest);
        }

        // Evaluate mode-specific priority (Priority 2, 3, or 4).
        let (mode_duty, mode_reason) = match input.mode {
            FanMode::ActiveHeating {
                step_down_target_deci_c,
            } => {
                self.set_flag(FLAG_SHOCK_THROTTLED, false);
                self.set_flag(FLAG_SAFE_TOUCH_ACTIVE, false);
                self.eval_step_down(input.plate_deci_c, step_down_target_deci_c)
            }
            FanMode::ReflowCooldown {
                liquidus_deci_c,
                elapsed_ms,
            } => {
                self.set_flag(FLAG_STEP_DOWN_ACTIVE, false);
                self.eval_reflow_cooldown(input.plate_deci_c, liquidus_deci_c, elapsed_ms)
            }
            FanMode::Standby => {
                self.set_flag(FLAG_STEP_DOWN_ACTIVE, false);
                self.set_flag(FLAG_SHOCK_THROTTLED, false);
                self.eval_safe_touch(input.plate_deci_c)
            }
            FanMode::PreArmTest => (100, FanReason::PreArmTest),
        };

        // Proactive chassis cooling always overrides lower duties.
        if chassis_duty > mode_duty {
            (chassis_duty, FanReason::ChassisThermal)
        } else {
            (mode_duty, mode_reason)
        }
    }

    fn eval_chassis(&mut self, ntc_deci_c: Option<i16>) -> u8 {
        let Some(ntc) = ntc_deci_c else {
            self.set_flag(FLAG_CHASSIS_ACTIVE, true);
            return 100;
        };

        if ntc >= CASE_CRITICAL_DECI_C {
            self.set_flag(FLAG_CHASSIS_ACTIVE, true);
            return 100;
        }
        if ntc >= CASE_RAMP_START_DECI_C {
            self.set_flag(FLAG_CHASSIS_ACTIVE, true);
        } else if ntc <= CASE_RAMP_OFF_DECI_C {
            self.set_flag(FLAG_CHASSIS_ACTIVE, false);
        }

        if !self.has_flag(FLAG_CHASSIS_ACTIVE) {
            return 0;
        }

        if ntc >= CASE_RAMP_FULL_DECI_C {
            return 100;
        }
        if ntc <= CASE_RAMP_START_DECI_C {
            return 35;
        }

        // Linear ramp: 35% @ 38.0 °C -> 100% @ 48.0 °C (span = 100 deci-°C, +65%).
        let above = u32::from((ntc - CASE_RAMP_START_DECI_C).cast_unsigned());
        let span = u32::from((CASE_RAMP_FULL_DECI_C - CASE_RAMP_START_DECI_C).cast_unsigned());
        let extra = (above * 65) / span;
        (35 + extra).min(100) as u8
    }

    fn eval_step_down(&mut self, plate_deci_c: i16, target_deci_c: Option<i16>) -> (u8, FanReason) {
        let Some(target) = target_deci_c else {
            self.set_flag(FLAG_STEP_DOWN_ACTIVE, false);
            return (0, FanReason::Off);
        };

        let delta = plate_deci_c.saturating_sub(target);
        if delta > STEP_DOWN_START_DECI_C {
            self.set_flag(FLAG_STEP_DOWN_ACTIVE, true);
        } else if delta <= STEP_DOWN_OFF_DECI_C {
            self.set_flag(FLAG_STEP_DOWN_ACTIVE, false);
        }

        if self.has_flag(FLAG_STEP_DOWN_ACTIVE) {
            (60, FanReason::StepDownAssist)
        } else {
            (0, FanReason::Off)
        }
    }

    fn eval_reflow_cooldown(
        &mut self,
        plate_deci_c: i16,
        liquidus_deci_c: i16,
        elapsed_ms: u32,
    ) -> (u8, FanReason) {
        if plate_deci_c <= SAFE_TOUCH_OFF_DECI_C {
            self.set_flag(FLAG_SHOCK_THROTTLED, false);
            return (0, FanReason::Off);
        }

        // Keep cooling gentle while still near/above liquidus or during initial 5 s.
        if plate_deci_c > liquidus_deci_c - 100 || elapsed_ms < REFLOW_GENTLE_MS {
            self.set_flag(FLAG_SHOCK_THROTTLED, false);
            return (50, FanReason::ReflowCooldown);
        }

        // Thermal shock guard: throttle to 50% if cooling faster than -4.5 °C/s.
        if self.filtered_rate_c_s < REFLOW_SHOCK_LIMIT_C_S {
            self.set_flag(FLAG_SHOCK_THROTTLED, true);
        } else if self.filtered_rate_c_s > REFLOW_SHOCK_RELEASE_C_S {
            self.set_flag(FLAG_SHOCK_THROTTLED, false);
        }

        if self.has_flag(FLAG_SHOCK_THROTTLED) {
            (50, FanReason::ReflowShockThrottle)
        } else if plate_deci_c >= SAFE_TOUCH_START_DECI_C {
            (100, FanReason::ReflowCooldown)
        } else {
            // 46..50 °C hysteresis tail
            (60, FanReason::SafeTouchCooldown)
        }
    }

    fn eval_safe_touch(&mut self, plate_deci_c: i16) -> (u8, FanReason) {
        if plate_deci_c >= SAFE_TOUCH_START_DECI_C {
            self.set_flag(FLAG_SAFE_TOUCH_ACTIVE, true);
        } else if plate_deci_c <= SAFE_TOUCH_OFF_DECI_C {
            self.set_flag(FLAG_SAFE_TOUCH_ACTIVE, false);
        }

        if !self.has_flag(FLAG_SAFE_TOUCH_ACTIVE) {
            return (0, FanReason::Off);
        }

        if plate_deci_c >= SAFE_TOUCH_HIGH_DECI_C {
            (100, FanReason::SafeTouchCooldown)
        } else {
            (60, FanReason::SafeTouchCooldown)
        }
    }
}

fn rate_to_deci_c_s(rate_c_s: f32) -> i16 {
    let scaled = (rate_c_s * 10.0).clamp(-3000.0, 3000.0);
    #[expect(clippy::cast_possible_truncation, reason = "clamped to -3000..=3000")]
    let v = scaled as i16;
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    fn idle_input(plate_deci_c: i16, ntc_deci_c: Option<i16>) -> FanInput {
        FanInput {
            dt_ms: 40,
            plate_deci_c,
            ntc_deci_c,
            safety_override: FanOverride::Normal,
            mode: FanMode::Standby,
        }
    }

    #[test]
    fn kickstart_runs_for_500ms_on_startup_from_zero() {
        let mut fan = FanArbiter::new();

        // Cool idle: 0%
        let out = fan.step(idle_input(300, Some(280)));
        assert_eq!(out.duty_pct, 0);
        assert_eq!(out.reason, FanReason::Off);

        // Hot plate at 60 °C requests 60%, but kickstart holds 100% for 500 ms.
        for tick in 0..13 {
            let out = fan.step(idle_input(600, Some(280)));
            assert_eq!(
                out.duty_pct, 100,
                "tick {tick} should still be in 500 ms kickstart"
            );
            assert_eq!(out.reason, FanReason::SafeTouchCooldown);
        }

        // Next tick (520 ms elapsed) settles to 60%.
        let out = fan.step(idle_input(600, Some(280)));
        assert_eq!(out.duty_pct, 60);
    }

    #[test]
    fn chassis_safety_overrides_active_heating() {
        let mut fan = FanArbiter::new();
        // Warm up past kickstart.
        let mut inp = FanInput {
            dt_ms: 100,
            plate_deci_c: 2000,
            ntc_deci_c: Some(300),
            safety_override: FanOverride::Normal,
            mode: FanMode::ActiveHeating {
                step_down_target_deci_c: None,
            },
        };
        assert_eq!(fan.step(inp).duty_pct, 0);

        // NTC hits 43.0 °C (midpoint of 38..48 -> ~67%).
        inp.ntc_deci_c = Some(430);
        for _ in 0..6 {
            let _ = fan.step(inp);
        }
        let out = fan.step(inp);
        assert_eq!(out.reason, FanReason::ChassisThermal);
        assert!(
            (65..=70).contains(&out.duty_pct),
            "expected ~67%, got {}",
            out.duty_pct
        );

        // NTC missing (fault) forces 100%.
        inp.ntc_deci_c = None;
        let out = fan.step(inp);
        assert_eq!(out.duty_pct, 100);
        assert_eq!(out.reason, FanReason::ChassisThermal);
    }

    #[test]
    fn reflow_cooldown_respects_liquidus_and_thermal_shock_limit() {
        let mut fan = FanArbiter::new();

        // Prime past kickstart while above liquidus (218 -> 206 °C gently).
        let mut plate = 2180i16;
        for i in 0..15u32 {
            let out = fan.step(FanInput {
                dt_ms: 40,
                plate_deci_c: plate,
                ntc_deci_c: Some(300),
                safety_override: FanOverride::Normal,
                mode: FanMode::ReflowCooldown {
                    liquidus_deci_c: 2170,
                    elapsed_ms: i * 40,
                },
            });
            if i >= 13 {
                assert_eq!(out.duty_pct, 50);
                assert_eq!(out.reason, FanReason::ReflowCooldown);
            }
            plate -= 1; // -2.5 °C/s
        }

        // Cool continuously below liquidus - 10 °C (207 °C) and after 5 s at -2.5 °C/s -> 100%.
        let mut out = FanOutput {
            duty_pct: 0,
            reason: FanReason::Off,
            plate_rate_deci_c_s: 0,
        };
        for step_idx in 0..150u32 {
            plate -= 1; // -0.1 °C per 40 ms = -2.5 °C/s
            out = fan.step(FanInput {
                dt_ms: 40,
                plate_deci_c: plate,
                ntc_deci_c: Some(300),
                safety_override: FanOverride::Normal,
                mode: FanMode::ReflowCooldown {
                    liquidus_deci_c: 2170,
                    elapsed_ms: 6_000 + step_idx * 40,
                },
            });
        }
        assert_eq!(out.duty_pct, 100);
        assert_eq!(out.reason, FanReason::ReflowCooldown);

        // Sudden rapid cooling (-5.5 °C/s) -> throttles back to 50% (shock guard).
        for step_idx in 0..50u32 {
            plate -= 2; // -0.2 °C per 40 ms = -5.0 °C/s
            out = fan.step(FanInput {
                dt_ms: 40,
                plate_deci_c: plate,
                ntc_deci_c: Some(300),
                safety_override: FanOverride::Normal,
                mode: FanMode::ReflowCooldown {
                    liquidus_deci_c: 2170,
                    elapsed_ms: 8_000 + step_idx * 40,
                },
            });
        }
        assert_eq!(out.duty_pct, 50);
        assert_eq!(out.reason, FanReason::ReflowShockThrottle);
    }

    #[test]
    fn safe_touch_cooldown_has_46c_hysteresis() {
        let mut fan = FanArbiter::new();

        // Boot onto hot 90 °C plate -> 100%.
        for _ in 0..15 {
            let out = fan.step(idle_input(900, Some(280)));
            assert_eq!(out.duty_pct, 100);
            assert_eq!(out.reason, FanReason::SafeTouchCooldown);
        }

        // Cool to 65 °C -> 60%.
        let out = fan.step(idle_input(650, Some(280)));
        assert_eq!(out.duty_pct, 60);

        // Cool to 48 °C (above 46 °C off threshold) -> stays 60%.
        let out = fan.step(idle_input(480, Some(280)));
        assert_eq!(out.duty_pct, 60);

        // Cool to 46.0 °C -> turns off.
        let out = fan.step(idle_input(460, Some(280)));
        assert_eq!(out.duty_pct, 0);
        assert_eq!(out.reason, FanReason::Off);
    }

    #[test]
    fn step_down_assist_activates_only_when_plate_far_above_setpoint() {
        let mut fan = FanArbiter::new();
        let mode = FanMode::ActiveHeating {
            step_down_target_deci_c: Some(1500),
        };
        // Prime past kickstart with 180 °C plate vs 150 °C setpoint (+30 °C > 15 °C).
        let mut out = FanOutput {
            duty_pct: 0,
            reason: FanReason::Off,
            plate_rate_deci_c_s: 0,
        };
        for _ in 0..16 {
            out = fan.step(FanInput {
                dt_ms: 40,
                plate_deci_c: 1800,
                ntc_deci_c: Some(280),
                safety_override: FanOverride::Normal,
                mode,
            });
        }
        assert_eq!(out.duty_pct, 60);
        assert_eq!(out.reason, FanReason::StepDownAssist);

        // Once within +8 °C, step-down assist turns off.
        out = fan.step(FanInput {
            dt_ms: 40,
            plate_deci_c: 1580,
            ntc_deci_c: Some(280),
            safety_override: FanOverride::Normal,
            mode,
        });
        assert_eq!(out.duty_pct, 0);
    }
}
