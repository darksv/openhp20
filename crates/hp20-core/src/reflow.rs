//! Piecewise-linear `T(t)` reflow profile engine and supply feasibility simulator.
//!
//! Implements Sections 2.1 and 2.2 of `docs/design-v1.md`:
//! - Manual-fitted thermal plant (`C_th = 85 J/K` bare, `1.5×` loss model) used for
//!   pre-start feasibility refusal (`< 100 W` refuses all default profiles; `100 W` refuses `SAC305`).
//! - End-of-preheat real `C_th` estimation with mid-run abort while still below liquidus.
//! - Progress-gated ramp pacing (`t_sp - T_plate <= 8.0 °C`), dual TAL tracking
//!   (plate TAL + estimated FR-4 joint TAL at `liquidus + 10 °C`), and strict `tal_max` abort
//!   ending in [`ReflowPhase::Aborted`] (never [`ReflowPhase::Complete`]).

use crate::{config::ReflowProfile, safety::plant_loss_w};

/// Nominal bare-plate thermal capacitance (`J/K`) fitted to the HP20 manual table.
pub const BARE_PLATE_C_TH_J_PER_K: f32 = 85.0;
/// Assumed conservative active cooldown rate (`°C/s`) for feasibility simulation.
const SIM_COOL_RATE_C_PER_S: f32 = 1.5;
/// Maximum allowed lag (`°C`) before ramp pacing pauses setpoint advancement.
const RAMP_PACING_MAX_LAG_C: f32 = 8.0;
/// Safe-touch completion temperature (`0.1 °C`).
const COOLDOWN_DONE_DECI_C: i16 = 500;

/// Active stage of a reflow run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReflowPhase {
    /// Not running.
    Idle,
    /// Ramping from ambient to `preheat_end_deci_c`.
    Preheat,
    /// Controlled soak from `preheat_end` to `soak_end` over `soak_duration_s`.
    Soak,
    /// Ramping from `soak_end` to `peak_deci_c`.
    ReflowRamp,
    /// Holding at `peak_deci_c` for `peak_dwell_s`.
    PeakDwell,
    /// Heater OFF, cooling down to safe-touch `<= 50.0 °C`.
    Cooldown,
    /// Finished normally (reached peak, held dwell, stayed within `tal_max_s`, cooled `<= 50 °C`).
    Complete,
    /// Aborted due to `tal_max` exceedance, insufficient supply power, or preheat timeout.
    Aborted(ReflowAbortReason),
}

/// Reason a reflow run ended in [`ReflowPhase::Aborted`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReflowAbortReason {
    /// Supply budget too low to complete profile within `tal_max_s`.
    InsufficientPower,
    /// Plate remained above liquidus past `tal_max_s`.
    TalExceeded,
    /// Preheat stage exceeded its hard wall-clock timeout.
    PreheatTimeout,
    /// Stopped manually by the user.
    UserStopped,
}

/// Result of pre-start or end-of-preheat feasibility simulation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FeasibilityReport {
    /// `true` if the profile completes within `tal_max_s` and reaches peak temperature.
    pub feasible: bool,
    /// Simulated peak plate temperature reached (`°C`).
    pub sim_peak_c: f32,
    /// Simulated plate TAL (`s`).
    pub sim_tal_s: u16,
    /// Minimum additional Watts needed if infeasible (`0.0` when feasible).
    pub deficit_w: f32,
}

/// Simulates `profile` on the manual-fitted plant (`c_th_j_per_k`, `p_cap_w`) to check
/// whether the supply can reach `peak_deci_c`, hold `peak_dwell_s`, and cool below
/// `liquidus_deci_c` within `tal_max_s`.
#[must_use]
pub fn check_feasibility(
    profile: ReflowProfile,
    p_cap_w: f32,
    c_th_j_per_k: f32,
    start_temp_c: f32,
) -> FeasibilityReport {
    let run = simulate_ideal_profile(profile, p_cap_w, c_th_j_per_k, start_temp_c);
    if run.ok {
        return FeasibilityReport {
            feasible: true,
            sim_peak_c: run.peak_c,
            sim_tal_s: run.tal_s,
            deficit_w: 0.0,
        };
    }

    // Estimate required power by stepping upward in 5 W increments up to 200 W.
    let mut needed_w = 200.0;
    let mut p = (p_cap_w + 5.0).max(60.0);
    while p <= 200.0 {
        if simulate_ideal_profile(profile, p, c_th_j_per_k, start_temp_c).ok {
            needed_w = p;
            break;
        }
        p += 5.0;
    }

    FeasibilityReport {
        feasible: false,
        sim_peak_c: run.peak_c,
        sim_tal_s: run.tal_s,
        deficit_w: (needed_w - p_cap_w).max(1.0),
    }
}

struct SimResult {
    ok: bool,
    peak_c: f32,
    tal_s: u16,
}

fn simulate_ideal_profile(
    profile: ReflowProfile,
    p_cap_w: f32,
    c_th_j_per_k: f32,
    start_temp_c: f32,
) -> SimResult {
    let preheat_end = f32::from(profile.preheat_end_deci_c) / 10.0;
    let soak_end = f32::from(profile.soak_end_deci_c) / 10.0;
    let peak = f32::from(profile.peak_deci_c) / 10.0;
    let liquidus = f32::from(profile.liquidus_deci_c) / 10.0;
    let preheat_rate = (f32::from(profile.preheat_rate_deci_c_s) / 10.0).min(3.0);
    let reflow_rate = (f32::from(profile.reflow_rate_deci_c_s) / 10.0).min(3.0);

    let dt = 0.5f32;
    let mut t = start_temp_c.max(25.0);
    let mut peak_seen = t;
    let mut tal_s = 0.0f32;

    // Stage 1: Preheat (max 240 s)
    let mut elapsed = 0.0f32;
    while t < preheat_end - 1.0 && elapsed < 240.0 {
        let p_net = (p_cap_w - plant_loss_w(t)).max(0.0);
        let rate = (p_net / c_th_j_per_k).min(preheat_rate);
        if rate < 0.05 {
            return SimResult {
                ok: false,
                peak_c: peak_seen,
                tal_s: tal_s as u16,
            };
        }
        t += rate * dt;
        elapsed += dt;
        peak_seen = peak_seen.max(t);
    }
    if t < preheat_end - 2.0 {
        return SimResult {
            ok: false,
            peak_c: peak_seen,
            tal_s: tal_s as u16,
        };
    }

    // Stage 2: Soak
    let soak_dur = f32::from(profile.soak_duration_s).max(1.0);
    let soak_rate = (soak_end - t).max(0.0) / soak_dur;
    let mut s_t = 0.0f32;
    while s_t < soak_dur {
        let p_net = p_cap_w - plant_loss_w(t);
        let max_r = p_net / c_th_j_per_k;
        t += soak_rate.min(max_r) * dt;
        s_t += dt;
        peak_seen = peak_seen.max(t);
        if t >= liquidus {
            tal_s += dt;
        }
    }

    // Stage 3: Reflow ramp to peak - 3 C
    let mut ramp_t = 0.0f32;
    while t < peak - 3.0 && ramp_t < 240.0 {
        let p_net = p_cap_w - plant_loss_w(t);
        if p_net <= 0.5 {
            return SimResult {
                ok: false,
                peak_c: peak_seen,
                tal_s: tal_s as u16,
            };
        }
        let rate = (p_net / c_th_j_per_k).min(reflow_rate);
        t += rate * dt;
        ramp_t += dt;
        peak_seen = peak_seen.max(t);
        if t >= liquidus {
            tal_s += dt;
            if tal_s > f32::from(profile.tal_max_s) {
                return SimResult {
                    ok: false,
                    peak_c: peak_seen,
                    tal_s: tal_s as u16,
                };
            }
        }
    }
    if t < peak - 3.5 {
        return SimResult {
            ok: false,
            peak_c: peak_seen,
            tal_s: tal_s as u16,
        };
    }

    // Stage 4: Peak dwell (check supply can hold steady loss at peak)
    if p_cap_w < plant_loss_w(peak - 2.0) {
        return SimResult {
            ok: false,
            peak_c: peak_seen,
            tal_s: tal_s as u16,
        };
    }
    let dwell = f32::from(profile.peak_dwell_s);
    tal_s += dwell;
    peak_seen = peak_seen.max(peak);

    // Stage 5: Cooldown from peak to liquidus at SIM_COOL_RATE_C_PER_S
    let cool_to_liq_s = ((peak - liquidus).max(0.0)) / SIM_COOL_RATE_C_PER_S;
    tal_s += cool_to_liq_s;

    SimResult {
        ok: tal_s <= f32::from(profile.tal_max_s),
        peak_c: peak_seen,
        tal_s: tal_s as u16,
    }
}

/// Output of one [`ReflowEngine::step`] update (`40 ms`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReflowStepOutput {
    /// Current reflow phase.
    pub phase: ReflowPhase,
    /// Active setpoint temperature (`0.1 °C`, `0` during `Cooldown`/`Complete`/`Aborted`).
    pub target_deci_c: i16,
    /// Instantaneous setpoint ramp slope (`°C/s`) for PID feed-forward.
    pub sp_rate_c_per_s: f32,
    /// `true` when heater should be energized.
    pub heater_active: bool,
    /// Total elapsed run time (`s`).
    pub elapsed_s: u16,
    /// Measured plate time above alloy liquidus (`s`).
    pub plate_tal_s: u16,
    /// Estimated PCB joint time above liquidus (`liquidus + 10 °C`, `s`).
    pub est_joint_tal_s: u16,
    /// Peak plate temperature reached during the run (`0.1 °C`).
    pub peak_reached_deci_c: i16,
}

/// Stateful reflow profile execution engine.
#[derive(Debug, Clone, Copy)]
pub struct ReflowEngine {
    profile: ReflowProfile,
    phase: ReflowPhase,
    sp_c: f32,
    elapsed_ms: u32,
    stage_ms: u32,
    preheat_timeout_ms: u32,
    preheat_start_c: f32,
    preheat_net_energy_j: f32,
    plate_tal_ms: u32,
    joint_tal_ms: u32,
    peak_reached_deci_c: i16,
    near_peak_ms: u32,
    aborted_reason: Option<ReflowAbortReason>,
}

impl ReflowEngine {
    /// Creates an idle reflow engine loaded with `profile`.
    #[must_use]
    pub const fn new(profile: ReflowProfile) -> Self {
        Self {
            profile,
            phase: ReflowPhase::Idle,
            sp_c: 25.0,
            elapsed_ms: 0,
            stage_ms: 0,
            preheat_timeout_ms: 180_000,
            preheat_start_c: 25.0,
            preheat_net_energy_j: 0.0,
            plate_tal_ms: 0,
            joint_tal_ms: 0,
            peak_reached_deci_c: 0,
            near_peak_ms: 0,
            aborted_reason: None,
        }
    }

    /// Starts a reflow run after checking bare-plate feasibility against `p_cap_w`.
    ///
    /// Returns `Err(FeasibilityReport)` and stays [`ReflowPhase::Idle`] if the power
    /// supply cannot complete the profile even on a bare plate.
    ///
    /// # Errors
    ///
    /// Returns the failed [`FeasibilityReport`] when `p_cap_w` is insufficient.
    pub fn start(
        &mut self,
        profile: ReflowProfile,
        plate_deci_c: i16,
        p_cap_w: f32,
    ) -> Result<(), FeasibilityReport> {
        let plate_c = (f32::from(plate_deci_c) / 10.0).max(25.0);
        let report = check_feasibility(profile, p_cap_w, BARE_PLATE_C_TH_J_PER_K, plate_c);
        if !report.feasible {
            return Err(report);
        }

        self.profile = profile;
        self.sp_c = plate_c;
        self.elapsed_ms = 0;
        self.stage_ms = 0;
        self.preheat_start_c = plate_c;
        self.preheat_net_energy_j = 0.0;
        self.plate_tal_ms = 0;
        self.joint_tal_ms = 0;
        self.peak_reached_deci_c = plate_deci_c;
        self.near_peak_ms = 0;
        self.aborted_reason = None;

        let preheat_end_c = f32::from(profile.preheat_end_deci_c) / 10.0;
        let rate = (f32::from(profile.preheat_rate_deci_c_s) / 10.0).clamp(0.5, 3.0);
        let nom_preheat_s = ((preheat_end_c - plate_c).max(0.0) / rate) as u32;
        self.preheat_timeout_ms = (nom_preheat_s + 180).max(240) * 1_000;

        self.phase = if plate_deci_c >= profile.preheat_end_deci_c {
            ReflowPhase::Soak
        } else {
            ReflowPhase::Preheat
        };
        Ok(())
    }

    /// Immediately aborts an active reflow run (e.g. user STOP), transitioning to `Aborted`.
    pub fn abort(&mut self, reason: ReflowAbortReason) {
        self.aborted_reason = Some(reason);
        self.phase = ReflowPhase::Aborted(reason);
        self.sp_c = 0.0;
    }

    /// Resets the engine back to [`ReflowPhase::Idle`].
    pub fn reset_to_idle(&mut self) {
        self.phase = ReflowPhase::Idle;
        self.sp_c = 25.0;
        self.aborted_reason = None;
    }

    /// Returns the current [`ReflowPhase`].
    #[must_use]
    pub const fn phase(&self) -> ReflowPhase {
        self.phase
    }

    /// Returns the loaded [`ReflowProfile`].
    #[must_use]
    pub const fn profile(&self) -> ReflowProfile {
        self.profile
    }

    /// Advances the reflow profile state machine by `dt_ms` (nominally `40 ms`).
    pub fn step(
        &mut self,
        plate_deci_c: i16,
        delivered_power_w: f32,
        p_cap_w: f32,
        dt_ms: u16,
    ) -> ReflowStepOutput {
        let clamped_ms = dt_ms.clamp(1, 200);
        let dt_u32 = u32::from(clamped_ms);
        let step_s = f32::from(clamped_ms) / 1_000.0;
        let plate_c = f32::from(plate_deci_c) / 10.0;

        if matches!(
            self.phase,
            ReflowPhase::Idle | ReflowPhase::Complete | ReflowPhase::Aborted(_)
        ) {
            return self.build_output(0.0, false);
        }

        self.elapsed_ms = self.elapsed_ms.saturating_add(dt_u32);
        self.stage_ms = self.stage_ms.saturating_add(dt_u32);
        if plate_deci_c > self.peak_reached_deci_c {
            self.peak_reached_deci_c = plate_deci_c;
        }

        if matches!(
            self.phase,
            ReflowPhase::ReflowRamp | ReflowPhase::PeakDwell | ReflowPhase::Cooldown
        ) {
            if plate_deci_c >= self.profile.liquidus_deci_c {
                self.plate_tal_ms = self.plate_tal_ms.saturating_add(dt_u32);
            }
            if plate_deci_c >= self.profile.liquidus_deci_c + 100 {
                self.joint_tal_ms = self.joint_tal_ms.saturating_add(dt_u32);
            }
        }

        let tal_s = (self.plate_tal_ms / 1_000) as u16;
        let sp_rate = match self.phase {
            ReflowPhase::Preheat => self.step_preheat(plate_c, delivered_power_w, p_cap_w, step_s),
            ReflowPhase::Soak => self.step_soak(plate_c),
            ReflowPhase::ReflowRamp => self.step_reflow_ramp(plate_c, tal_s, dt_u32, step_s),
            ReflowPhase::PeakDwell => {
                self.step_peak_dwell(tal_s);
                0.0
            }
            ReflowPhase::Cooldown => {
                self.step_cooldown(plate_deci_c, tal_s);
                0.0
            }
            ReflowPhase::Idle | ReflowPhase::Complete | ReflowPhase::Aborted(_) => 0.0,
        };

        let heater_active = matches!(
            self.phase,
            ReflowPhase::Preheat
                | ReflowPhase::Soak
                | ReflowPhase::ReflowRamp
                | ReflowPhase::PeakDwell
        );
        self.build_output(sp_rate, heater_active)
    }

    fn step_preheat(
        &mut self,
        plate_c: f32,
        delivered_power_w: f32,
        p_cap_w: f32,
        step_s: f32,
    ) -> f32 {
        let preheat_end = f32::from(self.profile.preheat_end_deci_c) / 10.0;
        let max_rate = (f32::from(self.profile.preheat_rate_deci_c_s) / 10.0).min(3.0);
        let p_net = (delivered_power_w - plant_loss_w(plate_c)).max(0.0);
        self.preheat_net_energy_j += p_net * step_s;

        let mut sp_rate = 0.0f32;
        let max_sp = (plate_c + RAMP_PACING_MAX_LAG_C).min(preheat_end);
        if self.sp_c < max_sp {
            let next_sp = (self.sp_c + max_rate * step_s).min(max_sp);
            sp_rate = ((next_sp - self.sp_c) / step_s).clamp(0.0, max_rate);
            self.sp_c = next_sp;
        }

        if self.sp_c >= preheat_end - 0.1 && plate_c >= preheat_end - 3.0 {
            let d_temp = (plate_c - self.preheat_start_c).max(1.0);
            if d_temp >= 30.0 && self.preheat_net_energy_j > 500.0 {
                let est_c_th = (self.preheat_net_energy_j / d_temp).clamp(60.0, 350.0);
                let check = check_feasibility(self.profile, p_cap_w, est_c_th, plate_c);
                if !check.feasible {
                    self.abort(ReflowAbortReason::InsufficientPower);
                    return 0.0;
                }
            }
            self.phase = ReflowPhase::Soak;
            self.stage_ms = 0;
            self.sp_c = preheat_end;
        } else if self.stage_ms >= self.preheat_timeout_ms {
            self.abort(ReflowAbortReason::PreheatTimeout);
            return 0.0;
        }
        sp_rate
    }

    fn step_soak(&mut self, plate_c: f32) -> f32 {
        let preheat_end = f32::from(self.profile.preheat_end_deci_c) / 10.0;
        let soak_end = f32::from(self.profile.soak_end_deci_c) / 10.0;
        let soak_dur_s = f32::from(self.profile.soak_duration_s).max(1.0);
        let centisecs =
            u16::try_from((self.stage_ms / 10).min(u32::from(u16::MAX))).unwrap_or(u16::MAX);
        let stage_s = f32::from(centisecs) / 100.0;
        let frac = (stage_s / soak_dur_s).clamp(0.0, 1.0);
        self.sp_c = preheat_end + (soak_end - preheat_end) * frac;
        let sp_rate = if stage_s < soak_dur_s {
            ((soak_end - preheat_end) / soak_dur_s).max(0.0)
        } else {
            0.0
        };

        let soak_ms = u32::from(self.profile.soak_duration_s) * 1_000;
        let done_time = self.stage_ms >= soak_ms && plate_c >= soak_end - 4.0;
        let settle_limit = self.stage_ms >= soak_ms + 20_000;
        if done_time || settle_limit {
            self.phase = ReflowPhase::ReflowRamp;
            self.stage_ms = 0;
            self.near_peak_ms = 0;
        }
        sp_rate
    }

    fn step_reflow_ramp(&mut self, plate_c: f32, tal_s: u16, dt_u32: u32, step_s: f32) -> f32 {
        let peak = f32::from(self.profile.peak_deci_c) / 10.0;
        let max_rate = (f32::from(self.profile.reflow_rate_deci_c_s) / 10.0).min(3.0);

        if tal_s >= self.profile.tal_max_s {
            self.aborted_reason = Some(ReflowAbortReason::TalExceeded);
            self.phase = ReflowPhase::Cooldown;
            self.stage_ms = 0;
            self.sp_c = 0.0;
            return 0.0;
        }

        let mut sp_rate = 0.0f32;
        let max_sp = (plate_c + RAMP_PACING_MAX_LAG_C).min(peak);
        if self.sp_c < max_sp {
            let next_sp = (self.sp_c + max_rate * step_s).min(max_sp);
            sp_rate = ((next_sp - self.sp_c) / step_s).clamp(0.0, max_rate);
            self.sp_c = next_sp;
        }

        if self.sp_c >= peak - 0.1 && plate_c >= peak - 5.0 {
            self.near_peak_ms = self.near_peak_ms.saturating_add(dt_u32);
        } else {
            self.near_peak_ms = 0;
        }

        if plate_c >= peak - 3.0 || self.near_peak_ms >= 5_000 {
            self.phase = ReflowPhase::PeakDwell;
            self.stage_ms = 0;
            self.sp_c = peak;
        }
        sp_rate
    }

    fn step_peak_dwell(&mut self, tal_s: u16) {
        let peak = f32::from(self.profile.peak_deci_c) / 10.0;
        self.sp_c = peak;
        let dwell_ms = u32::from(self.profile.peak_dwell_s) * 1_000;
        if tal_s >= self.profile.tal_max_s {
            self.aborted_reason = Some(ReflowAbortReason::TalExceeded);
            self.phase = ReflowPhase::Cooldown;
            self.stage_ms = 0;
            self.sp_c = 0.0;
        } else if self.stage_ms >= dwell_ms {
            self.phase = ReflowPhase::Cooldown;
            self.stage_ms = 0;
            self.sp_c = 0.0;
        }
    }

    fn step_cooldown(&mut self, plate_deci_c: i16, tal_s: u16) {
        self.sp_c = 0.0;
        if tal_s >= self.profile.tal_max_s && self.aborted_reason.is_none() {
            self.aborted_reason = Some(ReflowAbortReason::TalExceeded);
        }
        if plate_deci_c <= COOLDOWN_DONE_DECI_C {
            self.phase = match self.aborted_reason {
                Some(reason) => ReflowPhase::Aborted(reason),
                None => ReflowPhase::Complete,
            };
        }
    }

    fn build_output(&self, sp_rate_c_per_s: f32, heater_active: bool) -> ReflowStepOutput {
        ReflowStepOutput {
            phase: self.phase,
            target_deci_c: if heater_active {
                (self.sp_c * 10.0) as i16
            } else {
                0
            },
            sp_rate_c_per_s,
            heater_active,
            elapsed_s: (self.elapsed_ms / 1_000) as u16,
            plate_tal_s: (self.plate_tal_ms / 1_000) as u16,
            est_joint_tal_s: (self.joint_tal_ms / 1_000) as u16,
            peak_reached_deci_c: self.peak_reached_deci_c,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pid::{PidInput, PowerBudget, PowerPid};

    #[test]
    fn feasibility_matrix_matches_design_spec_section_2_1() {
        // 65 W PD (58 W budget): refuses ALL default profiles!
        for p in [
            ReflowProfile::SAC305,
            ReflowProfile::SN63_PB37,
            ReflowProfile::SN42_BI58,
        ] {
            let rep = check_feasibility(p, 58.0, BARE_PLATE_C_TH_J_PER_K, 25.0);
            assert!(
                !rep.feasible,
                "65 W (58 W budget) must refuse {p:?}: {rep:?}"
            );
            assert!(rep.deficit_w > 0.0);
        }

        // 100 W PD (91 W budget): refuses SAC305!
        let sac_100 = check_feasibility(ReflowProfile::SAC305, 91.0, BARE_PLATE_C_TH_J_PER_K, 25.0);
        assert!(
            !sac_100.feasible,
            "100 W (91 W budget) must refuse SAC305: {sac_100:?}"
        );

        // 140 W PD (129 W budget): SAC305 feasible on bare (85 J/K) and loaded (125 J/K);
        // heavy load (165 J/K) exceeds 115 s total TAL on 129 W and requires ~140-200 W DC.
        for c_th in [85.0f32, 125.0] {
            let rep = check_feasibility(ReflowProfile::SAC305, 129.0, c_th, 25.0);
            assert!(
                rep.feasible,
                "SAC305 should be feasible at 129 W / {c_th} J/K: {rep:?}"
            );
        }
        let heavy_pd = check_feasibility(ReflowProfile::SAC305, 129.0, 165.0, 25.0);
        assert!(
            !heavy_pd.feasible && heavy_pd.sim_tal_s > ReflowProfile::SAC305.tal_max_s,
            "129 W / 165 J/K exceeds 115 s plate TAL: {heavy_pd:?}"
        );

        // 200 W DC: SAC305 feasible across 85, 125, and 165 J/K!
        for c_th in [85.0f32, 125.0, 165.0] {
            let rep = check_feasibility(ReflowProfile::SAC305, 200.0, c_th, 25.0);
            assert!(
                rep.feasible,
                "SAC305 should be feasible at 200 W / {c_th} J/K: {rep:?}"
            );
        }
    }

    #[test]
    fn closed_loop_sac305_completes_on_140w_and_200w_and_aborts_heavy_load_before_liquidus() {
        let cases: &[(f32, u16, f32, bool)] = &[
            (129.0, 28_000, 85.0, true),
            (129.0, 28_000, 125.0, true),
            // Heavy 165 J/K board on 129 W PD must abort cleanly at end of preheat (< liquidus).
            (129.0, 28_000, 165.0, false),
            (200.0, 24_000, 85.0, true),
            (200.0, 24_000, 125.0, true),
            (200.0, 24_000, 165.0, true),
        ];

        for &(p_cap_w, vin_mv, c_th, expect_complete) in cases {
            let mut engine = ReflowEngine::new(ReflowProfile::SAC305);
            engine
                .start(ReflowProfile::SAC305, 250, p_cap_w)
                .expect("start SAC305");

            let mut pid = PowerPid::new(Some(250));
            pid.reset(250);
            let budget = PowerBudget {
                p_avail_w: (f32::from(vin_mv) / 1_000.0).powi(2) / 2.0,
                p_cap_w,
                i_lim_a: if vin_mv == 28_000 { 4.75 } else { 10.0 },
            };

            let mut plate_c = 25.0f32;
            let mut last_power = 0.0f32;
            let mut max_c = plate_c;
            let mut final_out = None;

            for _ in 0..20_000 {
                let plate_d = (plate_c * 10.0) as i16;
                let step = engine.step(plate_d, last_power, p_cap_w, 40);
                if matches!(step.phase, ReflowPhase::Complete | ReflowPhase::Aborted(_)) {
                    final_out = Some(step);
                    break;
                }
                if step.heater_active {
                    let out = pid.update(PidInput {
                        plate_deci_c: plate_d,
                        target_deci_c: step.target_deci_c,
                        sp_rate_c_per_s: step.sp_rate_c_per_s,
                        raw_dt_ms: 40,
                        budget,
                        vin_mv,
                        curr_ma: 0,
                    });
                    last_power = (f32::from(out.duty_permille) / 1_000.0) * budget.p_avail_w;
                    let p_loss = plant_loss_w(plate_c);
                    plate_c += ((last_power - p_loss) / c_th) * 0.04;
                } else {
                    last_power = 0.0;
                    // Active fan cooldown (~1.8 C/s above 120 C, tapering near 50 C)
                    let cool_rate = (1.8 * ((plate_c - 25.0) / 100.0).clamp(0.4, 1.5)).min(3.0);
                    plate_c = (plate_c - cool_rate * 0.04).max(25.0);
                }
                if plate_c > max_c {
                    max_c = plate_c;
                }
            }

            let res = final_out.expect("run must terminate");
            if expect_complete {
                assert_eq!(
                    res.phase,
                    ReflowPhase::Complete,
                    "SAC305 failed at {p_cap_w}W / {c_th} J/K: {res:?}"
                );
                assert!(
                    (249.0..=255.0).contains(&max_c),
                    "peak out of range at {p_cap_w}W / {c_th} J/K: max {max_c:.2} C"
                );
                assert!(
                    res.plate_tal_s <= ReflowProfile::SAC305.tal_max_s,
                    "TAL {} exceeded max",
                    res.plate_tal_s
                );
            } else {
                assert_eq!(
                    res.phase,
                    ReflowPhase::Aborted(ReflowAbortReason::InsufficientPower),
                    "heavy board on 129W should abort before liquidus: {res:?}"
                );
                assert!(
                    res.peak_reached_deci_c < ReflowProfile::SAC305.liquidus_deci_c,
                    "abort must happen below liquidus, peak={}",
                    res.peak_reached_deci_c
                );
            }
        }
    }

    #[test]
    fn tal_max_exceedance_ends_in_aborted_never_complete() {
        let mut engine = ReflowEngine::new(ReflowProfile::SAC305);
        engine
            .start(ReflowProfile::SAC305, 250, 200.0)
            .expect("start");

        // Jump straight into ReflowRamp stuck just above liquidus (220 C) with weak power.
        engine.phase = ReflowPhase::ReflowRamp;
        engine.sp_c = 225.0;
        let mut cooled = false;
        for _ in 0..4_000 {
            let plate = if matches!(engine.phase(), ReflowPhase::Cooldown) {
                cooled = true;
                450 // cooled down
            } else {
                2_200 // stuck at 220 C > 217 C liquidus
            };
            let out = engine.step(plate, 60.0, 200.0, 40);
            if matches!(out.phase, ReflowPhase::Complete | ReflowPhase::Aborted(_)) {
                assert_eq!(
                    out.phase,
                    ReflowPhase::Aborted(ReflowAbortReason::TalExceeded)
                );
                assert!(cooled);
                return;
            }
        }
        panic!("expected TalExceeded abort");
    }
}
