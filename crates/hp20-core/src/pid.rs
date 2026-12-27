//! Power-domain PID controller with physical feed-forward and PD/DC supply derating.
//!
//! Implements Section 3.1 of `docs/design-v1.md`:
//! - Control output is computed in **Watts** (`u_w`), eliminating loop-gain variation
//!   across `12–32 V` power supplies.
//! - Feed-forward uses `0.14*(T - T_amb) + 2.6e-10*(Tk^4 - Ta^4) + 68.0*max(0, dT_sp/dt)`
//!   (`68.0 J/K` = 80% of the 85 J/K manual-fitted bare plate capacitance).
//! - Derivative-on-measurement with 1st-order LPF (`tau = 0.40 s`, clamped `±60 W`),
//!   skipping one derivative step if real `dt` exceeds `100 ms`.
//! - Back-calculation anti-windup (`Kb = 0.80 s^-1`).
//! - `CH224Q == None` requires 3 consecutive polls with `Vin >= 15 V` before switching
//!   to DC mode (`140 W` default cap); a single I2C error retains the previous PD limit.

/// Nominal heater element resistance (`Ohm`) before online adaptation.
pub const NOMINAL_RESISTANCE_OHM: f32 = 2.0;
/// System auxiliary overhead subtracted from USB-PD budget (`W`).
pub const SYSTEM_OVERHEAD_W: f32 = 4.0;
/// Maximum USB-PD 3.1 EPR power (`28 V * 5 A = 140 W`).
pub const MAX_USB_PD_W: f32 = 140.0;
/// Maximum DC heater rating (`W`).
pub const MAX_DC_HEATER_W: f32 = 200.0;
/// Maximum heater current ceiling (`A`).
pub const MAX_HEATER_CURRENT_A: f32 = 10.0;

const K_CONV_FF: f32 = 0.14;
const K_RAD_FF: f32 = 2.6e-10;
const C_RAMP_FF_J_PER_K: f32 = 68.0; // [Δ] 80% of 85 J/K fitted bare plate

const KP_W_PER_C: f32 = 14.0;
const KI_W_PER_C_S: f32 = 0.85;
const KD_W_S_PER_C: f32 = 22.0;
const KB_ANTI_WINDUP: f32 = 0.80;
const TAU_D_S: f32 = 0.40;
const D_CLAMP_W: f32 = 60.0;
const MAX_DUTY_PERMILLE: u16 = 980;

/// Detected power source classification.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SupplyMode {
    /// USB-C Power Delivery contract negotiated via `CH224Q`.
    UsbPd {
        /// Negotiated maximum current (`mA`) from `CH224Q` reg `0x50`.
        max_current_ma: u16,
    },
    /// DC barrel supply (`CH224Q` absent for 3 consecutive polls and `Vin >= 15 V`).
    DcBarrel,
    /// Unconfirmed / below minimum voltage.
    Unknown,
}

/// Tracks `CH224Q` polling state so a single I2C glitch never drops a PD limit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SupplyTracker {
    mode: SupplyMode,
    none_streak: u8,
    open_circuit_vin_mv: u16,
}

impl SupplyTracker {
    /// Creates a new tracker starting in [`SupplyMode::Unknown`].
    #[must_use]
    pub const fn new() -> Self {
        Self {
            mode: SupplyMode::Unknown,
            none_streak: 0,
            open_circuit_vin_mv: 0,
        }
    }

    /// Updates supply classification from a periodic `CH224Q` poll (`~1 Hz`).
    ///
    /// A single `None` (I2C glitch) retains the previous PD limit; 3 consecutive `None`
    /// readings with `vin_mv >= 15_000` transition to [`SupplyMode::DcBarrel`].
    pub fn on_pd_poll(&mut self, pd_max_ma: Option<u16>, vin_mv: u16) {
        if let Some(ma) = pd_max_ma
            && ma > 0
        {
            self.none_streak = 0;
            self.mode = SupplyMode::UsbPd { max_current_ma: ma };
            return;
        }

        if vin_mv >= 15_000 {
            self.none_streak = self.none_streak.saturating_add(1);
            if self.none_streak >= 3 {
                self.mode = SupplyMode::DcBarrel;
            }
        } else {
            self.none_streak = 0;
            if matches!(self.mode, SupplyMode::DcBarrel) {
                self.mode = SupplyMode::Unknown;
            }
        }
    }

    /// Updates open-circuit supply voltage estimate while heater duty is `0`.
    pub fn record_idle_voltage(&mut self, vin_mv: u16) {
        self.open_circuit_vin_mv = vin_mv;
    }

    /// Returns the currently active supply mode.
    #[must_use]
    pub const fn mode(&self) -> SupplyMode {
        self.mode
    }

    /// Returns the last idle open-circuit voltage (`mV`) used for sag detection.
    #[must_use]
    pub const fn open_circuit_vin_mv(&self) -> u16 {
        self.open_circuit_vin_mv
    }
}

impl Default for SupplyTracker {
    fn default() -> Self {
        Self::new()
    }
}

/// Supply power budget calculation inputs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PowerBudgetInput {
    /// Current measured input voltage (`mV`).
    pub vin_mv: u16,
    /// Open-circuit idle voltage (`mV`) before load (`0` if unavailable).
    pub idle_vin_mv: u16,
    /// Configured undervoltage floor (`mV`, e.g., `15_000`).
    pub min_voltage_mv: u16,
    /// Active supply classification from [`SupplyTracker`].
    pub supply: SupplyMode,
    /// User max power setting for USB-PD (`20..=200 W`).
    pub user_max_pd_w: u16,
    /// User max power setting for DC barrel (`20..=200 W`, default `140 W`).
    pub user_max_dc_w: u16,
    /// Current estimated heater resistance (`Ohm`).
    pub r_est_ohm: f32,
}

/// Computed power & current limits for the current control tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PowerBudget {
    /// Available heater element power at 100% duty (`Vin^2 / R_est`, `W`).
    pub p_avail_w: f32,
    /// Final capped heater power budget (`W`) after PD/DC, user cap, and sag foldback.
    pub p_cap_w: f32,
    /// Maximum allowable element current (`A`).
    pub i_lim_a: f32,
}

/// Computes dynamic output power budget (`P_cap`) per `docs/design-v1.md` Section 3.1.
#[must_use]
pub fn compute_power_budget(inp: PowerBudgetInput) -> PowerBudget {
    let vin_v = f32::from(inp.vin_mv) / 1_000.0;
    let r_ohm = inp.r_est_ohm.clamp(1.6, 2.8);
    let p_avail_w = (vin_v * vin_v) / r_ohm;

    let (i_lim_a, raw_cap_w) = match inp.supply {
        SupplyMode::UsbPd { max_current_ma } => {
            let i_lim = (0.95 * (f32::from(max_current_ma) / 1_000.0)).min(MAX_HEATER_CURRENT_A);
            let p_pd = ((vin_v * i_lim) - SYSTEM_OVERHEAD_W).clamp(0.0, MAX_USB_PD_W);
            let cap = p_pd.min(f32::from(inp.user_max_pd_w)).min(p_avail_w);
            (i_lim, cap)
        }
        SupplyMode::DcBarrel => {
            let i_lim = MAX_HEATER_CURRENT_A;
            let p_dc = (vin_v * i_lim).min(MAX_DC_HEATER_W);
            let cap = p_dc.min(f32::from(inp.user_max_dc_w)).min(p_avail_w);
            (i_lim, cap)
        }
        SupplyMode::Unknown => (0.0, 0.0),
    };

    // Soft foldback within 0.5 V above `min_voltage_mv`.
    let margin_mv = i32::from(inp.vin_mv) - i32::from(inp.min_voltage_mv);
    let uv_scale = if margin_mv <= 0 {
        0.0
    } else if margin_mv < 500 {
        f32::from(margin_mv as u16) / 500.0
    } else {
        1.0
    };

    // Soft droop foldback if load sags > 1.2 V below idle voltage.
    let droop_mv = i32::from(inp.idle_vin_mv) - i32::from(inp.vin_mv);
    let sag_scale = if inp.idle_vin_mv > 0 && droop_mv > 1_200 {
        let excess_v = f32::from((droop_mv - 1_200).min(2_000) as u16) / 1_000.0;
        (1.0 - 0.35 * excess_v).clamp(0.25, 1.0)
    } else {
        1.0
    };

    PowerBudget {
        p_avail_w,
        p_cap_w: raw_cap_w * uv_scale * sag_scale,
        i_lim_a,
    }
}

/// Inputs for one [`PowerPid::update`] control step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PidInput {
    /// Measured plate temperature (`0.1 °C`).
    pub plate_deci_c: i16,
    /// Target setpoint temperature (`0.1 °C`).
    pub target_deci_c: i16,
    /// Positive setpoint ramp slope (`°C/s`), zero when holding or cooling.
    pub sp_rate_c_per_s: f32,
    /// Real elapsed milliseconds since previous PID update (`> 100 ms` skips one derivative step).
    pub raw_dt_ms: u16,
    /// Dynamic power & current ceiling from [`compute_power_budget`].
    pub budget: PowerBudget,
    /// Measured supply voltage (`mV`).
    pub vin_mv: u16,
    /// Live measured heater current from `ADC1 CH2` (`mA`).
    pub curr_ma: u16,
}

/// Output of one [`PowerPid::update`] control step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PidOutput {
    /// Commanded heater power (`W`, clamped to `0..=p_cap_w`).
    pub power_w: f32,
    /// Mapped active-LOW PWM duty (`0..=980‰`).
    pub duty_permille: u16,
    /// `true` when PID demand is saturated at the supply cap (`p_cap_w`).
    pub power_limited: bool,
    /// Updated heater resistance estimate (`Ohm`).
    pub r_est_ohm: f32,
}

/// Power-domain PID + physical feed-forward controller.
#[derive(Debug, Clone, Copy)]
pub struct PowerPid {
    t_amb_c: f32,
    integral_w: f32,
    d_filt_w: f32,
    prev_plate_c: Option<f32>,
    r_est_ohm: f32,
    steady_duty_ms: u16,
}

impl PowerPid {
    /// Creates a reset controller with latched room ambient estimate (`15..=30 °C`).
    #[must_use]
    pub fn new(boot_ntc_deci_c: Option<i16>) -> Self {
        let amb = boot_ntc_deci_c.map_or(25.0, |d| (f32::from(d) / 10.0).clamp(15.0, 30.0));
        Self {
            t_amb_c: amb,
            integral_w: 0.0,
            d_filt_w: 0.0,
            prev_plate_c: None,
            r_est_ohm: NOMINAL_RESISTANCE_OHM,
            steady_duty_ms: 0,
        }
    }

    /// Resets integrator and derivative states for a bumpless start at `plate_deci_c`.
    pub fn reset(&mut self, plate_deci_c: i16) {
        self.integral_w = 0.0;
        self.d_filt_w = 0.0;
        self.prev_plate_c = Some(f32::from(plate_deci_c) / 10.0);
        self.steady_duty_ms = 0;
    }

    /// Returns the current estimated heater resistance (`Ohm`).
    #[must_use]
    pub const fn r_est_ohm(&self) -> f32 {
        self.r_est_ohm
    }

    /// Executes one power-domain PID control step.
    pub fn update(&mut self, inp: PidInput) -> PidOutput {
        let skip_d = inp.raw_dt_ms > 100;
        let clamped_ms = inp.raw_dt_ms.clamp(20, 100);
        let step_s = f32::from(clamped_ms) / 1_000.0;

        let plate_c = f32::from(inp.plate_deci_c) / 10.0;
        let target_c = f32::from(inp.target_deci_c) / 10.0;
        let err_c = target_c - plate_c;

        // 1. Physical feed-forward (convection + T^4 radiation + 68 J/K ramp inertia).
        let ff_w = self.feed_forward_w(target_c, inp.sp_rate_c_per_s.max(0.0));

        // 2. Proportional term.
        let p_w = KP_W_PER_C * err_c;

        // 3. Derivative-on-measurement with 1st-order LPF.
        if let Some(prev_c) = self.prev_plate_c
            && !skip_d
        {
            let alpha_d = TAU_D_S / (TAU_D_S + step_s);
            let d_meas = (plate_c - prev_c) / step_s;
            let next_d = alpha_d * self.d_filt_w - KD_W_S_PER_C * (1.0 - alpha_d) * d_meas;
            self.d_filt_w = next_d.clamp(-D_CLAMP_W, D_CLAMP_W);
        }
        self.prev_plate_c = Some(plate_c);

        // 4. Combine, clamp to P_cap, and apply back-calculation anti-windup without
        //    reverse-winding the integrator past zero against the error sign.
        let u_raw_w = ff_w + p_w + self.integral_w + self.d_filt_w;
        let u_w = u_raw_w.clamp(0.0, inp.budget.p_cap_w);
        let i_max = inp.budget.p_cap_w.min(80.0);
        let sat_err = u_w - u_raw_w;
        let di = (KI_W_PER_C_S * err_c + KB_ANTI_WINDUP * sat_err) * step_s;
        let next_i = self.integral_w + di;
        self.integral_w = if sat_err < 0.0 && err_c > 0.0 {
            next_i.clamp(0.0, i_max)
        } else if sat_err > 0.0 && err_c < 0.0 {
            next_i.clamp(-30.0, 0.0)
        } else {
            next_i.clamp(-30.0, i_max)
        };

        let power_limited = inp.budget.p_cap_w > 0.0 && u_raw_w > inp.budget.p_cap_w + 0.5;

        // 5. Map Watts -> duty permille with current ceiling & live CH2 fast guard.
        let mut duty = if inp.budget.p_avail_w > 0.5 && u_w > 0.0 {
            let supply_v = (f32::from(inp.vin_mv) / 1_000.0).max(1.0);
            let max_i_duty = (inp.budget.i_lim_a * self.r_est_ohm) / supply_v;
            (u_w / inp.budget.p_avail_w).clamp(0.0, max_i_duty.min(0.98))
        } else {
            0.0
        };

        let i_lim_ma = inp.budget.i_lim_a * 1_000.0;
        let i_meas_ma = f32::from(inp.curr_ma);
        if i_lim_ma > 100.0 && i_meas_ma > 1.05 * i_lim_ma {
            duty *= i_lim_ma / i_meas_ma;
        }

        let duty_permille = if duty < 0.005 {
            0
        } else {
            ((duty * 1_000.0) as u16).min(MAX_DUTY_PERMILLE)
        };

        // 6. Slowly adapt heater resistance estimate when steady at >= 25% duty.
        if duty_permille >= 250 && inp.curr_ma >= 500 {
            self.steady_duty_ms = self.steady_duty_ms.saturating_add(clamped_ms);
            if self.steady_duty_ms >= 200 {
                let supply_v = f32::from(inp.vin_mv) / 1_000.0;
                let r_meas =
                    (supply_v * (f32::from(duty_permille) / 1_000.0)) / (i_meas_ma / 1_000.0);
                if (1.4..=3.2).contains(&r_meas) {
                    self.r_est_ohm = (0.98 * self.r_est_ohm + 0.02 * r_meas).clamp(1.6, 2.8);
                }
            }
        } else {
            self.steady_duty_ms = 0;
        }

        PidOutput {
            power_w: u_w,
            duty_permille,
            power_limited,
            r_est_ohm: self.r_est_ohm,
        }
    }

    fn feed_forward_w(&self, target_c: f32, sp_rate_c_s: f32) -> f32 {
        let dt = (target_c - self.t_amb_c).max(0.0);
        let tk = (target_c + 273.15).max(273.15);
        let ta = self.t_amb_c + 273.15;
        let tk2 = tk * tk;
        let ta2 = ta * ta;
        let rad = K_RAD_FF * (tk2 * tk2 - ta2 * ta2).max(0.0);
        K_CONV_FF * dt + rad + C_RAMP_FF_J_PER_K * sp_rate_c_s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn supply_tracker_ignores_single_i2c_glitch_and_requires_three_nones_for_dc() {
        let mut st = SupplyTracker::new();
        st.on_pd_poll(Some(5_000), 20_000);
        assert_eq!(
            st.mode(),
            SupplyMode::UsbPd {
                max_current_ma: 5_000
            }
        );

        // Single I2C None glitch -> keep PD limit!
        st.on_pd_poll(None, 20_000);
        assert_eq!(
            st.mode(),
            SupplyMode::UsbPd {
                max_current_ma: 5_000
            }
        );
        st.on_pd_poll(None, 20_000);
        assert_eq!(
            st.mode(),
            SupplyMode::UsbPd {
                max_current_ma: 5_000
            }
        );
        // Third consecutive None at >= 15 V -> DC barrel!
        st.on_pd_poll(None, 24_000);
        assert_eq!(st.mode(), SupplyMode::DcBarrel);
    }

    #[test]
    fn pd_and_dc_power_budgets_match_design_spec() {
        // 28 V / 5 A USB-PD -> 28 * 0.95 * 5 - 4 = 129 W
        let pd140 = compute_power_budget(PowerBudgetInput {
            vin_mv: 28_000,
            idle_vin_mv: 28_000,
            min_voltage_mv: 15_000,
            supply: SupplyMode::UsbPd {
                max_current_ma: 5_000,
            },
            user_max_pd_w: 200,
            user_max_dc_w: 140,
            r_est_ohm: 2.0,
        });
        assert!((pd140.p_cap_w - 129.0).abs() < 0.2, "got {}", pd140.p_cap_w);

        // 20 V / 5 A USB-PD -> 20 * 0.95 * 5 - 4 = 91 W
        let pd100 = compute_power_budget(PowerBudgetInput {
            vin_mv: 20_000,
            idle_vin_mv: 20_000,
            min_voltage_mv: 15_000,
            supply: SupplyMode::UsbPd {
                max_current_ma: 5_000,
            },
            user_max_pd_w: 200,
            user_max_dc_w: 140,
            r_est_ohm: 2.0,
        });
        assert!((pd100.p_cap_w - 91.0).abs() < 0.2, "got {}", pd100.p_cap_w);

        // DC barrel default 140 W at 24 V (available = 288 W -> capped to 140 W)
        let dc140 = compute_power_budget(PowerBudgetInput {
            vin_mv: 24_000,
            idle_vin_mv: 24_000,
            min_voltage_mv: 15_000,
            supply: SupplyMode::DcBarrel,
            user_max_pd_w: 200,
            user_max_dc_w: 140,
            r_est_ohm: 2.0,
        });
        assert!((dc140.p_cap_w - 140.0).abs() < 0.2, "got {}", dc140.p_cap_w);
    }

    #[test]
    fn pid_step_response_on_fitted_85jk_plant_has_low_overshoot() {
        let mut pid = PowerPid::new(Some(250));
        pid.reset(250);
        let budget = PowerBudget {
            p_avail_w: 288.0,
            p_cap_w: 200.0,
            i_lim_a: 10.0,
        };

        let mut plate_c = 25.0f32;
        let mut max_c = plate_c;
        let c_th = 85.0f32;
        let target_c = 200.0f32;

        for _ in 0..4_500 {
            let plate_d = (plate_c * 10.0) as i16;
            let out = pid.update(PidInput {
                plate_deci_c: plate_d,
                target_deci_c: 2_000,
                sp_rate_c_per_s: 0.0,
                raw_dt_ms: 40,
                budget,
                vin_mv: 24_000,
                curr_ma: 0,
            });
            let p_in = (f32::from(out.duty_permille) / 1_000.0) * budget.p_avail_w;
            let p_loss = crate::safety::plant_loss_w(plate_c);
            plate_c += ((p_in - p_loss) / c_th) * 0.04;
            if plate_c > max_c {
                max_c = plate_c;
            }
        }
        assert!(
            (plate_c - target_c).abs() < 0.5,
            "steady error too large: {plate_c:.2} C"
        );
        assert!(
            max_c <= target_c + 2.5,
            "overshoot too large: max {max_c:.2} C (target {target_c})"
        );
    }
}
