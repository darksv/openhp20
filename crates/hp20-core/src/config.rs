//! Configuration, reflow profiles, repair presets, and persistent fault records.
//!
//! All values use fixed integer units (`deci_c` = 0.1 °C, `mV`, `W`, `s`)
//! and enforce strict domain invariants matching `docs/design-v1.md`.

/// Display temperature unit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum TempUnit {
    /// Degrees Celsius (`°C`).
    #[default]
    Celsius = 0,
    /// Degrees Fahrenheit (`°F`).
    Fahrenheit = 1,
}

impl TempUnit {
    /// Decodes from a persisted `u8` tag, falling back to [`Self::Celsius`].
    #[must_use]
    pub const fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::Fahrenheit,
            _ => Self::Celsius,
        }
    }
}

/// Manual temperature adjustment step in `HEAT` mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum TempStep {
    /// `1 °C` per press.
    One = 1,
    /// `5 °C` per press (default).
    #[default]
    Five = 5,
    /// `10 °C` per press.
    Ten = 10,
}

impl TempStep {
    /// Returns the step size in tenths of a degree Celsius (`deci_c`).
    #[must_use]
    pub const fn deci_c(self) -> i16 {
        (self as i16) * 10
    }

    /// Decodes from a persisted `u8` tag, falling back to [`Self::Five`].
    #[must_use]
    pub const fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::One,
            10 => Self::Ten,
            _ => Self::Five,
        }
    }
}

/// User-selected piezo buzzer loudness (critical safety alarms still sound above `Quiet`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum BuzzerLevel {
    /// Non-fault UI sounds muted.
    Off = 0,
    /// Subtle key-clicks (~5% duty).
    Quiet = 1,
    /// Moderate alerts (~20% duty, default).
    #[default]
    Medium = 2,
    /// Maximum piezo volume (50% duty).
    Loud = 3,
}

impl BuzzerLevel {
    /// Decodes from a persisted `u8` tag, falling back to [`Self::Medium`].
    #[must_use]
    pub const fn from_u8(v: u8) -> Self {
        match v {
            0 => Self::Off,
            1 => Self::Quiet,
            3 => Self::Loud,
            _ => Self::Medium,
        }
    }
}

/// Read-only Bluetooth telemetry mode (`USART4` `PB4` TX-only; `PB5` RX physically disconnected).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum BtMode {
    /// Bluetooth radio disabled (`AT+SBSW0` + `AT+SSSW0`, `USART4` clock gated).
    #[default]
    Off = 0,
    /// Strictly read-only 2 Hz BLE telemetry streaming (zero RX path).
    ReadOnly = 1,
}

impl BtMode {
    /// Decodes from a persisted `u8` tag, falling back to [`Self::Off`].
    #[must_use]
    pub const fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::ReadOnly,
            _ => Self::Off,
        }
    }
}

/// Active display layout in `HEAT` mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum HeatView {
    /// Large numeric hero readout with power bar.
    #[default]
    Normal = 0,
    /// Live rolling temperature curve plot.
    Curve = 1,
}

impl HeatView {
    /// Decodes from a persisted `u8` tag, falling back to [`Self::Normal`].
    #[must_use]
    pub const fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::Curve,
            _ => Self::Normal,
        }
    }
}

/// Selectable reflow solder profile slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum ProfileId {
    /// Lead-free `SAC305` (217 °C liquidus, 252 °C plate peak).
    #[default]
    Sac305 = 0,
    /// Eutectic leaded `Sn63/Pb37` (183 °C liquidus, 220 °C plate peak).
    Sn63Pb37 = 1,
    /// Low-temperature `Sn42/Bi58` (138 °C liquidus, 172 °C plate peak).
    Sn42Bi58 = 2,
    /// User-editable custom profile persisted in NV flash.
    Custom = 3,
}

impl ProfileId {
    /// Decodes from a persisted `u8` tag, falling back to [`Self::Sac305`].
    #[must_use]
    pub const fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::Sn63Pb37,
            2 => Self::Sn42Bi58,
            3 => Self::Custom,
            _ => Self::Sac305,
        }
    }
}

/// Timed rework preset slot in `REPAIR` mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum RepairPresetId {
    /// Adhesive/screen debonding (default 100 °C, 2:00).
    #[default]
    Debonding = 0,
    /// Display/OCA delamination (default 80 °C, 2:00).
    Delamination = 1,
    /// Display/OCA lamination (default 80 °C, 2:00).
    Lamination = 2,
    /// BGA solder ball reballing (default 255 °C, 2:00).
    Reballing = 3,
}

impl RepairPresetId {
    /// All four `REPAIR` presets in UI order.
    pub const ALL: [Self; 4] = [
        Self::Debonding,
        Self::Delamination,
        Self::Lamination,
        Self::Reballing,
    ];

    /// Zero-based index `0..4`.
    #[must_use]
    pub const fn index(self) -> usize {
        self as usize
    }

    /// Returns the short uppercase display name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Debonding => "DEBONDING",
            Self::Delamination => "DELAMINATION",
            Self::Lamination => "LAMINATION",
            Self::Reballing => "REBALLING",
        }
    }
}

/// Piecewise-linear `T(t)` reflow profile parameters (plate-compensated).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReflowProfile {
    /// Preheat end / soak start temperature (`0.1 °C`, `600..=2000`).
    pub preheat_end_deci_c: i16,
    /// Maximum preheat ramp rate (`0.1 °C/s`, `5..=30`).
    pub preheat_rate_deci_c_s: u16,
    /// Soak end / reflow ramp start temperature (`0.1 °C`, `800..=2400`).
    pub soak_end_deci_c: i16,
    /// Soak duration (`s`, `10..=180`).
    pub soak_duration_s: u16,
    /// Maximum reflow ramp rate (`0.1 °C/s`, `5..=30`).
    pub reflow_rate_deci_c_s: u16,
    /// Target plate peak temperature (`0.1 °C`, `1200..=3000`).
    pub peak_deci_c: i16,
    /// Hold time at peak temperature (`s`, `5..=60`).
    pub peak_dwell_s: u16,
    /// Alloy liquidus marker for TAL tracking (`0.1 °C`, `1000..=2600`).
    pub liquidus_deci_c: i16,
    /// Hard maximum plate TAL before forced `ReflowAborted` cooldown (`s`, `30..=180`).
    pub tal_max_s: u16,
}

impl ReflowProfile {
    /// Built-in lead-free `SAC305` profile (provisional plate peak `252 °C`, pending Stage 5 calibration).
    pub const SAC305: Self = Self {
        preheat_end_deci_c: 1_500,
        preheat_rate_deci_c_s: 20,
        soak_end_deci_c: 1_850,
        soak_duration_s: 75,
        reflow_rate_deci_c_s: 20,
        peak_deci_c: 2_520,
        peak_dwell_s: 20,
        liquidus_deci_c: 2_170,
        tal_max_s: 115,
    };

    /// Built-in leaded `Sn63/Pb37` profile (`220 °C` plate peak).
    pub const SN63_PB37: Self = Self {
        preheat_end_deci_c: 1_300,
        preheat_rate_deci_c_s: 20,
        soak_end_deci_c: 1_600,
        soak_duration_s: 65,
        reflow_rate_deci_c_s: 20,
        peak_deci_c: 2_200,
        peak_dwell_s: 20,
        liquidus_deci_c: 1_830,
        tal_max_s: 105,
    };

    /// Built-in low-temperature `Sn42/Bi58` profile (`172 °C` plate peak).
    pub const SN42_BI58: Self = Self {
        preheat_end_deci_c: 950,
        preheat_rate_deci_c_s: 15,
        soak_end_deci_c: 1_200,
        soak_duration_s: 60,
        reflow_rate_deci_c_s: 15,
        peak_deci_c: 1_720,
        peak_dwell_s: 25,
        liquidus_deci_c: 1_380,
        tal_max_s: 110,
    };

    /// Returns the built-in profile for `id` (or `custom` for [`ProfileId::Custom`]).
    #[must_use]
    pub const fn for_id(id: ProfileId, custom: Self) -> Self {
        match id {
            ProfileId::Sac305 => Self::SAC305,
            ProfileId::Sn63Pb37 => Self::SN63_PB37,
            ProfileId::Sn42Bi58 => Self::SN42_BI58,
            ProfileId::Custom => custom,
        }
    }

    /// Computes the minimum physically achievable TAL (`s`) above `liquidus_deci_c`
    /// given the smaller of `reflow_rate_deci_c_s` and `sustainable_ramp_deci_c_s`,
    /// assuming `2.0 °C/s` nominal cooldown plus `15 s` margin (design spec 2.2).
    #[must_use]
    pub fn min_valid_tal_s(self, sustainable_ramp_deci_c_s: u16) -> u16 {
        let delta_deci = (self.peak_deci_c - self.liquidus_deci_c).max(0) as u32;
        let eff_ramp = u32::from(
            self.reflow_rate_deci_c_s
                .min(sustainable_ramp_deci_c_s)
                .max(1),
        );
        // Ceiling division for ramp-up time + cooldown at 20 deci-C/s (2.0 C/s).
        let ramp_up_s = delta_deci.div_ceil(eff_ramp);
        let cool_down_s = delta_deci.div_ceil(20);
        let total = ramp_up_s + u32::from(self.peak_dwell_s) + cool_down_s + 15;
        total.min(180) as u16
    }

    /// Clamps every field to safe hardware limits and enforces inter-field invariants.
    ///
    /// `sustainable_ramp_deci_c_s` may be set to `30` (`3.0 °C/s`) when validating
    /// offline edits independent of a connected power supply.
    #[must_use]
    pub fn validated(mut self, sustainable_ramp_deci_c_s: u16) -> Self {
        self.preheat_rate_deci_c_s = self.preheat_rate_deci_c_s.clamp(5, 30);
        self.reflow_rate_deci_c_s = self.reflow_rate_deci_c_s.clamp(5, 30);
        self.soak_duration_s = self.soak_duration_s.clamp(10, 180);
        self.peak_dwell_s = self.peak_dwell_s.clamp(5, 60);

        self.peak_deci_c = self.peak_deci_c.clamp(1_200, 3_000);
        self.soak_end_deci_c = self
            .soak_end_deci_c
            .clamp(800, 2_400)
            .min(self.peak_deci_c - 100);
        self.preheat_end_deci_c = self
            .preheat_end_deci_c
            .clamp(600, 2_000)
            .min(self.soak_end_deci_c - 50);
        self.liquidus_deci_c = self
            .liquidus_deci_c
            .clamp(1_000, 2_600)
            .min(self.peak_deci_c - 150);

        let min_tal = self.min_valid_tal_s(sustainable_ramp_deci_c_s).max(30);
        self.tal_max_s = self.tal_max_s.clamp(min_tal, 180);
        self
    }
}

impl Default for ReflowProfile {
    fn default() -> Self {
        Self::SAC305
    }
}

/// Timed constant-temperature preset for `REPAIR` mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RepairPreset {
    /// Target plate temperature (`0.1 °C`, `500..=3000`).
    pub target_deci_c: i16,
    /// Countdown timer once target is reached (`s`, `30..=1800`).
    pub duration_s: u16,
    /// Maximum ramp rate (`0.1 °C/s`, `5..=30`).
    pub ramp_rate_deci_c_s: u16,
}

impl RepairPreset {
    /// Conservative stock-safe defaults (`100 / 80 / 80 / 255 °C`, all `2:00`).
    pub const DEFAULTS: [Self; 4] = [
        // Debonding (screen/adhesive; user can raise to ~160 °C for BGA underfill)
        Self {
            target_deci_c: 1_000,
            duration_s: 120,
            ramp_rate_deci_c_s: 20,
        },
        // Delamination (display/OCA; user can raise to ~190 °C for dual-layer PCBs)
        Self {
            target_deci_c: 800,
            duration_s: 120,
            ramp_rate_deci_c_s: 20,
        },
        // Lamination (display/OCA; user can raise to ~185 °C for dual-layer PCBs)
        Self {
            target_deci_c: 800,
            duration_s: 120,
            ramp_rate_deci_c_s: 15,
        },
        // Reballing (SAC305 BGA solder balls; user can dial to ~220 °C for SnPb)
        Self {
            target_deci_c: 2_550,
            duration_s: 120,
            ramp_rate_deci_c_s: 25,
        },
    ];

    /// Clamps preset parameters to safe editable bounds.
    #[must_use]
    pub fn validated(mut self) -> Self {
        self.target_deci_c = self.target_deci_c.clamp(500, 3_000);
        self.duration_s = self.duration_s.clamp(30, 1_800);
        self.ramp_rate_deci_c_s = self.ramp_rate_deci_c_s.clamp(5, 30);
        self
    }
}

/// Persistent user configuration stored in the A/B NV flash log.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UserConfig {
    /// Last `HEAT` target temperature (`0.1 °C`, `400..=3500`).
    pub heat_target_deci_c: i16,
    /// Undervoltage cutoff (`mV`, `9000..=24000`, default `15000` = `15.0 V`).
    pub min_voltage_mv: u16,
    /// Maximum user power cap on USB-PD (`W`, `20..=200`, default `200`).
    pub max_power_pd_w: u16,
    /// Maximum user power cap on DC barrel input (`W`, `20..=200`, default `140`).
    pub max_power_dc_w: u16,
    /// Constant-heat timeout (`s`, `0` = off or `60..=3600`, default `900` = 15 min).
    pub max_heat_time_s: u16,
    /// User thermocouple display calibration trim (`0.1 °C`, `-250..=250`, ignored by safety!).
    pub temp_offset_deci_c: i16,
    /// `HEAT` adjustment step (`1`, `5`, or `10 °C`).
    pub temp_step: TempStep,
    /// LCD backlight brightness (`%`, `10..=100`, default `80`).
    pub brightness_pct: u8,
    /// Piezo buzzer volume level.
    pub buzzer_level: BuzzerLevel,
    /// Idle sleep timer (`min`, `0` = off or `1..=30`, default `5`).
    pub sleep_min: u8,
    /// Bluetooth read-only telemetry mode (default `Off`).
    pub bt_mode: BtMode,
    /// Display temperature unit (`°C` or `°F`).
    pub temp_unit: TempUnit,
    /// Last selected reflow profile.
    pub active_profile: ProfileId,
    /// Last selected `HEAT` display view (`Normal` or `Curve`).
    pub heat_view: HeatView,
}

impl UserConfig {
    /// Clamps every configuration field to safe design bounds.
    #[must_use]
    pub fn validated(mut self) -> Self {
        self.heat_target_deci_c = self.heat_target_deci_c.clamp(400, 3_500);
        self.min_voltage_mv = self.min_voltage_mv.clamp(9_000, 24_000);
        self.max_power_pd_w = self.max_power_pd_w.clamp(20, 200);
        self.max_power_dc_w = self.max_power_dc_w.clamp(20, 200);
        if self.max_heat_time_s != 0 {
            self.max_heat_time_s = self.max_heat_time_s.clamp(60, 3_600);
        }
        self.temp_offset_deci_c = self.temp_offset_deci_c.clamp(-250, 250);
        self.brightness_pct = self.brightness_pct.clamp(10, 100);
        self.sleep_min = self.sleep_min.min(30);
        self
    }
}

impl Default for UserConfig {
    fn default() -> Self {
        Self {
            heat_target_deci_c: 2_000,
            min_voltage_mv: 15_000,
            max_power_pd_w: 200,
            max_power_dc_w: 140,
            max_heat_time_s: 900,
            temp_offset_deci_c: 0,
            temp_step: TempStep::Five,
            brightness_pct: 80,
            buzzer_level: BuzzerLevel::Medium,
            sleep_min: 5,
            bt_mode: BtMode::Off,
            temp_unit: TempUnit::Celsius,
            active_profile: ProfileId::Sac305,
            heat_view: HeatView::Normal,
        }
    }
}

/// Persistent hard-fault latch stored in NV flash so it survives `UNPLUG POWER!`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PersistentFault {
    /// Active persistent `FaultFlags` bitmask (`0` = cleared).
    pub fault_bits: u16,
    /// Last measured plate temperature at fault time (`0.1 °C`).
    pub plate_deci_c: i16,
    /// Last measured `ADC1 CH2` heater current raw count at fault time.
    pub curr_raw: u16,
    /// Last measured input voltage at fault time (`mV`).
    pub vin_mv: u16,
}

impl PersistentFault {
    /// Returns `true` when no persistent fault is latched.
    #[must_use]
    pub const fn is_clear(self) -> bool {
        self.fault_bits == 0
    }
}

/// Complete persisted device state held in RAM and mirrored to the A/B NV flash log.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PersistedState {
    /// User configuration settings.
    pub config: UserConfig,
    /// Editable `CUSTOM` reflow profile.
    pub custom_profile: ReflowProfile,
    /// Editable `REPAIR` mode presets (`Debonding`, `Delamination`, `Lamination`, `Reballing`).
    pub repair_presets: [RepairPreset; 4],
    /// Persistent critical fault latch (survives power-cycling).
    pub fault: PersistentFault,
}

impl Default for PersistedState {
    fn default() -> Self {
        Self {
            config: UserConfig::default(),
            custom_profile: ReflowProfile::SAC305,
            repair_presets: RepairPreset::DEFAULTS,
            fault: PersistentFault::default(),
        }
    }
}

impl PersistedState {
    /// Validates and clamps every field in the state snapshot.
    #[must_use]
    pub fn validated(mut self) -> Self {
        self.config = self.config.validated();
        self.custom_profile = self.custom_profile.validated(30);
        for preset in &mut self.repair_presets {
            *preset = preset.validated();
        }
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builtin_profiles_satisfy_invariants() {
        for p in [
            ReflowProfile::SAC305,
            ReflowProfile::SN63_PB37,
            ReflowProfile::SN42_BI58,
        ] {
            let v = p.validated(30);
            assert_eq!(v, p, "built-in profile should already be valid: {p:?}");
            assert!(
                p.tal_max_s >= p.min_valid_tal_s(30),
                "tal_max {} < min_valid {}",
                p.tal_max_s,
                p.min_valid_tal_s(30)
            );
        }
    }

    #[test]
    fn custom_profile_enforces_tal_max_and_ordering() {
        let bad = ReflowProfile {
            preheat_end_deci_c: 2_200,
            preheat_rate_deci_c_s: 50,
            soak_end_deci_c: 2_600,
            soak_duration_s: 5,
            reflow_rate_deci_c_s: 10, // 1.0 C/s
            peak_deci_c: 2_600,
            peak_dwell_s: 30,
            liquidus_deci_c: 2_170,
            tal_max_s: 45, // Too short! (430/10=43s up + 30s dwell + 22s down + 15s = 110s)
        };
        let fixed = bad.validated(30);
        assert!(fixed.preheat_end_deci_c < fixed.soak_end_deci_c);
        assert!(fixed.soak_end_deci_c <= fixed.peak_deci_c - 100);
        assert!(fixed.liquidus_deci_c <= fixed.peak_deci_c - 150);
        assert_eq!(fixed.preheat_rate_deci_c_s, 30);
        assert!(
            fixed.tal_max_s >= 110,
            "expected tal_max >= 110 s, got {}",
            fixed.tal_max_s
        );
    }

    #[test]
    fn repair_defaults_match_display_safe_stock_levels() {
        let state = PersistedState::default();
        assert_eq!(
            state.repair_presets[RepairPresetId::Debonding.index()].target_deci_c,
            1_000
        );
        assert_eq!(
            state.repair_presets[RepairPresetId::Delamination.index()].target_deci_c,
            800
        );
        assert_eq!(
            state.repair_presets[RepairPresetId::Lamination.index()].target_deci_c,
            800
        );
        assert_eq!(
            state.repair_presets[RepairPresetId::Reballing.index()].target_deci_c,
            2_550
        );
    }
}
