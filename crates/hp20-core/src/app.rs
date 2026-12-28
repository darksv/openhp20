//! Top-level `OpenHP20` v1.0 application state machine, settings editor, LED/buzzer
//! priority mapping, and rolling temperature history buffer.
//!
//! Pure `no_std` logic (zero MMIO) uniting `config`, `safety`, `pid`, `reflow`, `repair`,
//! `fan`, and `gestures` for both host integration testing and `hp20-fw` runtime execution.

use crate::{
    config::{
        BtMode, BuzzerLevel, HeatView, PersistedState, ProfileId, ReflowProfile, RepairPresetId,
        TempStep, TempUnit,
    },
    fan::{FanArbiter, FanInput, FanMode},
    gestures::{
        ButtonLevels, ChordHoldMode, Gesture, GestureContext, GestureDetector, SingleHoldMode,
        StopMode,
    },
    pid::{PidInput, PowerBudget, PowerBudgetInput, PowerPid, SupplyMode, compute_power_budget},
    reflow::{
        BARE_PLATE_C_TH_J_PER_K, FeasibilityReport, ReflowAbortReason, ReflowEngine, ReflowPhase,
        check_feasibility,
    },
    repair::{RepairEngine, RepairEvent, RepairPhase},
    safety::{
        ArmCheckResult, FanOverride, FaultFlags, HeatDemand, SafetyConfig, SafetyInput,
        SafetyOutput, SafetySupervisor, SupervisorState,
    },
};

/// Number of flat settings rows per `docs/design-v1.md` Section 7.2.
pub const SETTINGS_COUNT: u8 = 13;
/// Number of editable fields in the `CUSTOM` reflow profile editor.
pub const CUSTOM_FIELD_COUNT: u8 = 9;
/// Rolling temperature history capacity (`140` samples = `280 px` at 2 px/sample).
pub const CURVE_POINTS: usize = 140;

/// Selectable bottom-dock tile on `HOME`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum HomeTile {
    /// Constant-temperature `HEAT` mode.
    #[default]
    Heat = 0,
    /// Multi-stage `REFLOW` solder profile mode.
    Reflow = 1,
    /// Timed `REPAIR` rework preset mode.
    Repair = 2,
    /// Flat `SETTINGS` menu.
    Config = 3,
}

impl HomeTile {
    /// All four tiles in left-to-right dock order.
    pub const ALL: [Self; 4] = [Self::Heat, Self::Reflow, Self::Repair, Self::Config];

    /// Moves selection one step left (wrapping).
    #[must_use]
    pub const fn prev(self) -> Self {
        match self {
            Self::Heat => Self::Config,
            Self::Reflow => Self::Heat,
            Self::Repair => Self::Reflow,
            Self::Config => Self::Repair,
        }
    }

    /// Moves selection one step right (wrapping).
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Heat => Self::Reflow,
            Self::Reflow => Self::Repair,
            Self::Repair => Self::Config,
            Self::Config => Self::Heat,
        }
    }
}

/// Editable focus target on `REPAIR` ready screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RepairFocus {
    /// Editing target temperature (`50..=300 °C`).
    #[default]
    Temp,
    /// Editing countdown duration (`0:30..=30:00`).
    Time,
}

/// Active UI screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Screen {
    /// Main landing dashboard with hero temp and 4-tile dock.
    Home {
        /// Currently highlighted dock tile.
        selected: HomeTile,
    },
    /// Constant-temperature mode (Standby or Active; Normal or Curve view).
    Heat {
        /// `true` while actively regulating temperature.
        active: bool,
    },
    /// Reflow 4-profile selector (`SAC305`, `Sn63/Pb37`, `Sn42/Bi58`, `CUSTOM`).
    ReflowSelect {
        /// Highlighted profile slot.
        selected: ProfileId,
    },
    /// Selected reflow profile summary & arming standby screen.
    ReflowReady {
        /// Selected profile slot.
        profile: ProfileId,
    },
    /// Inline editor for the 9 `CUSTOM` reflow parameters.
    ReflowCustom {
        /// Highlighted parameter index (`0..9`).
        field_idx: u8,
        /// `true` while adjusting the highlighted field's numeric value.
        editing: bool,
    },
    /// Active or recently completed/aborted reflow curve screen.
    ReflowActive {
        /// Running profile slot.
        profile: ProfileId,
    },
    /// `REPAIR` 2×2 preset selector grid.
    RepairGrid {
        /// Highlighted preset tile.
        selected: RepairPresetId,
    },
    /// Selected `REPAIR` preset ready screen (editable Temp/Time, Hold `L+R` to arm).
    RepairReady {
        /// Selected preset.
        preset: RepairPresetId,
        /// Currently editable field (`Temp` or `Time`).
        focus: RepairFocus,
    },
    /// Active or cooling `REPAIR` session screen.
    RepairActive {
        /// Active preset.
        preset: RepairPresetId,
    },
    /// Flat 13-item `SETTINGS` list with inline editing.
    Settings {
        /// Selected row index (`0..13`).
        selected: u8,
        /// First visible row index for the 5-row viewport.
        scroll_top: u8,
        /// `true` while editing the selected row's value inline.
        editing: bool,
    },
    /// Read-only hardware, firmware, and NV flash diagnostics page.
    SystemInfo,
    /// Low-brightness idle sleep screen (shows bold orange warning if plate `>= 50 °C`).
    Sleep,
}

impl Default for Screen {
    fn default() -> Self {
        Self::Home {
            selected: HomeTile::Heat,
        }
    }
}

/// Short transient status toast shown in the footer/banner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ToastKind {
    /// Bootloader DFU blocked because plate is `>= 50 °C`.
    CoolForDfu,
    /// Power supply too weak for selected reflow profile (`deficit_w` missing).
    PowerLow {
        /// Additional Watts needed to complete the profile.
        deficit_w: u16,
    },
    /// Emergency STOP triggered by user.
    HeaterStopped,
    /// Settings persisted to NV flash.
    Saved,
    /// Factory defaults restored.
    FactoryReset,
    /// Undervoltage/case inhibit prevents starting heating.
    StartInhibited,
}

/// Semantic LED pattern emitted per Section 7.3 priority stack.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LedPattern {
    /// Priority 1: 2 Hz bright red strobe (Safety Fault).
    FaultStrobeRed,
    /// Priority 2: Solid magenta (Bootloader DFU hold).
    DfuMagenta,
    /// Priority 3: Ramp white -> orange (`0..=100%` arming progress).
    ArmingRamp(u8),
    /// Priority 4: Breathing orange-red (actively ramping/peaking).
    HeatingBreath,
    /// Priority 5: Solid amber (holding at target / soak).
    AtTargetAmber,
    /// Priority 6: Slow 0.5 Hz orange pulse (hot plate `>= 50 °C`, including `SLEEP`).
    HotPlatePulse,
    /// Priority 7: Dim yellow (undervoltage standby).
    UndervoltageYellow,
    /// Priority 8: Dim teal (cool idle).
    CoolIdleTeal,
}

/// Semantic piezo buzzer cue emitted per Section 7.3.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SoundCue {
    /// No sound on this tick.
    None,
    /// Crisp 12 ms key tap (`2400 Hz`).
    KeyTap,
    /// Rising dual-tone confirm / heat start.
    ConfirmRise,
    /// Falling dual-tone back / STOP.
    BackFall,
    /// Single 10-second warning chime.
    TenSecondsLeft,
    /// 3-tone completion fanfare.
    CompleteFanfare,
    /// 3× loud `2700 Hz` safety fault alarm (overrides `Quiet`/`Off`).
    FaultAlarm,
}

/// Side-effect action requested by [`AppController::tick`] for the hardware layer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AppAction {
    /// No hardware side effect.
    None,
    /// Persist current [`PersistedState`] to NV flash (only when disarmed).
    SaveNv,
    /// Reset [`PersistedState`] to factory defaults and persist to NV flash.
    FactoryResetNv,
    /// Enter the factory USB DFU bootloader via `0x2002_6FFC` (only emitted when `< 50 °C` & disarmed).
    EnterDfu,
}

/// Compact fixed-size rolling temperature history for live `HEAT` / `REFLOW` curves.
#[derive(Debug, Clone, Copy)]
pub struct CurveHistory {
    plate_deci_c: [i16; CURVE_POINTS],
    target_deci_c: [i16; CURVE_POINTS],
    len: usize,
    sample_accum_ms: u16,
    sample_period_ms: u16,
}

impl Default for CurveHistory {
    fn default() -> Self {
        Self::new(1_000)
    }
}

impl CurveHistory {
    /// Creates an empty curve buffer sampling every `sample_period_ms`.
    #[must_use]
    pub const fn new(sample_period_ms: u16) -> Self {
        Self {
            plate_deci_c: [0; CURVE_POINTS],
            target_deci_c: [0; CURVE_POINTS],
            len: 0,
            sample_accum_ms: 0,
            sample_period_ms,
        }
    }

    /// Clears all recorded samples and sets a new sampling interval (`ms`).
    pub fn reset(&mut self, sample_period_ms: u16) {
        self.len = 0;
        self.sample_accum_ms = 0;
        self.sample_period_ms = sample_period_ms.max(200);
    }

    /// Feeds one tick (`dt_ms`), appending a sample whenever `sample_period_ms` elapses.
    pub fn push_tick(&mut self, plate_deci_c: i16, target_deci_c: i16, dt_ms: u16) {
        self.sample_accum_ms = self.sample_accum_ms.saturating_add(dt_ms);
        if self.sample_accum_ms < self.sample_period_ms && self.len > 0 {
            return;
        }
        self.sample_accum_ms = self.sample_accum_ms.saturating_sub(self.sample_period_ms);

        if self.len < CURVE_POINTS {
            self.plate_deci_c[self.len] = plate_deci_c;
            self.target_deci_c[self.len] = target_deci_c;
            self.len += 1;
        } else {
            self.plate_deci_c.copy_within(1..CURVE_POINTS, 0);
            self.target_deci_c.copy_within(1..CURVE_POINTS, 0);
            self.plate_deci_c[CURVE_POINTS - 1] = plate_deci_c;
            self.target_deci_c[CURVE_POINTS - 1] = target_deci_c;
        }
    }

    /// Returns the recorded plate temperatures (`0.1 °C`), oldest to newest.
    #[must_use]
    pub fn plate_samples(&self) -> &[i16] {
        &self.plate_deci_c[..self.len]
    }

    /// Returns the recorded setpoint temperatures (`0.1 °C`), oldest to newest.
    #[must_use]
    pub fn target_samples(&self) -> &[i16] {
        &self.target_deci_c[..self.len]
    }
}

/// Hardware snapshot fed into [`AppController::tick`] at `50 Hz` (`20 ms`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AppTickInput {
    /// Elapsed milliseconds since previous tick (nominally `20 ms`).
    pub dt_ms: u16,
    /// Debounced physical button levels (`PC13` left, `PH2` right).
    pub buttons: ButtonLevels,
    /// `true` if the 1 kHz `SysTick` ISR latched emergency STOP since the previous tick.
    pub isr_stop_latched: bool,
    /// `true` if `ADC1` conversion completed without timeout.
    pub adc_ok: bool,
    /// `true` if physical readback of `(PA6, PB8, PC15)` equals `(High, High, Low)` while disarmed.
    pub disarmed_pins_off_ok: bool,
    /// Raw un-offset plate temperature (`0.1 °C`).
    pub plate_raw_deci_c: i16,
    /// Thermocouple amplifier voltage (`mV`).
    pub tc_mv: u16,
    /// Raw 12-bit case NTC ADC count.
    pub ntc_raw: u16,
    /// Case NTC temperature (`0.1 °C`), `None` if out of bounds.
    pub ntc_deci_c: Option<i16>,
    /// Input supply voltage (`mV`).
    pub vin_mv: u16,
    /// Open-circuit idle voltage (`mV`).
    pub idle_vin_mv: u16,
    /// Raw 12-bit heater current sense count (`CH2`).
    pub curr_raw: u16,
    /// Converted heater current (`mA`).
    pub curr_ma: u16,
    /// Fan sense voltage (`CH4`, `mV`).
    pub fan_sense_mv: u16,
    /// Current supply mode from `SupplyTracker`.
    pub supply_mode: SupplyMode,
}

/// Complete control & UI outputs emitted by [`AppController::tick`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AppTickOutput {
    /// Whether heater energization is authorized by [`SafetySupervisor`].
    pub allow_heater: bool,
    /// Commanded heater PWM duty (`0..=980‰`, strictly `0` whenever `!allow_heater`).
    pub heater_duty_permille: u16,
    /// Commanded cooling fan duty (`0` or `30..=100%`).
    pub fan_duty_pct: u8,
    /// Required ISR emergency-STOP mode for the next millisecond ticks.
    pub stop_mode: StopMode,
    /// Target LCD backlight brightness (`10..=100%`).
    pub backlight_pct: u8,
    /// Priority RGB LED pattern (Section 7.3).
    pub led: LedPattern,
    /// Optional one-shot buzzer cue.
    pub sound: SoundCue,
    /// Optional side-effect action (`SaveNv`, `FactoryResetNv`, `EnterDfu`).
    pub action: AppAction,
    /// Full safety supervisor decision (for telemetry & persistent fault saving).
    pub safety: SafetyOutput,
    /// Computed supply power budget (`W`).
    pub budget: PowerBudget,
    /// Active target temperature (`0.1 °C`, `0` if disarmed).
    pub active_target_deci_c: i16,
}

/// Immutable view snapshot passed to the `320×172` v1.0 UI renderer.
#[derive(Debug, Clone, Copy)]
pub struct UiSnapshot<'a> {
    /// Active screen (overridden visually by `FAULT_OVERLAY` when `latched_faults` is non-empty).
    pub screen: Screen,
    /// Persisted user configuration and editable profiles/presets.
    pub persisted: &'a PersistedState,
    /// Display plate temperature (`plate_raw_deci_c + temp_offset_deci_c`, `0.1 °C`).
    pub plate_display_deci_c: i16,
    /// Raw un-offset plate temperature (`0.1 °C`).
    pub plate_raw_deci_c: i16,
    /// Case NTC temperature (`0.1 °C`).
    pub ntc_deci_c: Option<i16>,
    /// Input supply voltage (`mV`).
    pub vin_mv: u16,
    /// Supply classification.
    pub supply_mode: SupplyMode,
    /// Current power budget (`W`).
    pub budget: PowerBudget,
    /// Commanded heater PWM duty (`0..=980‰`).
    pub duty_permille: u16,
    /// Commanded fan duty (`0..=100%`).
    pub fan_pct: u8,
    /// Current safety state & flags.
    pub safety: SafetyOutput,
    /// Arming hold progress bar (`0..=100%`).
    pub arm_progress_pct: u8,
    /// DFU hold progress bar (`0..=100%`).
    pub dfu_progress_pct: u8,
    /// Optional active toast banner.
    pub toast: Option<ToastKind>,
    /// Live `HEAT` elapsed seconds (`0` when standby).
    pub heat_elapsed_s: u16,
    /// Live reflow engine status.
    pub reflow_phase: ReflowPhase,
    /// Live reflow elapsed seconds.
    pub reflow_elapsed_s: u16,
    /// Live reflow plate TAL (`s`).
    pub reflow_plate_tal_s: u16,
    /// Live reflow estimated joint TAL (`s`).
    pub reflow_joint_tal_s: u16,
    /// Live reflow feasibility report for the currently selected profile.
    pub reflow_feasibility: FeasibilityReport,
    /// Live repair phase.
    pub repair_phase: RepairPhase,
    /// Live repair remaining countdown (`s`).
    pub repair_remaining_s: u16,
    /// Rolling curve history (`HEAT` Curve or `REFLOW` live trace).
    pub curve: &'a CurveHistory,
    /// Monotonic uptime in whole seconds.
    pub uptime_s: u32,
}

const DISPLAY_PLATE_TAU_MS: f32 = 250.0;
const DISPLAY_NTC_TAU_MS: f32 = 350.0;
const DISPLAY_HYSTERESIS_DECI_C: f32 = 0.75;

/// Honest EMA + Schmitt-trigger hysteresis filter for `0.1 °C` UI readouts.
///
/// Suppresses 1-LSB ADC quantization chatter without ever clamping to the setpoint or
/// delaying safety/PID loops (which always consume unfiltered raw readings).
#[derive(Debug, Clone, Copy)]
struct DisplayReadoutFilter {
    ema: f32,
    shown: i16,
    initialized: bool,
    tau_ms: f32,
    deadband: f32,
}

impl DisplayReadoutFilter {
    const fn new(tau_ms: f32, deadband: f32) -> Self {
        Self {
            ema: 0.0,
            shown: 0,
            initialized: false,
            tau_ms,
            deadband,
        }
    }

    fn reset(&mut self) {
        self.initialized = false;
    }

    fn update(&mut self, raw: i16, dt_ms: u16) -> i16 {
        if !self.initialized {
            self.ema = f32::from(raw);
            self.shown = raw;
            self.initialized = true;
            return raw;
        }
        let dt = f32::from(dt_ms);
        let alpha = dt / (self.tau_ms + dt);
        self.ema += alpha * (f32::from(raw) - self.ema);
        let diff = self.ema - f32::from(self.shown);
        if diff >= self.deadband || diff <= -self.deadband {
            self.shown = round_to_i16(self.ema);
        }
        self.shown
    }

    const fn value_or(&self, fallback: i16) -> i16 {
        if self.initialized {
            self.shown
        } else {
            fallback
        }
    }
}

fn round_to_i16(v: f32) -> i16 {
    let clamped = v.clamp(f32::from(i16::MIN), f32::from(i16::MAX));
    let shifted = if clamped >= 0.0 {
        clamped + 0.5
    } else {
        clamped - 0.5
    };
    #[expect(
        clippy::cast_possible_truncation,
        reason = "clamped to i16::MIN..=i16::MAX before integer cast"
    )]
    let out = shifted as i16;
    out
}

/// Complete `OpenHP20` v1.0 application controller.
pub struct AppController {
    persisted: PersistedState,
    screen: Screen,
    safety: SafetySupervisor,
    pid: PowerPid,
    reflow: ReflowEngine,
    repair: RepairEngine,
    fan: FanArbiter,
    gestures: GestureDetector,
    curve: CurveHistory,
    uptime_ms: u64,
    pid_accum_ms: u16,
    idle_ms: u32,
    heat_elapsed_ms: u32,
    reflow_cooldown_ms: u32,
    last_duty_permille: u16,
    last_power_w: f32,
    last_power_limited: bool,
    last_fan_pct: u8,
    last_target_deci_c: i16,
    last_sp_rate: f32,
    last_reflow_elapsed_s: u16,
    last_reflow_plate_tal_s: u16,
    last_reflow_joint_tal_s: u16,
    last_repair_remaining_s: u16,
    last_arm_pct: u8,
    last_dfu_pct: u8,
    toast: Option<ToastKind>,
    toast_rem_ms: u16,
    nv_dirty: bool,
    prev_fault_bits: u16,
    last_safety: SafetyOutput,
    last_budget: PowerBudget,
    last_plate_raw_deci_c: i16,
    plate_display_filter: DisplayReadoutFilter,
    last_ntc_deci_c: Option<i16>,
    ntc_display_filter: DisplayReadoutFilter,
    last_vin_mv: u16,
    last_supply_mode: SupplyMode,
}

impl AppController {
    /// Creates the application controller initialized from NV-loaded [`PersistedState`].
    #[must_use]
    pub fn new(persisted: PersistedState, boot_ntc_deci_c: Option<i16>) -> Self {
        let validated = persisted.validated();
        let safety = SafetySupervisor::new(validated.fault);
        let init_safety = SafetyOutput {
            state: if validated.fault.is_clear() {
                SupervisorState::BootSafeOff
            } else {
                SupervisorState::FaultLatched
            },
            heater_permit: crate::safety::HeaterPermit::Disarmed,
            fan_override: FanOverride::Normal,
            hot_plate_warning: false,
            power_stalled: false,
            active_faults: FaultFlags::NONE,
            latched_faults: FaultFlags::from_bits(validated.fault.fault_bits),
            persistent_record: validated.fault,
            wdt: crate::safety::WdtAction::Feed,
        };
        Self {
            persisted: validated,
            screen: Screen::default(),
            safety,
            pid: PowerPid::new(boot_ntc_deci_c),
            reflow: ReflowEngine::new(ReflowProfile::SAC305),
            repair: RepairEngine::new(validated.repair_presets[0]),
            fan: FanArbiter::new(),
            gestures: GestureDetector::new(),
            curve: CurveHistory::new(1_000),
            uptime_ms: 0,
            pid_accum_ms: 0,
            idle_ms: 0,
            heat_elapsed_ms: 0,
            reflow_cooldown_ms: 0,
            last_duty_permille: 0,
            last_power_w: 0.0,
            last_power_limited: false,
            last_fan_pct: 0,
            last_target_deci_c: 0,
            last_sp_rate: 0.0,
            last_reflow_elapsed_s: 0,
            last_reflow_plate_tal_s: 0,
            last_reflow_joint_tal_s: 0,
            last_repair_remaining_s: validated.repair_presets[0].duration_s,
            last_arm_pct: 0,
            last_dfu_pct: 0,
            toast: None,
            toast_rem_ms: 0,
            nv_dirty: false,
            prev_fault_bits: validated.fault.fault_bits,
            last_safety: init_safety,
            last_budget: PowerBudget {
                p_avail_w: 0.0,
                p_cap_w: 0.0,
                i_lim_a: 0.0,
            },
            last_plate_raw_deci_c: 250,
            plate_display_filter: DisplayReadoutFilter::new(
                DISPLAY_PLATE_TAU_MS,
                DISPLAY_HYSTERESIS_DECI_C,
            ),
            last_ntc_deci_c: boot_ntc_deci_c,
            ntc_display_filter: DisplayReadoutFilter::new(
                DISPLAY_NTC_TAU_MS,
                DISPLAY_HYSTERESIS_DECI_C,
            ),
            last_vin_mv: 5_000,
            last_supply_mode: SupplyMode::Unknown,
        }
    }

    /// Returns a reference to the current persisted state (for NV flash serialization).
    #[must_use]
    pub const fn persisted(&self) -> &PersistedState {
        &self.persisted
    }

    /// Returns the currently active UI screen.
    #[must_use]
    pub const fn screen(&self) -> Screen {
        self.screen
    }

    /// Returns an immutable snapshot for the `320×172` renderer.
    #[must_use]
    pub fn ui_snapshot(&self) -> UiSnapshot<'_> {
        let selected_profile = match self.screen {
            Screen::ReflowSelect { selected } => selected,
            Screen::ReflowReady { profile } | Screen::ReflowActive { profile } => profile,
            _ => self.persisted.config.active_profile,
        };
        let prof = ReflowProfile::for_id(selected_profile, self.persisted.custom_profile);
        let reflow_feasibility = check_feasibility(
            prof,
            self.last_budget.p_cap_w,
            BARE_PLATE_C_TH_J_PER_K,
            f32::from(self.last_plate_raw_deci_c) / 10.0,
        );
        let plate_display = self
            .plate_display_filter
            .value_or(self.last_plate_raw_deci_c)
            .saturating_add(self.persisted.config.temp_offset_deci_c);
        let ntc_display = self
            .last_ntc_deci_c
            .map(|raw| self.ntc_display_filter.value_or(raw));
        #[expect(
            clippy::cast_possible_truncation,
            reason = "uptime_s fits in u32 for 136 years"
        )]
        let uptime_s = (self.uptime_ms / 1_000) as u32;
        #[expect(
            clippy::cast_possible_truncation,
            reason = "clamped heat timeout <= 65535 s"
        )]
        let heat_elapsed_s = (self.heat_elapsed_ms / 1_000).min(u32::from(u16::MAX)) as u16;

        UiSnapshot {
            screen: self.screen,
            persisted: &self.persisted,
            plate_display_deci_c: plate_display,
            plate_raw_deci_c: self.last_plate_raw_deci_c,
            ntc_deci_c: ntc_display,
            vin_mv: self.last_vin_mv,
            supply_mode: self.last_supply_mode,
            budget: self.last_budget,
            duty_permille: self.last_duty_permille,
            fan_pct: self.last_fan_pct,
            safety: self.last_safety,
            arm_progress_pct: self.last_arm_pct,
            dfu_progress_pct: self.last_dfu_pct,
            toast: self.toast,
            heat_elapsed_s,
            reflow_phase: self.reflow.phase(),
            reflow_elapsed_s: self.last_reflow_elapsed_s,
            reflow_plate_tal_s: self.last_reflow_plate_tal_s,
            reflow_joint_tal_s: self.last_reflow_joint_tal_s,
            reflow_feasibility,
            repair_phase: self.repair.phase(),
            repair_remaining_s: self.last_repair_remaining_s,
            curve: &self.curve,
            uptime_s,
        }
    }

    /// Runs one `50 Hz` (`20 ms`) application, gesture, safety, PID, and fan update.
    pub fn tick(&mut self, inp: AppTickInput) -> AppTickOutput {
        let dt_ms = inp.dt_ms.clamp(1, 200);
        self.uptime_ms = self.uptime_ms.saturating_add(u64::from(dt_ms));
        self.last_plate_raw_deci_c = inp.plate_raw_deci_c;
        let _ = self
            .plate_display_filter
            .update(inp.plate_raw_deci_c, dt_ms);
        self.last_ntc_deci_c = inp.ntc_deci_c;
        if let Some(ntc) = inp.ntc_deci_c {
            let _ = self.ntc_display_filter.update(ntc, dt_ms);
        } else {
            self.ntc_display_filter.reset();
        }
        self.last_vin_mv = inp.vin_mv;
        self.last_supply_mode = inp.supply_mode;

        if self.toast_rem_ms > 0 {
            self.toast_rem_ms = self.toast_rem_ms.saturating_sub(dt_ms);
            if self.toast_rem_ms == 0 {
                self.toast = None;
            }
        }

        // Compute live power budget.
        let budget = compute_power_budget(PowerBudgetInput {
            vin_mv: inp.vin_mv,
            idle_vin_mv: inp.idle_vin_mv,
            min_voltage_mv: self.persisted.config.min_voltage_mv,
            supply: inp.supply_mode,
            user_max_pd_w: self.persisted.config.max_power_pd_w,
            user_max_dc_w: self.persisted.config.max_power_dc_w,
            r_est_ohm: self.pid.r_est_ohm(),
        });
        self.last_budget = budget;

        let mut sound = SoundCue::None;
        let mut action = AppAction::None;

        // 1-2. Handle immediate ISR STOP, gestures, wake, and idle auto-sleep.
        self.step_inputs_and_sleep(inp, dt_ms, budget.p_cap_w, &mut sound, &mut action);

        // 3. Advance mode engines & PID at 25 Hz (40 ms).
        self.pid_accum_ms = self.pid_accum_ms.saturating_add(dt_ms);
        if self.pid_accum_ms >= 40 {
            let pid_dt = self.pid_accum_ms;
            self.pid_accum_ms = 0;
            self.step_control_25hz(inp, budget, pid_dt, &mut sound);
        }

        // 4. Evaluate SafetySupervisor every 20 ms tick (owns heater authorization!).
        let demand = self.build_heat_demand();
        let safety_input = self.make_safety_input(inp, demand);
        let safety_cfg = SafetyConfig {
            min_voltage_mv: self.persisted.config.min_voltage_mv,
            ..SafetyConfig::default()
        };
        let safety_out = self.safety.step(&safety_input, safety_cfg);
        self.last_safety = safety_out;
        self.persisted.fault = safety_out.persistent_record;

        // If SafetySupervisor disarmed us due to a new fault, terminate active mode cleanly.
        let new_faults = safety_out.latched_faults.bits() & !self.prev_fault_bits;
        self.prev_fault_bits = safety_out.latched_faults.bits();
        if new_faults != 0 {
            sound = SoundCue::FaultAlarm;
            if self.is_heating_screen() {
                self.stop_active_heating(ReflowAbortReason::UserStopped);
            }
            if !safety_out.persistent_record.is_clear() && action == AppAction::None {
                action = AppAction::SaveNv;
            }
        }

        let allow_heater = safety_out.allow_heater() && !inp.isr_stop_latched;
        let final_duty = if allow_heater {
            self.last_duty_permille
        } else {
            self.last_duty_permille = 0;
            self.last_power_w = 0.0;
            0
        };

        // 5. Arbitrate cooling fan.
        let fan_mode = self.current_fan_mode(allow_heater);
        let fan_out = self.fan.step(FanInput {
            dt_ms,
            plate_deci_c: inp.plate_raw_deci_c,
            ntc_deci_c: inp.ntc_deci_c,
            safety_override: safety_out.fan_override,
            mode: fan_mode,
        });
        self.last_fan_pct = fan_out.duty_pct;

        // 6. Compute LED pattern and backlight level.
        let led = self.compute_led(safety_out, allow_heater, inp.plate_raw_deci_c);
        let backlight_pct = if self.screen == Screen::Sleep {
            if inp.plate_raw_deci_c >= 500 { 25 } else { 10 }
        } else {
            self.persisted.config.brightness_pct
        };

        // Record rolling curve samples for HEAT Curve or REFLOW Active.
        self.record_curve_sample(inp.plate_raw_deci_c, allow_heater, dt_ms);

        AppTickOutput {
            allow_heater,
            heater_duty_permille: final_duty,
            fan_duty_pct: fan_out.duty_pct,
            stop_mode: self.current_stop_mode(allow_heater),
            backlight_pct,
            led,
            sound,
            action,
            safety: safety_out,
            budget,
            active_target_deci_c: if allow_heater {
                self.last_target_deci_c
            } else {
                0
            },
        }
    }

    fn record_curve_sample(&mut self, plate_raw_deci_c: i16, allow_heater: bool, dt_ms: u16) {
        if matches!(
            self.screen,
            Screen::Heat { .. } | Screen::ReflowActive { .. }
        ) {
            let curve_tgt = if allow_heater {
                self.last_target_deci_c
            } else if matches!(self.screen, Screen::Heat { .. }) {
                self.persisted.config.heat_target_deci_c
            } else {
                0
            };
            self.curve.push_tick(plate_raw_deci_c, curve_tgt, dt_ms);
        }
    }

    fn step_inputs_and_sleep(
        &mut self,
        inp: AppTickInput,
        dt_ms: u16,
        p_cap_w: f32,
        sound: &mut SoundCue,
        action: &mut AppAction,
    ) {
        if inp.isr_stop_latched && self.is_heating_screen() {
            self.stop_active_heating(ReflowAbortReason::UserStopped);
            self.gestures.engage_release_gate();
            self.set_toast(ToastKind::HeaterStopped, 2_000);
            *sound = SoundCue::BackFall;
        }

        if inp.buttons.left || inp.buttons.right {
            self.idle_ms = 0;
        } else if !self.is_heating_screen() && self.screen != Screen::Sleep {
            self.idle_ms = self.idle_ms.saturating_add(u32::from(dt_ms));
        }

        let gest_ctx = self.gesture_context(inp.plate_raw_deci_c);
        let gest_out = self.gestures.update(inp.buttons, dt_ms, gest_ctx);
        self.last_arm_pct = gest_out.arm_progress_pct;
        self.last_dfu_pct = gest_out.dfu_progress_pct;

        if self.screen == Screen::Sleep {
            if inp.buttons.left || inp.buttons.right {
                self.screen = Screen::Home {
                    selected: HomeTile::Heat,
                };
                self.gestures.engage_release_gate();
                *sound = SoundCue::KeyTap;
            }
        } else if !self.last_safety.latched_faults.is_empty() {
            let ack_input = self.make_safety_input(inp, HeatDemand::Off);
            self.handle_fault_overlay_gesture(gest_out.gesture, &ack_input, sound, action);
        } else {
            self.handle_gesture(
                gest_out.gesture,
                inp.plate_raw_deci_c,
                p_cap_w,
                sound,
                action,
            );
        }

        let sleep_min = self.persisted.config.sleep_min;
        if sleep_min > 0
            && !self.is_heating_screen()
            && self.screen != Screen::Sleep
            && self.last_safety.latched_faults.is_empty()
            && self.idle_ms >= u32::from(sleep_min) * 60_000
        {
            self.screen = Screen::Sleep;
            self.idle_ms = 0;
        }
    }

    fn is_heating_screen(&self) -> bool {
        matches!(
            self.screen,
            Screen::Heat { active: true }
                | Screen::ReflowActive { .. }
                | Screen::RepairActive { .. }
        ) && (matches!(self.screen, Screen::Heat { active: true })
            || matches!(
                self.reflow.phase(),
                ReflowPhase::Preheat
                    | ReflowPhase::Soak
                    | ReflowPhase::ReflowRamp
                    | ReflowPhase::PeakDwell
            )
            || matches!(
                self.repair.phase(),
                RepairPhase::Ramping | RepairPhase::Holding
            ))
    }

    fn make_safety_input(&self, inp: AppTickInput, demand: HeatDemand) -> SafetyInput {
        SafetyInput {
            dt_ms: inp.dt_ms.clamp(1, 200),
            adc_ok: inp.adc_ok,
            disarmed_pins_off_ok: inp.disarmed_pins_off_ok,
            plate_raw_deci_c: inp.plate_raw_deci_c,
            tc_mv: inp.tc_mv,
            ntc_raw: inp.ntc_raw,
            ntc_deci_c: inp.ntc_deci_c,
            vin_mv: inp.vin_mv,
            curr_raw: inp.curr_raw,
            curr_ma: inp.curr_ma,
            fan_cmd_pct: self.last_fan_pct,
            fan_sense_mv: inp.fan_sense_mv,
            demand,
        }
    }

    fn stop_active_heating(&mut self, reflow_reason: ReflowAbortReason) {
        self.last_duty_permille = 0;
        self.last_power_w = 0.0;
        self.last_target_deci_c = 0;
        self.last_sp_rate = 0.0;
        match self.screen {
            Screen::Heat { active: true } => {
                self.screen = Screen::Heat { active: false };
            }
            Screen::ReflowActive { .. } => {
                self.reflow.abort(reflow_reason);
            }
            Screen::RepairActive { preset } => {
                self.repair.stop();
                self.screen = Screen::RepairReady {
                    preset,
                    focus: RepairFocus::Temp,
                };
            }
            _ => {}
        }
    }

    fn gesture_context(&self, plate_raw_deci_c: i16) -> GestureContext {
        if !self.last_safety.latched_faults.is_empty() {
            return GestureContext {
                single_hold: SingleHoldMode::Navigation,
                chord_hold: ChordHoldMode::DfuEligible,
                plate_raw_deci_c,
            };
        }
        let (single_hold, chord_hold) = match self.screen {
            Screen::Home { .. } => (SingleHoldMode::Navigation, ChordHoldMode::DfuEligible),
            Screen::Heat { active: false } => {
                (SingleHoldMode::NumericRepeat, ChordHoldMode::ArmHeater)
            }
            Screen::Heat { active: true }
            | Screen::ReflowCustom { editing: true, .. }
            | Screen::Settings { editing: true, .. } => {
                (SingleHoldMode::NumericRepeat, ChordHoldMode::ShortOnly)
            }
            Screen::ReflowReady { .. } => (SingleHoldMode::Navigation, ChordHoldMode::ArmHeater),
            Screen::RepairReady { .. } => (SingleHoldMode::NumericRepeat, ChordHoldMode::ArmHeater),
            Screen::Settings { editing: false, .. } => {
                (SingleHoldMode::Navigation, ChordHoldMode::DfuEligible)
            }
            _ => (SingleHoldMode::Navigation, ChordHoldMode::ShortOnly),
        };
        GestureContext {
            single_hold,
            chord_hold,
            plate_raw_deci_c,
        }
    }

    fn handle_fault_overlay_gesture(
        &mut self,
        gesture: Gesture,
        ack_input: &SafetyInput,
        sound: &mut SoundCue,
        action: &mut AppAction,
    ) {
        match gesture {
            Gesture::DfuTrigger if ack_input.plate_raw_deci_c < 500 => {
                *action = AppAction::EnterDfu;
                *sound = SoundCue::ConfirmRise;
            }
            Gesture::DfuBlockedHot => {
                self.set_toast(ToastKind::CoolForDfu, 2_500);
                *sound = SoundCue::BackFall;
            }
            Gesture::ShortChord | Gesture::TapLeft | Gesture::TapRight => {
                let was_persistent = !self.persisted.fault.is_clear();
                if self.safety.acknowledge_faults(ack_input) {
                    self.persisted.fault = crate::config::PersistentFault::default();
                    if was_persistent {
                        *action = AppAction::SaveNv;
                    }
                    self.gestures.engage_release_gate();
                    *sound = SoundCue::ConfirmRise;
                } else {
                    *sound = SoundCue::BackFall;
                }
            }
            _ => {}
        }
    }

    fn handle_gesture(
        &mut self,
        gesture: Gesture,
        plate_raw_deci_c: i16,
        p_cap_w: f32,
        sound: &mut SoundCue,
        action: &mut AppAction,
    ) {
        if gesture == Gesture::None {
            return;
        }
        if gesture == Gesture::DfuTrigger {
            if !self.is_heating_screen() && plate_raw_deci_c < 500 {
                *action = AppAction::EnterDfu;
                *sound = SoundCue::ConfirmRise;
            }
            return;
        }
        if gesture == Gesture::DfuBlockedHot {
            self.set_toast(ToastKind::CoolForDfu, 2_500);
            *sound = SoundCue::BackFall;
            return;
        }

        match self.screen {
            Screen::Home { selected } => self.on_home_gesture(selected, gesture, sound),
            Screen::Heat { active } => {
                self.on_heat_gesture(active, gesture, plate_raw_deci_c, sound, action);
            }
            Screen::ReflowSelect { selected } => {
                self.on_reflow_select_gesture(selected, gesture, sound);
            }
            Screen::ReflowReady { profile } => {
                self.on_reflow_ready_gesture(profile, gesture, plate_raw_deci_c, p_cap_w, sound);
            }
            Screen::ReflowCustom { field_idx, editing } => {
                self.on_reflow_custom_gesture(field_idx, editing, gesture, sound, action);
            }
            Screen::ReflowActive { profile } => {
                self.on_reflow_active_gesture(profile, gesture, sound);
            }
            Screen::RepairGrid { selected } => {
                self.on_repair_grid_gesture(selected, gesture, sound);
            }
            Screen::RepairReady { preset, focus } => {
                self.on_repair_ready_gesture(
                    preset,
                    focus,
                    gesture,
                    plate_raw_deci_c,
                    sound,
                    action,
                );
            }
            Screen::RepairActive { preset } => {
                self.on_repair_active_gesture(preset, gesture, sound);
            }
            Screen::Settings {
                selected,
                scroll_top,
                editing,
            } => {
                self.on_settings_gesture(
                    selected,
                    scroll_top,
                    editing,
                    gesture,
                    plate_raw_deci_c,
                    sound,
                    action,
                );
            }
            Screen::SystemInfo => {
                if matches!(gesture, Gesture::HoldLeft | Gesture::ShortChord) {
                    self.screen = Screen::Settings {
                        selected: 12,
                        scroll_top: 8,
                        editing: false,
                    };
                    self.gestures.engage_release_gate();
                    *sound = SoundCue::BackFall;
                }
            }
            Screen::Sleep => {}
        }
    }

    fn on_reflow_active_gesture(
        &mut self,
        profile: ProfileId,
        gesture: Gesture,
        sound: &mut SoundCue,
    ) {
        if matches!(
            self.reflow.phase(),
            ReflowPhase::Complete | ReflowPhase::Aborted(_) | ReflowPhase::Idle
        ) && matches!(
            gesture,
            Gesture::ShortChord | Gesture::HoldLeft | Gesture::TapLeft | Gesture::TapRight
        ) {
            self.reflow.reset_to_idle();
            self.screen = Screen::ReflowReady { profile };
            self.gestures.engage_release_gate();
            *sound = SoundCue::BackFall;
        }
    }

    fn on_repair_active_gesture(
        &mut self,
        preset: RepairPresetId,
        gesture: Gesture,
        sound: &mut SoundCue,
    ) {
        if matches!(
            self.repair.phase(),
            RepairPhase::Complete | RepairPhase::Idle
        ) && matches!(
            gesture,
            Gesture::ShortChord | Gesture::HoldLeft | Gesture::TapLeft | Gesture::TapRight
        ) {
            self.repair.stop();
            self.screen = Screen::RepairReady {
                preset,
                focus: RepairFocus::Temp,
            };
            self.gestures.engage_release_gate();
            *sound = SoundCue::BackFall;
        }
    }

    fn on_home_gesture(&mut self, selected: HomeTile, gesture: Gesture, sound: &mut SoundCue) {
        match gesture {
            Gesture::TapLeft => {
                self.screen = Screen::Home {
                    selected: selected.prev(),
                };
                *sound = SoundCue::KeyTap;
            }
            Gesture::TapRight => {
                self.screen = Screen::Home {
                    selected: selected.next(),
                };
                *sound = SoundCue::KeyTap;
            }
            Gesture::HoldLeftLong => {
                self.screen = Screen::Sleep;
                self.gestures.engage_release_gate();
                *sound = SoundCue::BackFall;
            }
            Gesture::ShortChord | Gesture::HoldRight => {
                self.screen = match selected {
                    HomeTile::Heat => {
                        self.curve.reset(1_000);
                        Screen::Heat { active: false }
                    }
                    HomeTile::Reflow => Screen::ReflowSelect {
                        selected: self.persisted.config.active_profile,
                    },
                    HomeTile::Repair => Screen::RepairGrid {
                        selected: RepairPresetId::Debonding,
                    },
                    HomeTile::Config => Screen::Settings {
                        selected: 0,
                        scroll_top: 0,
                        editing: false,
                    },
                };
                self.gestures.engage_release_gate();
                *sound = SoundCue::ConfirmRise;
            }
            _ => {}
        }
    }

    fn on_heat_gesture(
        &mut self,
        active: bool,
        gesture: Gesture,
        plate_raw_deci_c: i16,
        sound: &mut SoundCue,
        action: &mut AppAction,
    ) {
        let step = self.persisted.config.temp_step.deci_c();
        match gesture {
            Gesture::TapLeft | Gesture::RepeatLeft => {
                let next = (self.persisted.config.heat_target_deci_c - step).clamp(400, 3_500);
                if next != self.persisted.config.heat_target_deci_c {
                    self.persisted.config.heat_target_deci_c = next;
                    self.nv_dirty = true;
                    *sound = SoundCue::KeyTap;
                }
            }
            Gesture::TapRight | Gesture::RepeatRight => {
                let next = (self.persisted.config.heat_target_deci_c + step).clamp(400, 3_500);
                if next != self.persisted.config.heat_target_deci_c {
                    self.persisted.config.heat_target_deci_c = next;
                    self.nv_dirty = true;
                    *sound = SoundCue::KeyTap;
                }
            }
            Gesture::ShortChord if !active => {
                self.persisted.config.heat_view = match self.persisted.config.heat_view {
                    HeatView::Normal => HeatView::Curve,
                    HeatView::Curve => HeatView::Normal,
                };
                self.nv_dirty = true;
                *sound = SoundCue::KeyTap;
            }
            Gesture::HoldLeft if !active => {
                self.screen = Screen::Home {
                    selected: HomeTile::Heat,
                };
                if self.nv_dirty {
                    self.nv_dirty = false;
                    *action = AppAction::SaveNv;
                }
                self.gestures.engage_release_gate();
                *sound = SoundCue::BackFall;
            }
            Gesture::ArmComplete if !active => {
                if self.safety.check_can_arm() == ArmCheckResult::Allowed {
                    self.pid.reset(plate_raw_deci_c);
                    self.heat_elapsed_ms = 0;
                    self.screen = Screen::Heat { active: true };
                    *sound = SoundCue::ConfirmRise;
                } else {
                    self.set_toast(ToastKind::StartInhibited, 2_000);
                    *sound = SoundCue::BackFall;
                }
            }
            _ => {}
        }
    }

    fn on_reflow_select_gesture(
        &mut self,
        selected: ProfileId,
        gesture: Gesture,
        sound: &mut SoundCue,
    ) {
        let all = [
            ProfileId::Sac305,
            ProfileId::Sn63Pb37,
            ProfileId::Sn42Bi58,
            ProfileId::Custom,
        ];
        let idx = all.iter().position(|&p| p == selected).unwrap_or(0);
        match gesture {
            Gesture::TapLeft => {
                let next = all[(idx + 3) % 4];
                self.persisted.config.active_profile = next;
                self.nv_dirty = true;
                self.screen = Screen::ReflowSelect { selected: next };
                *sound = SoundCue::KeyTap;
            }
            Gesture::TapRight => {
                let next = all[(idx + 1) % 4];
                self.persisted.config.active_profile = next;
                self.nv_dirty = true;
                self.screen = Screen::ReflowSelect { selected: next };
                *sound = SoundCue::KeyTap;
            }
            Gesture::ShortChord | Gesture::HoldRight => {
                self.screen = Screen::ReflowReady { profile: selected };
                self.gestures.engage_release_gate();
                *sound = SoundCue::ConfirmRise;
            }
            Gesture::HoldLeft => {
                self.screen = Screen::Home {
                    selected: HomeTile::Reflow,
                };
                self.gestures.engage_release_gate();
                *sound = SoundCue::BackFall;
            }
            _ => {}
        }
    }

    fn on_reflow_ready_gesture(
        &mut self,
        profile: ProfileId,
        gesture: Gesture,
        plate_raw_deci_c: i16,
        p_cap_w: f32,
        sound: &mut SoundCue,
    ) {
        match gesture {
            Gesture::HoldLeft => {
                self.screen = Screen::ReflowSelect { selected: profile };
                self.gestures.engage_release_gate();
                *sound = SoundCue::BackFall;
            }
            Gesture::ShortChord if profile == ProfileId::Custom => {
                self.screen = Screen::ReflowCustom {
                    field_idx: 0,
                    editing: false,
                };
                self.gestures.engage_release_gate();
                *sound = SoundCue::KeyTap;
            }
            Gesture::ArmComplete => {
                let prof = ReflowProfile::for_id(profile, self.persisted.custom_profile);
                if self.safety.check_can_arm() != ArmCheckResult::Allowed {
                    self.set_toast(ToastKind::StartInhibited, 2_000);
                    *sound = SoundCue::BackFall;
                    return;
                }
                match self.reflow.start(prof, plate_raw_deci_c, p_cap_w) {
                    Ok(()) => {
                        self.pid.reset(plate_raw_deci_c);
                        self.curve.reset(2_000);
                        self.reflow_cooldown_ms = 0;
                        self.screen = Screen::ReflowActive { profile };
                        *sound = SoundCue::ConfirmRise;
                    }
                    Err(rep) => {
                        #[expect(
                            clippy::cast_possible_truncation,
                            reason = "deficit clamped to 1..=200 W"
                        )]
                        let deficit_w = rep.deficit_w.clamp(1.0, 200.0) as u16;
                        self.set_toast(ToastKind::PowerLow { deficit_w }, 2_500);
                        *sound = SoundCue::BackFall;
                    }
                }
            }
            _ => {}
        }
    }

    fn on_reflow_custom_gesture(
        &mut self,
        field_idx: u8,
        editing: bool,
        gesture: Gesture,
        sound: &mut SoundCue,
        action: &mut AppAction,
    ) {
        match gesture {
            Gesture::TapLeft | Gesture::RepeatLeft => {
                if editing {
                    adjust_custom_field(&mut self.persisted.custom_profile, field_idx, -1);
                    self.nv_dirty = true;
                } else {
                    let next = if field_idx == 0 {
                        CUSTOM_FIELD_COUNT - 1
                    } else {
                        field_idx - 1
                    };
                    self.screen = Screen::ReflowCustom {
                        field_idx: next,
                        editing: false,
                    };
                }
                *sound = SoundCue::KeyTap;
            }
            Gesture::TapRight | Gesture::RepeatRight => {
                if editing {
                    adjust_custom_field(&mut self.persisted.custom_profile, field_idx, 1);
                    self.nv_dirty = true;
                } else {
                    self.screen = Screen::ReflowCustom {
                        field_idx: (field_idx + 1) % CUSTOM_FIELD_COUNT,
                        editing: false,
                    };
                }
                *sound = SoundCue::KeyTap;
            }
            Gesture::ShortChord => {
                if editing {
                    self.persisted.custom_profile = self.persisted.custom_profile.validated(30);
                }
                self.screen = Screen::ReflowCustom {
                    field_idx,
                    editing: !editing,
                };
                *sound = SoundCue::KeyTap;
            }
            Gesture::HoldLeft if !editing => {
                self.persisted.custom_profile = self.persisted.custom_profile.validated(30);
                if self.nv_dirty {
                    self.nv_dirty = false;
                    *action = AppAction::SaveNv;
                    self.set_toast(ToastKind::Saved, 1_500);
                }
                self.screen = Screen::ReflowReady {
                    profile: ProfileId::Custom,
                };
                self.gestures.engage_release_gate();
                *sound = SoundCue::BackFall;
            }
            _ => {}
        }
    }

    fn on_repair_grid_gesture(
        &mut self,
        selected: RepairPresetId,
        gesture: Gesture,
        sound: &mut SoundCue,
    ) {
        let idx = selected.index();
        match gesture {
            Gesture::TapLeft => {
                self.screen = Screen::RepairGrid {
                    selected: RepairPresetId::ALL[(idx + 3) % 4],
                };
                *sound = SoundCue::KeyTap;
            }
            Gesture::TapRight => {
                self.screen = Screen::RepairGrid {
                    selected: RepairPresetId::ALL[(idx + 1) % 4],
                };
                *sound = SoundCue::KeyTap;
            }
            Gesture::ShortChord | Gesture::HoldRight => {
                self.screen = Screen::RepairReady {
                    preset: selected,
                    focus: RepairFocus::Temp,
                };
                self.gestures.engage_release_gate();
                *sound = SoundCue::ConfirmRise;
            }
            Gesture::HoldLeft => {
                self.screen = Screen::Home {
                    selected: HomeTile::Repair,
                };
                self.gestures.engage_release_gate();
                *sound = SoundCue::BackFall;
            }
            _ => {}
        }
    }

    fn on_repair_ready_gesture(
        &mut self,
        preset: RepairPresetId,
        focus: RepairFocus,
        gesture: Gesture,
        plate_raw_deci_c: i16,
        sound: &mut SoundCue,
        action: &mut AppAction,
    ) {
        let slot = &mut self.persisted.repair_presets[preset.index()];
        match gesture {
            Gesture::TapLeft | Gesture::RepeatLeft => {
                match focus {
                    RepairFocus::Temp => {
                        slot.target_deci_c = (slot.target_deci_c - 50).clamp(500, 3_000);
                    }
                    RepairFocus::Time => {
                        slot.duration_s = slot.duration_s.saturating_sub(30).clamp(30, 1_800);
                    }
                }
                self.nv_dirty = true;
                *sound = SoundCue::KeyTap;
            }
            Gesture::TapRight | Gesture::RepeatRight => {
                match focus {
                    RepairFocus::Temp => {
                        slot.target_deci_c = (slot.target_deci_c + 50).clamp(500, 3_000);
                    }
                    RepairFocus::Time => {
                        slot.duration_s = slot.duration_s.saturating_add(30).clamp(30, 1_800);
                    }
                }
                self.nv_dirty = true;
                *sound = SoundCue::KeyTap;
            }
            Gesture::ShortChord => {
                let next_focus = match focus {
                    RepairFocus::Temp => RepairFocus::Time,
                    RepairFocus::Time => RepairFocus::Temp,
                };
                self.screen = Screen::RepairReady {
                    preset,
                    focus: next_focus,
                };
                *sound = SoundCue::KeyTap;
            }
            Gesture::HoldLeft => {
                if self.nv_dirty {
                    self.nv_dirty = false;
                    *action = AppAction::SaveNv;
                }
                self.screen = Screen::RepairGrid { selected: preset };
                self.gestures.engage_release_gate();
                *sound = SoundCue::BackFall;
            }
            Gesture::ArmComplete => {
                let cfg = *slot;
                if self.safety.check_can_arm() == ArmCheckResult::Allowed {
                    self.repair.start(cfg, plate_raw_deci_c);
                    self.pid.reset(plate_raw_deci_c);
                    self.last_repair_remaining_s = cfg.duration_s;
                    self.screen = Screen::RepairActive { preset };
                    *sound = SoundCue::ConfirmRise;
                } else {
                    self.set_toast(ToastKind::StartInhibited, 2_000);
                    *sound = SoundCue::BackFall;
                }
            }
            _ => {}
        }
    }

    #[expect(clippy::too_many_arguments, reason = "internal screen gesture handler")]
    fn on_settings_gesture(
        &mut self,
        selected: u8,
        mut scroll_top: u8,
        editing: bool,
        gesture: Gesture,
        plate_raw_deci_c: i16,
        sound: &mut SoundCue,
        action: &mut AppAction,
    ) {
        match gesture {
            Gesture::TapLeft | Gesture::RepeatLeft => {
                if editing {
                    self.adjust_setting(selected, -1);
                    self.nv_dirty = true;
                } else {
                    let next = if selected == 0 {
                        SETTINGS_COUNT - 1
                    } else {
                        selected - 1
                    };
                    scroll_top = adjust_scroll(next, scroll_top);
                    self.screen = Screen::Settings {
                        selected: next,
                        scroll_top,
                        editing: false,
                    };
                }
                *sound = SoundCue::KeyTap;
            }
            Gesture::TapRight | Gesture::RepeatRight => {
                if editing {
                    self.adjust_setting(selected, 1);
                    self.nv_dirty = true;
                } else {
                    let next = (selected + 1) % SETTINGS_COUNT;
                    scroll_top = adjust_scroll(next, scroll_top);
                    self.screen = Screen::Settings {
                        selected: next,
                        scroll_top,
                        editing: false,
                    };
                }
                *sound = SoundCue::KeyTap;
            }
            Gesture::ShortChord | Gesture::HoldRight => {
                match selected {
                    // 10 = FW Upgrade (DFU)
                    10 => {
                        if plate_raw_deci_c >= 500 {
                            self.set_toast(ToastKind::CoolForDfu, 2_500);
                            *sound = SoundCue::BackFall;
                        } else {
                            *action = AppAction::EnterDfu;
                            *sound = SoundCue::ConfirmRise;
                        }
                    }
                    // 11 = Factory Reset
                    11 => {
                        let persistent_fault = self.persisted.fault;
                        self.persisted = PersistedState {
                            fault: persistent_fault,
                            ..PersistedState::default()
                        };
                        self.nv_dirty = false;
                        self.set_toast(ToastKind::FactoryReset, 2_000);
                        *action = AppAction::FactoryResetNv;
                        *sound = SoundCue::ConfirmRise;
                    }
                    // 12 = System Info
                    12 => {
                        self.screen = Screen::SystemInfo;
                        self.gestures.engage_release_gate();
                        *sound = SoundCue::ConfirmRise;
                    }
                    _ => {
                        self.screen = Screen::Settings {
                            selected,
                            scroll_top,
                            editing: !editing,
                        };
                        *sound = SoundCue::KeyTap;
                    }
                }
            }
            Gesture::HoldLeft if !editing => {
                self.persisted = self.persisted.validated();
                if self.nv_dirty {
                    self.nv_dirty = false;
                    *action = AppAction::SaveNv;
                    self.set_toast(ToastKind::Saved, 1_500);
                }
                self.screen = Screen::Home {
                    selected: HomeTile::Config,
                };
                self.gestures.engage_release_gate();
                *sound = SoundCue::BackFall;
            }
            _ => {}
        }
    }

    fn adjust_setting(&mut self, idx: u8, dir: i8) {
        let cfg = &mut self.persisted.config;
        match idx {
            // 0: Temp Unit
            0 => {
                cfg.temp_unit = match cfg.temp_unit {
                    TempUnit::Celsius => TempUnit::Fahrenheit,
                    TempUnit::Fahrenheit => TempUnit::Celsius,
                };
            }
            // 1: Temp Step (1 / 5 / 10)
            1 => {
                cfg.temp_step = match (cfg.temp_step, dir > 0) {
                    (TempStep::One, true) | (TempStep::Ten, false) => TempStep::Five,
                    (TempStep::Five, true) | (TempStep::One, false) => TempStep::Ten,
                    (TempStep::Ten, true) | (TempStep::Five, false) => TempStep::One,
                };
            }
            // 2: Heat Timeout (0=Off, 1..=60 min)
            2 => {
                let mins = i16::try_from(cfg.max_heat_time_s / 60).unwrap_or(15);
                let next = (mins + i16::from(dir)).clamp(0, 60);
                cfg.max_heat_time_s = next.cast_unsigned() * 60;
            }
            // 3: Max Power (adjusts DC cap when on DC, PD cap otherwise; 20..=200 W step 10)
            3 => {
                let field = if self.last_supply_mode == SupplyMode::DcBarrel {
                    &mut cfg.max_power_dc_w
                } else {
                    &mut cfg.max_power_pd_w
                };
                let next = (i32::from(*field) + i32::from(dir) * 10).clamp(20, 200);
                *field = u16::try_from(next).unwrap_or(140);
            }
            // 4: Min Voltage (9.0..=24.0 V step 0.5 V)
            4 => {
                let next =
                    (i32::from(cfg.min_voltage_mv) + i32::from(dir) * 500).clamp(9_000, 24_000);
                cfg.min_voltage_mv = u16::try_from(next).unwrap_or(15_000);
            }
            // 5: Temp Offset (-25.0..=+25.0 °C step 0.5 °C)
            5 => {
                cfg.temp_offset_deci_c =
                    (cfg.temp_offset_deci_c + i16::from(dir) * 5).clamp(-250, 250);
            }
            // 6: Backlight (10..=100% step 10%)
            6 => {
                let next = (i16::from(cfg.brightness_pct) + i16::from(dir) * 10).clamp(10, 100);
                cfg.brightness_pct = u8::try_from(next).unwrap_or(80);
            }
            // 7: Buzzer Vol (Off / Quiet / Medium / Loud)
            7 => {
                let v = (i8::try_from(cfg.buzzer_level as u8).unwrap_or(2) + dir).clamp(0, 3);
                cfg.buzzer_level = BuzzerLevel::from_u8(v.cast_unsigned());
            }
            // 8: Sleep Timer (0=Off, 1..=30 min)
            8 => {
                let next = (i16::from(cfg.sleep_min) + i16::from(dir)).clamp(0, 30);
                cfg.sleep_min = u8::try_from(next).unwrap_or(5);
            }
            // 9: Bluetooth (OFF / RO TELEM)
            9 => {
                cfg.bt_mode = match cfg.bt_mode {
                    BtMode::Off => BtMode::ReadOnly,
                    BtMode::ReadOnly => BtMode::Off,
                };
            }
            _ => {}
        }
    }

    fn step_control_25hz(
        &mut self,
        inp: AppTickInput,
        budget: PowerBudget,
        dt_ms: u16,
        sound: &mut SoundCue,
    ) {
        let mut active_target: Option<(i16, f32)> = None;

        match self.screen {
            Screen::Heat { active: true } => {
                self.heat_elapsed_ms = self.heat_elapsed_ms.saturating_add(u32::from(dt_ms));
                active_target = Some((self.persisted.config.heat_target_deci_c, 0.0));
            }
            Screen::ReflowActive { .. } => {
                let prev_phase = self.reflow.phase();
                let step = self.reflow.step(
                    inp.plate_raw_deci_c,
                    self.last_power_w,
                    budget.p_cap_w,
                    dt_ms,
                );
                self.last_reflow_elapsed_s = step.elapsed_s;
                self.last_reflow_plate_tal_s = step.plate_tal_s;
                self.last_reflow_joint_tal_s = step.est_joint_tal_s;

                if step.phase == ReflowPhase::Cooldown {
                    self.reflow_cooldown_ms =
                        self.reflow_cooldown_ms.saturating_add(u32::from(dt_ms));
                } else if step.phase == ReflowPhase::Complete && prev_phase != ReflowPhase::Complete
                {
                    *sound = SoundCue::CompleteFanfare;
                } else if matches!(step.phase, ReflowPhase::Aborted(_))
                    && !matches!(prev_phase, ReflowPhase::Aborted(_))
                {
                    *sound = SoundCue::BackFall;
                }

                if step.heater_active {
                    active_target = Some((step.target_deci_c, step.sp_rate_c_per_s));
                }
            }
            Screen::RepairActive { .. } => {
                let step = self.repair.step(inp.plate_raw_deci_c, dt_ms);
                self.last_repair_remaining_s = step.remaining_s;
                match step.event {
                    RepairEvent::None => {}
                    RepairEvent::HoldStarted => *sound = SoundCue::ConfirmRise,
                    RepairEvent::TenSecondsLeft => *sound = SoundCue::TenSecondsLeft,
                    RepairEvent::TimerFinished => {
                        *sound = SoundCue::CompleteFanfare;
                    }
                }
                if step.heater_active {
                    active_target = Some((step.target_deci_c, step.sp_rate_c_per_s));
                }
            }
            _ => {}
        }

        if let Some((target_deci_c, sp_rate)) = active_target
            && self.last_safety.latched_faults.is_empty()
            && self.last_safety.active_faults.is_empty()
        {
            self.last_target_deci_c = target_deci_c;
            self.last_sp_rate = sp_rate;
            let pid_out = self.pid.update(PidInput {
                plate_deci_c: inp.plate_raw_deci_c,
                target_deci_c,
                sp_rate_c_per_s: sp_rate,
                raw_dt_ms: dt_ms,
                budget,
                vin_mv: inp.vin_mv,
                curr_ma: inp.curr_ma,
            });
            self.last_duty_permille = pid_out.duty_permille;
            self.last_power_w = pid_out.power_w;
            self.last_power_limited = pid_out.power_limited;
        } else {
            self.last_duty_permille = 0;
            self.last_power_w = 0.0;
            self.last_power_limited = false;
            self.last_target_deci_c = 0;
            self.last_sp_rate = 0.0;
        }
    }

    fn build_heat_demand(&self) -> HeatDemand {
        match self.screen {
            Screen::Heat { active: true } => {
                #[expect(clippy::cast_possible_truncation, reason = "clamped <= u16::MAX")]
                let elapsed_s = (self.heat_elapsed_ms / 1_000).min(u32::from(u16::MAX)) as u16;
                HeatDemand::Active {
                    target_deci_c: self.persisted.config.heat_target_deci_c,
                    duty_permille: self.last_duty_permille,
                    elapsed_s,
                    timeout_s: self.persisted.config.max_heat_time_s,
                    power_limited: self.last_power_limited,
                }
            }
            Screen::ReflowActive { .. }
                if matches!(
                    self.reflow.phase(),
                    ReflowPhase::Preheat
                        | ReflowPhase::Soak
                        | ReflowPhase::ReflowRamp
                        | ReflowPhase::PeakDwell
                ) =>
            {
                let nom_s = self.reflow.profile().soak_duration_s
                    + self.reflow.profile().peak_dwell_s
                    + 300;
                HeatDemand::Active {
                    target_deci_c: self.last_target_deci_c,
                    duty_permille: self.last_duty_permille,
                    elapsed_s: self.last_reflow_elapsed_s,
                    timeout_s: nom_s + 180,
                    power_limited: self.last_power_limited,
                }
            }
            Screen::RepairActive { preset }
                if matches!(
                    self.repair.phase(),
                    RepairPhase::Ramping | RepairPhase::Holding
                ) =>
            {
                let dur = self.persisted.repair_presets[preset.index()].duration_s;
                HeatDemand::Active {
                    target_deci_c: self.last_target_deci_c,
                    duty_permille: self.last_duty_permille,
                    elapsed_s: 0,
                    timeout_s: dur.saturating_add(600),
                    power_limited: self.last_power_limited,
                }
            }
            _ => HeatDemand::Off,
        }
    }

    fn current_fan_mode(&self, allow_heater: bool) -> FanMode {
        if let Screen::ReflowActive { .. } = self.screen
            && self.reflow.phase() == ReflowPhase::Cooldown
        {
            return FanMode::ReflowCooldown {
                liquidus_deci_c: self.reflow.profile().liquidus_deci_c,
                elapsed_ms: self.reflow_cooldown_ms,
            };
        }

        if allow_heater {
            let step_down_target = match self.screen {
                Screen::Heat { active: true } => Some(self.persisted.config.heat_target_deci_c),
                Screen::RepairActive { .. } => Some(self.last_target_deci_c),
                _ => None,
            };
            FanMode::ActiveHeating {
                step_down_target_deci_c: step_down_target,
            }
        } else {
            FanMode::Standby
        }
    }

    fn current_stop_mode(&self, allow_heater: bool) -> StopMode {
        if !allow_heater {
            return StopMode::Disabled;
        }
        match self.screen {
            Screen::Heat { active: true } => StopMode::ChordOnly,
            Screen::ReflowActive { .. } | Screen::RepairActive { .. } => StopMode::AnyButton,
            _ => StopMode::Disabled,
        }
    }

    fn compute_led(
        &self,
        safety: SafetyOutput,
        allow_heater: bool,
        plate_raw_deci_c: i16,
    ) -> LedPattern {
        if !safety.latched_faults.is_empty() {
            return LedPattern::FaultStrobeRed;
        }
        if self.last_dfu_pct > 0 {
            return LedPattern::DfuMagenta;
        }
        if self.last_arm_pct > 0 {
            return LedPattern::ArmingRamp(self.last_arm_pct);
        }
        if allow_heater {
            let near_target = (plate_raw_deci_c - self.last_target_deci_c).abs() <= 30;
            if near_target || self.reflow.phase() == ReflowPhase::Soak {
                return LedPattern::AtTargetAmber;
            }
            return LedPattern::HeatingBreath;
        }
        if plate_raw_deci_c >= 500 {
            return LedPattern::HotPlatePulse;
        }
        if safety.active_faults.contains(FaultFlags::UNDERVOLTAGE) {
            return LedPattern::UndervoltageYellow;
        }
        LedPattern::CoolIdleTeal
    }

    fn set_toast(&mut self, kind: ToastKind, duration_ms: u16) {
        self.toast = Some(kind);
        self.toast_rem_ms = duration_ms;
    }
}

const fn adjust_scroll(selected: u8, scroll_top: u8) -> u8 {
    if selected < scroll_top {
        selected
    } else if selected >= scroll_top + 5 {
        selected - 4
    } else {
        scroll_top
    }
}

fn adjust_custom_field(p: &mut ReflowProfile, field_idx: u8, dir: i8) {
    let d = i16::from(dir);
    match field_idx {
        0 => p.liquidus_deci_c = (p.liquidus_deci_c + d * 10).clamp(1_000, 2_600),
        1 => p.preheat_end_deci_c = (p.preheat_end_deci_c + d * 50).clamp(600, 2_000),
        2 => {
            p.preheat_rate_deci_c_s =
                u16::try_from((i32::from(p.preheat_rate_deci_c_s) + i32::from(dir)).clamp(5, 30))
                    .unwrap_or(20);
        }
        3 => p.soak_end_deci_c = (p.soak_end_deci_c + d * 50).clamp(800, 2_400),
        4 => {
            p.soak_duration_s =
                u16::try_from((i32::from(p.soak_duration_s) + i32::from(dir) * 5).clamp(10, 180))
                    .unwrap_or(75);
        }
        5 => {
            p.reflow_rate_deci_c_s =
                u16::try_from((i32::from(p.reflow_rate_deci_c_s) + i32::from(dir)).clamp(5, 30))
                    .unwrap_or(20);
        }
        6 => p.peak_deci_c = (p.peak_deci_c + d * 10).clamp(1_200, 3_000),
        7 => {
            p.peak_dwell_s =
                u16::try_from((i32::from(p.peak_dwell_s) + i32::from(dir) * 5).clamp(5, 60))
                    .unwrap_or(20);
        }
        8 => {
            p.tal_max_s =
                u16::try_from((i32::from(p.tal_max_s) + i32::from(dir) * 5).clamp(30, 180))
                    .unwrap_or(115);
        }
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn idle_tick(vin_mv: u16, plate_raw_deci_c: i16, buttons: ButtonLevels) -> AppTickInput {
        AppTickInput {
            dt_ms: 20,
            buttons,
            isr_stop_latched: false,
            adc_ok: true,
            disarmed_pins_off_ok: true,
            plate_raw_deci_c,
            tc_mv: 100,
            ntc_raw: 2048,
            ntc_deci_c: Some(250),
            vin_mv,
            idle_vin_mv: vin_mv,
            curr_raw: 0,
            curr_ma: 0,
            fan_sense_mv: 0,
            supply_mode: if vin_mv >= 20_000 {
                SupplyMode::UsbPd {
                    max_current_ma: 5_000,
                }
            } else {
                SupplyMode::Unknown
            },
        }
    }

    fn settle_boot(app: &mut AppController, vin_mv: u16) {
        for _ in 0..10 {
            let _ = app.tick(idle_tick(vin_mv, 250, ButtonLevels::BOTH_UP));
        }
    }

    #[test]
    fn five_volt_usb_allows_full_navigation_and_blocks_heater_arming() {
        let mut app = AppController::new(PersistedState::default(), Some(250));
        settle_boot(&mut app, 5_100);

        // Open HEAT via Short L+R from HOME.
        let _ = app.tick(idle_tick(5_100, 250, ButtonLevels::BOTH_DOWN));
        let _ = app.tick(idle_tick(5_100, 250, ButtonLevels::BOTH_UP));
        assert_eq!(app.screen(), Screen::Heat { active: false });
        settle_boot(&mut app, 5_100);

        // Attempt 900 ms L+R arming on 5 V USB -> must be inhibited, heater stays OFF!
        for _ in 0..50 {
            let out = app.tick(idle_tick(5_100, 250, ButtonLevels::BOTH_DOWN));
            assert!(!out.allow_heater);
            assert_eq!(out.heater_duty_permille, 0);
        }
        assert_eq!(app.screen(), Screen::Heat { active: false });
        assert_eq!(app.ui_snapshot().toast, Some(ToastKind::StartInhibited));
    }

    #[test]
    fn settings_navigation_edit_and_auto_save_on_exit() {
        let mut app = AppController::new(PersistedState::default(), Some(250));
        settle_boot(&mut app, 5_100);

        // Move HOME selection left once (Heat -> Config), open Settings.
        let _ = app.tick(idle_tick(
            5_100,
            250,
            ButtonLevels {
                left: true,
                right: false,
            },
        ));
        let _ = app.tick(idle_tick(5_100, 250, ButtonLevels::BOTH_UP));
        assert_eq!(
            app.screen(),
            Screen::Home {
                selected: HomeTile::Config
            }
        );
        let _ = app.tick(idle_tick(5_100, 250, ButtonLevels::BOTH_DOWN));
        let _ = app.tick(idle_tick(5_100, 250, ButtonLevels::BOTH_UP));
        assert!(matches!(app.screen(), Screen::Settings { selected: 0, .. }));
        settle_boot(&mut app, 5_100);

        // Toggle Temp Unit (row 0): Short L+R to edit, Tap R to toggle, Short L+R to confirm.
        let _ = app.tick(idle_tick(5_100, 250, ButtonLevels::BOTH_DOWN));
        let _ = app.tick(idle_tick(5_100, 250, ButtonLevels::BOTH_UP));
        let _ = app.tick(idle_tick(
            5_100,
            250,
            ButtonLevels {
                left: false,
                right: true,
            },
        ));
        let _ = app.tick(idle_tick(5_100, 250, ButtonLevels::BOTH_UP));
        assert_eq!(app.persisted().config.temp_unit, TempUnit::Fahrenheit);
        let _ = app.tick(idle_tick(5_100, 250, ButtonLevels::BOTH_DOWN));
        let _ = app.tick(idle_tick(5_100, 250, ButtonLevels::BOTH_UP));

        // Hold L 450 ms -> exits Settings to HOME and emits AppAction::SaveNv!
        let mut saved = false;
        for _ in 0..25 {
            let out = app.tick(idle_tick(
                5_100,
                250,
                ButtonLevels {
                    left: true,
                    right: false,
                },
            ));
            if out.action == AppAction::SaveNv {
                saved = true;
            }
        }
        assert!(
            saved,
            "exiting modified Settings must emit AppAction::SaveNv"
        );
        assert_eq!(
            app.screen(),
            Screen::Home {
                selected: HomeTile::Config
            }
        );
    }

    #[test]
    fn isr_stop_immediately_disarms_active_heat() {
        let mut app = AppController::new(PersistedState::default(), Some(250));
        settle_boot(&mut app, 28_000);

        // Open HEAT and hold L+R 900 ms to arm on 28 V PD.
        let _ = app.tick(idle_tick(28_000, 250, ButtonLevels::BOTH_DOWN));
        let _ = app.tick(idle_tick(28_000, 250, ButtonLevels::BOTH_UP));
        settle_boot(&mut app, 28_000);

        for _ in 0..48 {
            let _ = app.tick(idle_tick(28_000, 250, ButtonLevels::BOTH_DOWN));
        }
        assert_eq!(app.screen(), Screen::Heat { active: true });

        // Run one active heating tick -> heater allowed & duty > 0.
        let out = app.tick(idle_tick(28_000, 250, ButtonLevels::BOTH_UP));
        assert!(out.allow_heater);
        assert!(out.heater_duty_permille > 0);
        assert_eq!(out.stop_mode, StopMode::ChordOnly);

        // ISR latches STOP -> immediate disarm & zero PWM!
        let mut stop_inp = idle_tick(28_000, 250, ButtonLevels::BOTH_DOWN);
        stop_inp.isr_stop_latched = true;
        let out = app.tick(stop_inp);
        assert!(!out.allow_heater);
        assert_eq!(out.heater_duty_permille, 0);
        assert_eq!(app.screen(), Screen::Heat { active: false });
    }

    #[test]
    fn display_filter_suppresses_one_lsb_chatter() {
        let mut app = AppController::new(PersistedState::default(), Some(216));
        for i in 0..250 {
            let mut inp = idle_tick(5_110, 292 + (i % 2), ButtonLevels::BOTH_UP);
            inp.ntc_deci_c = Some(216 + (i % 2));
            let _ = app.tick(inp);
            let snap = app.ui_snapshot();
            assert_eq!(
                snap.plate_display_deci_c, 292,
                "1-LSB plate chatter must not toggle tenths digit (iter {i})"
            );
            assert_eq!(
                snap.ntc_deci_c,
                Some(216),
                "1-LSB NTC chatter must not toggle CASE tenths digit (iter {i})"
            );
        }
    }

    #[test]
    fn display_filter_tracks_real_ramp_and_clears_lost_ntc() {
        let mut app = AppController::new(PersistedState::default(), Some(250));
        // Initial boot reading snaps immediately (no slow startup ramp from 0).
        let _ = app.tick(idle_tick(28_000, 1_200, ButtonLevels::BOTH_UP));
        assert_eq!(app.ui_snapshot().plate_display_deci_c, 1_200);

        // Ramp +2.0 C/s (0.4 deci-C per 20 ms tick) for 10 s to 140.0 C, then hold for 2 s.
        for i in 1..=500i16 {
            let temp = 1_200 + (i * 2) / 5;
            let _ = app.tick(idle_tick(28_000, temp, ButtonLevels::BOTH_UP));
        }
        for _ in 0..100 {
            let _ = app.tick(idle_tick(28_000, 1_400, ButtonLevels::BOTH_UP));
        }
        let settled = app.ui_snapshot().plate_display_deci_c;
        assert!(
            (1_399..=1_401).contains(&settled),
            "expected honest settled temp ~140.0 C, got {settled}"
        );

        // Lost NTC must immediately propagate as None (never hidden by filter).
        let mut lost = idle_tick(28_000, 1_400, ButtonLevels::BOTH_UP);
        lost.ntc_deci_c = None;
        let _ = app.tick(lost);
        assert_eq!(app.ui_snapshot().ntc_deci_c, None);
    }
}
