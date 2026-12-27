//! Functional safety supervisor, 12-bit fault interlocks, and thermal runaway monitor.
//!
//! Implements Section 4 of `docs/design-v1.md` as pure, deterministic `no_std` logic
//! with zero MMIO dependencies so every fault path can be exhaustively verified on host.
//!
//! Safety invariants:
//! - Every temperature limit uses **raw un-offset** `plate_raw_deci_c` (ignoring user `Temp Offset`).
//! - Every boot verifies off-state `ADC1 CH2` heater current before arming is ever permitted.
//! - Latched faults keep `should_feed_wdt = true` so hardware WDT resets hung firmware only,
//!   never wiping fault screens or fan cooling.
//! - Critical faults (`HEATER_SHORT`, `ADC_OR_GATE_FAULT`) are flagged persistent for NV flash.

use crate::config::PersistentFault;

/// `u16` bitmask of safety fault flags matching `docs/design-v1.md` Section 4.2.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FaultFlags(u16);

impl FaultFlags {
    /// Empty fault set (no faults).
    pub const NONE: Self = Self(0);
    /// Bit 0: Heating timeout expired or reflow exceeded `nominal + 180 s`.
    pub const HEATING_TIMEOUT: Self = Self(1 << 0);
    /// Bit 1: Heater short circuit (pre-heat or runtime saturated shunt). Persistent.
    pub const HEATER_SHORT: Self = Self(1 << 1);
    /// Bit 2: Heater open circuit (pre-heat or runtime zero current under load).
    pub const HEATER_OPEN: Self = Self(1 << 2);
    /// Bit 3: Cooling fan stalled/unplugged (`ADC CH4 < 111 mV` when `Vin >= min_v`).
    pub const FAN_FAULT: Self = Self(1 << 3);
    /// Bit 4: Case NTC out of valid range (`< 259` or `> 3847`), invalidating CJC.
    pub const NTC_FAULT: Self = Self(1 << 4);
    /// Bit 5: Supply voltage below configured `min_voltage_mv` (naturally locks out 5 V USB).
    pub const UNDERVOLTAGE: Self = Self(1 << 5);
    /// Bit 6: Case NTC temperature `>= 50.0 °C`.
    pub const CASE_OVERTEMP: Self = Self(1 << 6);
    /// Bit 7: Plate overtemperature (`> 365.0 °C` or armed relative `> target + 25.0 °C`).
    pub const PLATE_OVERTEMP: Self = Self(1 << 7);
    /// Bit 8: Open/short/glitched plate thermocouple.
    pub const THERMOCOUPLE_FAULT: Self = Self(1 << 8);
    /// Bit 9: Energy-normalized thermal runaway, active overshoot, or off-state creep.
    pub const THERMAL_RUNAWAY: Self = Self(1 << 9);
    /// Bit 10: ADC timeout, disarmed pin mismatch, or off-state heater current (welded FET). Persistent.
    pub const ADC_OR_GATE_FAULT: Self = Self(1 << 10);
    /// Bit 11: Input supply overvoltage (`> 33.5 V`).
    pub const OVERVOLTAGE: Self = Self(1 << 11);

    /// Fault bits that must be persisted across power-unplug cycles in NV flash.
    pub const PERSISTENT_MASK: Self = Self(Self::HEATER_SHORT.0 | Self::ADC_OR_GATE_FAULT.0);

    /// Creates a [`FaultFlags`] from raw bitmask bits (masking reserved upper bits).
    #[must_use]
    pub const fn from_bits(bits: u16) -> Self {
        Self(bits & 0x0FFF)
    }

    /// Returns the raw `u16` bitmask.
    #[must_use]
    pub const fn bits(self) -> u16 {
        self.0
    }

    /// Returns `true` if no fault bits are set.
    #[must_use]
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    /// Returns `true` if all bits in `other` are present in `self`.
    #[must_use]
    pub const fn contains(self, other: Self) -> bool {
        (self.0 & other.0) == other.0
    }

    /// Returns the bitwise union of `self` and `other`.
    #[must_use]
    pub const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }

    /// Returns `self` with all bits in `other` cleared.
    #[must_use]
    pub const fn difference(self, other: Self) -> Self {
        Self(self.0 & !other.0)
    }

    /// Returns only the persistent subset of flags (`HEATER_SHORT | ADC_OR_GATE_FAULT`).
    #[must_use]
    pub const fn persistent_only(self) -> Self {
        Self(self.0 & Self::PERSISTENT_MASK.0)
    }

    /// Inserts all bits from `other` into `self`.
    pub fn insert(&mut self, other: Self) {
        self.0 |= other.0;
    }

    /// Removes all bits in `other` from `self`.
    pub fn remove(&mut self, other: Self) {
        self.0 &= !other.0;
    }
}

/// Top-level safety supervisor state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SupervisorState {
    /// Startup safe-off verification (`100 ms` of valid ADC + off-state `CH2` + pin readback).
    BootSafeOff,
    /// Disarmed and healthy; ready for user arming request.
    Idle,
    /// Disarmed due to an auto-clearing environmental inhibit (`Undervoltage`, `CaseOvertemp`, idle `NtcFault`).
    Inhibited,
    /// Armed and actively regulating heater power.
    Heating,
    /// Disarmed after heating; actively cooling until safe-touch `< 50 °C`.
    Cooldown,
    /// Disarmed due to a latched fault; requires explicit user acknowledgement once safe.
    FaultLatched,
}

/// Whether heating is currently commanded by the active application mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HeatDemand {
    /// Heater disarmed / OFF.
    Off,
    /// Heater actively regulating toward `target_deci_c`.
    Active {
        /// Current setpoint temperature (`0.1 °C`, un-offset plate target).
        target_deci_c: i16,
        /// Commanded PWM duty in permille (`0..=1000`).
        duty_permille: u16,
        /// Active heating elapsed seconds.
        elapsed_s: u16,
        /// Configured heating timeout in seconds (`0` = disabled).
        timeout_s: u16,
        /// `true` if PID is saturated at the supply power cap (`P_cap`).
        power_limited: bool,
    },
}

/// Sensor and hardware feedback snapshot fed into [`SafetySupervisor::step`] every ~20 ms.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SafetyInput {
    /// Elapsed milliseconds since previous step (`1..=500`).
    pub dt_ms: u16,
    /// `true` if `ADC1` conversion completed without timeout.
    pub adc_ok: bool,
    /// `true` if physical readback of `(PA6, PB8, PC15)` equals `(High, High, Low)` while disarmed.
    pub disarmed_pins_off_ok: bool,
    /// Raw un-offset plate temperature (`0.1 °C`) from thermocouple LUT + CJC.
    pub plate_raw_deci_c: i16,
    /// Thermocouple amplifier voltage (`mV`).
    pub tc_mv: u16,
    /// Raw 12-bit case NTC ADC count (`0..=4095`).
    pub ntc_raw: u16,
    /// Converted case NTC temperature (`0.1 °C`), `None` if out of bounds.
    pub ntc_deci_c: Option<i16>,
    /// Input supply voltage (`mV`).
    pub vin_mv: u16,
    /// Raw 12-bit heater current sense ADC count (`CH2`).
    pub curr_raw: u16,
    /// Converted heater current (`mA`).
    pub curr_ma: u16,
    /// Commanded cooling fan duty (`0..=100%`).
    pub fan_cmd_pct: u8,
    /// Fan sense voltage (`ADC CH4`, `mV`).
    pub fan_sense_mv: u16,
    /// Current heater demand from the mode controller.
    pub demand: HeatDemand,
}

/// Safety parameters derived from [`crate::config::UserConfig`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SafetyConfig {
    /// Undervoltage cutoff (`mV`, default `15_000`).
    pub min_voltage_mv: u16,
    /// Off-state heater current ADC threshold (`CH2` raw, provisional default `150` ≈ 400 mA).
    pub off_current_raw_limit: u16,
}

impl Default for SafetyConfig {
    fn default() -> Self {
        Self {
            min_voltage_mv: 15_000,
            off_current_raw_limit: 150,
        }
    }
}

/// Heater output authorization emitted by [`SafetySupervisor`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HeaterPermit {
    /// Heater must stay statically OFF (`PA6=H`, `PB8=H`, `PC15=L`).
    Disarmed,
    /// Heater may apply PID-regulated power.
    Allowed,
}

/// Cooling fan override emitted by [`SafetySupervisor`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FanOverride {
    /// Normal fan policy applies.
    Normal,
    /// Critical thermal or sensor fault requires `100%` cooling fan immediately.
    ForceFull,
}

/// Hardware watchdog action emitted by [`SafetySupervisor`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WdtAction {
    /// Feed `M4_WDT` (always emitted during healthy and `FaultLatched` loops per Section 4.3).
    Feed,
}

/// Decision output emitted every safety tick.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SafetyOutput {
    /// Current supervisor state.
    pub state: SupervisorState,
    /// Heater energization permit (`Allowed` only when `Heating` and zero faults).
    pub heater_permit: HeaterPermit,
    /// Cooling fan override for critical thermal/sensor faults.
    pub fan_override: FanOverride,
    /// `true` if the plate is `>= 50.0 °C` (hot-start / burn warning).
    pub hot_plate_warning: bool,
    /// `true` if supply power stalled below target for `>= 45 s` (non-fault abort for Reflow / banner for Heat).
    pub power_stalled: bool,
    /// Currently active (live) fault conditions.
    pub active_faults: FaultFlags,
    /// Latched faults requiring user acknowledgement.
    pub latched_faults: FaultFlags,
    /// Persistent fault record to write to NV flash when changed.
    pub persistent_record: PersistentFault,
    /// Watchdog action (always [`WdtAction::Feed`] during normal & `FaultLatched` execution).
    pub wdt: WdtAction,
}

impl SafetyOutput {
    /// Returns `true` when heater energization is permitted.
    #[must_use]
    pub const fn allow_heater(self) -> bool {
        matches!(self.heater_permit, HeaterPermit::Allowed)
    }

    /// Returns `true` when cooling fan must be forced to `100%`.
    #[must_use]
    pub const fn force_fan_full(self) -> bool {
        matches!(self.fan_override, FanOverride::ForceFull)
    }
}

/// Outcome of a pre-arm eligibility check before entering `Heating`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ArmCheckResult {
    /// All pre-conditions passed; caller may proceed to pre-heat open/short check and arm.
    Allowed,
    /// Arming refused because of active/latched faults or incomplete boot verification.
    Refused(FaultFlags),
}

// Physical plant loss model fitted to HP20 manual (Section 2.1):
// P_loss(T) = 1.5 * [0.14*(T - 25) + 2.6e-10*((T+273.15)^4 - 298.15^4)]
// P_loss_hi(T) = 1.25 * P_loss(T)
const LOSS_MODEL_SCALE: f32 = 1.5;
const RUNAWAY_LOSS_MARGIN: f32 = 1.25;
const K_CONV_W_PER_K: f32 = 0.14;
const K_RAD_W_PER_K4: f32 = 2.6e-10;
const T_AMB_C: f32 = 25.0;
const T_AMB_K: f32 = 298.15;

const PLATE_HARD_LIMIT_DECI_C: i16 = 3_650; // 365.0 C
const PLATE_ACK_CLEAR_DECI_C: i16 = 3_400; // 340.0 C
const HOT_PLATE_DECI_C: i16 = 500; // 50.0 C
const CASE_TRIP_DECI_C: i16 = 500; // 50.0 C
const CASE_CLEAR_DECI_C: i16 = 450; // 45.0 C
const OVERVOLTAGE_TRIP_MV: u16 = 33_500; // 33.5 V
const OVERVOLTAGE_CLEAR_MV: u16 = 32_500; // 32.5 V
const NTC_RAW_MIN: u16 = 259; // 0x0103
const NTC_RAW_MAX: u16 = 3_847; // 0x0F07
const TC_OPEN_MV: u16 = 2_950;
const FAN_STALL_MV: u16 = 111;
const RUNTIME_SHORT_RAW: u16 = 4_060;
const RUNTIME_OPEN_RAW: u16 = 60;

/// Stateful safety supervisor implementing all `docs/design-v1.md` Section 4 interlocks.
#[derive(Debug, Clone)]
pub struct SafetySupervisor {
    state: SupervisorState,
    active_faults: FaultFlags,
    latched_faults: FaultFlags,
    persistent_record: PersistentFault,

    // Boot & off-state current verification
    boot_clean_ms: u32,
    off_current_clean_ms: u32,
    off_current_fault_ms: u32,
    adc_timeout_ms: u32,

    // Voltage & thermal debounce timers (ms)
    uv_ms: u32,
    uv_clear_ms: u32,
    ov_ms: u32,
    ntc_fault_ms: u32,
    ntc_clear_ms: u32,
    case_hot_ms: u32,
    case_clear_ms: u32,
    fan_spin_ms: u32,
    fan_fault_ms: u32,
    short_ms: u32,
    open_ms: u32,

    // Plate overtemp (absolute & armed/suspended relative)
    plate_hard_ms: u32,
    rel_overtemp_armed: bool,
    rel_overtemp_suspended: bool,
    suspended_min_deci_c: i16,
    suspended_rise_ms: u32,
    rel_overtemp_ms: u32,
    prev_target_deci_c: Option<i16>,

    // Thermocouple glitch & drop
    tc_open_ms: u32,
    tc_glitch_ms: u32,
    prev_plate_deci_c: Option<i16>,
    drop_ref_deci_c: i16,
    drop_window_ms: u32,
    filtered_dt_ds: f32,

    // Thermal runaway (energy-normalized + active overshoot + off-state creep)
    runaway_ref_deci_c: i16,
    runaway_energy_j: f32,
    active_overshoot_ms: u32,
    heater_off_ms: u32,
    off_creep_ref_deci_c: Option<i16>,
    off_creep_ms: u32,

    // Non-fault weak-supply stall tracker
    stall_ref_deci_c: i16,
    stall_ms: u32,
    power_stalled: bool,
}

impl SafetySupervisor {
    /// Creates a new supervisor starting in [`SupervisorState::BootSafeOff`].
    ///
    /// If `persisted_fault` has non-zero `fault_bits` (recovered from NV flash / `SRAM_RET`),
    /// it is immediately latched into `latched_faults` and blocks arming until cleared.
    #[must_use]
    pub fn new(persisted_fault: PersistentFault) -> Self {
        let latched = FaultFlags::from_bits(persisted_fault.fault_bits);
        Self {
            state: SupervisorState::BootSafeOff,
            active_faults: FaultFlags::NONE,
            latched_faults: latched,
            persistent_record: persisted_fault,
            boot_clean_ms: 0,
            off_current_clean_ms: 0,
            off_current_fault_ms: 0,
            adc_timeout_ms: 0,
            uv_ms: 0,
            uv_clear_ms: 0,
            ov_ms: 0,
            ntc_fault_ms: 0,
            ntc_clear_ms: 0,
            case_hot_ms: 0,
            case_clear_ms: 0,
            fan_spin_ms: 0,
            fan_fault_ms: 0,
            short_ms: 0,
            open_ms: 0,
            plate_hard_ms: 0,
            rel_overtemp_armed: false,
            rel_overtemp_suspended: false,
            suspended_min_deci_c: 0,
            suspended_rise_ms: 0,
            rel_overtemp_ms: 0,
            prev_target_deci_c: None,
            tc_open_ms: 0,
            tc_glitch_ms: 0,
            prev_plate_deci_c: None,
            drop_ref_deci_c: 0,
            drop_window_ms: 0,
            filtered_dt_ds: 0.0,
            runaway_ref_deci_c: 0,
            runaway_energy_j: 0.0,
            active_overshoot_ms: 0,
            heater_off_ms: 0,
            off_creep_ref_deci_c: None,
            off_creep_ms: 0,
            stall_ref_deci_c: 0,
            stall_ms: 0,
            power_stalled: false,
        }
    }

    /// Returns whether heating may legally be armed right now.
    #[must_use]
    pub fn check_can_arm(&self) -> ArmCheckResult {
        if self.state == SupervisorState::BootSafeOff {
            return ArmCheckResult::Refused(FaultFlags::ADC_OR_GATE_FAULT);
        }
        let blocking = self.active_faults.union(self.latched_faults);
        if blocking.is_empty()
            && matches!(
                self.state,
                SupervisorState::Idle | SupervisorState::Cooldown
            )
        {
            ArmCheckResult::Allowed
        } else {
            ArmCheckResult::Refused(blocking)
        }
    }

    /// Latches a fault discovered by the pre-heat open/short check (`HEATER_SHORT` or `HEATER_OPEN`).
    pub fn record_preheat_fault(&mut self, fault: FaultFlags, input: &SafetyInput) {
        self.latch_fault(fault, input);
        self.state = SupervisorState::FaultLatched;
    }

    /// Attempts to acknowledge and clear latched faults on user action.
    ///
    /// Rules (Section 4.2 & 4.3):
    /// - `PLATE_OVERTEMP` clears only once `plate_raw_deci_c <= 340.0 °C`.
    /// - `OVERVOLTAGE` clears only once `vin_mv <= 32.5 V`.
    /// - Persistent faults (`HEATER_SHORT`, `ADC_OR_GATE_FAULT`) clear only after
    ///   `>= 200 ms` of passing off-state `CH2` current check with all pins OFF.
    /// - Returns `true` if all latched faults are now cleared.
    pub fn acknowledge_faults(&mut self, input: &SafetyInput) -> bool {
        if self.latched_faults.is_empty() {
            return true;
        }
        let mut remaining = FaultFlags::NONE;

        if self.latched_faults.contains(FaultFlags::PLATE_OVERTEMP)
            && (input.plate_raw_deci_c > PLATE_ACK_CLEAR_DECI_C
                || self.active_faults.contains(FaultFlags::PLATE_OVERTEMP))
        {
            remaining.insert(FaultFlags::PLATE_OVERTEMP);
        }
        if self.latched_faults.contains(FaultFlags::OVERVOLTAGE)
            && (input.vin_mv > OVERVOLTAGE_CLEAR_MV
                || self.active_faults.contains(FaultFlags::OVERVOLTAGE))
        {
            remaining.insert(FaultFlags::OVERVOLTAGE);
        }
        let persistent_latched = self.latched_faults.persistent_only();
        if !persistent_latched.is_empty() {
            let off_check_passed =
                input.adc_ok && input.disarmed_pins_off_ok && self.off_current_clean_ms >= 200;
            if !off_check_passed {
                remaining.insert(persistent_latched);
            }
        }
        // Any other fault still actively triggered cannot be dismissed yet.
        let still_active = self.latched_faults.0 & self.active_faults.0;
        remaining.insert(FaultFlags::from_bits(still_active));

        self.latched_faults = remaining;
        if remaining.persistent_only().is_empty() {
            self.persistent_record = PersistentFault::default();
        } else {
            self.persistent_record.fault_bits = remaining.persistent_only().bits();
        }
        if self.latched_faults.is_empty() && self.state == SupervisorState::FaultLatched {
            self.state = if self.active_faults.is_empty() {
                SupervisorState::Idle
            } else {
                SupervisorState::Inhibited
            };
        }
        self.latched_faults.is_empty()
    }

    /// Evaluates all safety interlocks for one loop tick (`dt_ms`, nominally `20 ms`).
    pub fn step(&mut self, input: &SafetyInput, cfg: SafetyConfig) -> SafetyOutput {
        let step_ms = input.dt_ms.clamp(1, 500);
        let dt_ms = u32::from(step_ms);
        let heating_requested = matches!(input.demand, HeatDemand::Active { .. });

        self.check_adc_and_pins(input, cfg, dt_ms, heating_requested);
        if input.adc_ok {
            self.check_voltage(input, cfg, dt_ms, heating_requested);
            self.check_ntc_and_case(input, dt_ms, heating_requested);
            self.check_fan(input, cfg, dt_ms);
            self.check_thermocouple(input, step_ms, heating_requested);
            self.check_plate_and_runaway(input, step_ms);
            self.check_runtime_current_and_timeout(input, dt_ms);
        }

        // State arbitration
        if !self.latched_faults.is_empty() {
            self.state = SupervisorState::FaultLatched;
        } else if self.state == SupervisorState::BootSafeOff {
            if input.adc_ok
                && input.disarmed_pins_off_ok
                && input.curr_raw < cfg.off_current_raw_limit
            {
                self.boot_clean_ms = self.boot_clean_ms.saturating_add(dt_ms);
                if self.boot_clean_ms >= 100 {
                    self.state = if self.active_faults.is_empty() {
                        SupervisorState::Idle
                    } else {
                        SupervisorState::Inhibited
                    };
                }
            } else {
                self.boot_clean_ms = 0;
            }
        } else if !self.active_faults.is_empty() {
            self.state = SupervisorState::Inhibited;
        } else if heating_requested {
            self.state = SupervisorState::Heating;
        } else if input.plate_raw_deci_c >= HOT_PLATE_DECI_C {
            self.state = SupervisorState::Cooldown;
        } else {
            self.state = SupervisorState::Idle;
        }

        let heater_permit = if self.state == SupervisorState::Heating
            && self.active_faults.is_empty()
            && self.latched_faults.is_empty()
        {
            HeaterPermit::Allowed
        } else {
            HeaterPermit::Disarmed
        };

        let hot_plate_warning = input.adc_ok && input.plate_raw_deci_c >= HOT_PLATE_DECI_C;

        let force_fan_mask = FaultFlags::CASE_OVERTEMP
            .union(FaultFlags::NTC_FAULT)
            .union(FaultFlags::PLATE_OVERTEMP)
            .union(FaultFlags::THERMOCOUPLE_FAULT)
            .union(FaultFlags::THERMAL_RUNAWAY)
            .union(FaultFlags::ADC_OR_GATE_FAULT)
            .union(FaultFlags::FAN_FAULT);
        let all_faults = self.active_faults.union(self.latched_faults);
        let fan_override = if (all_faults.bits() & force_fan_mask.bits()) != 0
            || (self.latched_faults.contains(FaultFlags::HEATER_SHORT) && hot_plate_warning)
        {
            FanOverride::ForceFull
        } else {
            FanOverride::Normal
        };

        SafetyOutput {
            state: self.state,
            heater_permit,
            fan_override,
            hot_plate_warning,
            power_stalled: self.power_stalled,
            active_faults: self.active_faults,
            latched_faults: self.latched_faults,
            persistent_record: self.persistent_record,
            wdt: WdtAction::Feed,
        }
    }

    fn latch_fault(&mut self, fault: FaultFlags, input: &SafetyInput) {
        self.latched_faults.insert(fault);
        let pers = self.latched_faults.persistent_only();
        if !pers.is_empty() {
            self.persistent_record = PersistentFault {
                fault_bits: pers.bits(),
                plate_deci_c: input.plate_raw_deci_c,
                curr_raw: input.curr_raw,
                vin_mv: input.vin_mv,
            };
        }
    }

    fn check_adc_and_pins(
        &mut self,
        input: &SafetyInput,
        cfg: SafetyConfig,
        dt_ms: u32,
        heating_requested: bool,
    ) {
        if input.adc_ok {
            self.adc_timeout_ms = 0;
        } else {
            self.adc_timeout_ms = self.adc_timeout_ms.saturating_add(dt_ms);
            if self.adc_timeout_ms >= 40 {
                self.active_faults.insert(FaultFlags::ADC_OR_GATE_FAULT);
                self.latch_fault(FaultFlags::ADC_OR_GATE_FAULT, input);
            }
        }

        let disarmed_now = !heating_requested || self.state != SupervisorState::Heating;
        if disarmed_now && !input.disarmed_pins_off_ok {
            self.active_faults.insert(FaultFlags::ADC_OR_GATE_FAULT);
            self.latch_fault(FaultFlags::ADC_OR_GATE_FAULT, input);
        }

        // Off-state current check (welded MOSFET detection) runs whenever duty == 0 / disarmed.
        let duty_zero = match input.demand {
            HeatDemand::Off => true,
            HeatDemand::Active { duty_permille, .. } => duty_permille == 0,
        };
        if input.adc_ok && (disarmed_now || duty_zero) {
            if input.curr_raw >= cfg.off_current_raw_limit {
                self.off_current_clean_ms = 0;
                self.off_current_fault_ms = self.off_current_fault_ms.saturating_add(dt_ms);
                if self.off_current_fault_ms >= 500 {
                    self.active_faults.insert(FaultFlags::ADC_OR_GATE_FAULT);
                    self.latch_fault(FaultFlags::ADC_OR_GATE_FAULT, input);
                }
            } else {
                self.off_current_fault_ms = 0;
                self.off_current_clean_ms = self.off_current_clean_ms.saturating_add(dt_ms);
                if input.disarmed_pins_off_ok {
                    self.active_faults.remove(FaultFlags::ADC_OR_GATE_FAULT);
                }
            }
        } else {
            self.off_current_fault_ms = 0;
            self.off_current_clean_ms = 0;
        }
    }

    fn check_voltage(
        &mut self,
        input: &SafetyInput,
        cfg: SafetyConfig,
        dt_ms: u32,
        heating_requested: bool,
    ) {
        // Undervoltage: 200 ms normal, 60 ms fast drop (>500 mV below min).
        if input.vin_mv < cfg.min_voltage_mv {
            self.uv_clear_ms = 0;
            self.uv_ms = self.uv_ms.saturating_add(dt_ms);
            let fast_drop = input.vin_mv < cfg.min_voltage_mv.saturating_sub(500);
            let trip_ms = if fast_drop { 60 } else { 200 };
            if self.uv_ms >= trip_ms {
                self.active_faults.insert(FaultFlags::UNDERVOLTAGE);
                if heating_requested || self.state == SupervisorState::Heating {
                    self.latch_fault(FaultFlags::UNDERVOLTAGE, input);
                }
            }
        } else if input.vin_mv >= cfg.min_voltage_mv.saturating_add(500) {
            self.uv_ms = 0;
            self.uv_clear_ms = self.uv_clear_ms.saturating_add(dt_ms);
            if self.uv_clear_ms >= 1_000 {
                self.active_faults.remove(FaultFlags::UNDERVOLTAGE);
            }
        } else {
            self.uv_ms = 0;
            self.uv_clear_ms = 0;
        }

        // Overvoltage: > 33.5 V for 60 ms -> latched until <= 32.5 V + ack.
        if input.vin_mv > OVERVOLTAGE_TRIP_MV {
            self.ov_ms = self.ov_ms.saturating_add(dt_ms);
            if self.ov_ms >= 60 {
                self.active_faults.insert(FaultFlags::OVERVOLTAGE);
                self.latch_fault(FaultFlags::OVERVOLTAGE, input);
            }
        } else {
            self.ov_ms = 0;
            if input.vin_mv <= OVERVOLTAGE_CLEAR_MV {
                self.active_faults.remove(FaultFlags::OVERVOLTAGE);
            }
        }
    }

    fn check_ntc_and_case(&mut self, input: &SafetyInput, dt_ms: u32, heating_requested: bool) {
        let ntc_bad = input.ntc_raw < NTC_RAW_MIN
            || input.ntc_raw > NTC_RAW_MAX
            || input.ntc_deci_c.is_none();
        if ntc_bad {
            self.ntc_clear_ms = 0;
            self.ntc_fault_ms = self.ntc_fault_ms.saturating_add(dt_ms);
            if self.ntc_fault_ms >= 100 {
                self.active_faults.insert(FaultFlags::NTC_FAULT);
                if heating_requested || self.state == SupervisorState::Heating {
                    self.latch_fault(FaultFlags::NTC_FAULT, input);
                }
            }
        } else {
            self.ntc_fault_ms = 0;
            self.ntc_clear_ms = self.ntc_clear_ms.saturating_add(dt_ms);
            if self.ntc_clear_ms >= 1_000 {
                self.active_faults.remove(FaultFlags::NTC_FAULT);
            }
        }

        if let Some(ntc_d_c) = input.ntc_deci_c {
            if ntc_d_c >= CASE_TRIP_DECI_C {
                self.case_clear_ms = 0;
                self.case_hot_ms = self.case_hot_ms.saturating_add(dt_ms);
                if self.case_hot_ms >= 200 {
                    self.active_faults.insert(FaultFlags::CASE_OVERTEMP);
                }
            } else if ntc_d_c <= CASE_CLEAR_DECI_C {
                self.case_hot_ms = 0;
                self.case_clear_ms = self.case_clear_ms.saturating_add(dt_ms);
                if self.case_clear_ms >= 2_000 {
                    self.active_faults.remove(FaultFlags::CASE_OVERTEMP);
                }
            } else {
                self.case_hot_ms = 0;
                self.case_clear_ms = 0;
            }
        }
    }

    fn check_fan(&mut self, input: &SafetyInput, cfg: SafetyConfig, dt_ms: u32) {
        // Gate behind `vin >= min_v` so 5 V USB bench testing (88 mV @ 100%) never false-trips.
        if input.vin_mv >= cfg.min_voltage_mv && input.fan_cmd_pct >= 50 {
            self.fan_spin_ms = self.fan_spin_ms.saturating_add(dt_ms);
            if self.fan_spin_ms > 3_000 {
                if input.fan_sense_mv < FAN_STALL_MV {
                    self.fan_fault_ms = self.fan_fault_ms.saturating_add(dt_ms);
                    if self.fan_fault_ms >= 1_000 {
                        self.active_faults.insert(FaultFlags::FAN_FAULT);
                        self.latch_fault(FaultFlags::FAN_FAULT, input);
                    }
                } else {
                    self.fan_fault_ms = 0;
                    self.active_faults.remove(FaultFlags::FAN_FAULT);
                }
            }
        } else {
            self.fan_spin_ms = 0;
            self.fan_fault_ms = 0;
        }
    }

    fn check_thermocouple(&mut self, input: &SafetyInput, step_ms: u16, heating_requested: bool) {
        let dt_ms = u32::from(step_ms);
        if input.tc_mv >= TC_OPEN_MV {
            self.tc_open_ms = self.tc_open_ms.saturating_add(dt_ms);
            if self.tc_open_ms >= 60 {
                self.active_faults.insert(FaultFlags::THERMOCOUPLE_FAULT);
                self.latch_fault(FaultFlags::THERMOCOUPLE_FAULT, input);
            }
        } else {
            self.tc_open_ms = 0;
            self.active_faults.remove(FaultFlags::THERMOCOUPLE_FAULT);
        }

        if let Some(prev) = self.prev_plate_deci_c {
            let delta = i32::from(input.plate_raw_deci_c) - i32::from(prev);
            let elapsed_s = f32::from(step_ms) / 1_000.0;
            let delta_c = (f32::from(input.plate_raw_deci_c) - f32::from(prev)) / 10.0;
            let inst_rate = delta_c / elapsed_s;
            self.filtered_dt_ds = 0.85 * self.filtered_dt_ds + 0.15 * inst_rate;

            // Step glitch: |ΔT| > 12.0 C per 40 ms scaled to dt_ms.
            let max_step_deci = (120 * i32::from(step_ms.max(40))) / 40;
            if delta.abs() > max_step_deci {
                self.tc_glitch_ms = self.tc_glitch_ms.saturating_add(dt_ms);
                if self.tc_glitch_ms >= 200 {
                    self.active_faults.insert(FaultFlags::THERMOCOUPLE_FAULT);
                    self.latch_fault(FaultFlags::THERMOCOUPLE_FAULT, input);
                }
            } else {
                self.tc_glitch_ms = 0;
            }
        } else {
            self.drop_ref_deci_c = input.plate_raw_deci_c;
        }
        self.prev_plate_deci_c = Some(input.plate_raw_deci_c);

        // Sudden >15 C drop within 1 s while duty > 10%.
        let high_duty = matches!(
            input.demand,
            HeatDemand::Active { duty_permille, .. } if duty_permille > 100
        );
        if heating_requested && high_duty {
            self.drop_window_ms = self.drop_window_ms.saturating_add(dt_ms);
            if input.plate_raw_deci_c > self.drop_ref_deci_c {
                self.drop_ref_deci_c = input.plate_raw_deci_c;
                self.drop_window_ms = 0;
            } else if self.drop_ref_deci_c - input.plate_raw_deci_c > 150 {
                self.active_faults.insert(FaultFlags::THERMOCOUPLE_FAULT);
                self.latch_fault(FaultFlags::THERMOCOUPLE_FAULT, input);
            } else if self.drop_window_ms >= 1_000 {
                self.drop_ref_deci_c = input.plate_raw_deci_c;
                self.drop_window_ms = 0;
            }
        } else {
            self.drop_ref_deci_c = input.plate_raw_deci_c;
            self.drop_window_ms = 0;
        }
    }

    fn check_plate_and_runaway(&mut self, input: &SafetyInput, step_ms: u16) {
        let dt_ms = u32::from(step_ms);
        let plate = input.plate_raw_deci_c;

        // 1. Unconditional absolute overtemperature (> 365.0 C for 60 ms).
        if plate > PLATE_HARD_LIMIT_DECI_C {
            self.plate_hard_ms = self.plate_hard_ms.saturating_add(dt_ms);
            if self.plate_hard_ms >= 60 {
                self.active_faults.insert(FaultFlags::PLATE_OVERTEMP);
                self.latch_fault(FaultFlags::PLATE_OVERTEMP, input);
            }
        } else {
            self.plate_hard_ms = 0;
            if plate <= PLATE_ACK_CLEAR_DECI_C {
                self.active_faults.remove(FaultFlags::PLATE_OVERTEMP);
            }
        }

        let HeatDemand::Active {
            target_deci_c,
            power_limited,
            ..
        } = input.demand
        else {
            self.check_off_state_creep(input, dt_ms);
            return;
        };

        self.heater_off_ms = 0;
        self.off_creep_ref_deci_c = None;
        self.off_creep_ms = 0;

        self.check_relative_plate_overtemp(input, target_deci_c, dt_ms);
        self.check_energy_runaway_and_stall(input, target_deci_c, power_limited, step_ms);
    }

    fn check_off_state_creep(&mut self, input: &SafetyInput, dt_ms: u32) {
        let plate = input.plate_raw_deci_c;
        self.prev_target_deci_c = None;
        self.rel_overtemp_armed = false;
        self.rel_overtemp_suspended = false;
        self.rel_overtemp_ms = 0;
        self.suspended_rise_ms = 0;
        self.runaway_energy_j = 0.0;
        self.runaway_ref_deci_c = plate;
        self.active_overshoot_ms = 0;
        self.stall_ms = 0;
        self.power_stalled = false;

        self.heater_off_ms = self.heater_off_ms.saturating_add(dt_ms);
        if self.heater_off_ms < 10_000 {
            self.off_creep_ref_deci_c = None;
            self.off_creep_ms = 0;
            return;
        }
        match self.off_creep_ref_deci_c {
            None => self.off_creep_ref_deci_c = Some(plate),
            Some(ref_t) => {
                if plate < ref_t {
                    self.off_creep_ref_deci_c = Some(plate);
                    self.off_creep_ms = 0;
                } else if plate > ref_t + 50 {
                    self.off_creep_ms = self.off_creep_ms.saturating_add(dt_ms);
                    if self.off_creep_ms >= 500 {
                        self.active_faults.insert(FaultFlags::THERMAL_RUNAWAY);
                        self.latch_fault(FaultFlags::THERMAL_RUNAWAY, input);
                    }
                } else {
                    self.off_creep_ms = 0;
                }
            }
        }
    }

    fn check_relative_plate_overtemp(
        &mut self,
        input: &SafetyInput,
        target_deci_c: i16,
        dt_ms: u32,
    ) {
        let plate = input.plate_raw_deci_c;
        if let Some(prev_tgt) = self.prev_target_deci_c {
            if target_deci_c < prev_tgt && plate > target_deci_c + 50 {
                self.rel_overtemp_suspended = true;
                self.suspended_min_deci_c = plate;
                self.suspended_rise_ms = 0;
                self.rel_overtemp_ms = 0;
            }
        } else {
            self.runaway_ref_deci_c = plate;
            self.runaway_energy_j = 0.0;
            self.stall_ref_deci_c = plate;
            self.stall_ms = 0;
        }
        self.prev_target_deci_c = Some(target_deci_c);

        if self.rel_overtemp_suspended {
            if plate <= target_deci_c + 50 {
                self.rel_overtemp_suspended = false;
                self.rel_overtemp_armed = true;
                self.suspended_rise_ms = 0;
            } else if plate < self.suspended_min_deci_c {
                self.suspended_min_deci_c = plate;
                self.suspended_rise_ms = 0;
            } else if plate > self.suspended_min_deci_c + 50 {
                // Stuck-on heater guard while cooling down from a lowered setpoint!
                self.suspended_rise_ms = self.suspended_rise_ms.saturating_add(dt_ms);
                if self.suspended_rise_ms >= 200 {
                    self.active_faults.insert(FaultFlags::PLATE_OVERTEMP);
                    self.latch_fault(FaultFlags::PLATE_OVERTEMP, input);
                }
            } else {
                self.suspended_rise_ms = 0;
            }
            return;
        }

        if !self.rel_overtemp_armed && plate >= target_deci_c - 30 {
            self.rel_overtemp_armed = true;
        }
        if self.rel_overtemp_armed && plate > target_deci_c + 250 {
            self.rel_overtemp_ms = self.rel_overtemp_ms.saturating_add(dt_ms);
            if self.rel_overtemp_ms >= 5_000 {
                self.active_faults.insert(FaultFlags::PLATE_OVERTEMP);
                self.latch_fault(FaultFlags::PLATE_OVERTEMP, input);
            }
        } else {
            self.rel_overtemp_ms = 0;
        }
    }

    fn check_energy_runaway_and_stall(
        &mut self,
        input: &SafetyInput,
        target_deci_c: i16,
        power_limited: bool,
        step_ms: u16,
    ) {
        let dt_ms = u32::from(step_ms);
        let plate = input.plate_raw_deci_c;
        let err_deci = i32::from(target_deci_c) - i32::from(plate);

        // Energy-normalized ThermalRunaway monitor (Section 4.5 [Δ]: active when target - plate > 3.0 C).
        if err_deci > 30 {
            if plate >= self.runaway_ref_deci_c + 20 {
                self.runaway_ref_deci_c = plate;
                self.runaway_energy_j = 0.0;
            } else {
                let p_meas =
                    (f32::from(input.vin_mv) / 1_000.0) * (f32::from(input.curr_ma) / 1_000.0);
                let p_loss_hi = RUNAWAY_LOSS_MARGIN * plant_loss_w(f32::from(plate) / 10.0);
                let p_net = p_meas - p_loss_hi;
                if p_net > 0.0 {
                    self.runaway_energy_j += p_net * (f32::from(step_ms) / 1_000.0);
                }
                let energy_limit_j = if self.runaway_ref_deci_c < 380 {
                    3_500.0
                } else {
                    1_200.0
                };
                if self.runaway_energy_j >= energy_limit_j {
                    self.active_faults.insert(FaultFlags::THERMAL_RUNAWAY);
                    self.latch_fault(FaultFlags::THERMAL_RUNAWAY, input);
                }
            }
        } else {
            self.runaway_ref_deci_c = plate;
            self.runaway_energy_j = 0.0;
        }

        // Active overshoot runaway: T > sp + 18 C AND rising > +0.2 C/s for 3 s.
        if plate > target_deci_c + 180 && self.filtered_dt_ds > 0.2 {
            self.active_overshoot_ms = self.active_overshoot_ms.saturating_add(dt_ms);
            if self.active_overshoot_ms >= 3_000 {
                self.active_faults.insert(FaultFlags::THERMAL_RUNAWAY);
                self.latch_fault(FaultFlags::THERMAL_RUNAWAY, input);
            }
        } else {
            self.active_overshoot_ms = 0;
        }

        // Non-fault weak-supply power stall tracker (45 s at cap without +2 C rise).
        if power_limited && err_deci > 150 {
            if plate >= self.stall_ref_deci_c + 20 {
                self.stall_ref_deci_c = plate;
                self.stall_ms = 0;
                self.power_stalled = false;
            } else {
                self.stall_ms = self.stall_ms.saturating_add(dt_ms);
                if self.stall_ms >= 45_000 {
                    self.power_stalled = true;
                }
            }
        } else {
            self.stall_ref_deci_c = plate;
            self.stall_ms = 0;
            self.power_stalled = false;
        }
    }

    fn check_runtime_current_and_timeout(&mut self, input: &SafetyInput, dt_ms: u32) {
        let HeatDemand::Active {
            duty_permille,
            elapsed_s,
            timeout_s,
            ..
        } = input.demand
        else {
            self.short_ms = 0;
            self.open_ms = 0;
            return;
        };

        if timeout_s > 0 && elapsed_s >= timeout_s {
            self.active_faults.insert(FaultFlags::HEATING_TIMEOUT);
            self.latch_fault(FaultFlags::HEATING_TIMEOUT, input);
        }

        if input.curr_raw >= RUNTIME_SHORT_RAW {
            self.short_ms = self.short_ms.saturating_add(dt_ms);
            if self.short_ms >= 100 {
                self.active_faults.insert(FaultFlags::HEATER_SHORT);
                self.latch_fault(FaultFlags::HEATER_SHORT, input);
            }
        } else {
            self.short_ms = 0;
        }

        if duty_permille >= 300 && input.curr_raw < RUNTIME_OPEN_RAW {
            self.open_ms = self.open_ms.saturating_add(dt_ms);
            if self.open_ms >= 2_000 {
                self.active_faults.insert(FaultFlags::HEATER_OPEN);
                self.latch_fault(FaultFlags::HEATER_OPEN, input);
            }
        } else {
            self.open_ms = 0;
        }
    }
}

/// Nominal steady-state plate thermal loss in Watts fitted to HP20 manual (`docs/design-v1.md` 2.1).
#[must_use]
pub fn plant_loss_w(temp_c: f32) -> f32 {
    let dt = (temp_c - T_AMB_C).max(0.0);
    let tk = (temp_c + 273.15).max(T_AMB_K);
    let tk2 = tk * tk;
    let tk4 = tk2 * tk2;
    let ta2 = T_AMB_K * T_AMB_K;
    let ta4 = ta2 * ta2;
    LOSS_MODEL_SCALE * (K_CONV_W_PER_K * dt + K_RAD_W_PER_K4 * (tk4 - ta4))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn healthy_idle_input() -> SafetyInput {
        SafetyInput {
            dt_ms: 20,
            adc_ok: true,
            disarmed_pins_off_ok: true,
            plate_raw_deci_c: 260,
            tc_mv: 5,
            ntc_raw: 2_048,
            ntc_deci_c: Some(250),
            vin_mv: 20_000,
            curr_raw: 0,
            curr_ma: 0,
            fan_cmd_pct: 0,
            fan_sense_mv: 10,
            demand: HeatDemand::Off,
        }
    }

    fn boot_to_idle(sup: &mut SafetySupervisor, cfg: SafetyConfig) {
        let inp = healthy_idle_input();
        for _ in 0..6 {
            sup.step(&inp, cfg);
        }
        assert_eq!(sup.check_can_arm(), ArmCheckResult::Allowed);
    }

    #[test]
    fn thirty_minute_hold_at_350c_never_false_trips() {
        let cfg = SafetyConfig::default();
        let mut sup = SafetySupervisor::new(PersistentFault::default());
        boot_to_idle(&mut sup, cfg);

        let mut inp = healthy_idle_input();
        inp.plate_raw_deci_c = 3_495;
        inp.tc_mv = 2_575;
        inp.curr_raw = 2_200;
        inp.curr_ma = 6_200;
        inp.demand = HeatDemand::Active {
            target_deci_c: 3_500,
            duty_permille: 620,
            elapsed_s: 0,
            timeout_s: 0,
            power_limited: false,
        };

        for tick in 0..90_000u32 {
            inp.plate_raw_deci_c = 3_498 + ((tick % 5) as i16);
            let out = sup.step(&inp, cfg);
            assert!(out.allow_heater(), "false trip at tick {tick}: {out:?}");
            assert!(out.latched_faults.is_empty());
        }
    }

    #[test]
    fn setpoint_drop_300_to_150_does_not_false_trip_when_cooling() {
        let cfg = SafetyConfig::default();
        let mut sup = SafetySupervisor::new(PersistentFault::default());
        boot_to_idle(&mut sup, cfg);

        let mut inp = healthy_idle_input();
        inp.plate_raw_deci_c = 3_000;
        inp.tc_mv = 2_160;
        inp.curr_raw = 1_800;
        inp.curr_ma = 4_850;
        inp.demand = HeatDemand::Active {
            target_deci_c: 3_000,
            duty_permille: 480,
            elapsed_s: 100,
            timeout_s: 900,
            power_limited: false,
        };
        assert!(sup.step(&inp, cfg).allow_heater());

        inp.curr_raw = 0;
        inp.curr_ma = 0;
        inp.demand = HeatDemand::Active {
            target_deci_c: 1_500,
            duty_permille: 0,
            elapsed_s: 105,
            timeout_s: 900,
            power_limited: false,
        };
        for tick in 0..500 {
            inp.plate_raw_deci_c = 3_000 - (tick / 10) as i16;
            let out = sup.step(&inp, cfg);
            assert!(
                out.latched_faults.is_empty(),
                "false trip during 300->150 cooldown at tick {tick}: {out:?}"
            );
        }
    }

    #[test]
    fn stuck_heater_after_setpoint_drop_latches_plate_overtemp() {
        let cfg = SafetyConfig::default();
        let mut sup = SafetySupervisor::new(PersistentFault::default());
        boot_to_idle(&mut sup, cfg);

        let mut inp = healthy_idle_input();
        inp.plate_raw_deci_c = 3_000;
        inp.tc_mv = 2_160;
        inp.curr_raw = 1_800;
        inp.curr_ma = 4_850;
        inp.demand = HeatDemand::Active {
            target_deci_c: 3_000,
            duty_permille: 480,
            elapsed_s: 100,
            timeout_s: 900,
            power_limited: false,
        };
        assert!(sup.step(&inp, cfg).allow_heater());

        inp.demand = HeatDemand::Active {
            target_deci_c: 1_500,
            duty_permille: 0,
            elapsed_s: 105,
            timeout_s: 900,
            power_limited: false,
        };
        sup.step(&inp, cfg);
        inp.plate_raw_deci_c = 3_060;
        let mut tripped = false;
        for _ in 0..20 {
            let out = sup.step(&inp, cfg);
            if out.latched_faults.contains(FaultFlags::PLATE_OVERTEMP) {
                tripped = true;
                break;
            }
        }
        assert!(
            tripped,
            "stuck heater after setpoint drop must latch PLATE_OVERTEMP"
        );
    }

    #[test]
    fn detached_tc_during_paced_reflow_ramp_trips_runaway() {
        let cfg = SafetyConfig::default();
        let mut sup = SafetySupervisor::new(PersistentFault::default());
        boot_to_idle(&mut sup, cfg);

        let mut inp = healthy_idle_input();
        inp.plate_raw_deci_c = 1_500;
        inp.tc_mv = 930;
        inp.vin_mv = 28_000;
        inp.curr_raw = 1_860;
        inp.curr_ma = 5_000;
        inp.demand = HeatDemand::Active {
            target_deci_c: 1_550,
            duty_permille: 700,
            elapsed_s: 60,
            timeout_s: 900,
            power_limited: false,
        };

        let mut tripped_at_ms = None;
        for tick in 0..1_000u32 {
            let out = sup.step(&inp, cfg);
            if out.latched_faults.contains(FaultFlags::THERMAL_RUNAWAY) {
                tripped_at_ms = Some(tick * 20);
                break;
            }
        }
        let ms = tripped_at_ms.expect("detached TC during 5 C paced ramp must trip runaway");
        assert!(ms <= 15_000, "runaway trip took too long: {ms} ms");
    }

    #[test]
    fn detached_tc_before_start_in_cold_deadzone_trips_at_3500j() {
        let cfg = SafetyConfig::default();
        let mut sup = SafetySupervisor::new(PersistentFault::default());
        boot_to_idle(&mut sup, cfg);

        let mut inp = healthy_idle_input();
        inp.plate_raw_deci_c = 250;
        inp.tc_mv = 0;
        inp.vin_mv = 28_000;
        inp.curr_raw = 1_860;
        inp.curr_ma = 5_000;
        inp.demand = HeatDemand::Active {
            target_deci_c: 1_500,
            duty_permille: 700,
            elapsed_s: 10,
            timeout_s: 900,
            power_limited: false,
        };

        let mut tripped_at_ms = None;
        for tick in 0..1_500u32 {
            let out = sup.step(&inp, cfg);
            if out.latched_faults.contains(FaultFlags::THERMAL_RUNAWAY) {
                tripped_at_ms = Some(tick * 20);
                break;
            }
        }
        let ms = tripped_at_ms.expect("cold-deadzone detached TC must trip runaway");
        assert!(
            (24_000..=27_000).contains(&ms),
            "expected ~25s, got {ms} ms"
        );
    }

    #[test]
    fn weak_supply_at_thermal_equilibrium_sets_power_stalled_not_runaway() {
        let cfg = SafetyConfig::default();
        let mut sup = SafetySupervisor::new(PersistentFault::default());
        boot_to_idle(&mut sup, cfg);

        let mut inp = healthy_idle_input();
        inp.plate_raw_deci_c = 2_120;
        inp.tc_mv = 1_420;
        inp.vin_mv = 20_000;
        inp.curr_raw = 1_080;
        inp.curr_ma = 2_900;
        inp.demand = HeatDemand::Active {
            target_deci_c: 2_520,
            duty_permille: 980,
            elapsed_s: 120,
            timeout_s: 900,
            power_limited: true,
        };

        let mut last = sup.step(&inp, cfg);
        for _ in 0..2_500 {
            last = sup.step(&inp, cfg);
            assert!(
                last.latched_faults.is_empty(),
                "weak supply equilibrium must not false-trip runaway: {last:?}"
            );
        }
        assert!(last.power_stalled, "expected power_stalled after 45 s");
    }

    #[test]
    fn welded_fet_persists_fault_and_keeps_feeding_wdt() {
        let cfg = SafetyConfig::default();
        let mut sup = SafetySupervisor::new(PersistentFault::default());
        boot_to_idle(&mut sup, cfg);

        let mut inp = healthy_idle_input();
        inp.curr_raw = 300;
        inp.curr_ma = 800;

        let mut out = sup.step(&inp, cfg);
        for _ in 0..30 {
            out = sup.step(&inp, cfg);
        }
        assert_eq!(out.state, SupervisorState::FaultLatched);
        assert!(!out.allow_heater());
        assert!(out.force_fan_full());
        assert_eq!(
            out.wdt,
            WdtAction::Feed,
            "K6: WDT must keep being fed in FaultLatched"
        );
        assert!(out.latched_faults.contains(FaultFlags::ADC_OR_GATE_FAULT));
        assert_eq!(
            out.persistent_record.fault_bits,
            FaultFlags::ADC_OR_GATE_FAULT.bits()
        );

        assert!(!sup.acknowledge_faults(&inp));

        let mut rebooted = SafetySupervisor::new(out.persistent_record);
        let clean = healthy_idle_input();
        for _ in 0..15 {
            let r_out = rebooted.step(&clean, cfg);
            assert_eq!(r_out.state, SupervisorState::FaultLatched);
            assert!(!r_out.allow_heater());
        }
        assert!(rebooted.acknowledge_faults(&clean));
    }

    #[test]
    fn five_volt_usb_locks_out_heating_without_false_fan_fault() {
        let cfg = SafetyConfig::default();
        let mut sup = SafetySupervisor::new(PersistentFault::default());
        let mut inp = healthy_idle_input();
        inp.vin_mv = 5_100;
        inp.fan_cmd_pct = 100;
        inp.fan_sense_mv = 88;

        let mut last = sup.step(&inp, cfg);
        for _ in 0..300 {
            last = sup.step(&inp, cfg);
        }
        assert_eq!(last.state, SupervisorState::Inhibited);
        assert!(last.active_faults.contains(FaultFlags::UNDERVOLTAGE));
        assert!(
            !last.latched_faults.contains(FaultFlags::FAN_FAULT),
            "5 V USB fan test must not false-trip FAN_FAULT"
        );
        assert!(matches!(sup.check_can_arm(), ArmCheckResult::Refused(_)));
    }

    #[test]
    fn hot_boot_triggers_hot_plate_warning_immediately() {
        let cfg = SafetyConfig::default();
        let mut sup = SafetySupervisor::new(PersistentFault::default());
        let mut inp = healthy_idle_input();
        inp.plate_raw_deci_c = 850;
        let out = sup.step(&inp, cfg);
        assert!(out.hot_plate_warning);
        assert!(!out.allow_heater());
    }
}
