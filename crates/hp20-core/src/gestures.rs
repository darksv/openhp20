//! 2-button gesture recognizer and 1 kHz ISR-safe emergency STOP detector.
//!
//! Implements Sections 4.4 and 7.1 of `docs/design-v1.md`:
//! - [`StopLatch`] + [`EmergencyStopDetector`]: runs inside the `1 kHz` `SysTick` ISR
//!   on debounced `PC13`/`PH2` levels, tracks per-button release since arming so the
//!   arming hold never false-triggers STOP, blocks arming if either button was never seen
//!   released (stuck button), and always bypasses `ReleaseGate`.
//! - [`GestureDetector`]: runs in the `50 Hz` (`20 ms`) loop with `<= 80 ms` chord skew,
//!   `50 ms` post-transition `ReleaseGate`, `400 ms` 3-tier numeric auto-repeat
//!   (`140 -> 70 -> 35 ms`), `900 ms` `L+R` arming progress, and `2500 ms` DFU hold
//!   blocked when `plate_raw_deci_c >= 500` (`50.0 °C`).

use core::sync::atomic::{AtomicBool, Ordering};

/// Maximum skew (`ms`) between `L` and `R` presses to merge into a chord.
pub const CHORD_SKEW_MS: u16 = 80;
/// Minimum both-released hold (`ms`) required by `ReleaseGate` after transitions/STOP/wake.
pub const RELEASE_GATE_MS: u16 = 50;
/// Maximum press duration (`ms`) that counts as a single-button tap on release.
pub const TAP_MAX_MS: u16 = 350;
/// Maximum chord duration (`ms`) that counts as a short `L+R` tap on release.
pub const SHORT_CHORD_MAX_MS: u16 = 300;
/// Single-button hold threshold (`ms`) in navigation screens (`Back`/`Enter`).
pub const NAV_HOLD_MS: u16 = 450;
/// Extended `L` hold threshold (`ms`) on `HOME` to enter `SLEEP`.
pub const SLEEP_HOLD_MS: u16 = 800;
/// Initial hold delay (`ms`) before numeric auto-repeat starts.
pub const REPEAT_DELAY_MS: u16 = 400;
/// Tier 1 auto-repeat period (`ms`, `0..1500 ms` of repeating).
pub const REPEAT_TIER1_MS: u16 = 140;
/// Tier 2 auto-repeat period (`ms`, `1500..3000 ms` of repeating).
pub const REPEAT_TIER2_MS: u16 = 70;
/// Tier 3 auto-repeat period (`ms`, `>= 3000 ms` of repeating).
pub const REPEAT_TIER3_MS: u16 = 35;
/// `L+R` hold threshold (`ms`) where the `ARMING HEATER...` progress bar appears.
pub const ARM_SHOW_MS: u16 = 300;
/// `L+R` hold duration (`ms`) required to arm the heater.
pub const ARM_COMPLETE_MS: u16 = 900;
/// `L+R` hold threshold (`ms`) where the yellow DFU countdown bar appears.
pub const DFU_SHOW_MS: u16 = 600;
/// `L+R` hold duration (`ms`) required to enter the factory USB DFU bootloader.
pub const DFU_COMPLETE_MS: u16 = 2_500;
/// Plate temperature (`0.1 °C`) at or above which DFU entry is blocked (`50.0 °C`).
pub const DFU_BLOCK_PLATE_DECI_C: i16 = 500;
/// Additional chord confirmation (`ms`) after 20 ms button debounce (`20 + 20 = 40 ms` total)
/// for `L+R` emergency STOP during active `HEAT`.
pub const CHORD_STOP_CONFIRM_MS: u16 = 20;

/// Post-debounce physical levels of the two front buttons (`PC13` left, `PH2` right).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ButtonLevels {
    /// `true` when Left (`PC13`) is pressed.
    pub left: bool,
    /// `true` when Right (`PH2`) is pressed.
    pub right: bool,
}

impl ButtonLevels {
    /// Both buttons released.
    pub const BOTH_UP: Self = Self {
        left: false,
        right: false,
    };
    /// Both buttons pressed simultaneously.
    pub const BOTH_DOWN: Self = Self {
        left: true,
        right: true,
    };
}

/// Error returned when a heater power update is rejected because [`StopLatch`] is active.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StopLatchedError;

/// Atomic emergency-STOP latch shared between the 1 kHz `SysTick` ISR and the 25 Hz control loop.
///
/// The HAL must invoke [`Self::apply_in_critical_section`] inside `cortex_m::interrupt::free`
/// so an ISR STOP cannot land between the latch check and the timer/GPIO register write.
#[derive(Debug, Default)]
pub struct StopLatch {
    latched: AtomicBool,
}

impl StopLatch {
    /// Creates an unlatched [`StopLatch`].
    #[must_use]
    pub const fn new() -> Self {
        Self {
            latched: AtomicBool::new(false),
        }
    }

    /// Sets the emergency-STOP latch (safe to call from the `SysTick` ISR).
    pub fn trigger_from_isr(&self) {
        self.latched.store(true, Ordering::SeqCst);
    }

    /// Returns `true` if emergency STOP has been latched since the last arming sequence.
    #[must_use]
    pub fn is_latched(&self) -> bool {
        self.latched.load(Ordering::SeqCst)
    }

    /// Clears the latch only when starting a brand-new user-authorized arming sequence.
    pub fn clear_on_arm(&self) {
        self.latched.store(false, Ordering::SeqCst);
    }

    /// Executes `write_hw` only if the STOP latch is NOT set.
    ///
    /// Callers MUST execute this inside an interrupt-disabled critical section alongside
    /// the actual hardware PWM/GPIO write so the `SysTick` ISR cannot preempt between
    /// the check and the register update (Section 4.4).
    ///
    /// # Errors
    /// Returns [`StopLatchedError`] without calling `write_hw` if STOP is latched.
    pub fn apply_in_critical_section<F: FnOnce()>(
        &self,
        write_hw: F,
    ) -> Result<(), StopLatchedError> {
        if self.latched.load(Ordering::SeqCst) {
            return Err(StopLatchedError);
        }
        write_hw();
        Ok(())
    }
}

/// Active emergency-STOP trigger policy while the heater is armed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopMode {
    /// Heater is disarmed; STOP detector is inactive.
    Disabled,
    /// `REFLOW ACTIVE` / `REPAIR ACTIVE`: ANY released-then-pressed button triggers STOP (`20 ms`).
    AnyButton,
    /// `HEAT ACTIVE`: simultaneous `L+R` held `40 ms` (`20 ms` debounce + `20 ms` chord confirm)
    /// triggers STOP, leaving single `L`/`R` free for live setpoint adjustment.
    ChordOnly,
}

/// Action returned by [`EmergencyStopDetector::tick`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopAction {
    /// No emergency STOP triggered on this tick.
    None,
    /// Emergency STOP triggered now: ISR must immediately drive `PA6=H, PC15=L` and set `STOP_LATCH`.
    CutHeaterNow,
}

#[derive(Debug, Clone, Copy, Default)]
struct ButtonStopTrack {
    seen_released_ever: bool,
    released_since_arm: bool,
}

/// Pure, `SysTick`-safe emergency STOP state machine (Section 4.4).
///
/// Tracks per-button release since boot (to detect a stuck button before arming) and
/// per-button release since arming (so the `L+R` arming hold never causes a false STOP).
#[derive(Debug, Clone, Copy)]
pub struct EmergencyStopDetector {
    mode: StopMode,
    left: ButtonStopTrack,
    right: ButtonStopTrack,
    chord_held_ms: u16,
    triggered: bool,
}

impl Default for EmergencyStopDetector {
    fn default() -> Self {
        Self::new()
    }
}

impl EmergencyStopDetector {
    /// Creates a new detector initialized in [`StopMode::Disabled`].
    #[must_use]
    pub const fn new() -> Self {
        Self {
            mode: StopMode::Disabled,
            left: ButtonStopTrack {
                seen_released_ever: false,
                released_since_arm: false,
            },
            right: ButtonStopTrack {
                seen_released_ever: false,
                released_since_arm: false,
            },
            chord_held_ms: 0,
            triggered: false,
        }
    }

    /// Returns `true` only if both `L` and `R` have been observed released at least once
    /// (preventing arming if either button is physically stuck closed).
    #[must_use]
    pub const fn both_buttons_seen_released(&self) -> bool {
        self.left.seen_released_ever && self.right.seen_released_ever
    }

    /// Returns `true` if emergency STOP has been triggered since the last [`Self::arm`].
    #[must_use]
    pub const fn is_triggered(&self) -> bool {
        self.triggered
    }

    /// Arms emergency STOP monitoring using the current debounced button levels.
    ///
    /// Any button still held from the `L+R` arming gesture will NOT become a STOP trigger
    /// until it is first observed released.
    pub fn arm(&mut self, mode: StopMode, levels: ButtonLevels) {
        self.mode = mode;
        self.left.released_since_arm = !levels.left;
        self.right.released_since_arm = !levels.right;
        self.chord_held_ms = 0;
        self.triggered = false;
    }

    /// Disarms emergency STOP monitoring when returning to standby/cooldown.
    pub fn disarm(&mut self) {
        self.mode = StopMode::Disabled;
        self.chord_held_ms = 0;
        self.triggered = false;
    }

    /// Advances the detector by `dt_ms` (normally `1 ms` inside `SysTick`) using post-debounce levels.
    ///
    /// Always bypasses `ReleaseGate`.
    pub fn tick(&mut self, levels: ButtonLevels, dt_ms: u16) -> StopAction {
        if !levels.left {
            self.left.seen_released_ever = true;
            if self.mode != StopMode::Disabled {
                self.left.released_since_arm = true;
            }
        }
        if !levels.right {
            self.right.seen_released_ever = true;
            if self.mode != StopMode::Disabled {
                self.right.released_since_arm = true;
            }
        }

        if self.mode == StopMode::Disabled || self.triggered {
            return StopAction::None;
        }

        match self.mode {
            StopMode::Disabled => StopAction::None,
            StopMode::AnyButton => {
                let left_stop = levels.left && self.left.released_since_arm;
                let right_stop = levels.right && self.right.released_since_arm;
                if left_stop || right_stop {
                    self.triggered = true;
                    StopAction::CutHeaterNow
                } else {
                    StopAction::None
                }
            }
            StopMode::ChordOnly => {
                let both_eligible = self.left.released_since_arm && self.right.released_since_arm;
                if both_eligible && levels.left && levels.right {
                    self.chord_held_ms = self.chord_held_ms.saturating_add(dt_ms);
                    if self.chord_held_ms >= CHORD_STOP_CONFIRM_MS {
                        self.triggered = true;
                        return StopAction::CutHeaterNow;
                    }
                } else {
                    self.chord_held_ms = 0;
                }
                StopAction::None
            }
        }
    }
}

/// Single-button hold behavior configured by the active UI screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SingleHoldMode {
    /// Navigation list/grid: fires once at `450 ms` (`HoldLeft`/`HoldRight`),
    /// plus `HoldLeftLong` at `800 ms` (`HOME -> SLEEP`).
    Navigation,
    /// Numeric value editing: `400 ms` delay then 3-tier auto-repeat (`140 -> 70 -> 35 ms`).
    NumericRepeat,
}

/// `L+R` chord hold behavior configured by the active UI screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChordHoldMode {
    /// Short chord only (`<= 300 ms`); long holds have no special action.
    ShortOnly,
    /// Standby screen: `300..900 ms` arming progress -> [`Gesture::ArmComplete`] at `900 ms`.
    ArmHeater,
    /// `HOME` / `SETTINGS` / `FAULT`: `600..2500 ms` DFU progress -> [`Gesture::DfuTrigger`]
    /// (blocked if `plate_raw_deci_c >= 500`).
    DfuEligible,
}

/// Screen context supplied to [`GestureDetector::update`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GestureContext {
    /// Single-button hold behavior.
    pub single_hold: SingleHoldMode,
    /// Chord (`L+R`) hold behavior.
    pub chord_hold: ChordHoldMode,
    /// Raw un-offset plate temperature (`0.1 °C`) used for the `< 50 °C` DFU guard.
    pub plate_raw_deci_c: i16,
}

/// Discrete semantic button gesture emitted by [`GestureDetector::update`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Gesture {
    /// No discrete event on this tick.
    #[default]
    None,
    /// Left button short tap (`20..350 ms`, on release).
    TapLeft,
    /// Right button short tap (`20..350 ms`, on release).
    TapRight,
    /// Left button auto-repeat step (`NumericRepeat` mode).
    RepeatLeft,
    /// Right button auto-repeat step (`NumericRepeat` mode).
    RepeatRight,
    /// Left button held `450 ms` (`Navigation` mode: Back).
    HoldLeft,
    /// Left button held `800 ms` (`Navigation` mode: `HOME -> SLEEP`).
    HoldLeftLong,
    /// Right button held `450 ms` (`Navigation` mode: Enter).
    HoldRight,
    /// Short simultaneous `L+R` tap (`<= 300 ms`, on release).
    ShortChord,
    /// `L+R` held `900 ms` on an armable standby screen.
    ArmComplete,
    /// `L+R` held `2500 ms` on a DFU-eligible screen with `plate < 50 °C`.
    DfuTrigger,
    /// `L+R` held `>= 600 ms` for DFU while `plate >= 50 °C` (blocked for safety).
    DfuBlockedHot,
}

/// Continuous progress bars emitted alongside [`Gesture`] for live UI feedback.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct GestureOutput {
    /// Discrete gesture event for this tick.
    pub gesture: Gesture,
    /// Arming progress bar (`0..=100%`, non-zero during `300..900 ms` `L+R` hold).
    pub arm_progress_pct: u8,
    /// DFU countdown progress bar (`0..=100%`, non-zero during `600..2500 ms` `L+R` hold when cool).
    pub dfu_progress_pct: u8,
    /// `true` while `ReleaseGate` is waiting for both buttons to remain UP for `50 ms`.
    pub release_gate_active: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Side {
    Left,
    Right,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TrackState {
    Idle,
    Single {
        side: Side,
        held_ms: u16,
        hold_fired: bool,
        long_hold_fired: bool,
        repeat_accum_ms: u16,
    },
    Chord {
        held_ms: u16,
        action_fired: bool,
    },
    WaitAllUp,
}

/// 2-button gesture recognizer running in the `50 Hz` (`20 ms`) main loop.
#[derive(Debug, Clone, Copy)]
pub struct GestureDetector {
    state: TrackState,
    left_seen_released: bool,
    right_seen_released: bool,
    release_gate_active: bool,
    release_gate_up_ms: u16,
}

impl Default for GestureDetector {
    fn default() -> Self {
        Self::new()
    }
}

impl GestureDetector {
    /// Creates a new detector with `ReleaseGate` active until both buttons are observed UP.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            state: TrackState::Idle,
            left_seen_released: false,
            right_seen_released: false,
            release_gate_active: true,
            release_gate_up_ms: 0,
        }
    }

    /// Engages the `50 ms` both-UP `ReleaseGate` (call on screen transitions, STOP, and wake).
    ///
    /// Note: [`EmergencyStopDetector`] always bypasses `ReleaseGate`.
    pub fn engage_release_gate(&mut self) {
        self.release_gate_active = true;
        self.release_gate_up_ms = 0;
        self.state = TrackState::Idle;
    }

    /// Returns `true` if both buttons have been seen released at least once since boot.
    #[must_use]
    pub const fn both_buttons_healthy(&self) -> bool {
        self.left_seen_released && self.right_seen_released
    }

    /// Advances the gesture recognizer by `dt_ms` (nominally `20 ms`).
    pub fn update(
        &mut self,
        levels: ButtonLevels,
        dt_ms: u16,
        ctx: GestureContext,
    ) -> GestureOutput {
        let dt = dt_ms.clamp(1, 200);
        if !levels.left {
            self.left_seen_released = true;
        }
        if !levels.right {
            self.right_seen_released = true;
        }

        if self.release_gate_active {
            if !levels.left && !levels.right {
                self.release_gate_up_ms = self.release_gate_up_ms.saturating_add(dt);
                if self.release_gate_up_ms >= RELEASE_GATE_MS {
                    self.release_gate_active = false;
                }
            } else {
                self.release_gate_up_ms = 0;
            }
            return GestureOutput {
                gesture: Gesture::None,
                arm_progress_pct: 0,
                dfu_progress_pct: 0,
                release_gate_active: self.release_gate_active,
            };
        }

        match self.state {
            TrackState::Idle => {
                self.step_idle(levels);
                GestureOutput::default()
            }
            TrackState::Single {
                side,
                held_ms,
                hold_fired,
                long_hold_fired,
                repeat_accum_ms,
            } => self.step_single(
                levels,
                dt,
                ctx.single_hold,
                side,
                held_ms,
                hold_fired,
                long_hold_fired,
                repeat_accum_ms,
            ),
            TrackState::Chord {
                held_ms,
                action_fired,
            } => self.step_chord(levels, dt, ctx, held_ms, action_fired),
            TrackState::WaitAllUp => {
                if !levels.left && !levels.right {
                    self.state = TrackState::Idle;
                }
                GestureOutput::default()
            }
        }
    }

    fn step_idle(&mut self, levels: ButtonLevels) {
        if levels.left && levels.right {
            self.state = TrackState::Chord {
                held_ms: 0,
                action_fired: false,
            };
        } else if levels.left {
            self.state = TrackState::Single {
                side: Side::Left,
                held_ms: 0,
                hold_fired: false,
                long_hold_fired: false,
                repeat_accum_ms: 0,
            };
        } else if levels.right {
            self.state = TrackState::Single {
                side: Side::Right,
                held_ms: 0,
                hold_fired: false,
                long_hold_fired: false,
                repeat_accum_ms: 0,
            };
        }
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "internal state unpacking avoids borrowing self.state mutably"
    )]
    fn step_single(
        &mut self,
        levels: ButtonLevels,
        dt: u16,
        single_hold: SingleHoldMode,
        side: Side,
        mut held_ms: u16,
        mut hold_fired: bool,
        mut long_hold_fired: bool,
        mut repeat_accum_ms: u16,
    ) -> GestureOutput {
        let mut out = GestureOutput::default();
        let (primary_down, other_down) = match side {
            Side::Left => (levels.left, levels.right),
            Side::Right => (levels.right, levels.left),
        };

        if primary_down && other_down {
            if held_ms <= CHORD_SKEW_MS && !hold_fired {
                self.state = TrackState::Chord {
                    held_ms: 0,
                    action_fired: false,
                };
            } else {
                // Second button pressed late while already holding primary: cancel safely.
                self.state = TrackState::WaitAllUp;
            }
            return out;
        }

        if !primary_down {
            if !hold_fired && held_ms <= TAP_MAX_MS {
                out.gesture = match side {
                    Side::Left => Gesture::TapLeft,
                    Side::Right => Gesture::TapRight,
                };
            }
            self.state = if other_down {
                TrackState::WaitAllUp
            } else {
                TrackState::Idle
            };
            return out;
        }

        held_ms = held_ms.saturating_add(dt);
        match single_hold {
            SingleHoldMode::Navigation => {
                if !hold_fired && held_ms >= NAV_HOLD_MS {
                    hold_fired = true;
                    out.gesture = match side {
                        Side::Left => Gesture::HoldLeft,
                        Side::Right => Gesture::HoldRight,
                    };
                } else if side == Side::Left && !long_hold_fired && held_ms >= SLEEP_HOLD_MS {
                    long_hold_fired = true;
                    out.gesture = Gesture::HoldLeftLong;
                }
            }
            SingleHoldMode::NumericRepeat => {
                if held_ms >= REPEAT_DELAY_MS {
                    let repeat_event = match side {
                        Side::Left => Gesture::RepeatLeft,
                        Side::Right => Gesture::RepeatRight,
                    };
                    if hold_fired {
                        let period = repeat_period_ms(held_ms - REPEAT_DELAY_MS);
                        repeat_accum_ms = repeat_accum_ms.saturating_add(dt);
                        if repeat_accum_ms >= period {
                            repeat_accum_ms = repeat_accum_ms.saturating_sub(period);
                            out.gesture = repeat_event;
                        }
                    } else {
                        hold_fired = true;
                        repeat_accum_ms = 0;
                        out.gesture = repeat_event;
                    }
                }
            }
        }

        self.state = TrackState::Single {
            side,
            held_ms,
            hold_fired,
            long_hold_fired,
            repeat_accum_ms,
        };
        out
    }

    fn step_chord(
        &mut self,
        levels: ButtonLevels,
        dt: u16,
        ctx: GestureContext,
        mut held_ms: u16,
        mut action_fired: bool,
    ) -> GestureOutput {
        let mut out = GestureOutput::default();
        if !levels.left || !levels.right {
            if !action_fired && held_ms <= SHORT_CHORD_MAX_MS {
                out.gesture = Gesture::ShortChord;
            }
            self.state = if !levels.left && !levels.right {
                TrackState::Idle
            } else {
                TrackState::WaitAllUp
            };
            return out;
        }

        held_ms = held_ms.saturating_add(dt);
        match ctx.chord_hold {
            ChordHoldMode::ShortOnly => {}
            ChordHoldMode::ArmHeater => {
                if self.both_buttons_healthy() && !action_fired {
                    if held_ms >= ARM_COMPLETE_MS {
                        action_fired = true;
                        out.arm_progress_pct = 100;
                        out.gesture = Gesture::ArmComplete;
                    } else if held_ms >= ARM_SHOW_MS {
                        out.arm_progress_pct = progress_pct(held_ms, ARM_SHOW_MS, ARM_COMPLETE_MS);
                    }
                }
            }
            ChordHoldMode::DfuEligible => {
                if !action_fired && held_ms >= DFU_SHOW_MS {
                    if ctx.plate_raw_deci_c >= DFU_BLOCK_PLATE_DECI_C {
                        action_fired = true;
                        out.gesture = Gesture::DfuBlockedHot;
                    } else if held_ms >= DFU_COMPLETE_MS {
                        action_fired = true;
                        out.dfu_progress_pct = 100;
                        out.gesture = Gesture::DfuTrigger;
                    } else {
                        out.dfu_progress_pct = progress_pct(held_ms, DFU_SHOW_MS, DFU_COMPLETE_MS);
                    }
                }
            }
        }
        self.state = TrackState::Chord {
            held_ms,
            action_fired,
        };
        out
    }
}

const fn repeat_period_ms(elapsed_repeating_ms: u16) -> u16 {
    if elapsed_repeating_ms < 1_500 {
        REPEAT_TIER1_MS
    } else if elapsed_repeating_ms < 3_000 {
        REPEAT_TIER2_MS
    } else {
        REPEAT_TIER3_MS
    }
}

const fn progress_pct(held_ms: u16, start_ms: u16, end_ms: u16) -> u8 {
    if held_ms <= start_ms {
        return 0;
    }
    if held_ms >= end_ms {
        return 100;
    }
    let num = (held_ms - start_ms) as u32 * 100;
    let den = (end_ms - start_ms) as u32;
    #[expect(
        clippy::cast_possible_truncation,
        reason = "num/den is strictly 0..=100"
    )]
    let pct = (num / den) as u8;
    pct
}

#[cfg(test)]
mod tests {
    use super::*;

    const LEFT_ONLY: ButtonLevels = ButtonLevels {
        left: true,
        right: false,
    };
    const RIGHT_ONLY: ButtonLevels = ButtonLevels {
        left: false,
        right: true,
    };

    fn standby_ctx(plate_raw_deci_c: i16) -> GestureContext {
        GestureContext {
            single_hold: SingleHoldMode::NumericRepeat,
            chord_hold: ChordHoldMode::ArmHeater,
            plate_raw_deci_c,
        }
    }

    fn nav_dfu_ctx(plate_raw_deci_c: i16) -> GestureContext {
        GestureContext {
            single_hold: SingleHoldMode::Navigation,
            chord_hold: ChordHoldMode::DfuEligible,
            plate_raw_deci_c,
        }
    }

    fn clear_release_gate(det: &mut GestureDetector, ctx: GestureContext) {
        for _ in 0..4 {
            let _ = det.update(ButtonLevels::BOTH_UP, 20, ctx);
        }
    }

    #[test]
    fn arming_hold_never_false_triggers_stop_until_button_released() {
        let mut stop = EmergencyStopDetector::new();

        assert_eq!(stop.tick(ButtonLevels::BOTH_UP, 1), StopAction::None);
        assert!(stop.both_buttons_seen_released());

        // Arming completes while L+R are still physically held down.
        stop.arm(StopMode::AnyButton, ButtonLevels::BOTH_DOWN);

        // Continuing to hold L+R for 200 ms must NOT false-trigger STOP.
        for _ in 0..200 {
            assert_eq!(stop.tick(ButtonLevels::BOTH_DOWN, 1), StopAction::None);
        }

        // Release L first while still holding R: still NO false STOP.
        for _ in 0..30 {
            assert_eq!(stop.tick(RIGHT_ONLY, 1), StopAction::None);
        }

        // Now press L again -> L was released since arming, so INSTANT STOP!
        assert_eq!(
            stop.tick(ButtonLevels::BOTH_DOWN, 1),
            StopAction::CutHeaterNow
        );
        assert!(stop.is_triggered());
    }

    #[test]
    fn stuck_button_from_boot_prevents_arming() {
        let mut stop = EmergencyStopDetector::new();
        let mut gest = GestureDetector::new();
        let ctx = standby_ctx(250);

        // L is stuck DOWN from boot; R is UP.
        for _ in 0..10 {
            assert_eq!(stop.tick(LEFT_ONLY, 1), StopAction::None);
            let out = gest.update(LEFT_ONLY, 20, ctx);
            assert_eq!(out.gesture, Gesture::None);
        }
        assert!(!stop.both_buttons_seen_released());
        assert!(!gest.both_buttons_healthy());

        // Even if user presses R for 2 seconds alongside stuck L, arming NEVER completes.
        for _ in 0..100 {
            let out = gest.update(ButtonLevels::BOTH_DOWN, 20, ctx);
            assert_ne!(out.gesture, Gesture::ArmComplete);
            assert_eq!(out.arm_progress_pct, 0);
        }
    }

    #[test]
    fn stop_latch_blocks_power_update_race() {
        let latch = StopLatch::new();
        let mut hw_power_written = false;

        assert_eq!(
            latch.apply_in_critical_section(|| {
                hw_power_written = true;
            }),
            Ok(())
        );
        assert!(hw_power_written);

        // ISR triggers STOP right before the main loop enters the critical section.
        latch.trigger_from_isr();
        hw_power_written = false;
        let res = latch.apply_in_critical_section(|| {
            hw_power_written = true;
        });
        assert_eq!(res, Err(StopLatchedError));
        assert!(
            !hw_power_written,
            "heater hardware must never be re-energized once STOP_LATCH is set"
        );

        latch.clear_on_arm();
        assert!(!latch.is_latched());
    }

    #[test]
    fn heat_active_chord_stop_ignores_single_buttons_and_cuts_at_20ms_chord() {
        let mut stop = EmergencyStopDetector::new();
        stop.tick(ButtonLevels::BOTH_UP, 1);
        stop.arm(StopMode::ChordOnly, ButtonLevels::BOTH_UP);

        // Single L or single R must NEVER stop active HEAT (used for live setpoint adjustment).
        for _ in 0..100 {
            assert_eq!(stop.tick(LEFT_ONLY, 1), StopAction::None);
        }
        for _ in 0..100 {
            assert_eq!(stop.tick(RIGHT_ONLY, 1), StopAction::None);
        }

        // Simultaneous L+R cuts at 20 ms post-debounce (40 ms total with 20 ms debounce).
        for _ in 0..19 {
            assert_eq!(stop.tick(ButtonLevels::BOTH_DOWN, 1), StopAction::None);
        }
        assert_eq!(
            stop.tick(ButtonLevels::BOTH_DOWN, 1),
            StopAction::CutHeaterNow
        );
    }

    #[test]
    fn arming_progress_aborts_cleanly_on_early_release_and_completes_at_900ms() {
        let mut gest = GestureDetector::new();
        let ctx = standby_ctx(250);
        clear_release_gate(&mut gest, ctx);

        // Hold L+R for 600 ms (progress visible), then release early -> aborted, zero ArmComplete.
        let mut saw_progress = false;
        for _ in 0..30 {
            let out = gest.update(ButtonLevels::BOTH_DOWN, 20, ctx);
            if out.arm_progress_pct > 0 {
                saw_progress = true;
            }
            assert_ne!(out.gesture, Gesture::ArmComplete);
        }
        assert!(saw_progress);
        let rel = gest.update(ButtonLevels::BOTH_UP, 20, ctx);
        assert_eq!(rel.gesture, Gesture::None);
        assert_eq!(rel.arm_progress_pct, 0);

        // Hold L+R for full 900 ms (with 40 ms chord skew) -> ArmComplete!
        let _ = gest.update(LEFT_ONLY, 20, ctx);
        let _ = gest.update(LEFT_ONLY, 20, ctx);
        let mut armed = false;
        for _ in 0..46 {
            let out = gest.update(ButtonLevels::BOTH_DOWN, 20, ctx);
            if out.gesture == Gesture::ArmComplete {
                armed = true;
                assert_eq!(out.arm_progress_pct, 100);
            }
        }
        assert!(armed, "900 ms L+R hold must emit ArmComplete");
    }

    #[test]
    fn dfu_blocked_above_50c_and_allowed_when_cool() {
        let mut gest = GestureDetector::new();
        let hot_ctx = nav_dfu_ctx(520);
        clear_release_gate(&mut gest, hot_ctx);

        let mut saw_block = false;
        for _ in 0..140 {
            let out = gest.update(ButtonLevels::BOTH_DOWN, 20, hot_ctx);
            if out.gesture == Gesture::DfuBlockedHot {
                saw_block = true;
            }
            assert_ne!(out.gesture, Gesture::DfuTrigger);
            assert_eq!(out.dfu_progress_pct, 0);
        }
        assert!(saw_block);

        let cool_ctx = nav_dfu_ctx(450);
        let _ = gest.update(ButtonLevels::BOTH_UP, 20, cool_ctx);
        let mut triggered = false;
        for _ in 0..130 {
            let out = gest.update(ButtonLevels::BOTH_DOWN, 20, cool_ctx);
            if out.gesture == Gesture::DfuTrigger {
                triggered = true;
                assert_eq!(out.dfu_progress_pct, 100);
            }
        }
        assert!(triggered);
    }

    #[test]
    fn numeric_auto_repeat_accelerates_across_three_tiers() {
        let mut gest = GestureDetector::new();
        let ctx = standby_ctx(250);
        clear_release_gate(&mut gest, ctx);

        let mut tier1 = 0u32;
        let mut tier2 = 0u32;
        let mut tier3 = 0u32;

        let _ = gest.update(RIGHT_ONLY, 20, ctx);
        for tick in 1..=220u32 {
            let t_ms = tick * 20;
            let out = gest.update(RIGHT_ONLY, 20, ctx);
            if out.gesture == Gesture::RepeatRight {
                if (400..1_900).contains(&t_ms) {
                    tier1 += 1;
                } else if (1_900..3_400).contains(&t_ms) {
                    tier2 += 1;
                } else if t_ms >= 3_400 {
                    tier3 += 1;
                }
            }
        }
        assert!(
            tier2 > tier1 && tier3 > tier2,
            "expected accelerating repeat counts: t1={tier1}, t2={tier2}, t3={tier3}"
        );
    }
}
