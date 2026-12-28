//! Sliced, zero-flicker `320×172` `OpenHP20` v1.0 UI renderer.
//!
//! Implements Sections 1.1 and 7.2 of `docs/design-v1.md`:
//! - Every screen transition queues compact horizontal/logical slices so a single call
//!   to [`UiRenderer::render_slice`] stays well below `~14,000 px` (`< 9 ms` at 25 MHz SPI),
//!   ensuring the `20 ms` base loop never overruns.
//! - Steady-state updates redraw only dirty hero digits (`ui_digits::HeroTempCache`) and
//!   opaque padded text fields with zero screen clearing and zero flicker.

use core::fmt::Write;
use embedded_graphics::{
    mono_font::{
        MonoTextStyleBuilder,
        ascii::{FONT_6X10, FONT_9X18_BOLD},
    },
    pixelcolor::Rgb565,
    prelude::*,
    primitives::Rectangle,
    text::{Alignment, Text},
};
use heapless::String;

use crate::{
    app::{
        CUSTOM_FIELD_COUNT, HomeTile, RepairFocus, SETTINGS_COUNT, Screen, ToastKind, UiSnapshot,
    },
    config::{BtMode, BuzzerLevel, HeatView, ProfileId, ReflowProfile, RepairPresetId, TempUnit},
    pid::SupplyMode,
    reflow::{ReflowAbortReason, ReflowPhase},
    repair::RepairPhase,
    safety::FaultFlags,
    ui::DISPLAY_WIDTH,
    ui_digits::{HeroTempCache, to_display_deci_unit},
};

const BG: Rgb565 = Rgb565::BLACK;
const TOPBAR_BG: Rgb565 = Rgb565::new(2, 6, 4);
const CARD_BG: Rgb565 = Rgb565::new(2, 5, 4);
const CARD_SEL_BG: Rgb565 = Rgb565::new(6, 14, 10);
const BORDER: Rgb565 = Rgb565::new(8, 20, 14);
const ACCENT: Rgb565 = Rgb565::new(0, 56, 28);
const AMBER: Rgb565 = Rgb565::new(31, 44, 0);
const ORANGE: Rgb565 = Rgb565::new(31, 26, 0);
const RED: Rgb565 = Rgb565::new(31, 6, 4);
const GREEN: Rgb565 = Rgb565::new(4, 48, 8);
const YELLOW: Rgb565 = Rgb565::new(31, 58, 0);
const MAGENTA: Rgb565 = Rgb565::new(28, 8, 28);
const TEXT_MAIN: Rgb565 = Rgb565::WHITE;
const TEXT_DIM: Rgb565 = Rgb565::new(16, 36, 20);
const GRID_LINE: Rgb565 = Rgb565::new(4, 10, 7);

/// High-level screen identity used to trigger a sliced full-screen transition.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum VisualPage {
    FaultOverlay,
    Home,
    HeatNormal,
    HeatCurve,
    ReflowSelect,
    ReflowReady,
    ReflowCustom,
    ReflowActive,
    RepairGrid,
    RepairReady,
    RepairActive,
    Settings,
    SystemInfo,
    Sleep,
}

impl VisualPage {
    const fn from_snapshot(s: &UiSnapshot<'_>) -> Self {
        if !s.safety.latched_faults.is_empty() {
            return Self::FaultOverlay;
        }
        match s.screen {
            Screen::Home { .. } => Self::Home,
            Screen::Heat { .. } => match s.persisted.config.heat_view {
                HeatView::Normal => Self::HeatNormal,
                HeatView::Curve => Self::HeatCurve,
            },
            Screen::ReflowSelect { .. } => Self::ReflowSelect,
            Screen::ReflowReady { .. } => Self::ReflowReady,
            Screen::ReflowCustom { .. } => Self::ReflowCustom,
            Screen::ReflowActive { .. } => Self::ReflowActive,
            Screen::RepairGrid { .. } => Self::RepairGrid,
            Screen::RepairReady { .. } => Self::RepairReady,
            Screen::RepairActive { .. } => Self::RepairActive,
            Screen::Settings { .. } => Self::Settings,
            Screen::SystemInfo => Self::SystemInfo,
            Screen::Sleep => Self::Sleep,
        }
    }
}

/// Progress indicator returned by [`UiRenderer::render_slice`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RenderProgress {
    /// More slices remain in the current full-screen transition; call again on the next 20 ms tick.
    MoreSlicesPending,
    /// Screen is fully drawn and up to date.
    Idle,
}

/// Dirty-tracking state so steady-state ticks never blank or redraw unchanged widgets.
#[derive(Debug, Clone, Copy, Default)]
struct DirtyCache {
    topbar_badge: Option<u8>,
    subline: Option<(Option<i16>, u8)>,
    side_card_bg_drawn: bool,
    side_card_sig: u64,
    home_dock_sel: Option<HomeTile>,
    bar_sig: Option<(u8, u16, u8, bool)>,
    footer_sig: Option<(Option<ToastKind>, u8, bool)>,
    page_body_sig: Option<u64>,
    body_pending_mask: u8,
    curve_sig: Option<(usize, i16)>,
    curve_pending_mask: u8,
}

/// Sliced `320×172` `OpenHP20` v1.0 renderer.
#[derive(Debug, Clone, Copy)]
pub struct UiRenderer {
    active_page: Option<VisualPage>,
    /// Next slice `0..9` during a full-screen transition (`9` = steady-state incremental updates).
    transition_slice: u8,
    /// Round-robin phase `0..4` for steady-state incremental refreshes (bounds SPI per tick).
    steady_phase: u8,
    hero: HeroTempCache,
    cache: DirtyCache,
}

impl Default for UiRenderer {
    fn default() -> Self {
        Self::new()
    }
}

impl UiRenderer {
    /// Creates a fresh renderer that will draw the initial page across bounded slices.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            active_page: None,
            transition_slice: 0,
            steady_phase: 0,
            hero: HeroTempCache::new(),
            cache: DirtyCache {
                topbar_badge: None,
                subline: None,
                side_card_bg_drawn: false,
                side_card_sig: 0,
                home_dock_sel: None,
                bar_sig: None,
                footer_sig: None,
                page_body_sig: None,
                body_pending_mask: 0,
                curve_sig: None,
                curve_pending_mask: 0,
            },
        }
    }

    /// Forces a complete sliced redraw on the next ticks.
    pub fn force_full_redraw(&mut self) {
        self.active_page = None;
        self.transition_slice = 0;
        self.steady_phase = 0;
        self.hero.invalidate();
        self.cache = DirtyCache::default();
    }

    /// Renders at most one bounded SPI slice (`<= 17,500 px`, `< 20 ms` on hardware) of `snap`.
    ///
    /// # Errors
    /// Propagates any error returned by `display`.
    pub fn render_slice<D>(
        &mut self,
        display: &mut D,
        snap: &UiSnapshot<'_>,
    ) -> Result<RenderProgress, D::Error>
    where
        D: DrawTarget<Color = Rgb565>,
    {
        let page = VisualPage::from_snapshot(snap);
        if self.active_page != Some(page) {
            self.active_page = Some(page);
            self.transition_slice = 0;
            self.steady_phase = 0;
            self.hero.invalidate();
            self.cache = DirtyCache::default();
        }

        if self.transition_slice < 9 {
            let slice = self.transition_slice;
            self.transition_slice += 1;
            self.draw_transition_slice(display, page, slice, snap)?;
            return Ok(if self.transition_slice < 9 {
                RenderProgress::MoreSlicesPending
            } else {
                RenderProgress::Idle
            });
        }

        // Steady-state 4-phase round-robin: only dirty widgets redraw (zero flicker!).
        let phase = self.steady_phase;
        self.steady_phase = (self.steady_phase + 1) % 4;
        self.draw_incremental_phase(display, page, phase, snap)?;
        Ok(RenderProgress::Idle)
    }

    fn draw_transition_slice<D>(
        &mut self,
        display: &mut D,
        page: VisualPage,
        slice: u8,
        snap: &UiSnapshot<'_>,
    ) -> Result<(), D::Error>
    where
        D: DrawTarget<Color = Rgb565>,
    {
        // Slices 0..5 clear compact 24-32 px bands (<= 10,240 px each).
        // Slices 5..8 paint foreground widgets in 4 bounded passes.
        match slice {
            0 => {
                let band_bg = if page == VisualPage::FaultOverlay {
                    RED
                } else if page != VisualPage::Sleep {
                    TOPBAR_BG
                } else {
                    BG
                };
                display.fill_solid(
                    &Rectangle::new(Point::new(0, 0), Size::new(DISPLAY_WIDTH, 24)),
                    band_bg,
                )?;
                draw_topbar(display, page, snap)?;
                self.cache.topbar_badge = Some(topbar_badge_id(page, snap));
                Ok(())
            }
            1 => display.fill_solid(
                &Rectangle::new(Point::new(0, 24), Size::new(DISPLAY_WIDTH, 32)),
                BG,
            ),
            2 => display.fill_solid(
                &Rectangle::new(Point::new(0, 56), Size::new(DISPLAY_WIDTH, 32)),
                BG,
            ),
            3 => display.fill_solid(
                &Rectangle::new(Point::new(0, 88), Size::new(DISPLAY_WIDTH, 32)),
                BG,
            ),
            4 => display.fill_solid(
                &Rectangle::new(Point::new(0, 120), Size::new(DISPLAY_WIDTH, 28)),
                BG,
            ),
            5 => self.draw_incremental_phase(display, page, 0, snap),
            6 => self.draw_incremental_phase(display, page, 1, snap),
            7 => self.draw_incremental_phase(display, page, 2, snap),
            _ => self.draw_incremental_phase(display, page, 3, snap),
        }
    }

    fn draw_incremental_phase<D>(
        &mut self,
        display: &mut D,
        page: VisualPage,
        phase: u8,
        snap: &UiSnapshot<'_>,
    ) -> Result<(), D::Error>
    where
        D: DrawTarget<Color = Rgb565>,
    {
        let body_sig = compute_body_sig(page, snap);
        if self.cache.page_body_sig != Some(body_sig) {
            self.cache.page_body_sig = Some(body_sig);
            self.cache.body_pending_mask = 0b0111;
        }
        let csig = curve_sig(snap);
        if self.cache.curve_sig != Some(csig) {
            self.cache.curve_sig = Some(csig);
            self.cache.curve_pending_mask = 0b0111;
        }

        let phase_bit = 1u8 << phase.min(3);
        let body_dirty = (self.cache.body_pending_mask & phase_bit) != 0;
        let curve_dirty = (self.cache.curve_pending_mask & phase_bit) != 0;
        self.cache.body_pending_mask &= !phase_bit;
        self.cache.curve_pending_mask &= !phase_bit;

        match phase {
            0 => self.draw_phase_0(display, page, snap, body_dirty, curve_dirty),
            1 => self.draw_phase_1(display, page, snap, body_dirty, curve_dirty),
            2 => self.draw_phase_2(display, page, snap, body_dirty, curve_dirty),
            _ => {
                let fsig = (
                    snap.toast,
                    snap.dfu_progress_pct,
                    snap.safety.allow_heater(),
                );
                if self.cache.footer_sig != Some(fsig) {
                    draw_footer(display, page, snap)?;
                    self.cache.footer_sig = Some(fsig);
                }
                Ok(())
            }
        }
    }

    fn draw_phase_0<D>(
        &mut self,
        display: &mut D,
        page: VisualPage,
        snap: &UiSnapshot<'_>,
        body_dirty: bool,
        curve_dirty: bool,
    ) -> Result<(), D::Error>
    where
        D: DrawTarget<Color = Rgb565>,
    {
        let badge = topbar_badge_id(page, snap);
        if self.cache.topbar_badge != Some(badge) {
            draw_topbar(display, page, snap)?;
            self.cache.topbar_badge = Some(badge);
        }
        match page {
            VisualPage::Home
            | VisualPage::HeatNormal
            | VisualPage::RepairReady
            | VisualPage::RepairActive => {
                let fg = plate_temp_color(snap.plate_raw_deci_c, snap.safety.allow_heater());
                self.hero.draw(
                    display,
                    Point::new(8, 36),
                    snap.plate_display_deci_c,
                    snap.persisted.config.temp_unit,
                    fg,
                    BG,
                )?;
                if page == VisualPage::Home {
                    let sub = (snap.ntc_deci_c, snap.fan_pct);
                    if self.cache.subline != Some(sub) {
                        draw_home_subline(display, snap)?;
                        self.cache.subline = Some(sub);
                    }
                }
            }
            VisualPage::HeatCurve | VisualPage::ReflowActive => {
                if body_dirty {
                    draw_curve_header(display, snap)?;
                }
                if curve_dirty {
                    draw_curve_strip(display, snap, 0)?;
                }
            }
            VisualPage::ReflowSelect if body_dirty => draw_reflow_select_tabs(display, snap)?,
            VisualPage::ReflowReady if body_dirty => draw_reflow_ready_body(display, snap)?,
            VisualPage::ReflowCustom if body_dirty => draw_custom_rows(display, snap, 0, 1)?,
            VisualPage::Settings if body_dirty => draw_settings_rows(display, snap, 0, 1)?,
            VisualPage::SystemInfo if body_dirty => draw_sysinfo_rows(display, snap, 0, 3)?,
            VisualPage::Sleep if body_dirty => draw_sleep_body(display, snap)?,
            VisualPage::FaultOverlay if body_dirty => draw_fault_body(display, snap)?,
            _ => {}
        }
        Ok(())
    }

    fn draw_phase_1<D>(
        &mut self,
        display: &mut D,
        page: VisualPage,
        snap: &UiSnapshot<'_>,
        body_dirty: bool,
        curve_dirty: bool,
    ) -> Result<(), D::Error>
    where
        D: DrawTarget<Color = Rgb565>,
    {
        match page {
            VisualPage::Home
            | VisualPage::HeatNormal
            | VisualPage::RepairReady
            | VisualPage::RepairActive => {
                let ssig = compute_side_card_sig(page, snap);
                if !self.cache.side_card_bg_drawn || self.cache.side_card_sig != ssig {
                    draw_side_card(display, page, snap, !self.cache.side_card_bg_drawn)?;
                    self.cache.side_card_bg_drawn = true;
                    self.cache.side_card_sig = ssig;
                }
            }
            VisualPage::HeatCurve | VisualPage::ReflowActive if curve_dirty => {
                draw_curve_strip(display, snap, 1)?;
            }
            VisualPage::ReflowSelect if body_dirty => draw_reflow_select_body(display, snap)?,
            VisualPage::ReflowCustom if body_dirty => draw_custom_rows(display, snap, 1, 3)?,
            VisualPage::RepairGrid if body_dirty => draw_repair_grid_row(display, snap, 0)?,
            VisualPage::Settings if body_dirty => draw_settings_rows(display, snap, 1, 3)?,
            VisualPage::SystemInfo if body_dirty => draw_sysinfo_rows(display, snap, 3, 6)?,
            _ => {}
        }
        Ok(())
    }

    fn draw_phase_2<D>(
        &mut self,
        display: &mut D,
        page: VisualPage,
        snap: &UiSnapshot<'_>,
        body_dirty: bool,
        curve_dirty: bool,
    ) -> Result<(), D::Error>
    where
        D: DrawTarget<Color = Rgb565>,
    {
        match page {
            VisualPage::Home => {
                let sel = match snap.screen {
                    Screen::Home { selected } => selected,
                    _ => HomeTile::Heat,
                };
                if self.cache.home_dock_sel != Some(sel) {
                    draw_home_dock(display, snap)?;
                    self.cache.home_dock_sel = Some(sel);
                }
            }
            VisualPage::HeatNormal
            | VisualPage::ReflowReady
            | VisualPage::RepairReady
            | VisualPage::RepairActive => {
                let bsig = (
                    snap.arm_progress_pct,
                    snap.duty_permille / 10,
                    snap.fan_pct,
                    snap.safety.allow_heater(),
                );
                if self.cache.bar_sig != Some(bsig) {
                    draw_power_or_arm_bar(display, snap)?;
                    self.cache.bar_sig = Some(bsig);
                }
            }
            VisualPage::HeatCurve | VisualPage::ReflowActive if curve_dirty => {
                draw_curve_strip(display, snap, 2)?;
            }
            VisualPage::ReflowCustom if body_dirty => draw_custom_rows(display, snap, 3, 5)?,
            VisualPage::RepairGrid if body_dirty => draw_repair_grid_row(display, snap, 1)?,
            VisualPage::Settings if body_dirty => draw_settings_rows(display, snap, 3, 5)?,
            _ => {}
        }
        Ok(())
    }
}

const fn topbar_badge_id(page: VisualPage, snap: &UiSnapshot<'_>) -> u8 {
    match page {
        VisualPage::Sleep => return 6,
        VisualPage::FaultOverlay => return 5,
        _ => {}
    }
    if snap.safety.allow_heater() {
        if snap.safety.power_stalled { 4 } else { 3 }
    } else if snap.plate_raw_deci_c >= 500 {
        2
    } else if snap.safety.active_faults.contains(FaultFlags::UNDERVOLTAGE) {
        1
    } else {
        0
    }
}

fn curve_sig(snap: &UiSnapshot<'_>) -> (usize, i16) {
    let samples = snap.curve.plate_samples();
    (samples.len(), samples.last().copied().unwrap_or(0))
}

fn mix_u64(mut h: u64, v: u64) -> u64 {
    h ^= v;
    h.wrapping_mul(0x517C_C1B7_2722_0A95)
}

fn compute_side_card_sig(page: VisualPage, snap: &UiSnapshot<'_>) -> u64 {
    let mut h = 0x9E37_79B9_7F4A_7C15u64;
    let cfg = snap.persisted.config;
    h = mix_u64(h, page as u64);
    h = mix_u64(h, u64::from(snap.vin_mv / 100));
    #[expect(clippy::cast_possible_truncation, reason = "clamped 0..=200 W")]
    let cap_w = snap.budget.p_cap_w.clamp(0.0, 200.0) as u16;
    h = mix_u64(h, u64::from(cap_w));
    h = mix_u64(h, u64::from(cfg.heat_target_deci_c.cast_unsigned()));
    h = mix_u64(h, cfg.temp_unit as u64);
    h = mix_u64(h, cfg.temp_step as u64);
    h = mix_u64(h, cfg.bt_mode as u64);
    h = mix_u64(h, u64::from(snap.duty_permille / 10));
    h = mix_u64(h, u64::from(snap.heat_elapsed_s));
    h = mix_u64(h, u64::from(snap.repair_remaining_s));
    h = mix_u64(h, snap.repair_phase as u64);
    if let Screen::RepairReady { preset, focus } = snap.screen {
        let p = snap.persisted.repair_presets[preset.index()];
        h = mix_u64(h, preset as u64);
        h = mix_u64(h, focus as u64);
        h = mix_u64(h, u64::from(p.target_deci_c.cast_unsigned()));
        h = mix_u64(h, u64::from(p.duration_s));
    }
    h
}

fn compute_body_sig(page: VisualPage, snap: &UiSnapshot<'_>) -> u64 {
    let mut h = 0xD1B5_4A32_D192_ED03u64;
    h = mix_u64(h, page as u64);
    match snap.screen {
        Screen::Settings {
            selected,
            scroll_top,
            editing,
        } => {
            let cfg = snap.persisted.config;
            h = mix_u64(h, u64::from(selected));
            h = mix_u64(h, u64::from(scroll_top));
            h = mix_u64(h, u64::from(editing));
            h = mix_u64(h, cfg.temp_unit as u64);
            h = mix_u64(h, cfg.temp_step as u64);
            h = mix_u64(h, u64::from(cfg.max_heat_time_s));
            h = mix_u64(h, u64::from(cfg.max_power_pd_w));
            h = mix_u64(h, u64::from(cfg.max_power_dc_w));
            h = mix_u64(h, u64::from(cfg.min_voltage_mv));
            h = mix_u64(h, u64::from(cfg.temp_offset_deci_c.cast_unsigned()));
            h = mix_u64(h, u64::from(cfg.brightness_pct));
            h = mix_u64(h, cfg.buzzer_level as u64);
            h = mix_u64(h, u64::from(cfg.sleep_min));
            h = mix_u64(h, cfg.bt_mode as u64);
        }
        Screen::ReflowCustom { field_idx, editing } => {
            let p = snap.persisted.custom_profile;
            h = mix_u64(h, u64::from(field_idx));
            h = mix_u64(h, u64::from(editing));
            h = mix_u64(h, u64::from(p.liquidus_deci_c.cast_unsigned()));
            h = mix_u64(h, u64::from(p.preheat_end_deci_c.cast_unsigned()));
            h = mix_u64(h, u64::from(p.preheat_rate_deci_c_s));
            h = mix_u64(h, u64::from(p.soak_end_deci_c.cast_unsigned()));
            h = mix_u64(h, u64::from(p.soak_duration_s));
            h = mix_u64(h, u64::from(p.reflow_rate_deci_c_s));
            h = mix_u64(h, u64::from(p.peak_deci_c.cast_unsigned()));
            h = mix_u64(h, u64::from(p.peak_dwell_s));
            h = mix_u64(h, u64::from(p.tal_max_s));
        }
        Screen::ReflowSelect { selected } | Screen::ReflowReady { profile: selected } => {
            h = mix_u64(h, selected as u64);
            h = mix_u64(h, u64::from(snap.reflow_feasibility.feasible));
            h = mix_u64(h, u64::from(snap.reflow_feasibility.sim_tal_s));
            #[expect(clippy::cast_possible_truncation, reason = "clamped 0..=200 W")]
            let cap_w = snap.budget.p_cap_w.clamp(0.0, 200.0) as u16;
            h = mix_u64(h, u64::from(cap_w));
        }
        Screen::RepairGrid { selected } => {
            h = mix_u64(h, selected as u64);
        }
        _ => {
            h = mix_u64(h, u64::from(snap.plate_display_deci_c.cast_unsigned()));
            h = mix_u64(h, u64::from(snap.vin_mv / 100));
            h = mix_u64(h, u64::from(snap.fan_pct));
            h = mix_u64(h, u64::from(snap.duty_permille / 10));
            h = mix_u64(h, u64::from(snap.uptime_s));
            h = mix_u64(h, u64::from(snap.safety.latched_faults.bits()));
            h = mix_u64(h, u64::from(snap.reflow_plate_tal_s));
        }
    }
    h
}

fn plate_temp_color(plate_raw_deci_c: i16, heating: bool) -> Rgb565 {
    if heating {
        ORANGE
    } else if plate_raw_deci_c >= 500 {
        AMBER
    } else {
        TEXT_MAIN
    }
}

fn draw_border_rect<D>(display: &mut D, rect: Rectangle, color: Rgb565) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let x = rect.top_left.x;
    let y = rect.top_left.y;
    let w = rect.size.width;
    let h = rect.size.height;
    if w < 2 || h < 2 {
        return Ok(());
    }
    display.fill_solid(&Rectangle::new(Point::new(x, y), Size::new(w, 1)), color)?;
    display.fill_solid(
        &Rectangle::new(Point::new(x, y + h.cast_signed() - 1), Size::new(w, 1)),
        color,
    )?;
    display.fill_solid(&Rectangle::new(Point::new(x, y), Size::new(1, h)), color)?;
    display.fill_solid(
        &Rectangle::new(Point::new(x + w.cast_signed() - 1, y), Size::new(1, h)),
        color,
    )
}

fn draw_text_bg<D>(
    display: &mut D,
    text: &str,
    pt: Point,
    fg: Rgb565,
    bg: Rgb565,
    bold: bool,
) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let font = if bold { &FONT_9X18_BOLD } else { &FONT_6X10 };
    let style = MonoTextStyleBuilder::new()
        .font(font)
        .text_color(fg)
        .background_color(bg)
        .build();
    Text::new(text, pt, style).draw(display)?;
    Ok(())
}

fn draw_topbar<D>(display: &mut D, page: VisualPage, snap: &UiSnapshot<'_>) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    if page == VisualPage::Sleep {
        return Ok(());
    }
    if page == VisualPage::FaultOverlay {
        draw_text_bg(
            display,
            "!! SAFETY FAULT !!",
            Point::new(8, 17),
            TEXT_MAIN,
            RED,
            true,
        )?;
        return Ok(());
    }

    let title = match page {
        VisualPage::Home => "OpenHP20",
        VisualPage::HeatNormal => "HEAT",
        VisualPage::HeatCurve => "HEAT CURVE",
        VisualPage::ReflowSelect => "REFLOW",
        VisualPage::ReflowReady => "REFLOW READY",
        VisualPage::ReflowCustom => "CUSTOM EDIT",
        VisualPage::ReflowActive => "REFLOW RUN",
        VisualPage::RepairGrid | VisualPage::RepairReady | VisualPage::RepairActive => "REPAIR",
        VisualPage::Settings => "SETTINGS",
        VisualPage::SystemInfo => "SYSTEM INFO",
        VisualPage::Sleep | VisualPage::FaultOverlay => "",
    };
    draw_text_bg(display, title, Point::new(8, 17), ACCENT, TOPBAR_BG, true)?;

    // Right status pill.
    let (badge, pill_fill, pill_ink) = if snap.safety.allow_heater() {
        if snap.safety.power_stalled {
            ("PWR LIMIT", YELLOW, Rgb565::BLACK)
        } else {
            ("HEATING", RED, TEXT_MAIN)
        }
    } else if snap.plate_raw_deci_c >= 500 {
        ("HOT PLATE", ORANGE, Rgb565::BLACK)
    } else if snap.safety.active_faults.contains(FaultFlags::UNDERVOLTAGE) {
        ("LOW VOLT", YELLOW, Rgb565::BLACK)
    } else {
        ("READY", GREEN, Rgb565::BLACK)
    };

    display.fill_solid(
        &Rectangle::new(Point::new(228, 3), Size::new(86, 18)),
        pill_fill,
    )?;
    Text::with_alignment(
        badge,
        Point::new(271, 15),
        MonoTextStyleBuilder::new()
            .font(&FONT_6X10)
            .text_color(pill_ink)
            .background_color(pill_fill)
            .build(),
        Alignment::Center,
    )
    .draw(display)?;
    Ok(())
}

fn draw_home_subline<D>(display: &mut D, snap: &UiSnapshot<'_>) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let mut line: String<28> = String::new();
    match snap.ntc_deci_c {
        Some(ntc) => {
            let _ = write!(
                line,
                "CASE {}.{}C  FAN {:3}%",
                ntc / 10,
                (ntc % 10).abs(),
                snap.fan_pct
            );
        }
        None => {
            let _ = write!(line, "CASE ERR   FAN {:3}%", snap.fan_pct);
        }
    }
    draw_text_bg(display, &line, Point::new(8, 102), TEXT_DIM, BG, false)
}

fn draw_side_card<D>(
    display: &mut D,
    page: VisualPage,
    snap: &UiSnapshot<'_>,
    draw_frame: bool,
) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    if draw_frame {
        let rect = Rectangle::new(Point::new(190, 30), Size::new(124, 78));
        display.fill_solid(&rect, CARD_BG)?;
        draw_border_rect(display, rect, BORDER)?;
    }

    let mut l1: String<20> = String::new();
    let mut l2: String<20> = String::new();
    let mut l3: String<20> = String::new();
    let mut l4: String<20> = String::new();

    match page {
        VisualPage::Home => {
            let src = match snap.supply_mode {
                SupplyMode::UsbPd { .. } => "PD",
                SupplyMode::DcBarrel => "DC",
                SupplyMode::Unknown => "USB",
            };
            let _ = write!(
                l1,
                "IN {:2}.{}V {src:<3}",
                snap.vin_mv / 1_000,
                (snap.vin_mv % 1_000) / 100
            );
            #[expect(clippy::cast_possible_truncation, reason = "p_cap clamped 0..=200 W")]
            let cap_w = snap.budget.p_cap_w.clamp(0.0, 200.0) as u16;
            let _ = write!(l2, "CAP: {cap_w:3} W      ");
            let tgt = to_display_deci_unit(
                snap.persisted.config.heat_target_deci_c,
                snap.persisted.config.temp_unit,
            );
            let u = unit_char(snap.persisted.config.temp_unit);
            let _ = write!(l3, "SET: {:3}{u}       ", tgt / 10);
            let bt = match snap.persisted.config.bt_mode {
                BtMode::Off => "OFF",
                BtMode::ReadOnly => "RO ",
            };
            let _ = write!(l4, "BT : {bt}         ");
        }
        VisualPage::HeatNormal => {
            let tgt = to_display_deci_unit(
                snap.persisted.config.heat_target_deci_c,
                snap.persisted.config.temp_unit,
            );
            let u = unit_char(snap.persisted.config.temp_unit);
            let _ = write!(l1, "SET {:3}.{}{u}    ", tgt / 10, (tgt % 10).abs());
            let _ = write!(
                l2,
                "STEP: {:2}C       ",
                snap.persisted.config.temp_step as u8
            );
            let _ = write!(l3, "PWM : {:3}%      ", snap.duty_permille / 10);
            let _ = write!(
                l4,
                "TIME {:02}:{:02}    ",
                snap.heat_elapsed_s / 60,
                snap.heat_elapsed_s % 60
            );
        }
        VisualPage::RepairReady | VisualPage::RepairActive => {
            let (preset_id, focus) = match snap.screen {
                Screen::RepairReady { preset, focus } => (preset, Some(focus)),
                Screen::RepairActive { preset } => (preset, None),
                _ => (RepairPresetId::Debonding, None),
            };
            let preset = snap.persisted.repair_presets[preset_id.index()];
            let _ = write!(l1, "{:<12}", preset_id.name());
            let t_mark = if focus == Some(RepairFocus::Temp) {
                '>'
            } else {
                ' '
            };
            let m_mark = if focus == Some(RepairFocus::Time) {
                '>'
            } else {
                ' '
            };
            let _ = write!(l2, "{t_mark}SET {:3}C       ", preset.target_deci_c / 10);
            let secs = if page == VisualPage::RepairActive {
                snap.repair_remaining_s
            } else {
                preset.duration_s
            };
            let _ = write!(l3, "{m_mark}TIM {:02}:{:02}     ", secs / 60, secs % 60);
            let st = match snap.repair_phase {
                RepairPhase::Idle => "STANDBY",
                RepairPhase::Ramping => "RAMPING",
                RepairPhase::Holding => "HOLDING",
                RepairPhase::Cooldown => "COOLING",
                RepairPhase::Complete => "DONE   ",
            };
            let _ = write!(l4, "ST : {st}    ");
        }
        _ => {}
    }

    draw_text_bg(display, &l1, Point::new(196, 44), AMBER, CARD_BG, false)?;
    draw_text_bg(display, &l2, Point::new(196, 60), TEXT_MAIN, CARD_BG, false)?;
    draw_text_bg(display, &l3, Point::new(196, 76), TEXT_MAIN, CARD_BG, false)?;
    draw_text_bg(display, &l4, Point::new(196, 92), TEXT_DIM, CARD_BG, false)?;
    Ok(())
}

fn draw_home_dock<D>(display: &mut D, snap: &UiSnapshot<'_>) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let sel = match snap.screen {
        Screen::Home { selected } => selected,
        _ => HomeTile::Heat,
    };
    let labels = ["HEAT", "REFLOW", "REPAIR", "CONFIG"];
    for (i, tile) in HomeTile::ALL.iter().enumerate() {
        let x = 6 + i32::try_from(i).unwrap_or(0) * 78;
        let is_sel = *tile == sel;
        let fill = if is_sel { CARD_SEL_BG } else { CARD_BG };
        let border = if is_sel { AMBER } else { BORDER };
        let fg = if is_sel { AMBER } else { TEXT_MAIN };
        let rect = Rectangle::new(Point::new(x, 114), Size::new(74, 28));
        display.fill_solid(&rect, fill)?;
        draw_border_rect(display, rect, border)?;
        Text::with_alignment(
            labels[i],
            Point::new(x + 37, 131),
            MonoTextStyleBuilder::new()
                .font(&FONT_6X10)
                .text_color(fg)
                .background_color(fill)
                .build(),
            Alignment::Center,
        )
        .draw(display)?;
    }
    Ok(())
}

fn draw_power_or_arm_bar<D>(display: &mut D, snap: &UiSnapshot<'_>) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let rect = Rectangle::new(Point::new(8, 116), Size::new(304, 22));
    display.fill_solid(&rect, CARD_BG)?;
    draw_border_rect(display, rect, BORDER)?;

    if snap.arm_progress_pct > 0 {
        let w = (u32::from(snap.arm_progress_pct) * 300) / 100;
        if w > 0 {
            display.fill_solid(
                &Rectangle::new(Point::new(10, 118), Size::new(w, 18)),
                ORANGE,
            )?;
        }
        draw_text_bg(
            display,
            "ARMING HEATER...",
            Point::new(100, 130),
            TEXT_MAIN,
            ORANGE,
            false,
        )?;
    } else if snap.safety.allow_heater() {
        let w = (u32::from(snap.duty_permille.min(1_000)) * 300) / 1_000;
        if w > 0 {
            display.fill_solid(
                &Rectangle::new(Point::new(10, 118), Size::new(w, 18)),
                AMBER,
            )?;
        }
        let mut lbl: String<24> = String::new();
        let _ = write!(
            lbl,
            "PWM {:3}%  FAN {:3}%",
            snap.duty_permille / 10,
            snap.fan_pct
        );
        draw_text_bg(
            display,
            &lbl,
            Point::new(98, 130),
            TEXT_MAIN,
            CARD_BG,
            false,
        )?;
    } else {
        draw_text_bg(
            display,
            "Hold L+R (0.9s) to ARM HEATER",
            Point::new(72, 130),
            TEXT_DIM,
            CARD_BG,
            false,
        )?;
    }
    Ok(())
}

fn draw_curve_header<D>(display: &mut D, snap: &UiSnapshot<'_>) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let mut line: String<52> = String::new();
    if matches!(snap.screen, Screen::ReflowActive { .. }) {
        let ph = match snap.reflow_phase {
            ReflowPhase::Preheat => "PRE ",
            ReflowPhase::Soak => "SOAK",
            ReflowPhase::ReflowRamp => "RAMP",
            ReflowPhase::PeakDwell => "PEAK",
            ReflowPhase::Cooldown => "COOL",
            ReflowPhase::Complete => "DONE",
            ReflowPhase::Aborted(ReflowAbortReason::TalExceeded) => "TAL!",
            ReflowPhase::Aborted(ReflowAbortReason::InsufficientPower) => "PWR!",
            ReflowPhase::Aborted(_) => "STOP",
            ReflowPhase::Idle => "IDLE",
        };
        let _ = write!(
            line,
            "{ph} {:3}.{}C TAL:{:3}s/{:3}s {:3}% ",
            snap.plate_display_deci_c / 10,
            (snap.plate_display_deci_c % 10).abs(),
            snap.reflow_plate_tal_s,
            snap.reflow_joint_tal_s,
            snap.duty_permille / 10
        );
    } else {
        let _ = write!(
            line,
            "NOW {:3}.{}C SET {:3}C PWM {:3}% FAN {:3}%",
            snap.plate_display_deci_c / 10,
            (snap.plate_display_deci_c % 10).abs(),
            snap.persisted.config.heat_target_deci_c / 10,
            snap.duty_permille / 10,
            snap.fan_pct
        );
    }
    draw_text_bg(display, &line, Point::new(8, 38), TEXT_MAIN, BG, false)
}

/// Renders one of three vertical strips (`0..3`) of the `278×92` curve plot (`~8,500 px` max).
fn draw_curve_strip<D>(display: &mut D, snap: &UiSnapshot<'_>, strip: u8) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    const PLOT_X: i32 = 34;
    const PLOT_Y: i32 = 46;
    const PLOT_H: i32 = 92;

    let (sx, sw): (i32, u32) = match strip {
        0 => (PLOT_X, 92),
        1 => (PLOT_X + 92, 93),
        _ => (PLOT_X + 185, 93),
    };
    display.fill_solid(
        &Rectangle::new(
            Point::new(sx, PLOT_Y),
            Size::new(sw, PLOT_H.cast_unsigned()),
        ),
        CARD_BG,
    )?;

    // Horizontal grid lines at 100 °C, 200 °C, 300 °C (scale 0..350 °C -> 92 px).
    for temp_c in [100i32, 200, 300] {
        let gy = PLOT_Y + PLOT_H - 1 - (temp_c * (PLOT_H - 2)) / 350;
        display.fill_solid(
            &Rectangle::new(Point::new(sx, gy), Size::new(sw, 1)),
            GRID_LINE,
        )?;
    }

    // Draw Y-axis labels only on strip 0.
    if strip == 0 {
        draw_text_bg(display, "300", Point::new(6, 62), TEXT_DIM, BG, false)?;
        draw_text_bg(display, "200", Point::new(6, 88), TEXT_DIM, BG, false)?;
        draw_text_bg(display, "100", Point::new(6, 114), TEXT_DIM, BG, false)?;
    }

    // Plot recorded points falling inside this vertical strip (2 px per sample).
    let plates = snap.curve.plate_samples();
    let targets = snap.curve.target_samples();
    let strip_end = sx + sw.cast_signed();
    for (idx, (&p_dc, &t_dc)) in plates.iter().zip(targets.iter()).enumerate() {
        let px = PLOT_X + i32::try_from(idx).unwrap_or(0) * 2;
        if px < sx || px + 1 >= strip_end {
            continue;
        }
        if t_dc > 0 {
            let ty = PLOT_Y + PLOT_H - 1 - (i32::from(t_dc).clamp(0, 3_500) * (PLOT_H - 2)) / 3_500;
            display.fill_solid(&Rectangle::new(Point::new(px, ty), Size::new(2, 1)), ACCENT)?;
        }
        let py = PLOT_Y + PLOT_H - 1 - (i32::from(p_dc).clamp(0, 3_500) * (PLOT_H - 2)) / 3_500;
        display.fill_solid(&Rectangle::new(Point::new(px, py), Size::new(2, 2)), ORANGE)?;
    }
    Ok(())
}

fn draw_reflow_select_tabs<D>(display: &mut D, snap: &UiSnapshot<'_>) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let sel = match snap.screen {
        Screen::ReflowSelect { selected } => selected,
        _ => snap.persisted.config.active_profile,
    };
    let items = [
        (ProfileId::Sac305, "SAC305"),
        (ProfileId::Sn63Pb37, "Sn63Pb"),
        (ProfileId::Sn42Bi58, "Sn42Bi"),
        (ProfileId::Custom, "CUSTOM"),
    ];
    for (i, (id, lbl)) in items.iter().enumerate() {
        let x = 6 + i32::try_from(i).unwrap_or(0) * 78;
        let active = *id == sel;
        let fill = if active { CARD_SEL_BG } else { CARD_BG };
        let fg = if active { AMBER } else { TEXT_MAIN };
        let r = Rectangle::new(Point::new(x, 30), Size::new(74, 24));
        display.fill_solid(&r, fill)?;
        draw_border_rect(display, r, if active { AMBER } else { BORDER })?;
        Text::with_alignment(
            lbl,
            Point::new(x + 37, 45),
            MonoTextStyleBuilder::new()
                .font(&FONT_6X10)
                .text_color(fg)
                .background_color(fill)
                .build(),
            Alignment::Center,
        )
        .draw(display)?;
    }
    Ok(())
}

fn draw_reflow_select_body<D>(display: &mut D, snap: &UiSnapshot<'_>) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let id = match snap.screen {
        Screen::ReflowSelect { selected } => selected,
        _ => snap.persisted.config.active_profile,
    };
    let prof = ReflowProfile::for_id(id, snap.persisted.custom_profile);
    let mut l1: String<44> = String::new();
    let mut l2: String<44> = String::new();
    let _ = write!(
        l1,
        "PRE {:3}C  SOAK {:3}C/{:3}s  PEAK {:3}C/{:2}s",
        prof.preheat_end_deci_c / 10,
        prof.soak_end_deci_c / 10,
        prof.soak_duration_s,
        prof.peak_deci_c / 10,
        prof.peak_dwell_s
    );
    let _ = write!(
        l2,
        "LIQ {:3}C  MAX TAL {:3}s   {}",
        prof.liquidus_deci_c / 10,
        prof.tal_max_s,
        if snap.reflow_feasibility.feasible {
            "SUPPLY OK "
        } else {
            "POWER LOW!"
        }
    );
    draw_text_bg(display, &l1, Point::new(8, 76), TEXT_MAIN, BG, false)?;
    let st_col = if snap.reflow_feasibility.feasible {
        GREEN
    } else {
        RED
    };
    draw_text_bg(display, &l2, Point::new(8, 96), st_col, BG, false)
}

fn draw_reflow_ready_body<D>(display: &mut D, snap: &UiSnapshot<'_>) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let id = match snap.screen {
        Screen::ReflowReady { profile } => profile,
        _ => snap.persisted.config.active_profile,
    };
    let prof = ReflowProfile::for_id(id, snap.persisted.custom_profile);
    let mut l1: String<44> = String::new();
    let mut l2: String<44> = String::new();
    let _ = write!(
        l1,
        "PEAK {:3}C ({:2}s)  LIQ {:3}C  TAL<={:3}s",
        prof.peak_deci_c / 10,
        prof.peak_dwell_s,
        prof.liquidus_deci_c / 10,
        prof.tal_max_s
    );
    if snap.reflow_feasibility.feasible {
        #[expect(clippy::cast_possible_truncation, reason = "p_cap clamped 0..=200 W")]
        let w = snap.budget.p_cap_w.clamp(0.0, 200.0) as u16;
        let _ = write!(
            l2,
            "FEASIBLE ON {w:3}W  SIM TAL {:3}s       ",
            snap.reflow_feasibility.sim_tal_s
        );
        draw_text_bg(display, &l1, Point::new(8, 52), TEXT_MAIN, BG, false)?;
        draw_text_bg(display, &l2, Point::new(8, 74), GREEN, BG, false)?;
    } else {
        #[expect(clippy::cast_possible_truncation, reason = "deficit clamped 1..=200 W")]
        let def = snap.reflow_feasibility.deficit_w.clamp(1.0, 200.0) as u16;
        let _ = write!(l2, "REFUSED: NEED +{def:3}W MORE POWER     ");
        draw_text_bg(display, &l1, Point::new(8, 52), TEXT_MAIN, BG, false)?;
        draw_text_bg(display, &l2, Point::new(8, 74), RED, BG, false)?;
    }
    Ok(())
}

fn draw_repair_grid_row<D>(
    display: &mut D,
    snap: &UiSnapshot<'_>,
    row: usize,
) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let sel = match snap.screen {
        Screen::RepairGrid { selected } => selected,
        _ => RepairPresetId::Debonding,
    };
    let y = if row == 0 { 30 } else { 88 };
    for col in 0..2 {
        let idx = row * 2 + col;
        let id = RepairPresetId::ALL[idx];
        let preset = snap.persisted.repair_presets[idx];
        let x = 8 + i32::try_from(col).unwrap_or(0) * 156;
        let active = id == sel;
        let fill = if active { CARD_SEL_BG } else { CARD_BG };
        let rect = Rectangle::new(Point::new(x, y), Size::new(148, 50));
        display.fill_solid(&rect, fill)?;
        draw_border_rect(display, rect, if active { AMBER } else { BORDER })?;
        draw_text_bg(
            display,
            id.name(),
            Point::new(x + 8, y + 18),
            if active { AMBER } else { TEXT_MAIN },
            fill,
            false,
        )?;
        let mut sub: String<22> = String::new();
        let _ = write!(
            sub,
            "{:3}C   {:02}:{:02}",
            preset.target_deci_c / 10,
            preset.duration_s / 60,
            preset.duration_s % 60
        );
        draw_text_bg(
            display,
            &sub,
            Point::new(x + 8, y + 36),
            TEXT_DIM,
            fill,
            false,
        )?;
    }
    Ok(())
}

fn draw_settings_rows<D>(
    display: &mut D,
    snap: &UiSnapshot<'_>,
    start_row: u8,
    end_row: u8,
) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let (selected, scroll_top, editing) = match snap.screen {
        Screen::Settings {
            selected,
            scroll_top,
            editing,
        } => (selected, scroll_top, editing),
        _ => (0, 0, false),
    };

    for vis in start_row..end_row {
        let idx = scroll_top + vis;
        if idx >= SETTINGS_COUNT {
            continue;
        }
        let y = 26 + i32::from(vis) * 24;
        let is_sel = idx == selected;
        let bg = if is_sel { CARD_SEL_BG } else { BG };
        let cell_fill = if is_sel && editing { AMBER } else { bg };
        let cell_ink = if is_sel && editing {
            Rgb565::BLACK
        } else if is_sel {
            AMBER
        } else {
            TEXT_MAIN
        };
        display.fill_solid(&Rectangle::new(Point::new(4, y), Size::new(200, 22)), bg)?;
        display.fill_solid(
            &Rectangle::new(Point::new(204, y), Size::new(112, 22)),
            cell_fill,
        )?;

        let label = setting_label(idx);
        let val = format_setting_value(idx, snap);
        draw_text_bg(
            display,
            label,
            Point::new(10, y + 14),
            if is_sel { TEXT_MAIN } else { TEXT_DIM },
            bg,
            false,
        )?;
        draw_text_bg(
            display,
            &val,
            Point::new(210, y + 14),
            cell_ink,
            cell_fill,
            false,
        )?;
    }
    Ok(())
}

fn draw_custom_rows<D>(
    display: &mut D,
    snap: &UiSnapshot<'_>,
    start_row: u8,
    end_row: u8,
) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let (field_idx, editing) = match snap.screen {
        Screen::ReflowCustom { field_idx, editing } => (field_idx, editing),
        _ => (0, false),
    };
    let scroll_top = field_idx.saturating_sub(4).min(CUSTOM_FIELD_COUNT - 5);
    let p = snap.persisted.custom_profile;
    let labels = [
        "Liquidus Temp",
        "Preheat End",
        "Preheat Ramp",
        "Soak End",
        "Soak Duration",
        "Reflow Ramp",
        "Peak Target",
        "Peak Dwell",
        "Hard Max TAL",
    ];
    for vis in start_row..end_row {
        let idx = scroll_top + vis;
        if idx >= CUSTOM_FIELD_COUNT {
            continue;
        }
        let y = 26 + i32::from(vis) * 24;
        let is_sel = idx == field_idx;
        let bg = if is_sel { CARD_SEL_BG } else { BG };
        let vbg = if is_sel && editing { AMBER } else { bg };
        let vfg = if is_sel && editing {
            Rgb565::BLACK
        } else {
            AMBER
        };
        display.fill_solid(&Rectangle::new(Point::new(4, y), Size::new(206, 22)), bg)?;
        display.fill_solid(&Rectangle::new(Point::new(210, y), Size::new(106, 22)), vbg)?;
        draw_text_bg(
            display,
            labels[usize::from(idx)],
            Point::new(10, y + 14),
            if is_sel { TEXT_MAIN } else { TEXT_DIM },
            bg,
            false,
        )?;
        let mut val: String<16> = String::new();
        match idx {
            0 => {
                let _ = write!(val, "{:3} C", p.liquidus_deci_c / 10);
            }
            1 => {
                let _ = write!(val, "{:3} C", p.preheat_end_deci_c / 10);
            }
            2 => {
                let _ = write!(
                    val,
                    "{}.{} C/s",
                    p.preheat_rate_deci_c_s / 10,
                    p.preheat_rate_deci_c_s % 10
                );
            }
            3 => {
                let _ = write!(val, "{:3} C", p.soak_end_deci_c / 10);
            }
            4 => {
                let _ = write!(val, "{:3} s", p.soak_duration_s);
            }
            5 => {
                let _ = write!(
                    val,
                    "{}.{} C/s",
                    p.reflow_rate_deci_c_s / 10,
                    p.reflow_rate_deci_c_s % 10
                );
            }
            6 => {
                let _ = write!(val, "{:3} C", p.peak_deci_c / 10);
            }
            7 => {
                let _ = write!(val, "{:2} s", p.peak_dwell_s);
            }
            _ => {
                let _ = write!(val, "{:3} s", p.tal_max_s);
            }
        }
        draw_text_bg(display, &val, Point::new(216, y + 14), vfg, vbg, false)?;
    }
    Ok(())
}

fn draw_sysinfo_rows<D>(
    display: &mut D,
    snap: &UiSnapshot<'_>,
    start_row: usize,
    end_row: usize,
) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let mut lines: [String<44>; 6] = core::array::from_fn(|_| String::new());
    let _ = write!(lines[0], "FW    : OpenHP20 v1.0 (HC32F460)");
    let _ = write!(
        lines[1],
        "UPTIME: {}s   VIN: {}.{}V",
        snap.uptime_s,
        snap.vin_mv / 1_000,
        (snap.vin_mv % 1_000) / 100
    );
    let _ = write!(
        lines[2],
        "PLATE : {}.{}C raw  OFS {:+}.{}C",
        snap.plate_raw_deci_c / 10,
        (snap.plate_raw_deci_c % 10).abs(),
        snap.persisted.config.temp_offset_deci_c / 10,
        (snap.persisted.config.temp_offset_deci_c % 10).abs()
    );
    let _ = write!(
        lines[3],
        "SAFETY: act=0x{:03X} lat=0x{:03X}",
        snap.safety.active_faults.bits(),
        snap.safety.latched_faults.bits()
    );
    let _ = write!(
        lines[4],
        "FAN   : {:3}%  BT: {:?}",
        snap.fan_pct, snap.persisted.config.bt_mode
    );
    let _ = write!(
        lines[5],
        "MIN V : {}.{}V  DC CAP: {}W",
        snap.persisted.config.min_voltage_mv / 1_000,
        (snap.persisted.config.min_voltage_mv % 1_000) / 100,
        snap.persisted.config.max_power_dc_w
    );

    for (i, line) in lines.iter().enumerate().take(end_row).skip(start_row) {
        let y = 40 + i32::try_from(i).unwrap_or(0) * 18;
        draw_text_bg(display, line, Point::new(10, y), TEXT_MAIN, BG, false)?;
    }
    Ok(())
}

fn draw_sleep_body<D>(display: &mut D, snap: &UiSnapshot<'_>) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let mut tbuf: String<24> = String::new();
    let _ = write!(
        tbuf,
        "PLATE: {}.{} C  FAN {:3}%",
        snap.plate_display_deci_c / 10,
        (snap.plate_display_deci_c % 10).abs(),
        snap.fan_pct
    );
    if snap.plate_raw_deci_c >= 500 {
        draw_text_bg(
            display,
            "!! CAUTION: HOT PLATE !!",
            Point::new(50, 72),
            ORANGE,
            BG,
            true,
        )?;
        draw_text_bg(display, &tbuf, Point::new(82, 100), AMBER, BG, false)?;
    } else {
        draw_text_bg(
            display,
            "SLEEP MODE",
            Point::new(112, 72),
            TEXT_DIM,
            BG,
            true,
        )?;
        draw_text_bg(display, &tbuf, Point::new(82, 100), TEXT_DIM, BG, false)?;
    }
    Ok(())
}

fn draw_fault_body<D>(display: &mut D, snap: &UiSnapshot<'_>) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let f = snap.safety.latched_faults;
    let name = primary_fault_name(f);
    draw_text_bg(display, name, Point::new(12, 54), RED, BG, true)?;

    let mut info: String<44> = String::new();
    let _ = write!(
        info,
        "PLATE {}.{}C  VIN {}.{}V  FAN {:3}%",
        snap.plate_raw_deci_c / 10,
        (snap.plate_raw_deci_c % 10).abs(),
        snap.vin_mv / 1_000,
        (snap.vin_mv % 1_000) / 100,
        snap.fan_pct
    );
    draw_text_bg(display, &info, Point::new(12, 82), TEXT_MAIN, BG, false)?;

    let recovery = if f.persistent_only().is_empty() {
        "HEATER DISARMED. PRESS KEY TO ACK."
    } else {
        "UNPLUG POWER! INSPECT HARDWARE."
    };
    draw_text_bg(display, recovery, Point::new(12, 108), AMBER, BG, false)
}

fn draw_footer<D>(display: &mut D, page: VisualPage, snap: &UiSnapshot<'_>) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let rect = Rectangle::new(Point::new(0, 148), Size::new(DISPLAY_WIDTH, 24));
    if snap.dfu_progress_pct > 0 {
        display.fill_solid(&rect, BG)?;
        let w = (u32::from(snap.dfu_progress_pct) * DISPLAY_WIDTH) / 100;
        if w > 0 {
            display.fill_solid(
                &Rectangle::new(Point::new(0, 150), Size::new(w, 20)),
                MAGENTA,
            )?;
        }
        draw_text_bg(
            display,
            "ENTERING DFU BOOTLOADER...",
            Point::new(72, 163),
            TEXT_MAIN,
            MAGENTA,
            false,
        )?;
        return Ok(());
    }

    if let Some(toast) = snap.toast {
        display.fill_solid(&rect, AMBER)?;
        let mut msg: String<40> = String::new();
        match toast {
            ToastKind::CoolForDfu => {
                let _ = write!(msg, "COOL PLATE <50C FOR DFU");
            }
            ToastKind::PowerLow { deficit_w } => {
                let _ = write!(msg, "POWER LOW: NEED +{deficit_w}W");
            }
            ToastKind::HeaterStopped => {
                let _ = write!(msg, "EMERGENCY STOP - HEATER OFF");
            }
            ToastKind::Saved => {
                let _ = write!(msg, "SETTINGS SAVED TO NV FLASH");
            }
            ToastKind::FactoryReset => {
                let _ = write!(msg, "FACTORY DEFAULTS RESTORED");
            }
            ToastKind::StartInhibited => {
                let _ = write!(msg, "START BLOCKED (CHECK SUPPLY/CASE)");
            }
        }
        draw_text_bg(
            display,
            &msg,
            Point::new(12, 163),
            Rgb565::BLACK,
            AMBER,
            false,
        )?;
        return Ok(());
    }

    let (hint, bg, fg) = if snap.safety.allow_heater() {
        if matches!(page, VisualPage::HeatNormal | VisualPage::HeatCurve) {
            ("L/R:Temp   L+R:EMERGENCY STOP!", RED, TEXT_MAIN)
        } else {
            ("ANY BUTTON = EMERGENCY STOP!", RED, TEXT_MAIN)
        }
    } else {
        let text = match page {
            VisualPage::Home => "L/R:Select  L+R:Open  Hold L:Sleep",
            VisualPage::HeatNormal | VisualPage::HeatCurve => "L/R:Temp  L+R:View  Hold L:Back",
            VisualPage::ReflowSelect => "L/R:Profile  L+R:Select  Hold L:Back",
            VisualPage::ReflowReady => "Hold L+R:Arm  L+R:Edit  Hold L:Back",
            VisualPage::ReflowCustom | VisualPage::Settings => "L/R:Nav/Val  L+R:Edit  Hold L:Save",
            VisualPage::RepairGrid => "L/R:Preset  L+R:Open  Hold L:Back",
            VisualPage::RepairReady => "L/R:Adj  L+R:T/Time  Hold L+R:Arm",
            VisualPage::Sleep => "Press any button to wake",
            VisualPage::FaultOverlay => "Tap:Ack (if safe)  Hold L+R:DFU",
            _ => "Hold L:Back",
        };
        (text, BG, TEXT_DIM)
    };
    display.fill_solid(&rect, bg)?;
    draw_text_bg(display, hint, Point::new(8, 163), fg, bg, false)
}

const fn unit_char(u: TempUnit) -> char {
    match u {
        TempUnit::Celsius => 'C',
        TempUnit::Fahrenheit => 'F',
    }
}

const fn setting_label(idx: u8) -> &'static str {
    match idx {
        0 => "Temp Unit",
        1 => "Temp Step",
        2 => "Heat Timeout",
        3 => "Max Power",
        4 => "Min Voltage",
        5 => "Temp Offset",
        6 => "Backlight",
        7 => "Buzzer Vol",
        8 => "Sleep Timer",
        9 => "Bluetooth",
        10 => "FW Upgrade",
        11 => "Factory Reset",
        _ => "System Info",
    }
}

fn format_setting_value(idx: u8, snap: &UiSnapshot<'_>) -> String<16> {
    let cfg = snap.persisted.config;
    let mut s: String<16> = String::new();
    match idx {
        0 => {
            let _ = write!(
                s,
                "{}",
                if cfg.temp_unit == TempUnit::Celsius {
                    "Celsius"
                } else {
                    "Fahr."
                }
            );
        }
        1 => {
            let _ = write!(s, "{} C", cfg.temp_step as u8);
        }
        2 => {
            if cfg.max_heat_time_s == 0 {
                let _ = write!(s, "OFF");
            } else {
                let _ = write!(s, "{} min", cfg.max_heat_time_s / 60);
            }
        }
        3 => {
            let w = if snap.supply_mode == SupplyMode::DcBarrel {
                cfg.max_power_dc_w
            } else {
                cfg.max_power_pd_w
            };
            let _ = write!(s, "{w} W");
        }
        4 => {
            let _ = write!(
                s,
                "{}.{} V",
                cfg.min_voltage_mv / 1_000,
                (cfg.min_voltage_mv % 1_000) / 100
            );
        }
        5 => {
            let _ = write!(
                s,
                "{:+}.{} C",
                cfg.temp_offset_deci_c / 10,
                (cfg.temp_offset_deci_c % 10).abs()
            );
        }
        6 => {
            let _ = write!(s, "{}%", cfg.brightness_pct);
        }
        7 => {
            let txt = match cfg.buzzer_level {
                BuzzerLevel::Off => "Off",
                BuzzerLevel::Quiet => "Quiet",
                BuzzerLevel::Medium => "Medium",
                BuzzerLevel::Loud => "Loud",
            };
            let _ = write!(s, "{txt}");
        }
        8 => {
            if cfg.sleep_min == 0 {
                let _ = write!(s, "OFF");
            } else {
                let _ = write!(s, "{} min", cfg.sleep_min);
            }
        }
        9 => {
            let _ = write!(
                s,
                "{}",
                if cfg.bt_mode == BtMode::Off {
                    "OFF"
                } else {
                    "RO TELEM"
                }
            );
        }
        10 => {
            let _ = write!(s, "Enter DFU");
        }
        11 => {
            let _ = write!(s, "Reset All");
        }
        _ => {
            let _ = write!(s, "View ->");
        }
    }
    s
}

const fn primary_fault_name(f: FaultFlags) -> &'static str {
    if f.contains(FaultFlags::ADC_OR_GATE_FAULT) {
        "ADC / GATE / WELDED FET"
    } else if f.contains(FaultFlags::HEATER_SHORT) {
        "HEATER SHORT CIRCUIT"
    } else if f.contains(FaultFlags::THERMAL_RUNAWAY) {
        "THERMAL RUNAWAY"
    } else if f.contains(FaultFlags::THERMOCOUPLE_FAULT) {
        "THERMOCOUPLE FAULT"
    } else if f.contains(FaultFlags::PLATE_OVERTEMP) {
        "PLATE OVERTEMP"
    } else if f.contains(FaultFlags::OVERVOLTAGE) {
        "INPUT OVERVOLTAGE"
    } else if f.contains(FaultFlags::HEATER_OPEN) {
        "HEATER OPEN CIRCUIT"
    } else if f.contains(FaultFlags::FAN_FAULT) {
        "COOLING FAN FAULT"
    } else if f.contains(FaultFlags::NTC_FAULT) {
        "CASE NTC FAULT"
    } else if f.contains(FaultFlags::CASE_OVERTEMP) {
        "CASE OVERTEMP"
    } else if f.contains(FaultFlags::UNDERVOLTAGE) {
        "SUPPLY UNDERVOLTAGE"
    } else if f.contains(FaultFlags::HEATING_TIMEOUT) {
        "HEATING TIMEOUT"
    } else {
        "UNKNOWN FAULT"
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::{AppController, AppTickInput};
    use crate::gestures::ButtonLevels;
    use crate::ui::DISPLAY_HEIGHT;

    struct SliceBudgetTarget {
        pixels_this_slice: usize,
        oob: usize,
    }

    impl OriginDimensions for SliceBudgetTarget {
        fn size(&self) -> Size {
            Size::new(DISPLAY_WIDTH, DISPLAY_HEIGHT)
        }
    }

    impl DrawTarget for SliceBudgetTarget {
        type Color = Rgb565;
        type Error = core::convert::Infallible;

        fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
        where
            I: IntoIterator<Item = Pixel<Self::Color>>,
        {
            for Pixel(pt, _) in pixels {
                if pt.x < 0
                    || pt.y < 0
                    || pt.x >= DISPLAY_WIDTH.cast_signed()
                    || pt.y >= DISPLAY_HEIGHT.cast_signed()
                {
                    self.oob += 1;
                } else {
                    self.pixels_this_slice += 1;
                }
            }
            Ok(())
        }
    }

    #[test]
    fn every_screen_renders_within_320x172_and_stays_under_slice_budget() {
        let mut app = AppController::new(crate::config::PersistedState::default(), Some(250));
        let _ = app.tick(AppTickInput {
            dt_ms: 20,
            buttons: ButtonLevels::BOTH_UP,
            isr_stop_latched: false,
            adc_ok: true,
            disarmed_pins_off_ok: true,
            plate_raw_deci_c: 265,
            tc_mv: 50,
            ntc_raw: 2048,
            ntc_deci_c: Some(250),
            vin_mv: 28_000,
            idle_vin_mv: 28_000,
            curr_raw: 0,
            curr_ma: 0,
            fan_sense_mv: 0,
            supply_mode: SupplyMode::UsbPd {
                max_current_ma: 5_000,
            },
        });
        let base_snap = app.ui_snapshot();

        let screens = [
            Screen::Home {
                selected: HomeTile::Heat,
            },
            Screen::Heat { active: false },
            Screen::ReflowSelect {
                selected: ProfileId::Sac305,
            },
            Screen::ReflowReady {
                profile: ProfileId::Sac305,
            },
            Screen::ReflowCustom {
                field_idx: 2,
                editing: true,
            },
            Screen::ReflowActive {
                profile: ProfileId::Sac305,
            },
            Screen::RepairGrid {
                selected: RepairPresetId::Reballing,
            },
            Screen::RepairReady {
                preset: RepairPresetId::Debonding,
                focus: RepairFocus::Time,
            },
            Screen::RepairActive {
                preset: RepairPresetId::Debonding,
            },
            Screen::Settings {
                selected: 3,
                scroll_top: 0,
                editing: true,
            },
            Screen::SystemInfo,
            Screen::Sleep,
        ];

        let mut renderer = UiRenderer::new();
        for screen in screens {
            let mut snap = base_snap;
            snap.screen = screen;

            // Render all 9 transition slices + 4 steady-state phases.
            for step in 0..13 {
                let mut target = SliceBudgetTarget {
                    pixels_this_slice: 0,
                    oob: 0,
                };
                let _ = renderer.render_slice(&mut target, &snap).expect("render");
                assert_eq!(target.oob, 0, "OOB pixels on {screen:?} step {step}");
                assert!(
                    target.pixels_this_slice <= 19_000,
                    "slice too heavy on {screen:?} step {step}: {} px",
                    target.pixels_this_slice
                );
            }
            // Steady-state unchanged ticks must emit ZERO pixels (proves zero flicker!).
            for idle_step in 0..4 {
                let mut target = SliceBudgetTarget {
                    pixels_this_slice: 0,
                    oob: 0,
                };
                let _ = renderer.render_slice(&mut target, &snap).expect("idle");
                assert_eq!(
                    target.pixels_this_slice, 0,
                    "expected zero redraw pixels when idle on {screen:?} phase {idle_step}"
                );
            }
        }
        let mut fault_snap = base_snap;
        fault_snap.safety.latched_faults = FaultFlags::THERMAL_RUNAWAY;
        for _ in 0..6 {
            let mut target = SliceBudgetTarget {
                pixels_this_slice: 0,
                oob: 0,
            };
            let _ = renderer
                .render_slice(&mut target, &fault_snap)
                .expect("fault");
            assert_eq!(target.oob, 0);
        }
    }
}
