//! `OpenHP20` v1.0 firmware for Alientek HP20 (`HC32F460`).
//!
//! Implements the Stage 2 integrated architecture from `docs/design-v1.md`:
//! - `1 kHz` `SysTick` ISR: 20 ms button debounce, buzzer shutoff, and instant ISR emergency STOP.
//! - `50 Hz` (`20 ms`) base loop: `ADC1` timeout-checked sampling, `SafetySupervisor`,
//!   `AppController` (25 Hz power-domain PID + reflow/repair/fan), sliced `320×172` LCD UI,
//!   non-blocking USB CDC-ACM ring buffer + TX-only Bluetooth, and single-point `M4_WDT` feed.
//! - Stage 2 safety: `Min Voltage = 15 V` locks out 5 V USB, and `PC15` stays strictly `LOW`.

#![no_std]
#![no_main]

use core::{
    cell::UnsafeCell,
    fmt::Write,
    panic::PanicInfo,
    sync::atomic::{AtomicI16, AtomicU16, AtomicU32, Ordering},
};
use cortex_m::singleton;
use cortex_m_rt::{ExceptionFrame, entry, exception};
use heapless::String;
use hp20_core::{
    app::{AppAction, AppController, AppTickInput, LedPattern, SoundCue},
    config::{BtMode, BuzzerLevel, PersistedState, RepairPresetId},
    gestures::{ButtonLevels, EmergencyStopDetector, StopAction, StopMode},
    pid::SupplyTracker,
    sensors,
    storage::{FlashBackend, FlashLog},
    telemetry::{self, TelemetryFrame},
    ui_v1::{RenderProgress, UiRenderer},
};
use hp20_hal::{
    adc::{Adc1, AdcRawSample},
    backlight,
    bt::BtTx,
    buttons,
    buzzer::{self, Volume},
    ch224q,
    clock::{self, BreadcrumbReason, CrashBreadcrumbs},
    display::Gc9307Display,
    fan, flash,
    gpio::{self, Level},
    heater::{self, Heater},
    regs,
    rgb::{self, Rgb},
    usb::{self, Hp20UsbBus},
    wdt,
};
use usb_device::prelude::{StringDescriptors, UsbDevice, UsbDeviceBuilder, UsbError, UsbVidPid};
use usbd_serial::{SerialPort, USB_CLASS_CDC};

const APP_BASE_ADDR: u32 = 0x0000_A000;
const SCB_VTOR: usize = 0xE000_ED08;
const BOOTLOADER_BASE: usize = 0x0000_0000;
const BOOTLOADER_LEN: usize = 0xA000;
const BASE_LOOP_MS: u32 = 20;
const BT_SETTLE_MS: u32 = 300;
const HOT_BLOCK_DECI_C: i16 = 500;

/// Single-core ISR-shared emergency STOP detector guarded by `cortex_m::interrupt::free`.
struct IsrStopCell(UnsafeCell<EmergencyStopDetector>);

// SAFETY: HC32F460 is single-core; all accesses happen inside `SysTick` or `interrupt::free`.
unsafe impl Sync for IsrStopCell {}

static ISR_STOP: IsrStopCell = IsrStopCell(UnsafeCell::new(EmergencyStopDetector::new()));

/// Live diagnostic snapshots stored in atomics so Panic / `HardFault` can write `SRAM_RET` breadcrumbs.
static LIVE_PLATE_DECI_C: AtomicI16 = AtomicI16::new(250);
static LIVE_VIN_MV: AtomicU16 = AtomicU16::new(0);
static LIVE_FAULT_BITS: AtomicU16 = AtomicU16::new(0);
static LIVE_UPTIME_S: AtomicU32 = AtomicU32::new(0);

/// Adapter exposing `hp20-hal::flash` (Sectors 61–62) to `hp20_core::storage::FlashLog`.
struct EfmFlash;

impl FlashBackend for EfmFlash {
    type Error = flash::FlashError;

    fn read_words(&self, addr: usize, dst: &mut [u32]) -> Result<(), Self::Error> {
        flash::read_words(addr, dst)
    }

    fn write_words(&mut self, addr: usize, words: &[u32]) -> Result<(), Self::Error> {
        flash::write_words(addr, words)
    }

    fn erase_sector(&mut self, sector_addr: usize) -> Result<(), Self::Error> {
        flash::erase_sector(sector_addr)
    }
}

/// Non-blocking USB TX ring buffer (drops oldest bytes on overflow; never feeds WDT).
struct UsbTxRing {
    buf: [u8; 512],
    head: usize,
    tail: usize,
    dropped_frames: u32,
}

impl UsbTxRing {
    const fn new() -> Self {
        Self {
            buf: [0; 512],
            head: 0,
            tail: 0,
            dropped_frames: 0,
        }
    }

    fn len(&self) -> usize {
        (self.head + self.buf.len() - self.tail) % self.buf.len()
    }

    fn free(&self) -> usize {
        (self.buf.len() - 1).saturating_sub(self.len())
    }

    /// Enqueues `data`, dropping oldest queued bytes if needed so fresh frames always fit.
    fn push_drop_oldest(&mut self, data: &[u8]) {
        if data.len() >= self.buf.len() {
            return;
        }
        if data.len() > self.free() {
            let need = data.len() - self.free();
            self.tail = (self.tail + need) % self.buf.len();
            self.dropped_frames = self.dropped_frames.saturating_add(1);
        }
        for &b in data {
            self.buf[self.head] = b;
            self.head = (self.head + 1) % self.buf.len();
        }
    }

    /// Drains queued bytes into USB CDC-ACM without blocking or feeding WDT.
    fn drain(
        &mut self,
        usb_dev: &mut UsbDevice<'_, Hp20UsbBus>,
        serial: &mut SerialPort<'_, Hp20UsbBus>,
    ) {
        for _ in 0..4 {
            let _ = usb_dev.poll(&mut [serial]);
            usb::ensure_out_endpoints_armed();
            if self.head == self.tail {
                break;
            }
            let contiguous_end = if self.head > self.tail {
                self.head
            } else {
                self.buf.len()
            };
            let chunk_len = (contiguous_end - self.tail).min(60);
            match serial.write(&self.buf[self.tail..self.tail + chunk_len]) {
                Ok(n) if n > 0 => {
                    self.tail = (self.tail + n) % self.buf.len();
                }
                Ok(_) | Err(UsbError::WouldBlock) => break,
                Err(_) => {
                    // Host disconnected; clear ring so future connects start fresh.
                    self.head = 0;
                    self.tail = 0;
                    break;
                }
            }
        }
    }
}

/// Boot diagnostics and loop timing counters exposed via USB `status`.
struct RuntimeDiag {
    reset_cause: u16,
    boot_breadcrumbs: Option<CrashBreadcrumbs>,
    worst_loop_ms: u32,
    stream_csv: bool,
    nv_saves: u32,
    nv_errors: u32,
    adc_timeouts: u32,
    prev_stop_mode: StopMode,
    prev_backlight: u8,
    applied_bt_mode: Option<BtMode>,
}

/// Non-blocking multi-tone piezo cue sequencer stepped at `50 Hz`.
struct SoundPlayer {
    steps: [(u16, u16); 3],
    idx: usize,
    count: usize,
    delay_ms: u16,
    vol: Volume,
}

impl SoundPlayer {
    const fn new() -> Self {
        Self {
            steps: [(0, 0); 3],
            idx: 0,
            count: 0,
            delay_ms: 0,
            vol: Volume::Medium,
        }
    }

    fn trigger(&mut self, cue: SoundCue, level: BuzzerLevel) {
        if cue == SoundCue::None {
            return;
        }
        let vol = if cue == SoundCue::FaultAlarm {
            Volume::Loud // Safety alarm always overrides Off/Quiet (Section 7.3).
        } else {
            match level {
                BuzzerLevel::Off => return,
                BuzzerLevel::Quiet => Volume::Quiet,
                BuzzerLevel::Medium => Volume::Medium,
                BuzzerLevel::Loud => Volume::Loud,
            }
        };
        self.vol = vol;
        self.idx = 0;
        self.delay_ms = 0;
        match cue {
            SoundCue::None => self.count = 0,
            SoundCue::KeyTap => {
                self.steps[0] = (2_400, 12);
                self.count = 1;
            }
            SoundCue::ConfirmRise => {
                self.steps[0] = (2_200, 35);
                self.steps[1] = (3_000, 45);
                self.count = 2;
            }
            SoundCue::BackFall => {
                self.steps[0] = (2_800, 35);
                self.steps[1] = (2_000, 50);
                self.count = 2;
            }
            SoundCue::TenSecondsLeft => {
                self.steps[0] = (2_700, 80);
                self.count = 1;
            }
            SoundCue::CompleteFanfare => {
                self.steps = [(2_200, 60), (2_700, 60), (3_300, 120)];
                self.count = 3;
            }
            SoundCue::FaultAlarm => {
                self.steps = [(2_700, 140), (2_700, 140), (2_700, 220)];
                self.count = 3;
            }
        }
    }

    fn step_20ms(&mut self) {
        if self.idx >= self.count {
            return;
        }
        if self.delay_ms > 0 {
            self.delay_ms = self.delay_ms.saturating_sub(20);
            return;
        }
        let (freq, dur) = self.steps[self.idx];
        buzzer::beep(freq, dur, self.vol);
        self.idx += 1;
        self.delay_ms = dur.saturating_add(40);
    }
}

#[exception]
fn SysTick() {
    buttons::on_systick_1ms();
    buzzer::on_systick_1ms();

    let snap = buttons::take_snapshot();
    let levels = ButtonLevels {
        left: snap.left_pressed,
        right: snap.right_pressed,
    };
    // SAFETY: Single-core Cortex-M4; `SysTick` is the sole ISR accessing `ISR_STOP`,
    // and main loop accesses it only inside `cortex_m::interrupt::free`.
    let action = unsafe { (&mut *ISR_STOP.0.get()).tick(levels, 1) };
    if action == StopAction::CutHeaterNow {
        heater::trigger_emergency_stop_from_isr();
    }
}

#[entry]
fn main() -> ! {
    // 1. Lock all power outputs OFF before touching clocks or peripherals.
    gpio::force_heater_safe_off();

    // 2. Relocate vector table to application base (0x0000_A000).
    // SAFETY: Application vector table is linked at `APP_BASE_ADDR` (256-byte aligned).
    unsafe {
        regs::write_u32(SCB_VTOR, APP_BASE_ADDR);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
    }

    // 3. Configure 200 MHz clock tree, capture reset cause & crash breadcrumbs, and lock heater OFF.
    clock::init_200mhz();
    let reset_cause = clock::read_and_clear_reset_cause();
    let boot_breadcrumbs = clock::read_breadcrumbs();
    clock::clear_breadcrumbs();
    let heater = Heater::new_safe_off();

    // 4. Bring up peripherals (< 250 ms to HOME; zero boot animation).
    buttons::init_systick_1khz();
    buzzer::init();
    let mut adc = Adc1::init();
    ch224q::init();
    fan::init();
    rgb::init();
    let bt = BtTx::new_disconnected();

    // Load A/B ping-pong NV flash state from Sectors 61-62.
    let efm = EfmFlash;
    let (nv_log, _) = FlashLog::load(&efm).expect("NV sectors 61-62 readable");
    let persisted = *nv_log.state();

    // Initial ADC sample to latch room ambient estimate before starting AppController.
    let init_ntc = adc
        .read_averaged()
        .ok()
        .and_then(|s| sensors::ntc_raw_to_deci_c(s.ntc_raw));
    let app = AppController::new(persisted, init_ntc);
    let supply = SupplyTracker::new();
    let display = Gc9307Display::init();
    let renderer = UiRenderer::new();
    backlight::init(persisted.config.brightness_pct);

    // 5. Bring up USB Full-Speed CDC-ACM console (/dev/openhp20).
    let ep_memory = singleton!(: [u32; 512] = [0; 512]).expect("USB EP memory singleton");
    let usb_bus = usb::new_bus(ep_memory);
    let mut serial = SerialPort::new(&usb_bus);
    let mut usb_dev = UsbDeviceBuilder::new(&usb_bus, UsbVidPid(0x1209, 0x4850))
        .strings(&[StringDescriptors::default()
            .manufacturer("OpenHP20")
            .product("OpenHP20 v1.0")
            .serial_number("OPENHP20-01")])
        .expect("USB string descriptors")
        .device_class(USB_CLASS_CDC)
        .max_packet_size_0(64)
        .expect("valid EP0 packet size")
        .build();
    usb::post_init_hc32f460();

    // 6. Start ~2.68 s hardware reset watchdog after peripheral bring-up.
    wdt::init_2680ms();

    let mut rt = RuntimeState {
        heater,
        adc,
        bt,
        efm,
        nv_log,
        app,
        supply,
        display,
        renderer,
        sound_player: SoundPlayer::new(),
        usb_tx: UsbTxRing::new(),
        cmd_buf: String::new(),
        last_sample: AdcRawSample {
            tc_raw: 0,
            ntc_raw: 2048,
            current_raw: 0,
            vin_raw: 560,
            fan_raw: 0,
        },
        tick_div: 0,
        ui_more_slices: true,
        diag: RuntimeDiag {
            reset_cause,
            boot_breadcrumbs,
            worst_loop_ms: 0,
            stream_csv: false,
            nv_saves: 0,
            nv_errors: 0,
            adc_timeouts: 0,
            prev_stop_mode: StopMode::Disabled,
            prev_backlight: persisted.config.brightness_pct,
            applied_bt_mode: None,
        },
    };

    let mut last_tick_ms = buttons::millis();

    loop {
        poll_usb_rx(&mut usb_dev, &mut serial, &mut rt);
        rt.usb_tx.drain(&mut usb_dev, &mut serial);
        rt.bt.drain_nonblocking();

        let now = buttons::millis();
        let dt_u32 = now.wrapping_sub(last_tick_ms);
        if dt_u32 < BASE_LOOP_MS {
            clock::delay_us(200);
            continue;
        }
        last_tick_ms = now;
        let dt_ms = dt_u32.min(200) as u16;

        run_base_tick(&mut rt, now, dt_ms);
    }
}

struct RuntimeState {
    heater: Heater,
    adc: Adc1,
    bt: BtTx,
    efm: EfmFlash,
    nv_log: FlashLog,
    app: AppController,
    supply: SupplyTracker,
    display: Gc9307Display,
    renderer: UiRenderer,
    sound_player: SoundPlayer,
    usb_tx: UsbTxRing,
    cmd_buf: String<64>,
    last_sample: AdcRawSample,
    tick_div: u32,
    ui_more_slices: bool,
    diag: RuntimeDiag,
}

fn run_base_tick(rt: &mut RuntimeState, now: u32, dt_ms: u16) {
    let loop_start = now;
    rt.tick_div = rt.tick_div.wrapping_add(1);

    let wanted_bt = rt.app.persisted().config.bt_mode;
    if now >= BT_SETTLE_MS && rt.diag.applied_bt_mode != Some(wanted_bt) {
        match wanted_bt {
            BtMode::Off => rt.bt.disable_radio_and_gate(),
            BtMode::ReadOnly => rt.bt.enable_readonly_telemetry(),
        }
        rt.diag.applied_bt_mode = Some(wanted_bt);
    }
    rt.bt.step_20ms(dt_ms);

    let adc_ok = if let Ok(sample) = rt.adc.read_averaged() {
        rt.last_sample = sample;
        true
    } else {
        rt.diag.adc_timeouts = rt.diag.adc_timeouts.saturating_add(1);
        false
    };

    let tc_mv = sensors::adc_to_mv(rt.last_sample.tc_raw);
    let ntc_deci_c = sensors::ntc_raw_to_deci_c(rt.last_sample.ntc_raw);
    let vin_mv = sensors::adc_to_vin_mv(rt.last_sample.vin_raw);
    let fan_sense_mv = sensors::adc_to_mv(rt.last_sample.fan_raw);
    let curr_ma = sensors::adc_to_curr_ma(rt.last_sample.current_raw);
    let tc_deci_c = sensors::thermocouple_mv_to_deci_c(tc_mv);
    let plate_raw_deci_c = tc_deci_c + ntc_deci_c.map_or(0, |ntc| ntc - 250);

    if rt.tick_div.is_multiple_of(50) {
        let pd_ma = ch224q::read_pd_info().map(|p| p.max_current_ma);
        rt.supply.on_pd_poll(pd_ma, vin_mv);
    }
    if !rt.heater.is_armed() {
        rt.supply.record_idle_voltage(vin_mv);
    }

    let btn = buttons::take_snapshot();
    let levels = ButtonLevels {
        left: btn.left_pressed,
        right: btn.right_pressed,
    };
    let out = rt.app.tick(AppTickInput {
        dt_ms,
        buttons: levels,
        isr_stop_latched: heater::is_stop_latched(),
        adc_ok,
        disarmed_pins_off_ok: rt.heater.pins_all_off(),
        plate_raw_deci_c,
        tc_mv,
        ntc_raw: rt.last_sample.ntc_raw,
        ntc_deci_c,
        vin_mv,
        idle_vin_mv: rt.supply.open_circuit_vin_mv(),
        curr_raw: rt.last_sample.current_raw,
        curr_ma,
        fan_sense_mv,
        supply_mode: rt.supply.mode(),
    });

    apply_heater_and_stop(
        &mut rt.heater,
        out.allow_heater,
        out.heater_duty_permille,
        out.stop_mode,
        levels,
        &mut rt.diag,
    );
    fan::set_percent(out.fan_duty_pct);

    if out.backlight_pct != rt.diag.prev_backlight {
        backlight::set_percent(out.backlight_pct);
        rt.diag.prev_backlight = out.backlight_pct;
    }
    rt.sound_player
        .trigger(out.sound, rt.app.persisted().config.buzzer_level);
    rt.sound_player.step_20ms();

    LIVE_PLATE_DECI_C.store(plate_raw_deci_c, Ordering::Relaxed);
    LIVE_VIN_MV.store(vin_mv, Ordering::Relaxed);
    LIVE_FAULT_BITS.store(out.safety.latched_faults.bits(), Ordering::Relaxed);
    LIVE_UPTIME_S.store(now / 1_000, Ordering::Relaxed);

    handle_app_action(
        out.action,
        &mut rt.efm,
        &mut rt.nv_log,
        *rt.app.persisted(),
        &mut rt.heater,
        plate_raw_deci_c,
        vin_mv,
        &mut rt.diag,
    );

    // Sliced 320x172 LCD refresh: runs every 20 ms tick because steady-state widgets are
    // dirty-cached (zero SPI traffic when unchanged, instant <20 ms response to button presses!).
    {
        let snap = rt.app.ui_snapshot();
        rt.ui_more_slices = matches!(
            rt.renderer.render_slice(&mut rt.display, &snap),
            Ok(RenderProgress::MoreSlicesPending)
        );
    }
    if rt.tick_div.is_multiple_of(5) {
        rgb::set_color(eval_led_rgb(out.led, now));
    }

    emit_periodic_telemetry(rt, now, plate_raw_deci_c, ntc_deci_c, vin_mv, curr_ma, &out);

    let elapsed_ms = buttons::millis().wrapping_sub(loop_start);
    if elapsed_ms > rt.diag.worst_loop_ms {
        rt.diag.worst_loop_ms = elapsed_ms;
    }

    // Single-point hardware watchdog feed after a complete safety pass (Section 4.3).
    wdt::feed();
}

fn emit_periodic_telemetry(
    rt: &mut RuntimeState,
    now: u32,
    plate_raw_deci_c: i16,
    ntc_deci_c: Option<i16>,
    vin_mv: u16,
    curr_ma: u16,
    out: &hp20_core::app::AppTickOutput,
) {
    let emit_usb = rt.diag.stream_csv && rt.tick_div.is_multiple_of(2);
    let emit_bt = rt.bt.is_enabled() && rt.tick_div.is_multiple_of(25);
    if !emit_usb && !emit_bt {
        return;
    }
    let line = telemetry::format_frame(TelemetryFrame {
        uptime_s: now / 1_000,
        state: out.safety.state,
        plate_deci_c: plate_raw_deci_c,
        target_deci_c: out.active_target_deci_c,
        case_deci_c: ntc_deci_c,
        vin_mv,
        curr_ma,
        duty_permille: out.heater_duty_permille,
        fan_pct: out.fan_duty_pct,
        active_faults: out.safety.active_faults,
        latched_faults: out.safety.latched_faults,
    });
    if emit_usb {
        rt.usb_tx.push_drop_oldest(line.as_bytes());
    }
    if emit_bt {
        rt.bt.enqueue_bytes(line.as_bytes());
    }
}

fn apply_heater_and_stop(
    heater: &mut Heater,
    allow_heater: bool,
    duty_permille: u16,
    stop_mode: StopMode,
    levels: ButtonLevels,
    diag: &mut RuntimeDiag,
) {
    if stop_mode != diag.prev_stop_mode {
        cortex_m::interrupt::free(|_| {
            // SAFETY: Single-core Cortex-M4 inside `interrupt::free`.
            let det = unsafe { &mut *ISR_STOP.0.get() };
            if stop_mode == StopMode::Disabled {
                det.disarm();
            } else {
                det.arm(stop_mode, levels);
            }
        });
        diag.prev_stop_mode = stop_mode;
    }

    if allow_heater {
        if !heater.is_armed() {
            heater.arm();
        }
        let _ = heater.set_power_permille(duty_permille);
    } else if heater.is_armed() || heater.power_permille() != 0 {
        heater.disarm();
    }
}

#[expect(
    clippy::too_many_arguments,
    reason = "explicit hardware action handler"
)]
fn handle_app_action(
    action: AppAction,
    efm: &mut EfmFlash,
    nv_log: &mut FlashLog,
    state: PersistedState,
    heater: &mut Heater,
    plate_raw_deci_c: i16,
    vin_mv: u16,
    diag: &mut RuntimeDiag,
) {
    match action {
        AppAction::None => {}
        AppAction::SaveNv => {
            // Section 5 write gate: disarmed, all pins OFF, Vin >= 4.5 V.
            if !heater.is_armed() && heater.pins_all_off() && vin_mv >= 4_500 {
                wdt::feed();
                let res = save_changed_records(nv_log, efm, state);
                match res {
                    Ok(()) => diag.nv_saves = diag.nv_saves.saturating_add(1),
                    Err(_) => diag.nv_errors = diag.nv_errors.saturating_add(1),
                }
                wdt::feed();
            }
        }
        AppAction::FactoryResetNv => {
            if !heater.is_armed() && heater.pins_all_off() && vin_mv >= 4_500 {
                wdt::feed();
                match nv_log.factory_reset(efm) {
                    Ok(()) => diag.nv_saves = diag.nv_saves.saturating_add(1),
                    Err(_) => diag.nv_errors = diag.nv_errors.saturating_add(1),
                }
                wdt::feed();
            }
        }
        AppAction::EnterDfu => {
            if !heater.is_armed() && plate_raw_deci_c < HOT_BLOCK_DECI_C {
                heater.disarm();
                fan::set_percent(0);
                buzzer::silence();
                rgb::set_color(Rgb::new(50, 0, 50));
                clock::enter_usb_bootloader();
            }
        }
    }
}

fn save_changed_records(
    nv_log: &mut FlashLog,
    efm: &mut EfmFlash,
    state: PersistedState,
) -> Result<(), hp20_core::storage::StorageError> {
    nv_log.save_config(efm, state.config)?;
    nv_log.save_custom_profile(efm, state.custom_profile)?;
    for id in RepairPresetId::ALL {
        nv_log.save_repair_preset(efm, id, state.repair_presets[id.index()])?;
    }
    nv_log.save_fault(efm, state.fault)?;
    Ok(())
}

fn eval_led_rgb(pattern: LedPattern, now_ms: u32) -> Rgb {
    match pattern {
        LedPattern::FaultStrobeRed => {
            if (now_ms / 250).is_multiple_of(2) {
                Rgb::new(90, 0, 0)
            } else {
                Rgb::new(4, 0, 0)
            }
        }
        LedPattern::DfuMagenta => Rgb::new(60, 0, 60),
        LedPattern::ArmingRamp(pct) => {
            let p = u16::from(pct.min(100));
            #[expect(clippy::cast_possible_truncation, reason = "scaled to 0..=80")]
            let g = (40 - (p * 20) / 100) as u8;
            #[expect(clippy::cast_possible_truncation, reason = "scaled to 0..=40")]
            let b = (40 - (p * 40) / 100) as u8;
            Rgb::new(70, g, b)
        }
        LedPattern::HeatingBreath => {
            let phase = (now_ms / 25) % 80;
            let tri = if phase < 40 { phase } else { 80 - phase };
            #[expect(clippy::cast_possible_truncation, reason = "tri <= 40")]
            let r = 35 + (tri as u8);
            #[expect(clippy::cast_possible_truncation, reason = "tri <= 40")]
            let g = 6 + (tri as u8) / 3;
            Rgb::new(r, g, 0)
        }
        LedPattern::AtTargetAmber => Rgb::new(65, 32, 0),
        LedPattern::HotPlatePulse => {
            let phase = (now_ms / 40) % 50;
            let tri = if phase < 25 { phase } else { 50 - phase };
            #[expect(clippy::cast_possible_truncation, reason = "tri <= 25")]
            let r = 16 + (tri as u8) * 2;
            #[expect(clippy::cast_possible_truncation, reason = "tri <= 25")]
            let g = 4 + (tri as u8) / 2;
            Rgb::new(r, g, 0)
        }
        LedPattern::UndervoltageYellow => Rgb::new(28, 22, 0),
        LedPattern::CoolIdleTeal => Rgb::new(0, 26, 16),
    }
}

fn poll_usb_rx(
    usb_dev: &mut UsbDevice<'_, Hp20UsbBus>,
    serial: &mut SerialPort<'_, Hp20UsbBus>,
    rt: &mut RuntimeState,
) {
    let mut rx_buf = [0u8; 64];
    for _ in 0..4 {
        let polled = usb_dev.poll(&mut [serial]);
        usb::ensure_out_endpoints_armed();
        if !polled {
            break;
        }
        if let Ok(count) = serial.read(&mut rx_buf) {
            for &b in &rx_buf[..count] {
                match b {
                    b'\r' | b'\n' => {
                        if !rt.cmd_buf.is_empty() {
                            let cmd_copy = rt.cmd_buf.clone();
                            rt.cmd_buf.clear();
                            handle_usb_cmd(cmd_copy.as_str(), usb_dev, serial, rt);
                        }
                    }
                    0x08 | 0x7F => {
                        let _ = rt.cmd_buf.pop();
                    }
                    0x20..=0x7E => {
                        let _ = rt.cmd_buf.push(char::from(b));
                    }
                    _ => {}
                }
            }
        }
    }
}

fn handle_usb_cmd(
    line: &str,
    usb_dev: &mut UsbDevice<'_, Hp20UsbBus>,
    serial: &mut SerialPort<'_, Hp20UsbBus>,
    rt: &mut RuntimeState,
) {
    let cmd = line.trim();
    let mut out: String<192> = String::new();

    match cmd {
        "help" => {
            rt.usb_tx.push_drop_oldest(
                b"OpenHP20 v1.0 Console (Stage 2)\r\n\
                  Commands: help, status, csv, stream on|off, heater, wdt, dumpboot, boot, reboot\r\n",
            );
        }
        "status" => write_status_line(&mut out, rt),
        "csv" => {
            let snap = rt.app.ui_snapshot();
            let frame = telemetry::format_frame(TelemetryFrame {
                uptime_s: snap.uptime_s,
                state: snap.safety.state,
                plate_deci_c: snap.plate_raw_deci_c,
                target_deci_c: 0,
                case_deci_c: snap.ntc_deci_c,
                vin_mv: snap.vin_mv,
                curr_ma: 0,
                duty_permille: snap.duty_permille,
                fan_pct: snap.fan_pct,
                active_faults: snap.safety.active_faults,
                latched_faults: snap.safety.latched_faults,
            });
            rt.usb_tx.push_drop_oldest(frame.as_bytes());
        }
        "stream on" => {
            rt.diag.stream_csv = true;
            rt.usb_tx.push_drop_oldest(b"OK stream=on (25Hz)\r\n");
        }
        "stream off" => {
            rt.diag.stream_csv = false;
            rt.usb_tx.push_drop_oldest(b"OK stream=off\r\n");
        }
        "heater" => {
            let (pa6, pb8, pc15) = rt.heater.pin_levels();
            let _ = write!(
                out,
                "OK heater armed={} stop_latch={} power={} PA6={} PB8={} PC15={}\r\n",
                rt.heater.is_armed(),
                heater::is_stop_latched(),
                rt.heater.power_permille(),
                active_low_str(pa6),
                active_low_str(pb8),
                match pc15 {
                    Level::Low => "LOW(OFF)",
                    Level::High => "HIGH(ON)",
                },
            );
            rt.usb_tx.push_drop_oldest(out.as_bytes());
        }
        "wdt" => {
            let cnt = wdt::counter();
            let _ = write!(out, "OK wdt cnt=0x{cnt:04X}\r\n");
            rt.usb_tx.push_drop_oldest(out.as_bytes());
        }
        "dumpboot" | "boot" | "bootloader" | "reboot" => {
            let plate_raw = rt.app.ui_snapshot().plate_raw_deci_c;
            handle_gated_system_cmd(cmd, usb_dev, serial, rt, plate_raw);
        }
        _ => {
            let _ = write!(out, "ERR unknown command '{cmd}'\r\n");
            rt.usb_tx.push_drop_oldest(out.as_bytes());
        }
    }
}

fn write_status_line(out: &mut String<192>, rt: &mut RuntimeState) {
    let snap = rt.app.ui_snapshot();
    let bc_reason = rt.diag.boot_breadcrumbs.map_or(0, |b| b.reason);
    let _ = write!(
        out,
        "plate_dC={} case_dC={} vin_mV={} fan_pct={} act=0x{:03X} lat=0x{:03X} loop_max_ms={} rst=0x{:04X} bc={} nv_gen={} nv_saves={} nv_err={} adc_to={} drop={}\r\n",
        snap.plate_raw_deci_c,
        snap.ntc_deci_c.unwrap_or(-999),
        snap.vin_mv,
        snap.fan_pct,
        snap.safety.active_faults.bits(),
        snap.safety.latched_faults.bits(),
        rt.diag.worst_loop_ms,
        rt.diag.reset_cause,
        bc_reason,
        rt.nv_log.generation(),
        rt.diag.nv_saves,
        rt.diag.nv_errors,
        rt.diag.adc_timeouts,
        rt.usb_tx.dropped_frames,
    );
    rt.usb_tx.push_drop_oldest(out.as_bytes());
}

fn handle_gated_system_cmd(
    cmd: &str,
    usb_dev: &mut UsbDevice<'_, Hp20UsbBus>,
    serial: &mut SerialPort<'_, Hp20UsbBus>,
    rt: &mut RuntimeState,
    plate_raw_deci_c: i16,
) {
    if rt.heater.is_armed() || plate_raw_deci_c >= HOT_BLOCK_DECI_C {
        rt.usb_tx
            .push_drop_oldest(b"ERR refused: disarm and cool plate <50C\r\n");
        return;
    }
    match cmd {
        "dumpboot" => dump_bootloader_safe(usb_dev, serial),
        "boot" | "bootloader" => {
            rt.usb_tx
                .push_drop_oldest(b"Entering USB bootloader...\r\n");
            drain_briefly(usb_dev, serial, &mut rt.usb_tx);
            fan::set_percent(0);
            buzzer::silence();
            clock::enter_usb_bootloader();
        }
        "reboot" => {
            rt.usb_tx.push_drop_oldest(b"Rebooting...\r\n");
            drain_briefly(usb_dev, serial, &mut rt.usb_tx);
            fan::set_percent(0);
            buzzer::silence();
            clock::system_reset();
        }
        _ => {}
    }
}

const fn active_low_str(level: Level) -> &'static str {
    match level {
        Level::High => "HIGH(OFF)",
        Level::Low => "LOW(ON)",
    }
}

fn drain_briefly(
    usb_dev: &mut UsbDevice<'_, Hp20UsbBus>,
    serial: &mut SerialPort<'_, Hp20UsbBus>,
    usb_tx: &mut UsbTxRing,
) {
    for _ in 0..30 {
        usb_tx.drain(usb_dev, serial);
        clock::delay_ms(2);
    }
}

fn dump_bootloader_safe(
    usb_dev: &mut UsbDevice<'_, Hp20UsbBus>,
    serial: &mut SerialPort<'_, Hp20UsbBus>,
) {
    let mut ring = UsbTxRing::new();
    ring.push_drop_oldest(b"BOOT_BEGIN 00000000 0000A000\r\n");
    let mut crc: u32 = 0xFFFF_FFFF;
    let mut line: String<80> = String::new();

    for offset in (0..BOOTLOADER_LEN).step_by(32) {
        line.clear();
        let _ = write!(line, "{offset:04X}:");
        for i in 0..32 {
            // SAFETY: `0x0000_0000..0x0000_A000` is readable internal flash on HC32F460.
            let b = unsafe { regs::read_u8(BOOTLOADER_BASE + offset + i) };
            crc ^= u32::from(b);
            for _ in 0..8 {
                let mask = (crc & 1).wrapping_neg();
                crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
            }
            let _ = write!(line, "{b:02X}");
        }
        let _ = line.push_str("\r\n");
        ring.push_drop_oldest(line.as_bytes());
        for _ in 0..20 {
            ring.drain(usb_dev, serial);
            if ring.len() < 128 {
                break;
            }
            clock::delay_us(200);
        }
    }
    line.clear();
    let _ = write!(line, "BOOT_END {:08X}\r\n", !crc);
    ring.push_drop_oldest(line.as_bytes());
    drain_briefly(usb_dev, serial, &mut ring);
}

fn halt_safe_with_breadcrumbs(reason: BreadcrumbReason) -> ! {
    cortex_m::interrupt::disable();
    gpio::force_heater_safe_off();
    heater::trigger_emergency_stop_from_isr();
    // Section 4.1 layer 5: keep cooling fan 100% ON during panic/HardFault until WDT resets MCU.
    fan::set_percent(100);
    buzzer::silence();
    rgb::set_color(Rgb::new(90, 0, 0));
    clock::write_breadcrumbs(CrashBreadcrumbs {
        reason: reason as u32,
        fault_bits: LIVE_FAULT_BITS.load(Ordering::Relaxed),
        plate_deci_c: LIVE_PLATE_DECI_C.load(Ordering::Relaxed),
        vin_mv: LIVE_VIN_MV.load(Ordering::Relaxed),
        uptime_s: LIVE_UPTIME_S.load(Ordering::Relaxed),
    });
    loop {
        cortex_m::asm::wfi();
    }
}

#[exception]
unsafe fn HardFault(_ef: &ExceptionFrame) -> ! {
    halt_safe_with_breadcrumbs(BreadcrumbReason::HardFault);
}

#[panic_handler]
fn panic(_info: &PanicInfo<'_>) -> ! {
    halt_safe_with_breadcrumbs(BreadcrumbReason::Panic);
}
