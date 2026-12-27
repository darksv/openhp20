//! `OpenHP20` hardware diagnostic + USB CDC-ACM console firmware for Alientek HP20.
//!
//! Safety invariant: heater outputs are locked inactive (`PA6` and `PB8` HIGH,
//! `PC15` LOW) immediately at reset, kept disarmed in [`Heater`], and
//! re-asserted inside the panic handler.

#![no_std]
#![no_main]

use core::{fmt::Write, panic::PanicInfo};
use cortex_m::singleton;
use cortex_m_rt::{entry, exception};
use heapless::String;
use hp20_core::{
    sensors,
    ui::{self, ButtonState, DiagState},
};
use hp20_hal::{
    adc::Adc1,
    backlight, buttons,
    buzzer::{self, Volume},
    ch224q, clock,
    display::Gc9307Display,
    fan,
    flash::{self, FlashError},
    gpio::{self, Level},
    heater::Heater,
    regs,
    rgb::{self, Rgb},
    usb::{self, Hp20UsbBus},
    wdt,
};
use usb_device::prelude::{StringDescriptors, UsbDevice, UsbDeviceBuilder, UsbError, UsbVidPid};
use usbd_serial::{SerialPort, USB_CLASS_CDC};

const APP_BASE_ADDR: u32 = 0x0000_A000;
const SCB_VTOR: usize = 0xE000_ED08;

/// Bootloader region on HC32F460 (`0x0000_0000..0x0000_A000`, 40 KB).
const BOOTLOADER_BASE: usize = 0x0000_0000;
const BOOTLOADER_LEN: usize = 0xA000;

/// UI / ADC refresh interval in milliseconds (driven by 1 kHz `SysTick`).
const UI_REFRESH_MS: u32 = 100;
/// Hold both `L + R` for 1.5 s to reboot directly into the `WinUSB` bootloader.
const BOOT_HOLD_MS: u32 = 1_500;

struct Telemetry {
    plate_deci_c: i16,
    tc_mv: u16,
    ntc_deci_c: Option<i16>,
    ntc_raw: u16,
    vin_mv: u16,
    curr_raw: u16,
    fan_sense_mv: u16,
    pd_max_ma: Option<u16>,
    pd_status: u8,
    fan_pct: u8,
}

#[exception]
fn SysTick() {
    buttons::on_systick_1ms();
    buzzer::on_systick_1ms();
}

#[entry]
fn main() -> ! {
    // 1. Lock all power outputs OFF before touching any clock or peripheral.
    gpio::force_heater_safe_off();

    // 2. Point vector table at our application base (0x0000A000).
    // SAFETY: Application vector table is linked at `APP_BASE_ADDR` (256-byte aligned).
    unsafe {
        regs::write_u32(SCB_VTOR, APP_BASE_ADDR);
        cortex_m::asm::dsb();
        cortex_m::asm::isb();
    }

    // 3. Configure 200 MHz PLL clock tree and release JTAG pins for PB3 backlight & PA15 buzzer.
    clock::init_200mhz();
    let heater = Heater::new_safe_off();

    // 4. Bring up 1 kHz SysTick buttons, buzzer, ADC1, CH224Q I2C, Fan PWM, RGB LED, Display.
    buttons::init_systick_1khz();
    buzzer::init();
    let mut adc = Adc1::init();
    ch224q::init();
    fan::init();
    rgb::init();
    rgb::set_color(Rgb::new(0, 40, 20)); // soft safe-idle teal glow

    let mut display = Gc9307Display::init();
    let _ = ui::draw_diag_static(&mut display);
    backlight::init(80);

    // 5. Bring up USB Full-Speed CDC-ACM serial console (/dev/ttyACM0).
    let ep_memory = singleton!(: [u32; 512] = [0; 512]).expect("USB EP memory singleton");
    let usb_bus = usb::new_bus(ep_memory);
    let mut serial = SerialPort::new(&usb_bus);
    let mut usb_dev = UsbDeviceBuilder::new(&usb_bus, UsbVidPid(0x1209, 0x4850))
        .strings(&[StringDescriptors::default()
            .manufacturer("OpenHP20")
            .product("HP20 USB Serial Console")
            .serial_number("OPENHP20-01")])
        .expect("USB string descriptors")
        .device_class(USB_CLASS_CDC)
        .max_packet_size_0(64)
        .expect("valid EP0 packet size")
        .build();
    usb::post_init_hc32f460();

    // 6. Start ~2.68 s hardware reset watchdog after peripheral bring-up.
    wdt::init_2680ms();

    let mut fan_pct: u8 = 0;
    let mut pd_poll_div: u8 = 0;
    let mut pd_info = ch224q::read_pd_info();
    let flash_last_written = find_last_written_flash_offset();

    let mut cmd_buf: String<64> = String::new();
    let mut last_tel = sample_telemetry(&mut adc, pd_info, fan_pct);
    let mut prev_diag: Option<DiagState> = None;
    let mut last_ui_ms = buttons::millis().wrapping_sub(UI_REFRESH_MS);

    loop {
        wdt::feed();

        poll_usb_console(
            &mut usb_dev,
            &mut serial,
            &mut cmd_buf,
            &mut last_tel,
            &mut fan_pct,
            &heater,
        );

        let btn = buttons::take_snapshot();
        handle_buttons(btn, &mut fan_pct);

        let now = buttons::millis();
        if now.wrapping_sub(last_ui_ms) >= UI_REFRESH_MS {
            last_ui_ms = now;

            pd_poll_div = pd_poll_div.wrapping_add(1);
            if pd_poll_div >= 10 {
                pd_poll_div = 0;
                pd_info = ch224q::read_pd_info();
            }

            last_tel = sample_telemetry(&mut adc, pd_info, fan_pct);

            let diag = DiagState {
                plate_deci_c: last_tel.plate_deci_c,
                tc_mv: last_tel.tc_mv,
                ntc_deci_c: last_tel.ntc_deci_c,
                ntc_raw: last_tel.ntc_raw,
                vin_mv: last_tel.vin_mv,
                curr_raw: last_tel.curr_raw,
                fan_sense_mv: last_tel.fan_sense_mv,
                pd_max_ma: last_tel.pd_max_ma,
                pd_status: last_tel.pd_status,
                fan_pct,
                btn_l: bool_to_button(btn.left_pressed),
                btn_r: bool_to_button(btn.right_pressed),
                flash_last_written,
            };
            if prev_diag != Some(diag) {
                let _ = ui::draw_diag_dynamic(&mut display, diag);
                prev_diag = Some(diag);
            }
        }

        clock::delay_us(200);
    }
}

fn handle_buttons(btn: buttons::ButtonSnapshot, fan_pct: &mut u8) {
    if btn.both_hold_ms >= BOOT_HOLD_MS {
        fan::set_percent(0);
        buzzer::silence();
        rgb::set_color(Rgb::new(0, 0, 60));
        clock::enter_usb_bootloader();
    }
    if btn.both_hold_ms == 0 {
        let mut fan_changed = false;
        for _ in 0..btn.left_clicks {
            *fan_pct = fan_pct.saturating_sub(25);
            fan_changed = true;
        }
        for _ in 0..btn.right_clicks {
            *fan_pct = (*fan_pct + 25).min(100);
            fan_changed = true;
        }
        if fan_changed {
            buzzer::beep(2_700, 25, Volume::Quiet);
            fan::set_percent(*fan_pct);
            rgb::set_color(if *fan_pct > 0 {
                Rgb::new(0, 20, 60)
            } else {
                Rgb::new(0, 40, 20)
            });
        }
    }
}

fn bool_to_button(pressed: bool) -> ButtonState {
    if pressed {
        ButtonState::Pressed
    } else {
        ButtonState::Released
    }
}

fn poll_usb_console(
    usb_dev: &mut UsbDevice<'_, Hp20UsbBus>,
    serial: &mut SerialPort<'_, Hp20UsbBus>,
    cmd_buf: &mut String<64>,
    last_tel: &mut Telemetry,
    fan_pct: &mut u8,
    heater: &Heater,
) {
    let mut rx_buf = [0u8; 64];
    for _ in 0..8 {
        let polled = usb_dev.poll(&mut [serial]);
        usb::ensure_out_endpoints_armed();
        if !polled {
            break;
        }
        if let Ok(count) = serial.read(&mut rx_buf) {
            for &b in &rx_buf[..count] {
                match b {
                    b'\r' | b'\n' => {
                        if !cmd_buf.is_empty() {
                            handle_command(
                                cmd_buf.as_str(),
                                usb_dev,
                                serial,
                                last_tel,
                                fan_pct,
                                heater,
                            );
                            cmd_buf.clear();
                        }
                    }
                    0x08 | 0x7F => {
                        let _ = cmd_buf.pop();
                    }
                    0x20..=0x7E => {
                        let _ = cmd_buf.push(char::from(b));
                    }
                    _ => {}
                }
            }
        }
    }
}

fn sample_telemetry(adc: &mut Adc1, pd_info: Option<ch224q::PdInfo>, fan_pct: u8) -> Telemetry {
    let raw = adc.read_averaged();
    let tc_mv = sensors::adc_to_mv(raw.tc_raw);
    let ntc_deci_c = sensors::ntc_raw_to_deci_c(raw.ntc_raw);
    let vin_mv = sensors::adc_to_vin_mv(raw.vin_raw);
    let fan_sense_mv = sensors::adc_to_mv(raw.fan_raw);
    let tc_deci_c = sensors::thermocouple_mv_to_deci_c(tc_mv);
    let cjc_delta = ntc_deci_c.map_or(0, |ntc| ntc - 250);
    let plate_deci_c = tc_deci_c + cjc_delta;

    Telemetry {
        plate_deci_c,
        tc_mv,
        ntc_deci_c,
        ntc_raw: raw.ntc_raw,
        vin_mv,
        curr_raw: raw.current_raw,
        fan_sense_mv,
        pd_max_ma: pd_info.map(|p| p.max_current_ma),
        pd_status: pd_info.map_or(0, |p| p.status_reg),
        fan_pct,
    }
}

fn handle_command(
    line: &str,
    usb_dev: &mut UsbDevice<'_, Hp20UsbBus>,
    serial: &mut SerialPort<'_, Hp20UsbBus>,
    tel: &mut Telemetry,
    fan_pct: &mut u8,
    heater: &Heater,
) {
    let cmd = line.trim();
    let mut out: String<160> = String::new();

    if cmd == "help" {
        usb_write_all(
            usb_dev,
            serial,
            b"OpenHP20 USB Console (heater LOCKED OFF)\r\n\
              Commands:\r\n\
              \x20 help                    - show this help\r\n\
              \x20 status                  - print live sensors & USBFS CID\r\n\
              \x20 fan <0-100>             - set fan PWM percent\r\n\
              \x20 rgb <r> <g> <b>         - set WS2812 status LED (0-255)\r\n\
              \x20 beep [hz] [ms] [q|m|l]  - test piezo buzzer\r\n\
              \x20 flashtest               - verify NV scratch sector erase/write/bounds\r\n\
              \x20 wdt                     - verify hardware watchdog counter & reload\r\n\
              \x20 heater                  - report disarmed heater state & PA6/PB8/PC15 pins\r\n\
              \x20 dumpboot                - dump 40 KB bootloader as hex + CRC32\r\n\
              \x20 boot                    - reboot into factory WinUSB bootloader\r\n\
              \x20 reboot                  - trigger system reset\r\n",
        );
    } else if cmd == "status" {
        let ntc = tel.ntc_deci_c.unwrap_or(-999);
        let pd_ma = tel.pd_max_ma.unwrap_or(0);
        let _ = write!(
            out,
            "plate_dC={} tc_mV={} ntc_dC={} ntc_raw={} vin_mV={} curr_raw={} fan_pct={} fan_mV={} pd_mA={} pd_st=0x{:02X} hw_cid=0x{:08X} cid=0x{:08X}\r\n",
            tel.plate_deci_c,
            tel.tc_mv,
            ntc,
            tel.ntc_raw,
            tel.vin_mv,
            tel.curr_raw,
            tel.fan_pct,
            tel.fan_sense_mv,
            pd_ma,
            tel.pd_status,
            usb::hardware_core_id(),
            usb::core_id(),
        );
        usb_write_all(usb_dev, serial, out.as_bytes());
    } else if let Some(arg) = cmd.strip_prefix("fan ") {
        if let Ok(pct) = arg.trim().parse::<u8>() {
            let clamped = pct.min(100);
            *fan_pct = clamped;
            tel.fan_pct = clamped;
            fan::set_percent(clamped);
            let _ = write!(out, "OK fan={clamped}%\r\n");
            usb_write_all(usb_dev, serial, out.as_bytes());
        } else {
            usb_write_all(usb_dev, serial, b"ERR usage: fan <0-100>\r\n");
        }
    } else if let Some(arg) = cmd.strip_prefix("rgb ") {
        let mut parts = arg.split_whitespace();
        let parsed = (
            parts.next().and_then(|s| s.parse::<u8>().ok()),
            parts.next().and_then(|s| s.parse::<u8>().ok()),
            parts.next().and_then(|s| s.parse::<u8>().ok()),
        );
        if let (Some(r), Some(g), Some(b)) = parsed {
            rgb::set_color(Rgb::new(r, g, b));
            let _ = write!(out, "OK rgb=({r},{g},{b})\r\n");
            usb_write_all(usb_dev, serial, out.as_bytes());
        } else {
            usb_write_all(usb_dev, serial, b"ERR usage: rgb <r> <g> <b>\r\n");
        }
    } else if cmd == "beep" || cmd.starts_with("beep ") {
        handle_beep_cmd(cmd, usb_dev, serial);
    } else if cmd == "flashtest" {
        handle_flashtest_cmd(usb_dev, serial);
    } else if cmd == "wdt" {
        handle_wdt_cmd(usb_dev, serial);
    } else if cmd == "heater" {
        handle_heater_cmd(heater, usb_dev, serial);
    } else if cmd == "dumpboot" {
        dump_bootloader(usb_dev, serial);
    } else if cmd == "boot" || cmd == "bootloader" {
        usb_write_all(usb_dev, serial, b"Entering USB bootloader...\r\n");
        flush_usb_and_delay(usb_dev, serial);
        fan::set_percent(0);
        buzzer::silence();
        clock::enter_usb_bootloader();
    } else if cmd == "reboot" {
        usb_write_all(usb_dev, serial, b"Rebooting...\r\n");
        flush_usb_and_delay(usb_dev, serial);
        fan::set_percent(0);
        buzzer::silence();
        clock::system_reset();
    } else {
        let _ = write!(out, "ERR unknown command '{cmd}' (try 'help')\r\n");
        usb_write_all(usb_dev, serial, out.as_bytes());
    }
}

fn handle_beep_cmd(
    cmd: &str,
    usb_dev: &mut UsbDevice<'_, Hp20UsbBus>,
    serial: &mut SerialPort<'_, Hp20UsbBus>,
) {
    let mut parts = cmd.split_whitespace();
    let _ = parts.next(); // "beep"
    let freq = parts
        .next()
        .and_then(|s| s.parse::<u16>().ok())
        .unwrap_or(2_700);
    let dur = parts
        .next()
        .and_then(|s| s.parse::<u16>().ok())
        .unwrap_or(80);
    let vol = match parts.next() {
        Some("q" | "quiet") => Volume::Quiet,
        Some("l" | "loud") => Volume::Loud,
        _ => Volume::Medium,
    };
    buzzer::beep(freq, dur, vol);
    let mut out: String<64> = String::new();
    let _ = write!(out, "OK beep freq={freq}Hz dur={dur}ms vol={vol:?}\r\n");
    usb_write_all(usb_dev, serial, out.as_bytes());
}

fn handle_flashtest_cmd(
    usb_dev: &mut UsbDevice<'_, Hp20UsbBus>,
    serial: &mut SerialPort<'_, Hp20UsbBus>,
) {
    const PATTERN: [u32; 4] = [0x4F50_4850, 0x0001_0000, 0xCAFE_BABE, 0x1234_5678];
    let mut out: String<160> = String::new();

    // 1. Verify out-of-bounds protection refuses bootloader, app, and reserved top sector.
    let bounds_ok = flash::erase_sector(0x0000_0000) == Err(FlashError::OutOfBounds)
        && flash::erase_sector(0x0000_A000) == Err(FlashError::OutOfBounds)
        && flash::erase_sector(0x0007_E000) == Err(FlashError::OutOfBounds);

    // 2. Full erase -> blank check -> program -> readback -> re-erase -> blank check on Sector 62.
    wdt::feed();
    let res = flash::erase_sector(flash::NV_CONFIG_SECTOR).and_then(|()| {
        wdt::feed();
        let mut erased = [0u32; 4];
        flash::read_words(flash::NV_CONFIG_SECTOR, &mut erased)?;
        if erased != [0xFFFF_FFFF; 4] {
            return Err(FlashError::VerifyFailed);
        }
        flash::write_words(flash::NV_CONFIG_SECTOR, &PATTERN)?;
        wdt::feed();
        let mut readback = [0u32; 4];
        flash::read_words(flash::NV_CONFIG_SECTOR, &mut readback)?;
        if readback != PATTERN {
            return Err(FlashError::VerifyFailed);
        }
        // Re-erase after verification so non-FF -> FF erase is also proven on silicon.
        flash::erase_sector(flash::NV_CONFIG_SECTOR)?;
        wdt::feed();
        flash::read_words(flash::NV_CONFIG_SECTOR, &mut erased)?;
        if erased != [0xFFFF_FFFF; 4] {
            return Err(FlashError::VerifyFailed);
        }
        Ok(readback)
    });

    match (bounds_ok, res) {
        (true, Ok(words)) => {
            let _ = write!(
                out,
                "OK flashtest sector=0x{:06X} bounds=PASS rw_erase=PASS words=[0x{:08X}, 0x{:08X}, 0x{:08X}, 0x{:08X}]\r\n",
                flash::NV_CONFIG_SECTOR,
                words[0],
                words[1],
                words[2],
                words[3],
            );
        }
        (false, _) => {
            let _ = write!(out, "ERR flashtest bounds check failed\r\n");
        }
        (true, Err(err)) => {
            let _ = write!(
                out,
                "ERR flashtest {err} fsr=0x{:08X}\r\n",
                flash::status_reg(),
            );
        }
    }
    usb_write_all(usb_dev, serial, out.as_bytes());
}

fn handle_wdt_cmd(
    usb_dev: &mut UsbDevice<'_, Hp20UsbBus>,
    serial: &mut SerialPort<'_, Hp20UsbBus>,
) {
    wdt::feed();
    clock::delay_us(200);
    let c0 = wdt::counter();
    clock::delay_ms(50);
    let c1 = wdt::counter();
    wdt::feed();
    clock::delay_us(200);
    let c2 = wdt::counter();
    let mut out: String<96> = String::new();
    let _ = write!(
        out,
        "OK wdt start=0x{c0:04X} after_50ms=0x{c1:04X} after_feed=0x{c2:04X} delta={}\r\n",
        c0.saturating_sub(c1),
    );
    usb_write_all(usb_dev, serial, out.as_bytes());
}

fn handle_heater_cmd(
    heater: &Heater,
    usb_dev: &mut UsbDevice<'_, Hp20UsbBus>,
    serial: &mut SerialPort<'_, Hp20UsbBus>,
) {
    let (pa6, pb8, pc15) = heater.pin_levels();
    let mut out: String<96> = String::new();
    let _ = write!(
        out,
        "OK heater armed={} power={} PA6={} PB8={} PC15={}\r\n",
        heater.is_armed(),
        heater.power_permille(),
        level_str(pa6),
        level_str(pb8),
        match pc15 {
            Level::Low => "LOW(OFF)",
            Level::High => "HIGH(ON)",
        },
    );
    usb_write_all(usb_dev, serial, out.as_bytes());
}

const fn level_str(level: Level) -> &'static str {
    match level {
        Level::High => "HIGH(OFF)",
        Level::Low => "LOW(ON)",
    }
}

fn flush_usb_and_delay(
    usb_dev: &mut UsbDevice<'_, Hp20UsbBus>,
    serial: &mut SerialPort<'_, Hp20UsbBus>,
) {
    for _ in 0..40 {
        wdt::feed();
        let _ = usb_dev.poll(&mut [serial]);
        usb::ensure_out_endpoints_armed();
        clock::delay_ms(2);
    }
}

/// Streams `0x0000_0000..0x0000_9FFF` (40 KB) as framed 32-byte hex lines with a trailing CRC32.
fn dump_bootloader(
    usb_dev: &mut UsbDevice<'_, Hp20UsbBus>,
    serial: &mut SerialPort<'_, Hp20UsbBus>,
) {
    usb_write_all(usb_dev, serial, b"BOOT_BEGIN 00000000 0000A000\r\n");

    let mut crc: u32 = 0xFFFF_FFFF;
    let mut line_buf: String<80> = String::new();

    for offset in (0..BOOTLOADER_LEN).step_by(32) {
        wdt::feed();
        line_buf.clear();
        let _ = write!(line_buf, "{offset:04X}:");
        for i in 0..32 {
            // SAFETY: `0x0000_0000..0x0000_A000` is valid readable internal flash on HC32F460.
            let byte = unsafe { regs::read_u8(BOOTLOADER_BASE + offset + i) };
            crc = crc32_update(crc, byte);
            let _ = write!(line_buf, "{byte:02X}");
        }
        let _ = line_buf.push_str("\r\n");
        usb_write_all(usb_dev, serial, line_buf.as_bytes());
    }

    line_buf.clear();
    let final_crc = !crc;
    let _ = write!(line_buf, "BOOT_END {final_crc:08X}\r\n");
    usb_write_all(usb_dev, serial, line_buf.as_bytes());
}

fn crc32_update(mut crc: u32, byte: u8) -> u32 {
    crc ^= u32::from(byte);
    for _ in 0..8 {
        let mask = (crc & 1).wrapping_neg();
        crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
    }
    crc
}

/// Writes `data` completely to the USB CDC-ACM endpoint while actively polling the USB bus.
fn usb_write_all(
    usb_dev: &mut UsbDevice<'_, Hp20UsbBus>,
    serial: &mut SerialPort<'_, Hp20UsbBus>,
    mut data: &[u8],
) {
    let mut retries: u32 = 0;
    while !data.is_empty() {
        wdt::feed();
        let _ = usb_dev.poll(&mut [serial]);
        usb::ensure_out_endpoints_armed();
        let chunk = &data[..data.len().min(60)];
        match serial.write(chunk) {
            Ok(0) | Err(UsbError::WouldBlock) => {
                retries += 1;
                if retries > 4_000 {
                    break;
                }
                clock::delay_us(250);
            }
            Ok(written) => {
                data = &data[written..];
                retries = 0;
            }
            Err(_) => break,
        }
    }
}

/// Scans `0x0000A000..0x00018000` backwards to locate the last non-erased (`!= 0xFF`) byte.
fn find_last_written_flash_offset() -> u32 {
    for off in (0..0xE000usize).rev() {
        // SAFETY: `0x0000A000..0x00018000` is valid readable internal flash on HC32F460.
        let b = unsafe { regs::read_u8((APP_BASE_ADDR as usize) + off) };
        if b != 0xFF {
            return (off + 1) as u32;
        }
    }
    0
}

#[panic_handler]
fn panic(_info: &PanicInfo<'_>) -> ! {
    gpio::force_heater_safe_off();
    buzzer::silence();
    rgb::set_color(Rgb::new(80, 0, 0));
    loop {
        cortex_m::asm::wfi();
    }
}
