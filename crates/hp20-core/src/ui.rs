//! Embedded-graphics screens for `OpenHP20`.

use core::fmt::Write;
use embedded_graphics::{
    mono_font::{
        MonoTextStyle, MonoTextStyleBuilder,
        ascii::{FONT_6X10, FONT_9X18_BOLD, FONT_10X20},
    },
    pixelcolor::Rgb565,
    prelude::*,
    primitives::{PrimitiveStyle, Rectangle, RoundedRectangle},
    text::{Alignment, Text},
};
use heapless::String;

/// Display width in pixels (landscape GC9307).
pub const DISPLAY_WIDTH: u32 = 320;
/// Display height in pixels (landscape GC9307).
pub const DISPLAY_HEIGHT: u32 = 172;

/// Press state of a physical hardware button.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ButtonState {
    /// Button is not pressed (input pulled high).
    Released,
    /// Button is currently held down (input pulled low).
    Pressed,
}

/// Snapshot of bring-up inputs rendered on the proof-of-concept screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PocState {
    /// State of `PH2` button pin (Right).
    pub ph2: ButtonState,
    /// State of `PC13` button pin (Left).
    pub pc13: ButtonState,
    /// Heartbeat frame counter.
    pub ticks: u32,
}

/// Live hardware telemetry snapshot rendered on the Milestone 2 bring-up screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DiagState {
    /// Cold-junction-compensated plate temperature in tenths of °C.
    pub plate_deci_c: i16,
    /// Thermocouple amplifier reading in millivolts (`ADC1 CH0`).
    pub tc_mv: u16,
    /// Case NTC temperature in tenths of °C (`None` if out of valid thermistor bounds).
    pub ntc_deci_c: Option<i16>,
    /// Raw 12-bit NTC ADC reading (`ADC1 CH1`).
    pub ntc_raw: u16,
    /// Input supply voltage in millivolts (`ADC1 CH3`).
    pub vin_mv: u16,
    /// Heater current sense raw 12-bit ADC count (`ADC1 CH2`, expected near zero when OFF).
    pub curr_raw: u16,
    /// Fan sense voltage in millivolts (`ADC1 CH4`).
    pub fan_sense_mv: u16,
    /// Negotiated `CH224Q` USB-PD maximum current in mA (`None` if no I2C ACK).
    pub pd_max_ma: Option<u16>,
    /// Raw `CH224Q` status register (`0x09`).
    pub pd_status: u8,
    /// Commanded cooling fan PWM percentage (`0..=100`).
    pub fan_pct: u8,
    /// Physical Left button (`PC13`) state.
    pub btn_l: ButtonState,
    /// Physical Right button (`PH2`) state.
    pub btn_r: ButtonState,
    /// Offset of the last non-`0xFF` byte found in app flash (diagnostic).
    pub flash_last_written: u32,
}

const BG: Rgb565 = Rgb565::BLACK;
const HEADER_BG: Rgb565 = Rgb565::new(2, 6, 4);
const CARD_BG: Rgb565 = Rgb565::new(2, 5, 4);
const BORDER: Rgb565 = Rgb565::new(8, 20, 14);
const ACCENT: Rgb565 = Rgb565::new(0, 56, 28);
const AMBER: Rgb565 = Rgb565::new(31, 44, 0);
const SAFE_GREEN: Rgb565 = Rgb565::new(4, 48, 8);
const TEXT_MAIN: Rgb565 = Rgb565::WHITE;
const TEXT_DIM: Rgb565 = Rgb565::new(16, 36, 20);

/// Draws the static background, header, and title of the Hello World proof-of-concept screen.
///
/// # Errors
///
/// Propagates any error returned by the display [`DrawTarget`].
pub fn draw_poc_static<D>(display: &mut D) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    display.clear(BG)?;
    draw_header(display, "OpenHP20 PoC", "HEATER LOCKED OFF")?;

    Text::with_alignment(
        "Hello World!",
        Point::new(160, 66),
        MonoTextStyle::new(&FONT_10X20, TEXT_MAIN),
        Alignment::Center,
    )
    .draw(display)?;

    Text::with_alignment(
        "Rust no_std @ 200MHz (HC32F460)",
        Point::new(160, 88),
        MonoTextStyle::new(&FONT_6X10, TEXT_DIM),
        Alignment::Center,
    )
    .draw(display)?;

    Text::with_alignment(
        "Hold R + replug USB-C for bootloader",
        Point::new(160, 164),
        MonoTextStyle::new(&FONT_6X10, TEXT_DIM),
        Alignment::Center,
    )
    .draw(display)?;

    Ok(())
}

/// Draws only the dynamic button pills and heartbeat tick on the proof-of-concept screen.
///
/// # Errors
///
/// Propagates any error returned by the display [`DrawTarget`].
pub fn draw_poc_dynamic<D>(display: &mut D, state: PocState) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    draw_button_pill(display, Point::new(18, 106), "PH2", state.ph2)?;
    draw_button_pill(display, Point::new(118, 106), "PC13", state.pc13)?;

    let tick_rect = Rectangle::new(Point::new(218, 106), Size::new(84, 34));
    tick_rect
        .into_styled(PrimitiveStyle::with_fill(CARD_BG))
        .draw(display)?;
    tick_rect
        .into_styled(PrimitiveStyle::with_stroke(BORDER, 1))
        .draw(display)?;

    let mut buf: String<16> = String::new();
    let _ = write!(buf, "T:{:06}", state.ticks % 1_000_000);
    Text::with_alignment(
        &buf,
        Point::new(260, 127),
        MonoTextStyle::new(&FONT_6X10, TEXT_MAIN),
        Alignment::Center,
    )
    .draw(display)?;

    Ok(())
}

/// Draws the static chrome of the Milestone 2 hardware diagnostic dashboard.
///
/// # Errors
///
/// Propagates any error returned by the display [`DrawTarget`].
pub fn draw_diag_static<D>(display: &mut D) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    display.clear(BG)?;
    draw_header(display, "OpenHP20 Diag", "HEATER OFF")?;

    // Card frames: 2x2 grid + bottom control strip
    for (x, y, w, h, title) in [
        (8, 34, 148, 52, "PLATE (TC)"),
        (164, 34, 148, 52, "CASE (NTC)"),
        (8, 92, 148, 52, "POWER / PD"),
        (164, 92, 148, 52, "FAN / SENSE"),
    ] {
        let r = Rectangle::new(Point::new(x, y), Size::new(w, h));
        r.into_styled(PrimitiveStyle::with_fill(CARD_BG))
            .draw(display)?;
        r.into_styled(PrimitiveStyle::with_stroke(BORDER, 1))
            .draw(display)?;
        Text::new(
            title,
            Point::new(x + 6, y + 12),
            MonoTextStyle::new(&FONT_6X10, TEXT_DIM),
        )
        .draw(display)?;
    }

    Ok(())
}

/// Updates the live telemetry fields on the Milestone 2 hardware diagnostic dashboard.
///
/// # Errors
///
/// Propagates any error returned by the display [`DrawTarget`].
pub fn draw_diag_dynamic<D>(display: &mut D, s: DiagState) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let mut main_buf: String<24> = String::new();
    let mut sub_buf: String<28> = String::new();

    // 1. Plate TC card
    let _ = write!(
        main_buf,
        "{}.{} C",
        s.plate_deci_c / 10,
        (s.plate_deci_c % 10).abs()
    );
    let _ = write!(sub_buf, "TC:{}mV  I:{}", s.tc_mv, s.curr_raw);
    draw_card_values(display, 8, 34, &main_buf, AMBER, &sub_buf)?;

    // 2. Case NTC card
    main_buf.clear();
    sub_buf.clear();
    match s.ntc_deci_c {
        Some(dc) => {
            let _ = write!(main_buf, "{}.{} C", dc / 10, (dc % 10).abs());
        }
        None => {
            let _ = write!(main_buf, "ERR");
        }
    }
    let _ = write!(sub_buf, "ADC1 CH1: {}", s.ntc_raw);
    draw_card_values(display, 164, 34, &main_buf, ACCENT, &sub_buf)?;

    // 3. Power / CH224Q PD card
    main_buf.clear();
    sub_buf.clear();
    let _ = write!(main_buf, "{}.{}V", s.vin_mv / 1000, (s.vin_mv % 1000) / 100);
    match s.pd_max_ma {
        Some(ma) => {
            let watts = (u32::from(s.vin_mv) * u32::from(ma)) / 1_000_000;
            let _ = write!(sub_buf, "PD:{ma}mA ~{watts}W [{:02X}]", s.pd_status);
        }
        None => {
            let _ = write!(sub_buf, "PD: no ACK (5V/DC)");
        }
    }
    draw_card_values(display, 8, 92, &main_buf, TEXT_MAIN, &sub_buf)?;

    // 4. Fan PWM / sense card
    main_buf.clear();
    sub_buf.clear();
    let _ = write!(main_buf, "FAN {:3}%", s.fan_pct);
    let _ = write!(sub_buf, "CH4: {} mV", s.fan_sense_mv);
    draw_card_values(display, 164, 92, &main_buf, SAFE_GREEN, &sub_buf)?;

    draw_diag_footer(display, s.btn_l, s.btn_r, s.flash_last_written)
}

fn draw_card_values<D>(
    display: &mut D,
    x: i32,
    y: i32,
    main_text: &str,
    main_color: Rgb565,
    sub_text: &str,
) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let mut main_padded: String<16> = String::new();
    let _ = write!(main_padded, "{main_text:<15}");
    let mut sub_padded: String<24> = String::new();
    let _ = write!(sub_padded, "{sub_text:<23}");

    let main_style = MonoTextStyleBuilder::new()
        .font(&FONT_9X18_BOLD)
        .text_color(main_color)
        .background_color(CARD_BG)
        .build();
    let sub_style = MonoTextStyleBuilder::new()
        .font(&FONT_6X10)
        .text_color(TEXT_DIM)
        .background_color(CARD_BG)
        .build();

    Text::new(&main_padded, Point::new(x + 6, y + 31), main_style).draw(display)?;
    Text::new(&sub_padded, Point::new(x + 6, y + 46), sub_style).draw(display)?;
    Ok(())
}

fn draw_diag_footer<D>(
    display: &mut D,
    btn_l: ButtonState,
    btn_r: ButtonState,
    flash_last_written: u32,
) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let l_color = if btn_l == ButtonState::Pressed {
        ACCENT
    } else {
        TEXT_DIM
    };
    let r_color = if btn_r == ButtonState::Pressed {
        ACCENT
    } else {
        TEXT_DIM
    };
    let l_style = MonoTextStyleBuilder::new()
        .font(&FONT_6X10)
        .text_color(l_color)
        .background_color(BG)
        .build();
    let mid_style = MonoTextStyleBuilder::new()
        .font(&FONT_6X10)
        .text_color(TEXT_DIM)
        .background_color(BG)
        .build();
    let r_style = MonoTextStyleBuilder::new()
        .font(&FONT_6X10)
        .text_color(r_color)
        .background_color(BG)
        .build();

    Text::new("[L] Fan-", Point::new(10, 164), l_style).draw(display)?;
    let mut mid: String<20> = String::new();
    let _ = write!(mid, "USB:OK FL:0x{flash_last_written:04X}");
    Text::with_alignment(&mid, Point::new(160, 164), mid_style, Alignment::Center).draw(display)?;
    Text::with_alignment("[R] Fan+", Point::new(310, 164), r_style, Alignment::Right)
        .draw(display)?;
    Ok(())
}

fn draw_header<D>(display: &mut D, title: &str, badge: &str) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    Rectangle::new(Point::new(0, 0), Size::new(DISPLAY_WIDTH, 28))
        .into_styled(PrimitiveStyle::with_fill(HEADER_BG))
        .draw(display)?;

    Text::new(
        title,
        Point::new(10, 19),
        MonoTextStyle::new(&FONT_9X18_BOLD, ACCENT),
    )
    .draw(display)?;

    let badge_w = (badge.len() as u32) * 6 + 16;
    let badge_x = (DISPLAY_WIDTH - badge_w - 8).cast_signed();
    RoundedRectangle::with_equal_corners(
        Rectangle::new(Point::new(badge_x, 5), Size::new(badge_w, 18)),
        Size::new(4, 4),
    )
    .into_styled(PrimitiveStyle::with_fill(SAFE_GREEN))
    .draw(display)?;

    Text::with_alignment(
        badge,
        Point::new(badge_x + (badge_w / 2).cast_signed(), 17),
        MonoTextStyle::new(&FONT_6X10, Rgb565::BLACK),
        Alignment::Center,
    )
    .draw(display)?;
    Ok(())
}

fn draw_button_pill<D>(
    display: &mut D,
    top_left: Point,
    label: &str,
    state: ButtonState,
) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    let (fill, fg, status) = match state {
        ButtonState::Pressed => (ACCENT, Rgb565::BLACK, "DOWN"),
        ButtonState::Released => (CARD_BG, TEXT_MAIN, "UP"),
    };
    let rect = Rectangle::new(top_left, Size::new(86, 34));
    rect.into_styled(PrimitiveStyle::with_fill(fill))
        .draw(display)?;
    rect.into_styled(PrimitiveStyle::with_stroke(BORDER, 1))
        .draw(display)?;

    let mut line: String<16> = String::new();
    let _ = write!(line, "{label}:{status}");
    Text::with_alignment(
        &line,
        Point::new(top_left.x + 43, top_left.y + 21),
        MonoTextStyle::new(&FONT_6X10, fg),
        Alignment::Center,
    )
    .draw(display)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    struct BoundsTarget {
        pixels: usize,
        oob: usize,
    }

    impl OriginDimensions for BoundsTarget {
        fn size(&self) -> Size {
            Size::new(DISPLAY_WIDTH, DISPLAY_HEIGHT)
        }
    }

    impl DrawTarget for BoundsTarget {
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
                    self.pixels += 1;
                }
            }
            Ok(())
        }
    }

    #[test]
    fn poc_screen_renders_within_320x172() {
        let mut target = BoundsTarget { pixels: 0, oob: 0 };
        draw_poc_static(&mut target).expect("static draw");
        draw_poc_dynamic(
            &mut target,
            PocState {
                ph2: ButtonState::Pressed,
                pc13: ButtonState::Released,
                ticks: 42,
            },
        )
        .expect("dynamic draw");

        assert_eq!(target.oob, 0, "found out-of-bounds pixels");
        assert!(target.pixels > 50_000, "expected full screen fill");
    }

    #[test]
    fn diag_screen_renders_within_320x172() {
        let mut target = BoundsTarget { pixels: 0, oob: 0 };
        draw_diag_static(&mut target).expect("diag static");
        draw_diag_dynamic(
            &mut target,
            DiagState {
                plate_deci_c: 245,
                tc_mv: 12,
                ntc_deci_c: Some(251),
                ntc_raw: 2044,
                vin_mv: 20_100,
                curr_raw: 2,
                fan_sense_mv: 420,
                pd_max_ma: Some(5000),
                pd_status: 0x18,
                fan_pct: 50,
                btn_l: ButtonState::Released,
                btn_r: ButtonState::Pressed,
                flash_last_written: 0x4C00,
            },
        )
        .expect("diag dynamic");

        assert_eq!(target.oob, 0, "found out-of-bounds pixels");
        assert!(target.pixels > 50_000, "expected full screen fill");
    }
}
