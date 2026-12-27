//! Embedded-graphics screens for `OpenHP20`.

use core::fmt::Write;
use embedded_graphics::{
    mono_font::{
        MonoTextStyle,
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
    /// State of `PH2` button pin.
    pub ph2: ButtonState,
    /// State of `PC13` button pin.
    pub pc13: ButtonState,
    /// Heartbeat frame counter.
    pub ticks: u32,
}

const BG: Rgb565 = Rgb565::new(2, 5, 4);
const HEADER_BG: Rgb565 = Rgb565::new(4, 10, 8);
const CARD_BG: Rgb565 = Rgb565::new(3, 8, 6);
const BORDER: Rgb565 = Rgb565::new(10, 22, 16);
const ACCENT: Rgb565 = Rgb565::new(0, 56, 28);
const SAFE_GREEN: Rgb565 = Rgb565::new(4, 48, 8);
const TEXT_MAIN: Rgb565 = Rgb565::WHITE;
const TEXT_DIM: Rgb565 = Rgb565::new(18, 38, 22);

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

    Rectangle::new(Point::new(0, 0), Size::new(DISPLAY_WIDTH, 28))
        .into_styled(PrimitiveStyle::with_fill(HEADER_BG))
        .draw(display)?;

    Text::new(
        "OpenHP20 PoC",
        Point::new(10, 19),
        MonoTextStyle::new(&FONT_9X18_BOLD, ACCENT),
    )
    .draw(display)?;

    RoundedRectangle::with_equal_corners(
        Rectangle::new(Point::new(178, 5), Size::new(134, 18)),
        Size::new(4, 4),
    )
    .into_styled(PrimitiveStyle::with_fill(SAFE_GREEN))
    .draw(display)?;

    Text::with_alignment(
        "HEATER LOCKED OFF",
        Point::new(245, 17),
        MonoTextStyle::new(&FONT_6X10, Rgb565::BLACK),
        Alignment::Center,
    )
    .draw(display)?;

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
}
