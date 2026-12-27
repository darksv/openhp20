//! Crisp `28×48` 7-segment hero temperature digits rendered via fast `fill_solid` bursts.
//!
//! Uses per-character dirty caching so steady-state temperature updates redraw only
//! the single changed digit (`~1,344 px`, `< 1 ms` over 25 MHz SPI) with zero flicker.

use embedded_graphics::{pixelcolor::Rgb565, prelude::*, primitives::Rectangle};

use crate::config::TempUnit;

/// Width of one hero digit cell in pixels.
pub const DIGIT_W: i32 = 28;
/// Height of one hero digit cell in pixels.
pub const DIGIT_H: i32 = 48;
/// Horizontal pitch between adjacent hero digits (`28 px` glyph + `4 px` gap).
pub const DIGIT_PITCH: i32 = 32;
/// Width of the decimal point cell (`10 px`).
pub const DOT_W: i32 = 10;

/// Bitmask for 7 segments: bit 0=A(top), 1=B(tr), 2=C(br), 3=D(bot), 4=E(bl), 5=F(tl), 6=G(mid).
const fn seg_mask(ch: u8) -> u8 {
    match ch {
        b'0' => 0b0011_1111,
        b'1' => 0b0000_0110,
        b'2' => 0b0101_1011,
        b'3' => 0b0100_1111,
        b'4' => 0b0110_0110,
        b'5' => 0b0110_1101,
        b'6' => 0b0111_1101,
        b'7' => 0b0000_0111,
        b'8' => 0b0111_1111,
        b'9' => 0b0110_1111,
        b'-' => 0b0100_0000,
        _ => 0,
    }
}

/// Draws one `28×48` opaque hero digit cell at `(x, y)` using `fill_solid` bursts.
///
/// # Errors
/// Propagates any error returned by `display`.
pub fn draw_hero_digit<D>(
    display: &mut D,
    x: i32,
    y: i32,
    ch: u8,
    fg: Rgb565,
    bg: Rgb565,
) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    // Clear cell background opaquely.
    display.fill_solid(&Rectangle::new(Point::new(x, y), Size::new(28, 48)), bg)?;

    let mask = seg_mask(ch);
    if mask == 0 {
        return Ok(());
    }

    // Segment geometry inside 28x48 (stroke thickness = 5 px, 1 px corner insets).
    let segs: [(u8, i32, i32, u32, u32); 7] = [
        (0, 4, 1, 20, 5),   // A: top horizontal
        (1, 22, 6, 5, 16),  // B: top-right vertical
        (2, 22, 26, 5, 16), // C: bottom-right vertical
        (3, 4, 42, 20, 5),  // D: bottom horizontal
        (4, 1, 26, 5, 16),  // E: bottom-left vertical
        (5, 1, 6, 5, 16),   // F: top-left vertical
        (6, 4, 21, 20, 5),  // G: middle horizontal
    ];

    for (bit, sx, sy, sw, sh) in segs {
        if (mask & (1 << bit)) != 0 {
            display.fill_solid(
                &Rectangle::new(Point::new(x + sx, y + sy), Size::new(sw, sh)),
                fg,
            )?;
        }
    }
    Ok(())
}

/// Converts tenths of °C into tenths of the selected [`TempUnit`].
#[must_use]
pub const fn to_display_deci_unit(deci_c: i16, unit: TempUnit) -> i16 {
    match unit {
        TempUnit::Celsius => deci_c,
        TempUnit::Fahrenheit => {
            // F_deci = (C_deci * 9) / 5 + 320
            let v = (deci_c as i32 * 9) / 5 + 320;
            #[expect(
                clippy::cast_possible_truncation,
                reason = "valid plate temps fit in i16"
            )]
            let clamped = v as i16;
            clamped
        }
    }
}

/// Formats a temperature (`0.1` unit) into 4 fixed digit slots `[hundreds, tens, ones, tenths]`.
#[must_use]
pub fn format_hero_slots(deci_val: i16) -> [u8; 4] {
    let neg = deci_val < 0;
    let abs = deci_val.unsigned_abs().min(9_999);
    let whole = abs / 10;
    let frac = (abs % 10) as u8;

    let h = ((whole / 100) % 10) as u8;
    let t = ((whole / 10) % 10) as u8;
    let o = (whole % 10) as u8;

    let d0 = if neg && whole < 100 {
        b'-'
    } else if whole >= 100 {
        b'0' + h
    } else {
        b' '
    };
    let d1 = if whole >= 10 {
        b'0' + t
    } else if neg && whole < 10 {
        b'-'
    } else {
        b' '
    };
    let d2 = b'0' + o;
    let d3 = b'0' + frac;
    [d0, d1, d2, d3]
}

/// Dirty-tracked cache for a `NNN.N°U` hero temperature readout (`154×48` total width).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HeroTempCache {
    valid: bool,
    x: i32,
    y: i32,
    slots: [u8; 4],
    unit: TempUnit,
    fg: Rgb565,
    bg: Rgb565,
}

impl Default for HeroTempCache {
    fn default() -> Self {
        Self::new()
    }
}

impl HeroTempCache {
    /// Creates an invalidated hero digit cache.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            valid: false,
            x: 0,
            y: 0,
            slots: [b' '; 4],
            unit: TempUnit::Celsius,
            fg: Rgb565::WHITE,
            bg: Rgb565::BLACK,
        }
    }

    /// Forces every digit cell and unit glyph to be redrawn on the next [`Self::draw`].
    pub fn invalidate(&mut self) {
        self.valid = false;
    }

    /// Draws the `NNN.N` hero temperature at `origin`, redrawing only changed cells.
    ///
    /// # Errors
    /// Propagates any error returned by `display`.
    pub fn draw<D>(
        &mut self,
        display: &mut D,
        origin: Point,
        deci_c: i16,
        unit: TempUnit,
        fg: Rgb565,
        bg: Rgb565,
    ) -> Result<(), D::Error>
    where
        D: DrawTarget<Color = Rgb565>,
    {
        let x = origin.x;
        let y = origin.y;
        let deci_u = to_display_deci_unit(deci_c, unit);
        let slots = format_hero_slots(deci_u);
        let full_redraw =
            !self.valid || self.x != x || self.y != y || self.fg != fg || self.bg != bg;

        // Digits 0, 1, 2 (hundreds, tens, ones).
        for (i, &ch) in slots[..3].iter().enumerate() {
            if full_redraw || self.slots[i] != ch {
                let dx = x + i32::try_from(i).unwrap_or(0) * DIGIT_PITCH;
                draw_hero_digit(display, dx, y, ch, fg, bg)?;
            }
        }

        // Decimal point at x + 3 * DIGIT_PITCH - 2.
        let dot_x = x + 3 * DIGIT_PITCH - 2;
        if full_redraw {
            display.fill_solid(
                &Rectangle::new(Point::new(dot_x, y), Size::new(DOT_W.cast_unsigned(), 48)),
                bg,
            )?;
            display.fill_solid(
                &Rectangle::new(Point::new(dot_x + 2, y + 40), Size::new(6, 6)),
                fg,
            )?;
        }

        // Digit 3 (tenths) right of decimal point.
        let frac_x = dot_x + DOT_W;
        if full_redraw || self.slots[3] != slots[3] {
            draw_hero_digit(display, frac_x, y, slots[3], fg, bg)?;
        }

        // Degree ring + C/F unit glyph at frac_x + DIGIT_W + 4.
        let unit_x = frac_x + DIGIT_W + 4;
        if full_redraw || self.unit != unit {
            draw_unit_glyph(display, unit_x, y, unit, fg, bg)?;
        }

        self.valid = true;
        self.x = x;
        self.y = y;
        self.slots = slots;
        self.unit = unit;
        self.fg = fg;
        self.bg = bg;
        Ok(())
    }
}

fn draw_unit_glyph<D>(
    display: &mut D,
    x: i32,
    y: i32,
    unit: TempUnit,
    fg: Rgb565,
    bg: Rgb565,
) -> Result<(), D::Error>
where
    D: DrawTarget<Color = Rgb565>,
{
    display.fill_solid(&Rectangle::new(Point::new(x, y), Size::new(20, 48)), bg)?;
    // Degree ring (8x8 hollow square at top-left).
    display.fill_solid(
        &Rectangle::new(Point::new(x + 2, y + 2), Size::new(8, 8)),
        fg,
    )?;
    display.fill_solid(
        &Rectangle::new(Point::new(x + 4, y + 4), Size::new(4, 4)),
        bg,
    )?;

    // Bold 'C' or 'F' (14x22 below degree mark).
    let uy = y + 18;
    // Left vertical bar (shared by C and F).
    display.fill_solid(&Rectangle::new(Point::new(x + 3, uy), Size::new(4, 22)), fg)?;
    // Top bar (shared by C and F).
    display.fill_solid(&Rectangle::new(Point::new(x + 3, uy), Size::new(14, 4)), fg)?;
    match unit {
        TempUnit::Celsius => {
            // Bottom bar of 'C'.
            display.fill_solid(
                &Rectangle::new(Point::new(x + 3, uy + 18), Size::new(14, 4)),
                fg,
            )?;
        }
        TempUnit::Fahrenheit => {
            // Middle bar of 'F'.
            display.fill_solid(
                &Rectangle::new(Point::new(x + 3, uy + 9), Size::new(11, 4)),
                fg,
            )?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn formats_celsius_and_fahrenheit_slots() {
        assert_eq!(format_hero_slots(254), *b" 254");
        assert_eq!(format_hero_slots(2_520), *b"2520");
        assert_eq!(format_hero_slots(50), *b"  50");
        assert_eq!(to_display_deci_unit(1_000, TempUnit::Fahrenheit), 2_120);
        assert_eq!(to_display_deci_unit(0, TempUnit::Fahrenheit), 320);
    }
}
