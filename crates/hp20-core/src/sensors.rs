//! ADC scaling and sensor lookup tables extracted from stock HP20 V1.8.

/// Thermocouple calibration points: `(millivolts, degrees_c)`.
const THERMOCOUPLE_LUT: [(u16, u16); 19] = [
    (10, 34),
    (58, 41),
    (227, 62),
    (400, 80),
    (557, 100),
    (745, 120),
    (845, 140),
    (1008, 160),
    (1160, 180),
    (1325, 200),
    (1480, 220),
    (1643, 240),
    (1816, 260),
    (1980, 280),
    (2160, 300),
    (2345, 320),
    (2480, 340),
    (2580, 350),
    (2660, 360),
];

/// Case NTC 12-bit ADC counts for `-30 °C` through `+99 °C` in `1 °C` steps.
const NTC_LUT: [u16; 130] = [
    3847, 3833, 3819, 3804, 3789, 3773, 3757, 3740, 3722, 3703, 3684, 3664, 3643, 3622, 3599, 3576,
    3552, 3527, 3502, 3475, 3448, 3420, 3390, 3360, 3329, 3298, 3265, 3231, 3197, 3162, 3123, 3089,
    3051, 3013, 2973, 2933, 2893, 2852, 2810, 2767, 2720, 2681, 2637, 2593, 2548, 2503, 2458, 2412,
    2367, 2321, 2275, 2230, 2184, 2138, 2093, 2048, 2002, 1958, 1913, 1869, 1825, 1782, 1739, 1697,
    1655, 1614, 1573, 1533, 1494, 1455, 1417, 1380, 1343, 1307, 1272, 1237, 1203, 1170, 1138, 1106,
    1081, 1045, 1016, 987, 959, 932, 905, 879, 854, 829, 806, 782, 760, 738, 716, 696, 675, 656,
    637, 618, 600, 583, 566, 550, 534, 518, 503, 489, 475, 461, 448, 435, 422, 410, 398, 387, 376,
    365, 355, 345, 335, 326, 316, 308, 299, 290, 283, 274, 267, 259,
];

/// Converts raw 12-bit `ADC1 CH3` (`PA3`) sample to input voltage in millivolts.
pub const fn adc_to_vin_mv(raw: u16) -> u16 {
    (((raw as u32) * 36_300) >> 12) as u16 + 150
}

/// Converts raw 12-bit `ADC1 CH0` (`PA0`) sample to millivolts (`0..3300 mV`).
#[must_use]
pub const fn adc_to_mv(raw: u16) -> u16 {
    (((raw as u32) * 3_300) >> 12) as u16
}

/// Converts raw 12-bit `ADC1 CH2` (`PA2`) heater shunt reading to milliamperes (stock V1.8 scaling).
#[must_use]
pub const fn adc_to_curr_ma(raw: u16) -> u16 {
    ((((raw as u32) * 3_300) >> 12) * 10 / 3) as u16
}

/// Converts raw 12-bit `ADC1 CH1` (`PA1`) NTC sample to tenths of °C.
///
/// Returns `None` when the raw count is outside the valid thermistor range
/// (`259..=3847`), matching the stock `WAR_NTC_ERR` fault bounds.
pub fn ntc_raw_to_deci_c(raw: u16) -> Option<i16> {
    if raw < NTC_LUT[NTC_LUT.len() - 1] || raw > NTC_LUT[0] {
        return None;
    }
    if raw == NTC_LUT[0] {
        return Some(-300);
    }
    for idx in 1..NTC_LUT.len() {
        let hi = NTC_LUT[idx - 1];
        let lo = NTC_LUT[idx];
        if raw >= lo {
            let span = i32::from(hi - lo);
            let frac = if span > 0 {
                (i32::from(hi - raw) * 10) / span
            } else {
                0
            };
            let base_c = i32::try_from(idx).unwrap_or(0) - 31;
            return Some((base_c * 10 + frac) as i16);
        }
    }
    Some(990)
}

/// Converts thermocouple amplifier millivolts to tenths of °C via piecewise linear interpolation.
pub fn thermocouple_mv_to_deci_c(mv: u16) -> i16 {
    let first = THERMOCOUPLE_LUT[0];
    let last = THERMOCOUPLE_LUT[THERMOCOUPLE_LUT.len() - 1];

    if mv <= first.0 {
        let next = THERMOCOUPLE_LUT[1];
        let slope_num = i32::from(next.1 - first.1) * 10;
        let slope_den = i32::from(next.0 - first.0);
        let delta = i32::from(mv) - i32::from(first.0);
        return (i32::from(first.1) * 10 + (delta * slope_num) / slope_den) as i16;
    }

    if mv >= last.0 {
        let prev = THERMOCOUPLE_LUT[THERMOCOUPLE_LUT.len() - 2];
        let slope_num = i32::from(last.1 - prev.1) * 10;
        let slope_den = i32::from(last.0 - prev.0);
        let delta = i32::from(mv) - i32::from(last.0);
        return (i32::from(last.1) * 10 + (delta * slope_num) / slope_den) as i16;
    }

    for pair in THERMOCOUPLE_LUT.windows(2) {
        let (mv0, t0) = pair[0];
        let (mv1, t1) = pair[1];
        if mv <= mv1 {
            let den = i32::from(mv1).saturating_sub(i32::from(mv0));
            if den <= 0 {
                return (t0 * 10).cast_signed();
            }
            let num = i32::from(mv.saturating_sub(mv0)) * i32::from(t1.saturating_sub(t0)) * 10;
            return (i32::from(t0) * 10 + num / den) as i16;
        }
    }

    (last.1 * 10).cast_signed()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ntc_midpoint_is_25c() {
        assert_eq!(ntc_raw_to_deci_c(2048), Some(250));
    }

    #[test]
    fn ntc_bounds_match_stock_limits() {
        assert_eq!(ntc_raw_to_deci_c(3847), Some(-300));
        assert_eq!(ntc_raw_to_deci_c(259), Some(990));
        assert_eq!(ntc_raw_to_deci_c(3848), None);
        assert_eq!(ntc_raw_to_deci_c(258), None);
    }

    #[test]
    fn ntc_is_strictly_monotonic() {
        let mut prev = i16::MIN;
        for raw in (259..=3847).rev().step_by(7) {
            let temp = ntc_raw_to_deci_c(raw).expect("in-range raw count");
            assert!(temp >= prev, "non-monotonic at raw={raw}: {temp} < {prev}");
            prev = temp;
        }
    }

    #[test]
    fn thermocouple_exact_waypoints_and_interpolation() {
        assert_eq!(thermocouple_mv_to_deci_c(557), 1000);
        assert_eq!(thermocouple_mv_to_deci_c(1325), 2000);
        assert_eq!(thermocouple_mv_to_deci_c(2160), 3000);
        // Midpoint between (1325, 200C) and (1480, 220C) -> ~210C
        let mid = thermocouple_mv_to_deci_c(u16::midpoint(1325, 1480));
        assert!((2090..=2110).contains(&mid), "mid={mid}");
    }

    #[test]
    fn vin_scaling_matches_20v() {
        // 20000 mV -> raw ~= (20000 - 150) * 4096 / 36300 = 2240
        let mv = adc_to_vin_mv(2240);
        assert!((19_950..=20_050).contains(&mv), "mv={mv}");
    }
}
