//! Simulation time.

pub const TICKS_PER_SECOND: u64 = 60;
pub type Tick = u64;

/// Converts a plain decimal number of seconds such as "0.5" to ticks.
///
/// Never rounds: a duration that is not a whole number of ticks is an error.
pub fn seconds_to_ticks(text: &str) -> Result<Tick, String> {
    let (whole, fraction) = match text.split_once('.') {
        Some((whole, fraction)) => (whole, Some(fraction)),
        None => (text, None),
    };
    let is_number = |s: &str| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit());
    if !is_number(whole) || !fraction.is_none_or(is_number) {
        return Err(format!("{text:?} is not a plain decimal number of seconds"));
    }

    let too_long = || format!("{text:?} seconds is too long");
    let uneven =
        || format!("{text:?} seconds is not a whole number of ticks (1/{TICKS_PER_SECOND} s)");

    let per_second = u128::from(TICKS_PER_SECOND);
    let whole_ticks = parse_digits(whole)
        .and_then(|n| n.checked_mul(per_second))
        .ok_or_else(too_long)?;

    // Without its trailing zeros, a fraction too long for a u128 cannot be a
    // whole number of ticks.
    let fraction = fraction.unwrap_or("").trim_end_matches('0');
    let (scaled, unit) = parse_digits(fraction)
        .and_then(|n| n.checked_mul(per_second))
        .zip(10u128.checked_pow(fraction.len() as u32))
        .ok_or_else(uneven)?;
    if scaled % unit != 0 {
        return Err(uneven());
    }

    whole_ticks
        .checked_add(scaled / unit)
        .and_then(|ticks| Tick::try_from(ticks).ok())
        .ok_or_else(too_long)
}

/// The value of a run of ASCII digits (0 if empty), or `None` on overflow.
fn parse_digits(digits: &str) -> Option<u128> {
    digits.bytes().try_fold(0u128, |n, b| {
        n.checked_mul(10)?.checked_add(u128::from(b - b'0'))
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn converts_exactly() {
        for (text, ticks) in [
            ("0", 0),
            ("0.0", 0),
            ("1", TICKS_PER_SECOND),
            ("6", 360),
            ("007", 420),
            ("0.5", 30),
            ("0.500000", 30),
            ("0.05", 3),
            ("0.35", 21),
            ("7.25", 435),
        ] {
            assert_eq!(seconds_to_ticks(text), Ok(ticks), "{text}");
        }
        let many_zeros = format!("{}1.5{}", "0".repeat(100), "0".repeat(100));
        assert_eq!(seconds_to_ticks(&many_zeros), Ok(90));
    }

    #[track_caller]
    fn assert_rejected(text: &str, reason: &str) {
        let error = seconds_to_ticks(text).unwrap_err();
        assert!(error.contains(&format!("{text:?}")), "{error}");
        assert!(error.contains(reason), "{error}");
    }

    #[test]
    fn rejects_malformed_text() {
        for text in [
            "", ".", "1.", ".5", "1.2.3", "+1", "-1", "1.-5", "1.+5", "1e3", " 1", "1 ", "1_000",
            "1,5", "0x10", "inf", "NaN", "\u{661}",
        ] {
            assert_rejected(text, "plain decimal");
        }
    }

    #[test]
    fn rejects_partial_ticks() {
        let long = format!("0.{}", "3".repeat(5000));
        for text in ["0.01", "0.016666", "1.001", "0.051", &long] {
            assert_rejected(text, "whole number of ticks");
        }
    }

    #[test]
    fn rejects_overflow() {
        // u64::MAX is 15 ticks past a whole second.
        let seconds = Tick::MAX / TICKS_PER_SECOND;
        let longest = format!("{seconds}.25");
        assert_eq!(seconds_to_ticks(&longest), Ok(Tick::MAX));
        assert_rejected(&format!("{seconds}.3"), "too long");
        assert_rejected(&format!("{}", seconds + 1), "too long");
        assert_rejected(&"9".repeat(5000), "too long");
    }
}
