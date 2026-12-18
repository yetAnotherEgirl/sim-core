//! Fixed-point numbers and integer lengths.
//!
//! The operators panic on overflow and on division by zero in every build
//! profile, rather than relying on `overflow-checks`: crates that link this
//! one choose their own profile. Use the `checked_*` methods wherever a result
//! can legitimately be out of range.

use serde::{Deserialize, Serialize};
use std::fmt;
use std::ops::{Add, AddAssign, Div, Mul, Neg, Sub, SubAssign};

/// A signed Q32.32 fixed-point number.
///
/// The range is -2^31 to just under 2^31 (about ±2.147 billion) and the
/// resolution is 2^-32 (about 2.3e-10). Intermediate results have to fit too,
/// so callers must pick units that keep products and squares in range.
///
/// Multiplication, division and [`Fx::from_ratio`] round to nearest, ties away
/// from zero. That makes them symmetric: `(-a) * b == -(a * b)`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(transparent)]
pub struct Fx(i64);

/// A length or coordinate in whole millimetres.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(transparent)]
pub struct Mm(pub i64);

impl Fx {
    pub const FRAC_BITS: u32 = 32;
    pub const ZERO: Self = Self(0);
    pub const ONE: Self = Self(1 << Self::FRAC_BITS);
    pub const MIN: Self = Self(i64::MIN);
    pub const MAX: Self = Self(i64::MAX);

    pub const fn from_bits(bits: i64) -> Self {
        Self(bits)
    }

    pub const fn to_bits(self) -> i64 {
        self.0
    }

    pub const fn from_int(n: i32) -> Self {
        Self((n as i64) << Self::FRAC_BITS)
    }

    /// The closest value to `num / den`. Panics if `den` is zero or the result
    /// is out of range.
    #[track_caller]
    pub const fn from_ratio(num: i64, den: i64) -> Self {
        match Self::quotient(num, den) {
            Some(x) => x,
            None => panic!("Fx::from_ratio: zero denominator or result out of range"),
        }
    }

    pub fn checked_add(self, rhs: Self) -> Option<Self> {
        self.0.checked_add(rhs.0).map(Self)
    }

    pub fn checked_sub(self, rhs: Self) -> Option<Self> {
        self.0.checked_sub(rhs.0).map(Self)
    }

    pub fn checked_mul(self, rhs: Self) -> Option<Self> {
        Self::narrow(div_round(
            self.0 as i128 * rhs.0 as i128,
            1 << Self::FRAC_BITS,
        ))
    }

    pub fn checked_div(self, rhs: Self) -> Option<Self> {
        Self::quotient(self.0, rhs.0)
    }

    pub fn checked_neg(self) -> Option<Self> {
        self.0.checked_neg().map(Self)
    }

    /// Rounds towards negative infinity.
    pub const fn floor(self) -> i64 {
        self.0 >> Self::FRAC_BITS
    }

    /// Rounds to nearest, ties away from zero.
    pub const fn round(self) -> i64 {
        div_round(self.0 as i128, 1 << Self::FRAC_BITS) as i64
    }

    const fn quotient(num: i64, den: i64) -> Option<Self> {
        if den == 0 {
            return None;
        }
        Self::narrow(div_round((num as i128) << Self::FRAC_BITS, den as i128))
    }

    const fn narrow(bits: i128) -> Option<Self> {
        if bits < i64::MIN as i128 || bits > i64::MAX as i128 {
            return None;
        }
        Some(Self(bits as i64))
    }
}

/// `num / den` to nearest, ties away from zero.
const fn div_round(num: i128, den: i128) -> i128 {
    let truncated = num / den;
    let remainder = (num % den).unsigned_abs();
    if remainder >= den.unsigned_abs() - remainder {
        truncated + if (num < 0) == (den < 0) { 1 } else { -1 }
    } else {
        truncated
    }
}

/// Rounded to ten decimals, enough to tell any two values apart.
impl fmt::Display for Fx {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        const SCALE: i128 = 10_i128.pow(10);
        let scaled = div_round(self.0.unsigned_abs() as i128 * SCALE, 1 << Self::FRAC_BITS);
        let digits = format!("{}.{:010}", scaled / SCALE, scaled % SCALE);
        f.pad_integral(self.0 >= 0, "", &digits)
    }
}

impl Mm {
    pub fn checked_add(self, rhs: Self) -> Option<Self> {
        self.0.checked_add(rhs.0).map(Self)
    }

    pub fn checked_sub(self, rhs: Self) -> Option<Self> {
        self.0.checked_sub(rhs.0).map(Self)
    }
}

macro_rules! checked_operators {
    ($($type:ident: $trait:ident $method:ident $checked:ident $problem:literal;)*) => {$(
        impl $trait for $type {
            type Output = Self;

            #[track_caller]
            fn $method(self, rhs: Self) -> Self {
                match self.$checked(rhs) {
                    Some(result) => result,
                    None => panic!(
                        concat!(stringify!($type), " ", $problem, ": {:?}, {:?}"),
                        self, rhs
                    ),
                }
            }
        }
    )*};
}

checked_operators! {
    Fx: Add add checked_add "addition overflow";
    Fx: Sub sub checked_sub "subtraction overflow";
    Fx: Mul mul checked_mul "multiplication overflow";
    Fx: Div div checked_div "division by zero or overflow";
    Mm: Add add checked_add "addition overflow";
    Mm: Sub sub checked_sub "subtraction overflow";
}

impl Neg for Fx {
    type Output = Self;

    #[track_caller]
    fn neg(self) -> Self {
        self.checked_neg().expect("Fx negation overflow")
    }
}

impl Neg for Mm {
    type Output = Self;

    #[track_caller]
    fn neg(self) -> Self {
        Self(self.0.checked_neg().expect("Mm negation overflow"))
    }
}

impl AddAssign for Fx {
    #[track_caller]
    fn add_assign(&mut self, rhs: Self) {
        *self = *self + rhs;
    }
}

impl SubAssign for Fx {
    #[track_caller]
    fn sub_assign(&mut self, rhs: Self) {
        *self = *self - rhs;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    const EPSILON: Fx = Fx(1);
    const HALF: Fx = Fx::from_ratio(1, 2);

    #[test]
    fn mul_and_div_round_ties_away_from_zero() {
        let quarter = Fx::from_ratio(1, 4);
        let two = Fx::from_int(2);
        for (bits, half, quartered) in [(1, 1, 0), (2, 1, 1), (3, 2, 1), (5, 3, 1), (6, 3, 2)] {
            for sign in [1, -1] {
                let x = Fx(sign * bits);
                assert_eq!(x * HALF, Fx(sign * half));
                assert_eq!(x / two, Fx(sign * half));
                assert_eq!(x * quarter, Fx(sign * quartered));
                assert_eq!(x / -two, Fx(-sign * half));
            }
        }
    }

    #[test]
    fn from_ratio_rounds_to_nearest() {
        // 2^32 / 3 = 1431655765.33.., and twice that is 2863311530.67..
        assert_eq!(Fx::from_ratio(1, 3), Fx(1_431_655_765));
        assert_eq!(Fx::from_ratio(2, 3), Fx(2_863_311_531));
        assert_eq!(Fx::from_ratio(-2, 3), Fx(-2_863_311_531));
        assert_eq!(Fx::from_ratio(2, -3), Fx(-2_863_311_531));
        assert_eq!(Fx::from_ratio(1, 1 << 33), EPSILON);
        assert_eq!(Fx::from_ratio(-1, 1 << 33), Fx(-1));
        assert_eq!(Fx::from_ratio(1, (1 << 33) + 1), Fx::ZERO);
        assert_eq!(Fx::from_ratio(i64::MIN, i64::MIN), Fx::ONE);
    }

    #[test]
    fn floor_and_round() {
        for (x, floor, round) in [
            (Fx::ZERO, 0, 0),
            (HALF, 0, 1),
            (HALF - EPSILON, 0, 0),
            (-EPSILON, -1, 0),
            (-HALF, -1, -1),
            (EPSILON - HALF, -1, 0),
            (Fx::from_ratio(-5, 2), -3, -3),
            (Fx::from_int(-3), -3, -3),
            (Fx::MAX, i64::from(i32::MAX), 1 << 31),
            (Fx::MIN, -1 << 31, -1 << 31),
        ] {
            assert_eq!((x.floor(), x.round()), (floor, round), "{x}");
        }
    }

    #[test]
    fn overflow_edges() {
        let minus_one = -Fx::ONE;
        assert_eq!(Fx::MAX.checked_add(EPSILON), None);
        assert_eq!(Fx::MIN.checked_sub(EPSILON), None);
        assert_eq!(Fx::MIN.checked_neg(), None);
        assert_eq!(Fx::MIN.checked_div(minus_one), None);
        assert_eq!(Fx::MIN.checked_mul(minus_one), None);
        assert_eq!(Fx::MIN.checked_mul(Fx::MIN), None);
        assert_eq!(Fx::MIN.checked_div(EPSILON), None);
        assert_eq!(Fx::MAX.checked_div(HALF), None);
        assert_eq!(Fx::MAX.checked_mul(Fx::ONE), Some(Fx::MAX));
        assert_eq!(Fx::MIN.checked_div(Fx::ONE), Some(Fx::MIN));
        assert_eq!(Fx::MAX.checked_mul(minus_one), Some(-Fx::MAX));
        // Only out of range once rounded.
        assert_eq!(Fx::MAX.checked_mul(Fx::ONE + EPSILON), None);
        assert_eq!(Fx::from_int(i32::MIN), Fx::MIN);

        assert_eq!(Mm(i64::MAX).checked_add(Mm(1)), None);
        assert_eq!(Mm(i64::MIN).checked_sub(Mm(1)), None);
        assert_eq!(-(Mm(2) + Mm(3) - Mm(10)), Mm(5));
    }

    #[test]
    fn division_by_zero() {
        assert_eq!(Fx::ONE.checked_div(Fx::ZERO), None);
        assert_eq!(Fx::ZERO.checked_div(Fx::ZERO), None);
    }

    #[test]
    fn operators_panic() {
        let cases: [(&str, fn()); 13] = [
            ("Fx addition", || _ = Fx::MAX + EPSILON),
            ("Fx subtraction", || _ = Fx::MIN - EPSILON),
            ("Fx multiplication", || _ = Fx::MAX * Fx::MAX),
            ("Fx division", || _ = Fx::ONE / Fx::ZERO),
            ("Fx division", || _ = Fx::MIN / -Fx::ONE),
            ("Fx negation", || _ = -Fx::MIN),
            ("Fx addition", || {
                let mut x = Fx::MAX;
                x += EPSILON;
            }),
            ("Fx subtraction", || {
                let mut x = Fx::MIN;
                x -= EPSILON;
            }),
            ("Fx::from_ratio", || _ = Fx::from_ratio(1, 0)),
            ("Fx::from_ratio", || _ = Fx::from_ratio(1 << 31, 1)),
            ("Mm addition", || _ = Mm(i64::MAX) + Mm(1)),
            ("Mm subtraction", || _ = Mm(i64::MIN) - Mm(1)),
            ("Mm negation", || _ = -Mm(i64::MIN)),
        ];
        for (expected, case) in cases {
            let payload = std::panic::catch_unwind(case).expect_err(expected);
            let message = payload
                .downcast_ref::<String>()
                .map(String::as_str)
                .or_else(|| payload.downcast_ref::<&str>().copied())
                .unwrap();
            assert!(message.contains(expected), "{message}");
        }
    }

    #[test]
    fn display() {
        for (x, text) in [
            (Fx::ZERO, "0.0000000000"),
            (Fx::from_ratio(-1, 4), "-0.2500000000"),
            (Fx::from_ratio(-5, 4), "-1.2500000000"),
            (Fx::from_ratio(1, 3), "0.3333333333"),
            (EPSILON, "0.0000000002"),
            (-EPSILON, "-0.0000000002"),
            (Fx::ONE - EPSILON, "0.9999999998"),
            (Fx::MAX, "2147483647.9999999998"),
            (Fx::MIN, "-2147483648.0000000000"),
        ] {
            assert_eq!(x.to_string(), text);
        }
        assert_eq!(format!("{:>14}", -HALF), " -0.5000000000");
    }

    proptest! {
        #[test]
        fn mul_and_div_are_symmetric(a in -1i64 << 48..1 << 48, b in -1i64 << 46..1 << 46) {
            let (a, b) = (Fx(a), Fx(b));
            prop_assert_eq!(a * b, b * a);
            prop_assert_eq!(-a * b, -(a * b));
            prop_assert_eq!(a * -b, -(a * b));
            prop_assume!(b.0.abs() > 1 << 18); // else the quotient may overflow
            prop_assert_eq!(-a / b, -(a / b));
            prop_assert_eq!(a / -b, -(a / b));
        }

        #[test]
        fn from_ratio_undoes_scaling(n: i32, d in any::<i32>().prop_filter("nonzero", |&d| d != 0)) {
            let (n64, d64) = (i64::from(n), i64::from(d));
            prop_assert_eq!(Fx::from_ratio(n64 * d64, d64), Fx::from_int(n));
        }
    }
}
