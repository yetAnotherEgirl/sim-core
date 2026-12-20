//! Numbers, angles and vectors for geometry and orbits.
//!
//! [`Fx`](crate::Fx) has a fixed range, which is right for quantities but not for
//! orbits: cubing a distance and dividing a star's pull by it needs some 150 binary
//! digits. A [`Real`] keeps 63 significant bits at any size. It is made of integers
//! and every operation rounds in one defined way, so results are the same bits on
//! every platform, which `f64` and platform maths libraries don't promise.
//!
//! State that changes every tick should still be stored as integers with a fixed unit
//! ([`Mm`], [`Angle`]), so that errors don't depend on where something is.

use crate::maths_types::fx::Mm;
use serde::{Deserialize, Serialize};
use std::cmp::Ordering;
use std::ops::{Add, AddAssign, Div, Mul, Neg, Sub};

/// `mantissa * 2^exponent`. The mantissa is 0 (and then so is the exponent), or has
/// exactly 63 significant bits, so equal numbers have equal fields.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Real {
    mantissa: i64,
    exponent: i32,
}

/// Significant bits of a mantissa.
const BITS: i32 = 63;

impl Real {
    pub const ZERO: Self = Self {
        mantissa: 0,
        exponent: 0,
    };
    pub const ONE: Self = Self {
        mantissa: 1 << 62,
        exponent: -62,
    };
    pub const HALF: Self = Self {
        mantissa: 1 << 62,
        exponent: -63,
    };
    pub const TWO: Self = Self {
        mantissa: 1 << 62,
        exponent: -61,
    };
    pub const PI: Self = Self {
        mantissa: 7_244_019_458_077_122_842,
        exponent: -61,
    };
    /// A full turn in radians.
    pub const TAU: Self = Self {
        mantissa: 7_244_019_458_077_122_842,
        exponent: -60,
    };

    /// `value * 2^exponent`, rounded to nearest, ties away from zero.
    pub fn scaled(value: i128, exponent: i32) -> Self {
        if value == 0 {
            return Self::ZERO;
        }
        let magnitude = value.unsigned_abs();
        let excess = 128 - magnitude.leading_zeros() as i32 - BITS;
        let mut exponent = exponent + excess;
        let mut mantissa = if excess > 0 {
            ((magnitude >> (excess - 1)) + 1) >> 1
        } else {
            magnitude << -excess
        };
        if mantissa >> BITS != 0 {
            mantissa >>= 1;
            exponent += 1;
        }
        let mantissa = mantissa as i64;
        Self {
            mantissa: if value < 0 { -mantissa } else { mantissa },
            exponent,
        }
    }

    pub fn from_int(n: i64) -> Self {
        Self::scaled(n.into(), 0)
    }

    /// Panics if `den` is zero.
    #[track_caller]
    pub fn from_ratio(num: i64, den: i64) -> Self {
        Self::from_int(num) / Self::from_int(den)
    }

    /// `self * 2^bits` as an integer, rounded to nearest, ties away from zero.
    /// `None` if it has more than 126 bits.
    pub fn checked_to_scaled(self, bits: i32) -> Option<i128> {
        let shift = self.exponent + bits;
        let mantissa = i128::from(self.mantissa);
        if self.mantissa == 0 || shift < -BITS - 1 {
            Some(0)
        } else if shift < 0 {
            let magnitude = mantissa.unsigned_abs();
            let rounded = ((magnitude >> (-shift - 1)) + 1) >> 1;
            Some(rounded as i128 * mantissa.signum())
        } else {
            (shift <= BITS).then(|| mantissa << shift)
        }
    }

    #[track_caller]
    pub fn to_scaled(self, bits: i32) -> i128 {
        self.checked_to_scaled(bits).expect("Real out of range")
    }

    /// The nearest integer. Panics if it doesn't fit.
    #[track_caller]
    pub fn to_int(self) -> i64 {
        i64::try_from(self.to_scaled(0)).expect("Real out of range for an i64")
    }

    #[track_caller]
    pub fn to_mm(self) -> Mm {
        Mm(self.to_int())
    }

    /// The exact parts, as `mantissa * 2^exponent`, for converting to another format.
    pub fn parts(self) -> (i64, i32) {
        (self.mantissa, self.exponent)
    }

    pub fn is_zero(self) -> bool {
        self.mantissa == 0
    }

    pub fn is_negative(self) -> bool {
        self.mantissa < 0
    }

    pub fn abs(self) -> Self {
        Self {
            mantissa: self.mantissa.abs(),
            ..self
        }
    }

    /// Panics if negative.
    #[track_caller]
    pub fn sqrt(self) -> Self {
        assert!(!self.is_negative(), "square root of a negative Real");
        // An even exponent, with as many bits as fit for the root to be exact to 63.
        let shift = if self.exponent % 2 == 0 { 64 } else { 63 };
        let root = ((self.mantissa as u128) << shift).isqrt();
        Self::scaled(root as i128, (self.exponent - shift) / 2)
    }

    pub fn squared(self) -> Self {
        self * self
    }

    /// The natural logarithm, to within a few times 2^-60. Panics unless positive.
    #[track_caller]
    pub fn ln(self) -> Self {
        assert!(self.mantissa > 0, "logarithm of a Real that isn't positive");
        // self = f * 2^k, with f from 1 up to 2, and ln f = 2 atanh(s) for s below 1/3.
        let k = i128::from(self.exponent + BITS - 1);
        let m = i128::from(self.mantissa);
        let s = ((m - ONE_62) << 62) / (m + ONE_62);
        let squared = (s * s) >> 62;
        let (mut sum, mut power, mut n) = (0, s, 1);
        while power != 0 {
            sum += power / n;
            power = (power * squared) >> 62;
            n += 2;
        }
        let whole = k.checked_mul(LN_2_100).expect("logarithm out of range");
        Self::scaled(whole + (sum << 39), -100)
    }

    /// e to this power, to within a few parts in 2^60. Panics if the power is
    /// more than about a million.
    #[track_caller]
    pub fn exp(self) -> Self {
        let x = self.checked_to_scaled(100);
        let x = x
            .filter(|x| x.unsigned_abs() < 1 << 120)
            .expect("power out of range");
        // x = k ln 2 + r, with r at most half of ln 2.
        let k = (x + LN_2_100 / 2).div_euclid(LN_2_100);
        let r = (x - k * LN_2_100 + (1 << 37)) >> 38;
        let (mut sum, mut term, mut n) = (ONE_62, ONE_62, 1);
        while term != 0 {
            term = ((term * r) >> 62) / n;
            sum += term;
            n += 1;
        }
        Self::scaled(sum, k as i32 - 62)
    }

    pub fn sinh(self) -> Self {
        let up = self.exp();
        (up - Self::ONE / up) * Self::HALF
    }

    pub fn cosh(self) -> Self {
        let up = self.exp();
        (up + Self::ONE / up) * Self::HALF
    }

    /// The inverse of [`sinh`](Self::sinh).
    pub fn asinh(self) -> Self {
        let size = self.abs();
        let result = (size + (size.squared() + Self::ONE).sqrt()).ln();
        if self.is_negative() { -result } else { result }
    }
}

/// One, in units of 2^-62.
const ONE_62: i128 = 1 << 62;
/// The natural logarithm of 2, in units of 2^-100.
const LN_2_100: i128 = 878_668_439_483_319_573_618_263_538_048;

impl Add for Real {
    type Output = Self;

    fn add(self, rhs: Self) -> Self {
        if self.is_zero() {
            return rhs;
        }
        if rhs.is_zero() {
            return self;
        }
        let (big, small) = if self.exponent >= rhs.exponent {
            (self, rhs)
        } else {
            (rhs, self)
        };
        let shift = big.exponent - small.exponent;
        if shift > BITS {
            return big; // less than half a unit in its last place
        }
        let sum = (i128::from(big.mantissa) << shift) + i128::from(small.mantissa);
        Self::scaled(sum, small.exponent)
    }
}

impl Neg for Real {
    type Output = Self;

    fn neg(self) -> Self {
        Self {
            mantissa: -self.mantissa,
            ..self
        }
    }
}

impl Sub for Real {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self {
        self + -rhs
    }
}

impl Mul for Real {
    type Output = Self;

    fn mul(self, rhs: Self) -> Self {
        let exponent = self.exponent + rhs.exponent;
        let product =
            u128::from(self.mantissa.unsigned_abs()) * u128::from(rhs.mantissa.unsigned_abs());
        // Two mantissas of 63 bits make 125 or 126: then this is what `scaled` does,
        // without having to find out how long the product is. Zero, or anything else,
        // goes the long way.
        if product >> 124 == 0 {
            let product = i128::from(self.mantissa) * i128::from(rhs.mantissa);
            return Self::scaled(product, exponent);
        }
        let excess = if product >> 125 == 0 { BITS - 1 } else { BITS };
        let mut exponent = exponent + excess;
        let mut mantissa = ((product >> (excess - 1)) + 1) >> 1;
        if mantissa >> BITS != 0 {
            mantissa >>= 1;
            exponent += 1;
        }
        let mantissa = mantissa as i64;
        Self {
            mantissa: match (self.mantissa < 0) != (rhs.mantissa < 0) {
                true => -mantissa,
                false => mantissa,
            },
            exponent,
        }
    }
}

impl Div for Real {
    type Output = Self;

    #[track_caller]
    fn div(self, rhs: Self) -> Self {
        assert!(!rhs.is_zero(), "Real division by zero");
        let quotient = (i128::from(self.mantissa) << BITS) / i128::from(rhs.mantissa);
        Self::scaled(quotient, self.exponent - rhs.exponent - BITS)
    }
}

impl AddAssign for Real {
    fn add_assign(&mut self, rhs: Self) {
        *self = *self + rhs;
    }
}

impl Ord for Real {
    // As the sign of `self - other`, without working it out: mantissas all have 63
    // significant bits, so of two with the same sign, the larger exponent is the larger.
    fn cmp(&self, other: &Self) -> Ordering {
        let (a, b) = (self.mantissa, other.mantissa);
        match a.signum().cmp(&b.signum()) {
            Ordering::Equal if a == 0 => Ordering::Equal,
            Ordering::Equal => {
                let larger = self
                    .exponent
                    .cmp(&other.exponent)
                    .then(a.abs().cmp(&b.abs()));
                if a > 0 { larger } else { larger.reverse() }
            }
            sign => sign,
        }
    }
}

impl PartialOrd for Real {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl From<Mm> for Real {
    fn from(length: Mm) -> Self {
        Self::from_int(length.0)
    }
}

/// An angle in units of 2^-64 turns, so that going round is ordinary wrapping.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(transparent)]
pub struct Angle(pub u64);

impl Angle {
    pub const ZERO: Self = Self(0);
    pub const QUARTER: Self = Self(1 << 62);
    pub const HALF: Self = Self(1 << 63);

    pub fn from_degrees(degrees: i64) -> Self {
        Self::from_turns(Real::from_ratio(degrees, 360))
    }

    /// Whole turns are dropped.
    pub fn from_turns(turns: Real) -> Self {
        Self(turns.to_scaled(64) as u64)
    }

    pub fn from_radians(radians: Real) -> Self {
        Self::from_turns(radians / Real::TAU)
    }

    /// In turns, from -1/2 up to 1/2.
    pub fn to_turns(self) -> Real {
        Real::scaled((self.0 as i64).into(), -64)
    }

    /// From -pi up to pi.
    pub fn to_radians(self) -> Real {
        self.to_turns() * Real::TAU
    }

    /// Both to within a few times 2^-62.
    pub fn sin_cos(self) -> (Real, Real) {
        // The part of a quarter turn, folded so that it is at most half of one.
        let part = self.0 << 2;
        let folded = part > 1 << 63;
        let part = if folded { part.wrapping_neg() } else { part };
        const ONE: i128 = 1 << 62;
        let x = (i128::from(part) * i128::from(Real::PI.mantissa)) >> 64;
        let squared = (x * x) >> 62;
        // Taylor series, until the terms vanish.
        let series = |first: i128, mut n: i128| {
            let (mut sum, mut term) = (first, first);
            while term != 0 {
                term = -((term * squared) >> 62) / ((n + 1) * (n + 2));
                sum += term;
                n += 2;
            }
            sum
        };
        let (mut sin, mut cos) = (series(x, 1), series(ONE, 0));
        if folded {
            (sin, cos) = (cos, sin);
        }
        let (sin, cos) = match self.0 >> 62 {
            0 => (sin, cos),
            1 => (cos, -sin),
            2 => (-sin, -cos),
            _ => (-cos, sin),
        };
        (Real::scaled(sin, -62), Real::scaled(cos, -62))
    }

    /// The direction of the point (x, y), anticlockwise from the x axis. Zero for
    /// the origin.
    pub fn atan2(y: Real, x: Real) -> Self {
        let length = (x.squared() + y.squared()).sqrt();
        if length.is_zero() {
            return Self::ZERO;
        }
        let (x, y) = (x / length, y / length);
        // A guess in the first eighth, good to 0.005 rad, moved to where it belongs.
        let (small, big) = (x.abs().min(y.abs()), x.abs().max(y.abs()));
        let ratio = small / big;
        let curve = Real::from_ratio(273, 1000) * (Real::ONE - ratio);
        let guess = Self::from_radians(ratio * (Real::PI / Real::from_int(4) + curve));
        let guess = if y.abs() > x.abs() {
            Self::QUARTER - guess
        } else {
            guess
        };
        let guess = if x.is_negative() {
            Self::HALF - guess
        } else {
            guess
        };
        let mut angle = if y.is_negative() { -guess } else { guess };
        // The sine of what is left, taken for the angle itself, cubes the error.
        for _ in 0..3 {
            let (sin, cos) = angle.sin_cos();
            angle = angle + Self::from_radians(y * cos - x * sin);
        }
        angle
    }
}

impl Add for Angle {
    type Output = Self;

    fn add(self, rhs: Self) -> Self {
        Self(self.0.wrapping_add(rhs.0))
    }
}

impl Sub for Angle {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self {
        Self(self.0.wrapping_sub(rhs.0))
    }
}

impl Neg for Angle {
    type Output = Self;

    fn neg(self) -> Self {
        Self(self.0.wrapping_neg())
    }
}

/// A position in whole millimetres. What it is relative to depends on the use. Axes
/// are as in Godot: right-handed, with y towards the north of a body.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Pos {
    pub x: Mm,
    pub y: Mm,
    pub z: Mm,
}

impl Pos {
    pub const fn new(x: i64, y: i64, z: i64) -> Self {
        Self {
            x: Mm(x),
            y: Mm(y),
            z: Mm(z),
        }
    }
}

impl Add for Pos {
    type Output = Self;

    #[track_caller]
    fn add(self, rhs: Self) -> Self {
        Self {
            x: self.x + rhs.x,
            y: self.y + rhs.y,
            z: self.z + rhs.z,
        }
    }
}

impl Sub for Pos {
    type Output = Self;

    #[track_caller]
    fn sub(self, rhs: Self) -> Self {
        Self {
            x: self.x - rhs.x,
            y: self.y - rhs.y,
            z: self.z - rhs.z,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Vec3 {
    pub x: Real,
    pub y: Real,
    pub z: Real,
}

impl Vec3 {
    pub const X: Self = Self::new(Real::ONE, Real::ZERO, Real::ZERO);
    pub const Y: Self = Self::new(Real::ZERO, Real::ONE, Real::ZERO);
    pub const Z: Self = Self::new(Real::ZERO, Real::ZERO, Real::ONE);

    pub const fn new(x: Real, y: Real, z: Real) -> Self {
        Self { x, y, z }
    }

    pub fn dot(self, rhs: Self) -> Real {
        self.x * rhs.x + self.y * rhs.y + self.z * rhs.z
    }

    pub fn cross(self, rhs: Self) -> Self {
        Self {
            x: self.y * rhs.z - self.z * rhs.y,
            y: self.z * rhs.x - self.x * rhs.z,
            z: self.x * rhs.y - self.y * rhs.x,
        }
    }

    pub fn length(self) -> Real {
        self.dot(self).sqrt()
    }

    /// Panics if the length is zero.
    #[track_caller]
    pub fn unit(self) -> Self {
        self * (Real::ONE / self.length())
    }

    /// Turned anticlockwise around the y axis, as seen from above.
    pub fn turned(self, angle: Angle) -> Self {
        let (sin, cos) = angle.sin_cos();
        Self {
            x: self.x * cos + self.z * sin,
            y: self.y,
            z: self.z * cos - self.x * sin,
        }
    }

    #[track_caller]
    pub fn to_pos(self) -> Pos {
        Pos {
            x: self.x.to_mm(),
            y: self.y.to_mm(),
            z: self.z.to_mm(),
        }
    }
}

impl From<Pos> for Vec3 {
    fn from(pos: Pos) -> Self {
        Self::new(pos.x.into(), pos.y.into(), pos.z.into())
    }
}

impl Add for Vec3 {
    type Output = Self;

    fn add(self, rhs: Self) -> Self {
        Self::new(self.x + rhs.x, self.y + rhs.y, self.z + rhs.z)
    }
}

impl Sub for Vec3 {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self {
        self + -rhs
    }
}

impl Neg for Vec3 {
    type Output = Self;

    fn neg(self) -> Self {
        Self::new(-self.x, -self.y, -self.z)
    }
}

impl Mul<Real> for Vec3 {
    type Output = Self;

    fn mul(self, rhs: Real) -> Self {
        Self::new(self.x * rhs, self.y * rhs, self.z * rhs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    /// Whether two numbers differ by less than 2^`exponent`.
    fn close(a: Real, b: Real, exponent: i32) -> bool {
        (a - b).abs() < Real::scaled(1, exponent)
    }

    #[test]
    fn integers_are_exact() {
        for n in [0, 1, -1, 7, -1000, i64::MAX / 2, i64::MAX, i64::MIN] {
            assert_eq!(Real::from_int(n).to_int(), n);
        }
        assert_eq!(Real::from_int(1), Real::ONE);
        assert_eq!(Real::ONE + Real::ONE, Real::TWO);
        assert_eq!(Real::ONE / Real::TWO, Real::HALF);
        assert_eq!(Real::from_int(5) - Real::from_int(5), Real::ZERO);
    }

    #[test]
    fn rounds_to_nearest_away_from_zero() {
        for (num, den, rounded) in [(5, 2, 3), (-5, 2, -3), (7, 3, 2), (-8, 3, -3), (1, 3, 0)] {
            assert_eq!(Real::from_ratio(num, den).to_int(), rounded, "{num}/{den}");
        }
        assert_eq!(Real::HALF.to_int(), 1);
        assert_eq!(Real::scaled(1, -100).to_int(), 0);
        // 2^63 - 1 and 2^62 - 1/2 need more bits than there are.
        assert_eq!(Real::scaled((1 << 64) - 1, 0), Real::scaled(1, 64));
    }

    #[test]
    fn keeps_its_precision_at_any_size() {
        // The pull of a star over the cube of a distance to it, in mm.
        let distance = Real::from_int(14_500_000_000_000);
        let cube = distance * distance * distance;
        assert!(close(cube / distance / distance / distance, Real::ONE, -60));
        let root = (distance * distance).sqrt();
        assert!(close(root / distance, Real::ONE, -60));
        assert_eq!(Real::scaled(1, 1000).checked_to_scaled(0), None);
    }

    #[test]
    fn sines_of_round_angles() {
        let third = Real::from_ratio(3, 4).sqrt();
        for (degrees, sin, cos) in [
            (0, Real::ZERO, Real::ONE),
            (30, Real::HALF, third),
            (60, third, Real::HALF),
            (90, Real::ONE, Real::ZERO),
            (120, third, -Real::HALF),
            (180, Real::ZERO, -Real::ONE),
            (270, -Real::ONE, Real::ZERO),
            (-30, -Real::HALF, third),
            (390, Real::HALF, third),
        ] {
            let (s, c) = Angle::from_degrees(degrees).sin_cos();
            assert!(
                close(s, sin, -59) && close(c, cos, -59),
                "{degrees}: {s:?} {c:?}"
            );
        }
    }

    #[test]
    fn logarithms_and_powers() {
        let ratio = |a, b| Real::from_ratio(a, b);
        // From 80-digit decimal arithmetic.
        for (x, ln) in [
            (
                Real::HALF,
                ratio(-6_931_471_805_599_453, 10_000_000_000_000_000),
            ),
            (
                Real::from_int(10),
                ratio(23_025_850_929_940_457, 10_000_000_000_000_000),
            ),
            (
                Real::from_int(123_456_789),
                ratio(186_314_017_661_680_180, 10_000_000_000_000_000),
            ),
            (Real::ONE, Real::ZERO),
        ] {
            assert!(close(x.ln(), ln, -52), "ln {x:?}: {:?}", x.ln());
        }
        let tiny = Real::scaled(1, -40);
        assert!(close((Real::ONE + tiny).ln() / tiny, Real::ONE, -20));
        let e = ratio(27_182_818_284_590_452, 10_000_000_000_000_000);
        assert!(close(Real::ONE.exp(), e, -52));
        assert_eq!(Real::ZERO.exp(), Real::ONE);
        // e^-30 is 9.3576229688401746e-14.
        let small = Real::from_int(-30).exp() * Real::from_int(100_000_000_000_000);
        let small = small / ratio(93_576_229_688_401_746, 10_000_000_000_000_000);
        assert!(close(small, Real::ONE, -50), "{small:?}");
        let three = Real::from_int(3);
        assert!(close(three.asinh().sinh(), three, -55));
        assert!(close((-three).asinh().sinh(), -three, -55));
        let c = three.cosh();
        let s = three.sinh();
        assert!(close(c.squared() - s.squared(), Real::ONE, -50));
    }

    #[test]
    fn turning_goes_from_x_towards_minus_z() {
        let turned = Vec3::X.turned(Angle::QUARTER);
        assert_eq!((turned.x, turned.z), (Real::ZERO, -Real::ONE));
    }

    /// Saved states and hashes depend on every one of these bits.
    #[test]
    fn results_are_these_exact_bits() {
        let third = Real::from_ratio(1, 3);
        let (sin, cos) = Angle::from_radians(Real::ONE).sin_cos();
        let angle = Angle::atan2(Real::from_int(3), Real::from_int(-4));
        // Agrees with 60-digit decimal arithmetic to within 8 in the last place.
        for (value, expected) in [
            (third, 6_148_914_691_236_517_205),
            (third.sqrt(), 5_325_116_328_314_171_701),
            (sin, 7_761_199_951_101_802_512),
            (cos, 4_983_409_179_392_355_913),
        ] {
            assert!(value.mantissa.abs_diff(expected) <= 8, "{value:?}");
        }
        assert!(
            angle.0.abs_diff(7_334_123_242_697_134_285) <= 8,
            "{angle:?}"
        );
        let hash = crate::world::hash::stable_hash(&(third, third.sqrt(), sin, cos, angle));
        assert_eq!(hash, 6_762_520_824_530_837_729);
    }

    proptest! {
        /// The quick ways of multiplying and comparing give the very bits of the long
        /// ways: a scaled product, and the sign of a difference.
        #[test]
        fn quick_ways_change_nothing(
            a: i64, b: i64, ea in -300i32..300, eb in -300i32..300, zero in 0u8..8,
        ) {
            let x = Real::scaled(i128::from(a), ea);
            let y = match zero {
                0 => Real::ZERO,
                1 => x,
                2 => -x,
                _ => Real::scaled(i128::from(b), eb),
            };
            let long = Real::scaled(i128::from(x.mantissa) * i128::from(y.mantissa), x.exponent + y.exponent);
            prop_assert_eq!(x * y, long);
            prop_assert_eq!(x.cmp(&y), (x - y).mantissa.cmp(&0));
            prop_assert_eq!(y.cmp(&x), (y - x).mantissa.cmp(&0));
        }

        #[test]
        fn arithmetic_agrees_with_integers(a in -1i64 << 30..1 << 30, b in -1i64 << 30..1 << 30) {
            let [x, y] = [a, b].map(Real::from_int);
            prop_assert_eq!((x + y).to_int(), a + b);
            prop_assert_eq!((x - y).to_int(), a - b);
            prop_assert_eq!((x * y).to_int(), a * b);
            prop_assert_eq!(x.cmp(&y), a.cmp(&b));
            if b != 0 {
                prop_assert_eq!((x * y / y).to_int(), a);
            }
            prop_assert_eq!(x.squared().sqrt(), x.abs());
        }

        #[test]
        fn angles_survive_the_round_trip(bits: u64, length in 1i64..1 << 40) {
            let angle = Angle(bits);
            let (sin, cos) = angle.sin_cos();
            prop_assert!(close(sin.squared() + cos.squared(), Real::ONE, -58));
            let length = Real::from_int(length);
            let back = Angle::atan2(sin * length, cos * length);
            prop_assert!(close((back - angle).to_radians(), Real::ZERO, -56), "{:?}", back);
            let back = Angle::from_radians(angle.to_radians());
            prop_assert!(close((back - angle).to_turns(), Real::ZERO, -60));
        }

        #[test]
        fn logarithms_undo_powers(numerator in -40_000i64..40_000, exponent in -80i32..80) {
            let x = Real::from_ratio(numerator, 1000);
            let back = x.exp().ln();
            prop_assert!(close(back, x, -50), "{:?} {:?}", x, back);
            let y = Real::scaled(numerator.abs().max(1).into(), exponent);
            let back = y.ln().exp() / y;
            prop_assert!(close(back, Real::ONE, -50), "{:?} {:?}", y, back);
        }
    }
}
