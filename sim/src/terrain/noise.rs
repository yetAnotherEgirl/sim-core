//! Integer noise and trigonometry for terrain, the same on every machine.
//!
//! Shared with `build.rs` (through `#[path]`), which makes the static maps with it, so
//! it uses nothing but `std`. Lattice coordinates are fixed point with [`BITS`]
//! fractional bits; directions are fixed point with [`UNIT_BITS`].

/// Fractional bits of lattice coordinates and of noise values.
pub const BITS: u32 = 16;
/// One, in lattice coordinates and noise values.
pub const ONE: i64 = 1 << BITS;
/// Fractional bits of unit vectors.
pub const UNIT_BITS: u32 = 30;
/// One, in unit vectors.
pub const UNIT: i64 = 1 << UNIT_BITS;

/// Mixes a lattice point and a seed into 64 well-spread bits.
#[inline]
pub fn hash(x: i64, y: i64, z: i64, seed: u64) -> u64 {
    let mut h = (x as u64)
        .wrapping_mul(0x9E37_79B9_7F4A_7C15)
        .wrapping_add((y as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F))
        .wrapping_add((z as u64).wrapping_mul(0x1656_67B1_9E37_79F9))
        ^ seed;
    h ^= h >> 31;
    h = h.wrapping_mul(0xD6E8_FEB8_6659_FD93);
    h ^= h >> 32;
    h = h.wrapping_mul(0xD6E8_FEB8_6659_FD93);
    h ^ (h >> 29)
}

/// A seed for one use of the noise, from the body's seed and a number for the use.
pub fn sub_seed(seed: u64, n: u64) -> u64 {
    hash(n as i64, 0x5EED, 0, seed)
}

/// Fractional bits of the lattice coordinates and values inside [`perlin`]: finer than
/// [`BITS`], so that noise of long wavelength still changes smoothly over a metre (at 16
/// bits, a 150 km wavelength moved in steps of 2.3 m, and steep ground came out as stairs).
pub const FINE_BITS: u32 = 32;
/// One, in [`FINE_BITS`].
pub const FINE: i64 = 1 << FINE_BITS;

/// 6t⁵ − 15t⁴ + 10t³, for t from 0 to [`FINE`].
#[inline]
fn fade(t: i64) -> i64 {
    let t = i128::from(t);
    let one = i128::from(FINE);
    let t3 = (((t * t) >> FINE_BITS) * t) >> FINE_BITS;
    let inner = ((t * (t * 6 - 15 * one)) >> FINE_BITS) + 10 * one;
    ((t3 * inner) >> FINE_BITS) as i64
}

#[inline]
fn lerp(a: i64, b: i64, t: i64) -> i64 {
    a + ((i128::from(b - a) * i128::from(t)) >> FINE_BITS) as i64
}

/// The dot product of one of the 12 edge gradients of a cube with an offset.
#[inline]
fn grad(h: u64, x: i64, y: i64, z: i64) -> i64 {
    match h & 15 {
        0 | 12 => x + y,
        1 | 13 => -x + y,
        2 => x - y,
        3 => -x - y,
        4 => x + z,
        5 => -x + z,
        6 => x - z,
        7 => -x - z,
        8 => y + z,
        9 | 14 => -y + z,
        10 => y - z,
        _ => -y - z,
    }
}

/// Gradient noise at a point in lattice coordinates with [`FINE_BITS`] fractional bits,
/// between −[`FINE`] and [`FINE`]. Continuous everywhere, zero at lattice points.
pub fn perlin(p: [i64; 3], seed: u64) -> i64 {
    let [xi, yi, zi] = p.map(|c| c >> FINE_BITS);
    let [xf, yf, zf] = p.map(|c| c & (FINE - 1));
    let [u, v, w] = [xf, yf, zf].map(fade);
    let corner = |dx: i64, dy: i64, dz: i64| {
        let h = hash(xi + dx, yi + dy, zi + dz, seed);
        grad(h, xf - dx * FINE, yf - dy * FINE, zf - dz * FINE)
    };
    let x00 = lerp(corner(0, 0, 0), corner(1, 0, 0), u);
    let x10 = lerp(corner(0, 1, 0), corner(1, 1, 0), u);
    let x01 = lerp(corner(0, 0, 1), corner(1, 0, 1), u);
    let x11 = lerp(corner(0, 1, 1), corner(1, 1, 1), u);
    let y0 = lerp(x00, x10, v);
    let y1 = lerp(x01, x11, v);
    lerp(y0, y1, w).clamp(-FINE, FINE)
}

/// Lattice coordinates of a point in mm with [`FINE_BITS`] fractional bits, for the
/// `scale` of [`lattice`].
#[inline]
pub fn fine_lattice(p: [i64; 3], scale: i64) -> [i64; 3] {
    p.map(|c| ((i128::from(c) * i128::from(scale)) >> (32 + BITS - FINE_BITS)) as i64)
}

/// Lattice coordinates of a point in mm, for a wavelength given as `scale` =
/// 2^(BITS + 32) / wavelength in mm.
#[inline]
pub fn lattice(p: [i64; 3], scale: i64) -> [i64; 3] {
    p.map(|c| ((i128::from(c) * i128::from(scale)) >> 32) as i64)
}

/// The `scale` of [`lattice`] for a wavelength in mm.
pub fn scale_for(wavelength_mm: i64) -> i64 {
    ((1i128 << (BITS + 32)) / i128::from(wavelength_mm.max(1))) as i64
}

/// Several octaves of noise, each half the wavelength of the one before, weighted by
/// `gain` (in [`ONE`]s) each time. Normalised to between −[`ONE`] and [`ONE`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Fbm {
    /// Per octave: lattice scale, weight, seed.
    octaves: Vec<(i64, i64, u64)>,
    total: i64,
}

impl Fbm {
    pub fn new(wavelength_mm: i64, octaves: u32, gain: i64, seed: u64) -> Self {
        let mut list = Vec::new();
        let (mut weight, mut total) = (ONE, 0);
        for i in 0..octaves.max(1) {
            let wavelength = (wavelength_mm >> i).max(1);
            list.push((scale_for(wavelength), weight, sub_seed(seed, u64::from(i))));
            total += weight;
            weight = (weight * gain) >> BITS;
        }
        Self {
            octaves: list,
            total: total.max(1),
        }
    }

    /// At a point in mm.
    pub fn at(&self, p: [i64; 3]) -> i64 {
        self.fine(p) >> (FINE_BITS - BITS)
    }

    /// At a point in mm, between −[`FINE`] and [`FINE`]: for where small changes in
    /// the noise make large ones in height.
    pub fn fine(&self, p: [i64; 3]) -> i64 {
        let mut sum = 0i128;
        for &(scale, weight, seed) in &self.octaves {
            sum += i128::from(perlin(fine_lattice(p, scale), seed)) * i128::from(weight);
        }
        (sum / i128::from(self.total)) as i64
    }

    /// Ridges: 1 − |noise|, squared and summed, between 0 and [`ONE`]. Sharp crests
    /// along the zeros of the noise.
    pub fn ridged(&self, p: [i64; 3]) -> i64 {
        let mut sum = 0;
        for &(scale, weight, seed) in &self.octaves {
            let r = i128::from(FINE - perlin(fine_lattice(p, scale), seed).abs());
            sum += (((r * r) >> (2 * FINE_BITS - BITS)) as i64) * weight;
        }
        sum / self.total
    }
}

/// 0 below `lo`, [`ONE`] above `hi`, and a smooth step between.
pub fn smoothstep(lo: i64, hi: i64, x: i64) -> i64 {
    if hi <= lo {
        return if x >= hi { ONE } else { 0 };
    }
    let t = (((x - lo) << BITS) / (hi - lo)).clamp(0, ONE);
    (((t * t) >> BITS) * (3 * ONE - 2 * t)) >> BITS
}

/// The unit vector of a direction of any length but zero, in [`UNIT`]s.
pub fn unit(dir: [i64; 3]) -> [i64; 3] {
    let big = dir.iter().map(|c| c.unsigned_abs()).max().unwrap_or(0);
    // Down to 30 bits, so that the sum of squares fits.
    let shift = (64 - big.leading_zeros()).saturating_sub(30);
    let d = dir.map(|c| c >> shift);
    let squares = d.iter().map(|c| (c * c) as u64).sum::<u64>();
    let length = squares.isqrt().max(1) as i64;
    d.map(|c| (c << UNIT_BITS) / length)
}

/// Thousandths of a degree in a quarter turn, and in a half.
pub const QUARTER_MDEG: i64 = 90_000;

/// The sine of an angle in thousandths of a degree, in [`UNIT`]s. Slow: for making
/// maps and setting up, not for every sample.
pub fn sin_mdeg(mdeg: i64) -> i64 {
    let a = mdeg.rem_euclid(360_000);
    let (a, sign) = if a >= 180_000 {
        (a - 180_000, -1)
    } else {
        (a, 1)
    };
    let a = if a > QUARTER_MDEG { 180_000 - a } else { a };
    // Radians in 2^-60: π/180000 × 2^60.
    let x = i128::from(a) * 20_122_276_272_436;
    let one: i128 = 1 << 60;
    // Taylor series, enough terms for a quarter turn.
    let x2 = (x * x) >> 60;
    let mut term = x;
    let mut sum = x;
    for n in 1..12 {
        term = -((term * x2) >> 60) / ((2 * n) * (2 * n + 1));
        sum += term;
    }
    let sum = sum.clamp(-one, one);
    sign * (sum >> (60 - UNIT_BITS)) as i64
}

/// The angle whose sine this is (in [`UNIT`]s), in thousandths of a degree from −90 000
/// to 90 000.
pub fn asin_mdeg(s: i64) -> i64 {
    let s = s.clamp(-UNIT, UNIT);
    let (mut lo, mut hi) = (-QUARTER_MDEG, QUARTER_MDEG);
    while hi - lo > 1 {
        let mid = (lo + hi) / 2;
        if sin_mdeg(mid) <= s {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}

/// The angle between two unit vectors, in thousandths of a degree from 0 to 180 000.
pub fn angle_mdeg(a: [i64; 3], b: [i64; 3]) -> i64 {
    let dot = (0..3).map(|i| (a[i] * b[i]) >> UNIT_BITS).sum::<i64>();
    QUARTER_MDEG - asin_mdeg(dot)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn trigonometry() {
        assert_eq!(sin_mdeg(0), 0);
        assert!((sin_mdeg(90_000) - UNIT).abs() <= 2);
        assert!((sin_mdeg(30_000) - UNIT / 2).abs() <= 2);
        assert!((sin_mdeg(-30_000) + UNIT / 2).abs() <= 2);
        assert!((sin_mdeg(210_000) + UNIT / 2).abs() <= 2);
        assert!((asin_mdeg(UNIT / 2) - 30_000).abs() <= 1);
        assert_eq!(angle_mdeg([UNIT, 0, 0], [0, UNIT, 0]), 90_000);
        assert!(angle_mdeg([UNIT, 0, 0], [-UNIT, 0, 0]) >= 179_999);
    }

    #[test]
    fn units_have_unit_length() {
        for dir in [
            [1, 0, 0],
            [-3, 4, 0],
            [640_000_000, 20_000, -60_000],
            [i64::MAX / 2, i64::MIN / 2, 7],
        ] {
            let u = unit(dir);
            let length: i128 = u.iter().map(|&c| i128::from(c) * i128::from(c)).sum();
            let one = i128::from(UNIT) * i128::from(UNIT);
            assert!((length - one).abs() < one >> 25, "{dir:?}");
        }
    }

    #[test]
    fn perlin_is_bounded_and_continuous() {
        let mut last = perlin([0, 0, 0], 3);
        let mut most = 0;
        let mut changes = 0;
        for i in 1..200_000i64 {
            let p = [i * 37, i * 11 - 900_000, 5000 - i * 23].map(|c| c << 16);
            let n = perlin(p, 3);
            assert!(n.abs() <= FINE);
            most = most.max(n.abs());
            if i > 1 {
                // Neighbouring points a fraction of a lattice cell apart.
                assert!((n - last).abs() < FINE / 100, "{i}");
            }
            changes += i32::from(n != last);
            last = n;
        }
        assert!(most > FINE / 2);
        // Even steps of a 65536th of a cell change it.
        assert!(changes > 199_000, "{changes}");
    }
}
