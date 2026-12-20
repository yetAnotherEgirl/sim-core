//! Static maps: values fixed for each world (temperature, humidity, heat flow…), made
//! once from its data file and looked up by direction.
//!
//! `build.rs` makes the maps of the built-in bodies when the crate is compiled (through
//! `#[path]`, so this uses nothing from the crate but [`noise`](super::noise)), and the
//! crate embeds them. Maps of other game data are made the same way when it is loaded.
//!
//! A map is a cube map: each of the six faces of a cube is a grid of `SIZE` by `SIZE`
//! cells, and a value is stored at every corner of every cell. Corners on the edge of a
//! face are the same points as those of its neighbour, and get the same value, so
//! looking up between corners (bilinearly) is continuous over the whole sphere.

use super::noise::{Fbm, ONE, angle_mdeg, asin_mdeg, unit};
use serde::{Deserialize, Serialize};

/// Cells along an edge of a face.
pub const SIZE: usize = 64;
const CORNERS: usize = SIZE + 1;
/// Bytes in a map.
pub const BYTES: usize = 6 * CORNERS * CORNERS;

/// How one map is made: a smooth base plus noise, as a value from 0 to 255.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MapSpec {
    /// What it is for, such as "temperature": the rules of the body look it up by name.
    pub name: String,
    pub base: Base,
    /// How far noise moves the value up or down.
    #[serde(default)]
    pub noise: i64,
    /// Of the broadest noise, in degrees of arc.
    #[serde(default = "default_wavelength")]
    pub wavelength_deg: i64,
    #[serde(default = "default_octaves")]
    pub octaves: u32,
    #[serde(default)]
    pub seed: u64,
}

fn default_wavelength() -> i64 {
    30
}

fn default_octaves() -> u32 {
    4
}

/// Profiles are (degrees, value) points in increasing order of degrees, joined by
/// straight lines, and level past either end.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Base {
    Flat(i64),
    /// By latitude, from −90 (south) to 90 (north).
    Latitude(Vec<(i64, i64)>),
    /// By the angle from a direction in the fixed frame of the body, 0 to 180. A locked
    /// body faces what it goes around with −x.
    FromPoint((i64, i64, i64), Vec<(i64, i64)>),
}

/// A value along a profile, at an angle in thousandths of a degree, in 256ths.
fn along(profile: &[(i64, i64)], mdeg: i64) -> i64 {
    let Some(&(first, value)) = profile.first() else {
        return 0;
    };
    if mdeg <= first * 1000 {
        return value * 256;
    }
    for pair in profile.windows(2) {
        let [(a, va), (b, vb)] = [pair[0], pair[1]].map(|(d, v)| (d * 1000, v * 256));
        if mdeg <= b {
            return match b > a {
                true => va + (vb - va) * (mdeg - a) / (b - a),
                false => vb,
            };
        }
    }
    profile.last().map_or(0, |&(_, v)| v * 256)
}

/// Units of a unit vector per degree of arc: 2^30 × π / 180.
const UNITS_PER_DEGREE: i64 = 18_740_330;

impl MapSpec {
    /// The value in a direction, given as a unit vector, from 0 to 255.
    pub fn value(&self, dir: [i64; 3], noise: &Fbm) -> u8 {
        let base = match &self.base {
            Base::Flat(v) => v * 256,
            Base::Latitude(profile) => along(profile, asin_mdeg(dir[1])),
            Base::FromPoint((x, y, z), profile) => {
                along(profile, angle_mdeg(dir, unit([*x, *y, *z])))
            }
        };
        let noise = noise.at(dir) * self.noise * 256 / ONE;
        ((base + noise + 128) / 256).clamp(0, 255) as u8
    }

    pub fn noise(&self) -> Fbm {
        let wavelength = self.wavelength_deg.max(1) * UNITS_PER_DEGREE;
        Fbm::new(wavelength, self.octaves, ONE / 2, self.seed)
    }

    /// Every corner of every face, in the order [`Map::at`] reads them.
    pub fn make(&self) -> Vec<u8> {
        let noise = self.noise();
        let mut bytes = Vec::with_capacity(BYTES);
        let step = 2 * ONE / SIZE as i64;
        for face in 0..6 {
            for j in 0..CORNERS as i64 {
                for i in 0..CORNERS as i64 {
                    let point = face_point(face, -ONE + i * step, -ONE + j * step);
                    bytes.push(self.value(unit(point), &noise));
                }
            }
        }
        bytes
    }

    /// Changes whenever the map would: to tell whether embedded bytes are this map's.
    pub fn key(&self) -> u64 {
        let text = format!("{SIZE} {self:?}");
        text.bytes().fold(0xcbf2_9ce4_8422_2325, |h, b| {
            (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3)
        })
    }
}

/// The point (u, v) of a face of the cube of half-side [`ONE`]. The inverse of
/// [`face_of`].
fn face_point(face: usize, u: i64, v: i64) -> [i64; 3] {
    match face {
        0 => [ONE, v, u],
        1 => [-ONE, v, u],
        2 => [u, ONE, v],
        3 => [u, -ONE, v],
        4 => [u, v, ONE],
        _ => [u, v, -ONE],
    }
}

/// The face a direction goes through, and where on it, from −[`ONE`] to [`ONE`].
fn face_of(dir: [i64; 3]) -> (usize, i64, i64) {
    let [x, y, z] = dir;
    let [ax, ay, az] = dir.map(i64::abs);
    let ratio = |a: i64, m: i64| ((i128::from(a) << 16) / i128::from(m.max(1))) as i64;
    if ax >= ay && ax >= az {
        (usize::from(x < 0), ratio(z, ax), ratio(y, ax))
    } else if ay >= az {
        (2 + usize::from(y < 0), ratio(x, ay), ratio(z, ay))
    } else {
        (4 + usize::from(z < 0), ratio(x, az), ratio(y, az))
    }
}

/// A map made by [`MapSpec::make`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Map(pub Vec<u8>);

impl Map {
    /// The value in a direction of any length but zero, in 256ths, from 0 to 255 × 256.
    pub fn at(&self, dir: [i64; 3]) -> i64 {
        let (face, u, v) = face_of(dir);
        let cell = |c: i64| {
            let g = (c + ONE) * SIZE as i64 / 2;
            let i = (g >> 16).clamp(0, SIZE as i64 - 1);
            (i as usize, g - (i << 16))
        };
        let ((i, fu), (j, fv)) = (cell(u), cell(v));
        let corner = |i: usize, j: usize| i64::from(self.0[(face * CORNERS + j) * CORNERS + i]);
        let low = corner(i, j) * (ONE - fu) + corner(i + 1, j) * fu;
        let high = corner(i, j + 1) * (ONE - fu) + corner(i + 1, j + 1) * fu;
        (low * (ONE - fv) + high * fv) >> (32 - 8)
    }
}
