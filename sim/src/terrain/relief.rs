//! The height of the ground: one generator for every world, from a list of layers in
//! the body's data file, each adding something to the height: rolling hills, ridged
//! mountains, canyons, craters, volcanoes, a basin, or flattening what is below them.
//!
//! Everything is a function of the point on the sphere in mm (3D noise and 3D cells),
//! so there are no seams anywhere. Layers also say what is there (a crater bowl, a
//! canyon floor…), for the biome rules.

use super::maps::Map;
use super::noise::{
    BITS, FINE_BITS, Fbm, ONE, hash, scale_for, sin_mdeg, smoothstep, sub_seed, unit,
};
use crate::maths_types::fx::Mm;
use serde::{Deserialize, Serialize};

/// A layer as written in a data file. Lengths are in metres.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Layer {
    /// Smooth noise: continents, ocean basins, rolling ground. Between
    /// `offset_m - height_m` and `offset_m + height_m`.
    Hills {
        wavelength_m: i64,
        octaves: u32,
        height_m: i64,
        #[serde(default)]
        offset_m: i64,
        /// How much each octave weighs next to the one before.
        #[serde(default = "half")]
        gain_permille: i64,
    },
    /// Sharp ridges where the mask allows them.
    Mountains {
        wavelength_m: i64,
        octaves: u32,
        height_m: i64,
        mask: Mask,
    },
    /// Steep cuts with flat floors along the zeros of some noise.
    Canyons {
        wavelength_m: i64,
        depth_m: i64,
        /// How wide, as a part of the wavelength.
        width_permille: i64,
        mask: Mask,
    },
    /// Bowls with raised rims, scattered over cells of `size_m` and then of half that
    /// size, and so on, `layers` times. Each cell has one with this chance.
    Craters {
        size_m: i64,
        layers: u32,
        coverage_permille: u64,
        /// Depth, as a part of the width.
        depth_permille: i64,
    },
    /// Cones with a caldera at the top, one in some cells of `size_m`. With a heat
    /// map, they are taller where it is hot, and the hottest have lava in the caldera.
    Volcanoes {
        size_m: i64,
        coverage_permille: u64,
        height_m: i64,
        /// Width of the caldera, as a part of the cone's.
        caldera_permille: i64,
        #[serde(default)]
        heat_map: Option<String>,
    },
    /// Ground near a point is brought down (or up) to a level: within `inner_deg` all
    /// the way, fading out by `outer_deg`.
    Basin {
        toward: (i64, i64, i64),
        inner_deg: i64,
        outer_deg: i64,
        floor_m: i64,
    },
    /// Ground between 0 and `below_m` is squashed to `permille` of its height, and
    /// what is above is lowered to match: flat lowlands.
    Flatten { below_m: i64, permille: i64 },
}

fn half() -> i64 {
    500
}

/// Where a layer has its effect.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Mask {
    Everywhere,
    /// Patches of about this size, covering about this much of the world.
    Noise {
        wavelength_m: i64,
        coverage_permille: i64,
    },
    /// Where a static map goes from `from` (none) to `to` (all).
    Map {
        name: String,
        from: i64,
        to: i64,
    },
}

/// What the layers left at a point, besides its height.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Features {
    /// The largest crater whose bowl this is in: its layer (0 for the largest).
    pub crater: Option<u32>,
    /// From 0 to [`ONE`]: how far up a mountain range this is.
    pub mountain: i64,
    /// From 0 to [`ONE`]: how far down into a canyon.
    pub canyon: i64,
    /// In the caldera of a volcano, with the level of its lava if it has any.
    pub caldera: Option<Option<Mm>>,
    /// From 0 to [`ONE`]: how much a basin set the height.
    pub basin: i64,
}

#[derive(Clone, Debug, PartialEq, Eq)]
enum Built {
    Hills {
        noise: Fbm,
        height: i64,
        offset: i64,
    },
    Mountains {
        noise: Fbm,
        height: i64,
        mask: BuiltMask,
    },
    Canyons {
        noise: Fbm,
        depth: i64,
        width: i64,
        mask: BuiltMask,
    },
    Craters {
        /// Per layer: lattice scale, cell size in mm, seed.
        layers: Vec<(i64, i64, u64)>,
        coverage: u64,
        depth: i64,
    },
    Volcanoes {
        scale: i64,
        size: i64,
        seed: u64,
        coverage: u64,
        height: i64,
        caldera: i64,
        heat: Option<usize>,
    },
    Basin {
        toward: [i64; 3],
        inner: i64,
        outer: i64,
        floor: i64,
    },
    Flatten {
        below: i64,
        part: i64,
    },
}

#[derive(Clone, Debug, PartialEq, Eq)]
enum BuiltMask {
    Everywhere,
    Noise { noise: Fbm, threshold: i64 },
    Map { map: usize, from: i64, to: i64 },
}

impl BuiltMask {
    fn new(mask: &Mask, seed: u64, maps: &[(String, Map)]) -> Result<Self, String> {
        Ok(match mask {
            Mask::Everywhere => Self::Everywhere,
            Mask::Noise {
                wavelength_m,
                coverage_permille,
            } => Self::Noise {
                noise: Fbm::new(wavelength_m * 1000, 2, ONE / 2, seed),
                // Noise is roughly even between −0.6 and 0.6.
                threshold: (500 - coverage_permille) * ONE / 830,
            },
            Mask::Map { name, from, to } => Self::Map {
                map: find_map(maps, name)?,
                from: from * 256,
                to: to * 256,
            },
        })
    }

    fn at(&self, p: [i64; 3], maps: &[(String, Map)]) -> i64 {
        match self {
            Self::Everywhere => ONE,
            Self::Noise { noise, threshold } => {
                let fine = |n: i64| n << (FINE_BITS - BITS);
                let (lo, hi) = (fine(threshold - ONE / 10), fine(threshold + ONE / 10));
                smoothstep(lo, hi, noise.fine(p))
            }
            Self::Map { map, from, to } => smoothstep(*from, *to, maps[*map].1.at(p)),
        }
    }
}

pub(super) fn find_map(maps: &[(String, Map)], name: &str) -> Result<usize, String> {
    maps.iter()
        .position(|(n, _)| n == name)
        .ok_or(format!("no map named {name}"))
}

fn metres(m: i64) -> Result<i64, String> {
    match m.checked_abs() {
        Some(0..=1_000_000) => Ok(m * 1000),
        _ => Err(format!("{m} m is out of range")),
    }
}

/// Every layer of a body, ready to sample.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Relief {
    layers: Vec<Built>,
    /// No height is further from 0 than this, in mm.
    pub bound: i64,
}

impl Relief {
    pub fn new(raw: &[Layer], seed: u64, maps: &[(String, Map)]) -> Result<Self, String> {
        let mut layers = Vec::new();
        let mut bound = 0i64;
        for (i, layer) in raw.iter().enumerate() {
            let seed = sub_seed(seed, 100 + i as u64);
            let positive = |what: &str, n: i64| match n > 0 {
                true => Ok(n),
                false => Err(format!("{what} must be positive")),
            };
            let built = match layer {
                Layer::Hills {
                    wavelength_m,
                    octaves,
                    height_m,
                    offset_m,
                    gain_permille,
                } => {
                    let (height, offset) = (metres(*height_m)?, metres(*offset_m)?);
                    bound += height.abs() + offset.abs();
                    let gain = gain_permille.clamp(&0, &1000) * ONE / 1000;
                    let wavelength = metres(positive("wavelength", *wavelength_m)?)?;
                    Built::Hills {
                        noise: Fbm::new(wavelength, (*octaves).clamp(1, 20), gain, seed),
                        height,
                        offset,
                    }
                }
                Layer::Mountains {
                    wavelength_m,
                    octaves,
                    height_m,
                    mask,
                } => {
                    let height = metres(*height_m)?;
                    bound += height.abs();
                    let wavelength = metres(positive("wavelength", *wavelength_m)?)?;
                    Built::Mountains {
                        noise: Fbm::new(wavelength, (*octaves).clamp(1, 20), ONE / 2, seed),
                        height,
                        mask: BuiltMask::new(mask, sub_seed(seed, 1), maps)?,
                    }
                }
                Layer::Canyons {
                    wavelength_m,
                    depth_m,
                    width_permille,
                    mask,
                } => {
                    let depth = metres(*depth_m)?;
                    bound += depth.abs();
                    let wavelength = metres(positive("wavelength", *wavelength_m)?)?;
                    Built::Canyons {
                        noise: Fbm::new(wavelength, 2, ONE / 4, seed),
                        depth,
                        width: width_permille.clamp(&1, &1000) * ONE / 1000,
                        mask: BuiltMask::new(mask, sub_seed(seed, 1), maps)?,
                    }
                }
                Layer::Craters {
                    size_m,
                    layers: count,
                    coverage_permille,
                    depth_permille,
                } => {
                    let size = metres(positive("size", *size_m)?)?;
                    let depth = depth_permille.clamp(&0, &1000) * ONE / 1000;
                    let list: Vec<_> = (0..(*count).clamp(1, 16))
                        .map(|k| {
                            let cell = (size >> k).max(1);
                            (scale_for(cell), cell, sub_seed(seed, u64::from(k)))
                        })
                        .collect();
                    // The deepest bowl and highest rim of each layer: 0.35 of a cell
                    // wide, a quarter of its depth for the rim.
                    for &(_, cell, _) in &list {
                        let deepest = cell * 7 / 10 * depth / ONE;
                        bound += deepest + deepest / 4;
                    }
                    Built::Craters {
                        layers: list,
                        coverage: (*coverage_permille).min(1000),
                        depth,
                    }
                }
                Layer::Volcanoes {
                    size_m,
                    coverage_permille,
                    height_m,
                    caldera_permille,
                    heat_map,
                } => {
                    let size = metres(positive("size", *size_m)?)?;
                    let height = metres(*height_m)?;
                    bound += height.abs();
                    let heat = heat_map.as_ref().map(|n| find_map(maps, n)).transpose()?;
                    Built::Volcanoes {
                        scale: scale_for(size),
                        size,
                        seed,
                        coverage: (*coverage_permille).min(1000),
                        height,
                        caldera: caldera_permille.clamp(&1, &900) * ONE / 1000,
                        heat,
                    }
                }
                Layer::Basin {
                    toward: (x, y, z),
                    inner_deg,
                    outer_deg,
                    floor_m,
                } => {
                    if [*x, *y, *z] == [0; 3] || !(0..*outer_deg).contains(inner_deg) {
                        return Err("a basin needs a direction and inner < outer".into());
                    }
                    let floor = metres(*floor_m)?;
                    bound = bound.max(floor.abs());
                    let cos = |deg: i64| sin_mdeg((90 - deg.min(180)) * 1000);
                    Built::Basin {
                        toward: unit([*x, *y, *z]),
                        inner: cos(*inner_deg),
                        outer: cos(*outer_deg),
                        floor,
                    }
                }
                Layer::Flatten { below_m, permille } => Built::Flatten {
                    below: metres(*below_m)?.max(0),
                    part: permille.clamp(&0, &1000) * ONE / 1000,
                },
            };
            layers.push(built);
        }
        Ok(Self { layers, bound })
    }

    /// The height at a point (`dir` a unit vector and `p` the point at the radius, in
    /// mm), and what is there. Without `features`, skips what only they need.
    pub fn at(
        &self,
        dir: [i64; 3],
        p: [i64; 3],
        maps: &[(String, Map)],
        features: Option<&mut Features>,
    ) -> i64 {
        let mut found = Features::default();
        let mut h = 0i64;
        for layer in &self.layers {
            match layer {
                Built::Hills {
                    noise,
                    height,
                    offset,
                } => {
                    h += offset
                        + ((i128::from(noise.fine(p)) * i128::from(*height)) >> FINE_BITS) as i64
                }
                Built::Mountains {
                    noise,
                    height,
                    mask,
                } => {
                    let mask = mask.at(p, maps);
                    if mask > 0 {
                        let up = noise.ridged(p) * mask / ONE;
                        found.mountain = found.mountain.max(up);
                        h += up * height / ONE;
                    }
                }
                Built::Canyons {
                    noise,
                    depth,
                    width,
                    mask,
                } => {
                    let mask = mask.at(p, maps);
                    if mask > 0 {
                        // Finely: the walls are steep, so a small step in the noise is
                        // a large one in height.
                        let near = noise.fine(p).abs();
                        let fine = |w: i64| w << (FINE_BITS - BITS);
                        let cut = ONE - smoothstep(fine(width / 2), fine(*width), near);
                        let cut = cut * mask / ONE;
                        found.canyon = found.canyon.max(cut);
                        h -= cut * depth / ONE;
                    }
                }
                Built::Craters {
                    layers,
                    coverage,
                    depth,
                } => {
                    for (k, &(scale, cell, seed)) in layers.iter().enumerate() {
                        let mut bowl = false;
                        h += craters(
                            p,
                            up_of(dir),
                            (scale, cell, seed),
                            *coverage,
                            *depth,
                            &mut bowl,
                        );
                        if bowl && found.crater.is_none() {
                            found.crater = Some(k as u32);
                        }
                    }
                }
                Built::Volcanoes {
                    scale,
                    size,
                    seed,
                    coverage,
                    height,
                    caldera,
                    heat,
                } => {
                    let heat = heat.map(|i| &maps[i].1);
                    let cone = Cone {
                        scale: *scale,
                        size: *size,
                        seed: *seed,
                        coverage: *coverage,
                        height: *height,
                        caldera: *caldera,
                    };
                    h += cone.at(p, up_of(dir), heat, h, &mut found);
                }
                Built::Basin {
                    toward,
                    inner,
                    outer,
                    floor,
                } => {
                    let dot = (0..3).map(|i| (dir[i] * toward[i]) >> 30).sum::<i64>();
                    let w = smoothstep(*outer, *inner, dot);
                    if w > 0 {
                        found.basin = found.basin.max(w);
                        h = (h * (ONE - w) + floor * w) >> 16;
                    }
                }
                Built::Flatten { below, part } => {
                    if h > 0 {
                        h = match h < *below {
                            true => h * part / ONE,
                            false => below * part / ONE + (h - below),
                        };
                    }
                }
            }
        }
        if let Some(features) = features {
            *features = found;
        }
        h
    }
}

/// One random number from 0 to n − 1 out of some bits of a hash.
fn pick(h: u64, shift: u32, n: i64) -> i64 {
    (((h >> shift) & 0xFFFF) as i64 * n) >> 16
}

/// How far a feature's middle may be above or below the sphere and still count fully,
/// and where it stops counting, in lattice units. Features are put in 3D cells, so
/// their middles are off the sphere: fading them out by that distance, rather than by
/// which cells are looked at, is what keeps the ground from jumping.
const BAND_FULL: i64 = ONE * 4 / 5;
const BAND: i64 = ONE;

/// The cells whose features may reach `q` (whose unit vector is `up`, in [`ONE`]s), for
/// features reaching at most `reach` across the sphere (in lattice units): every cell
/// whose middle half comes within that of `q` across the sphere and within [`BAND`] of it
/// up or down.
pub(super) fn near_cells(q: [i64; 3], up: [i64; 3], reach: i64) -> impl Iterator<Item = [i64; 3]> {
    // Along axis i, a middle can be at most this far from q: the part of the reach across
    // the sphere that lies along the axis, plus the part of the band.
    let range = [0, 1, 2].map(|i| {
        let u = up[i].abs().min(ONE);
        let across = ((ONE * ONE - u * u) as u64).isqrt() as i64;
        let r = (reach * across + BAND * u) / ONE + 1;
        // Middles are in the middle half of their cell, from c + 1/4 to c + 3/4.
        let low = ((q[i] - r - ONE * 3 / 4) >> 16) + 1;
        let high = (q[i] + r - ONE / 4 - 1) >> 16;
        (low, high)
    });
    let [(x0, x1), (y0, y1), (z0, z1)] = range;
    (x0..=x1).flat_map(move |x| (y0..=y1).flat_map(move |y| (z0..=z1).map(move |z| [x, y, z])))
}

/// A feature in a cell, if it has one and it reaches `q`: its middle (in lattice
/// coordinates, within the middle half of the cell), its radius (between `least` and
/// `most` of the cell), its distance from `q` across the sphere that `q` is on (`up`
/// is the unit vector of `q`, in [`ONE`]s), both in lattice units, and its weight (to
/// [`ONE`]), less the further its middle is off the sphere. It reaches as far as
/// `reach` (in [`ONE`]s) times its radius.
///
/// Measuring across the sphere cuts every feature through its middle, wherever in
/// its cell that is: only its direction is random. Features must be scaled by their
/// weight, so that they fade in and out smoothly as the sphere passes their middle.
pub(super) fn feature(
    q: [i64; 3],
    up: [i64; 3],
    cell: [i64; 3],
    seed: u64,
    coverage: u64,
    (least, most, reach): (i64, i64, i64),
) -> Option<([i64; 3], i64, i64, i64)> {
    let h = hash(cell[0], cell[1], cell[2], seed);
    if h % 1000 >= coverage {
        return None;
    }
    let middle =
        [0, 1, 2].map(|i| (cell[i] << 16) + ONE / 4 + pick(h, 10 + 16 * i as u32, ONE / 2));
    let radius = least + pick(h.rotate_left(20), 0, most - least);
    let v = [0, 1, 2].map(|i| q[i] - middle[i]);
    let along = (0..3).map(|i| v[i] * up[i]).sum::<i64>() >> 16;
    if along.abs() >= BAND {
        return None;
    }
    let squares = (0..3).map(|i| v[i] * v[i]).sum::<i64>() - along * along;
    let far = (radius * reach) >> 16;
    if squares >= far * far {
        return None;
    }
    let weight = ONE - smoothstep(BAND_FULL, BAND, along.abs());
    Some((
        middle,
        radius,
        (squares.max(0) as u64).isqrt() as i64,
        weight,
    ))
}

/// The furthest across the sphere that features with these `(least, most, reach)` go,
/// in lattice units.
pub(super) fn reach_of((_, most, reach): (i64, i64, i64)) -> i64 {
    (most * reach) >> 16
}

/// The unit vector of a point, in [`ONE`]s.
pub(super) fn up_of(dir: [i64; 3]) -> [i64; 3] {
    dir.map(|c| c >> 14)
}

/// The height that craters of one layer add at a point.
fn craters(
    p: [i64; 3],
    up: [i64; 3],
    (scale, cell, seed): (i64, i64, u64),
    coverage: u64,
    depth: i64,
    bowl: &mut bool,
) -> i64 {
    let q = super::noise::lattice(p, scale);
    // Where craters overlap, the deepest bowl and the highest rim count: the most any
    // one crater can do.
    let (mut lowest, mut highest) = (0, 0);
    let range = (ONE * 3 / 20, ONE * 7 / 20, ONE * 8 / 5);
    for c in near_cells(q, up, reach_of(range)) {
        let Some((_, r, d, w)) = feature(q, up, c, seed, coverage, range) else {
            continue;
        };
        // Distance over radius, and the crater's depth in mm.
        let x = d * ONE / r.max(1);
        let deep = 2 * r * cell / ONE * depth / ONE * w / ONE;
        let rim = deep / 4;
        if x < ONE {
            *bowl = true;
            let v = (x * x / ONE - ONE) * deep / ONE + rim;
            (lowest, highest) = (lowest.min(v), highest.max(v));
        } else if x < ONE * 8 / 5 {
            let t = ONE - (x - ONE) * 5 / 3;
            highest = highest.max(rim * (t * t / ONE) / ONE);
        }
    }
    lowest + highest
}

struct Cone {
    scale: i64,
    size: i64,
    seed: u64,
    coverage: u64,
    height: i64,
    caldera: i64,
}

impl Cone {
    fn at(
        &self,
        p: [i64; 3],
        up: [i64; 3],
        heat: Option<&Map>,
        base: i64,
        found: &mut Features,
    ) -> i64 {
        let q = super::noise::lattice(p, self.scale);
        let mut h = 0;
        let range = (ONE / 4, ONE * 9 / 20, ONE);
        for c in near_cells(q, up, reach_of(range)) {
            let Some((middle, r, d, w)) = feature(q, up, c, self.seed, self.coverage, range) else {
                continue;
            };
            let x = d * ONE / r.max(1);
            if x >= ONE {
                continue;
            }
            // Hotter ground makes taller volcanoes, and the hottest hold lava.
            let warmth = heat.map_or(ONE, |map| {
                let at = middle.map(|m| (m * self.size) >> 16);
                map.at(at) * ONE / (255 * 256)
            });
            let top = self.height * (ONE * 3 / 10 + warmth * 7 / 10) / ONE * w / ONE;
            let t = ((ONE - x) * ONE / (ONE - self.caldera)).min(ONE);
            let flank = top * (t * t / ONE) / ONE;
            let sink = top * 3 / 10;
            let into = smoothstep(self.caldera * 7 / 10, self.caldera, x);
            // The tallest of overlapping cones.
            h = h.max(flank - sink * (ONE - into) / ONE);
            if x < self.caldera && w > ONE / 2 {
                let lava = (warmth > ONE / 2).then(|| Mm(base + top - sink * 6 / 10));
                found.caldera = Some(lava);
            }
        }
        h
    }
}

/// A point at the radius, in mm, for a unit vector.
pub fn at_radius(dir: [i64; 3], radius: i64) -> [i64; 3] {
    dir.map(|c| ((i128::from(c) * i128::from(radius)) >> 30) as i64)
}
