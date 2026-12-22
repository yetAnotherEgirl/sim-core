//! The surface of each body: its height, biome, liquids and ore deposits, from
//! integer maths only, so that every machine agrees on where the ground is.
//!
//! A body's data file describes its terrain (`terrain: Some((...))`, see [`TerrainSpec`]):
//!
//! - `relief`: layers of the one height generator ([`relief`]), seeded per body.
//! - `maps`: static maps such as temperature ([`maps`]), made when the crate is built.
//! - `rules`: which world's biome rules place its biomes ([`rules`]), from the height,
//!   what the relief left (craters, canyons, calderas), the maps and a patchy noise.
//! - `deposits`: patches of ore, generated, plus some at fixed places.
//! - `flat_spots`, `spots`: places made flat, or given a biome, by hand (where players
//!   start).
//!
//! Everything is a pure function of the direction from the body's centre, cheap
//! enough to be sampled thousands of times per mesh, from any thread. A body without a
//! `terrain` is a smooth sphere of one biome.
//!
//! - `noise`, `maps`: shared with `build.rs`, so they use nothing else of the crate.

pub mod maps;
pub mod noise;
pub mod relief;
pub mod rules;

use crate::data::ItemId;
use crate::maths_types::fx::Mm;
use crate::orbits::bodies::BodyId;
use maps::{Map, MapSpec};
use noise::{Fbm, ONE, hash, scale_for, smoothstep, unit};
use relief::{Features, Layer, Relief, at_radius};
use rules::Rules;
use serde::{Deserialize, Serialize};
use std::sync::Arc;

/// The maps that `build.rs` made for the built-in bodies: body, map, key, bytes.
static BUILT_MAPS: &[(&str, &str, u64, &[u8])] =
    include!(concat!(env!("OUT_DIR"), "/static_maps.rs"));

/// A biome of one body, by position in [`Terrain::biomes`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize)]
pub struct BiomeId(pub u8);

#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct Biome {
    pub name: String,
    /// How it looks, for drawing.
    pub colour: [u8; 3],
}

/// What a body of liquid is made of.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize)]
pub enum Liquid {
    // Only append.
    Water,
    Lava,
}

impl Liquid {
    /// In kg/m³, for floating.
    pub fn density(self) -> i64 {
        match self {
            Self::Water => 1000,
            Self::Lava => 2600,
        }
    }
}

/// Everything about one point of a surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct Sample {
    /// Of the ground, above the body's radius (negative below it).
    pub height: Mm,
    pub biome: BiomeId,
    /// A liquid covering the ground here, and the height of its surface.
    pub liquid: Option<(Liquid, Mm)>,
    /// The ore a mining drill here gives.
    pub deposit: Option<ItemId>,
}

/// A body's terrain as written in its data file. Lengths in metres; points (`at`) are
/// in mm in the fixed frame of the body, and only their direction counts.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TerrainSpec {
    #[serde(default)]
    pub seed: u64,
    pub rules: Rules,
    /// The level of water in the lowlands, where the rules have a sea.
    #[serde(default)]
    pub sea_m: Option<i64>,
    /// The level of lava where the rules have it in the open (bifron's sun point).
    #[serde(default)]
    pub lava_m: Option<i64>,
    /// The size of the patches of the "regions" noise, if the rules use it.
    #[serde(default)]
    pub region_m: Option<i64>,
    #[serde(default)]
    pub relief: Vec<Layer>,
    #[serde(default)]
    pub maps: Vec<MapSpec>,
    #[serde(default)]
    pub deposits: Option<DepositSpec>,
    #[serde(default)]
    pub flat_spots: Vec<FlatSpot>,
    #[serde(default)]
    pub spots: Vec<BiomeSpot>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DepositSpec {
    /// Items, and how often each comes up.
    pub ores: Vec<(String, u32)>,
    /// One patch in some cells of this size.
    pub spacing_m: i64,
    pub coverage_permille: u64,
    #[serde(default)]
    pub fixed: Vec<FixedDeposit>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FixedDeposit {
    pub at: (i64, i64, i64),
    pub radius_m: i64,
    pub ore: String,
}

/// Ground within `radius_m` of a point is at `height_m`, fading back to what it would
/// be by twice that.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FlatSpot {
    pub at: (i64, i64, i64),
    pub radius_m: i64,
    pub height_m: i64,
}

/// A biome put at a place by hand.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BiomeSpot {
    pub biome: String,
    pub at: (i64, i64, i64),
    pub radius_m: i64,
}

/// The surface of one body. Cheap to clone; may be used from any thread.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct Terrain {
    body: BodyId,
    inner: Arc<Inner>,
}

#[derive(Debug, PartialEq, Eq, Serialize)]
pub(crate) struct Inner {
    radius: i64,
    spec: Option<TerrainSpec>,
    #[serde(skip)]
    rules: Option<Rules>,
    #[serde(skip)]
    biomes: Vec<Biome>,
    #[serde(skip)]
    sea: Option<(Liquid, Mm)>,
    #[serde(skip)]
    lava: Option<Mm>,
    #[serde(skip)]
    relief: Relief,
    #[serde(skip)]
    maps: Vec<(String, Map)>,
    /// The maps the rules read, by position in `maps`.
    #[serde(skip)]
    map_slots: [Option<usize>; 2],
    #[serde(skip)]
    region: Option<Fbm>,
    #[serde(skip)]
    deposits: Option<Deposits>,
    /// Point at the radius, radius, height: in mm.
    #[serde(skip)]
    flat_spots: Vec<([i64; 3], i64, i64)>,
    #[serde(skip)]
    spots: Vec<([i64; 3], i64, BiomeId)>,
    #[serde(skip)]
    bound: i64,
    /// Tells terrains apart, for caches of what is made from them.
    #[serde(skip)]
    key: u64,
}

fn key_of(body: BodyId, radius: i64, spec: &Option<TerrainSpec>) -> u64 {
    let text = format!("{body:?} {radius} {spec:?}");
    text.bytes().fold(0xcbf2_9ce4_8422_2325, |h, b| {
        (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3)
    })
}

#[derive(Debug, PartialEq, Eq)]
struct Deposits {
    ores: Vec<(ItemId, u64)>,
    total: u64,
    scale: i64,
    seed: u64,
    coverage: u64,
    /// Point at the radius, radius, ore.
    fixed: Vec<([i64; 3], i64, ItemId)>,
}

fn point(radius: i64, (x, y, z): (i64, i64, i64)) -> Result<[i64; 3], String> {
    if [x, y, z] == [0; 3] {
        return Err("a place must not be the centre".into());
    }
    Ok(at_radius(unit([x, y, z]), radius))
}

fn length_m(m: i64) -> Result<i64, String> {
    match m {
        1..=10_000_000 => Ok(m * 1000),
        _ => Err(format!("{m} m is out of range")),
    }
}

/// Whether two points are within some distance, in mm.
fn within(a: [i64; 3], b: [i64; 3], distance: i64) -> Option<i64> {
    let d = [0, 1, 2].map(|i| a[i] - b[i]);
    if d.iter().any(|c| c.abs() > distance) {
        return None;
    }
    let squares: u128 = d
        .iter()
        .map(|&c| (i128::from(c) * i128::from(c)) as u128)
        .sum();
    let length = squares.isqrt() as i64;
    (length <= distance).then_some(length)
}

impl Terrain {
    /// A smooth sphere of one biome.
    pub(crate) fn flat(body: BodyId, radius: Mm) -> Self {
        Self {
            body,
            inner: Arc::new(Inner {
                radius: radius.0,
                spec: None,
                rules: None,
                biomes: vec![Biome {
                    name: "ground".into(),
                    colour: [128, 128, 128],
                }],
                sea: None,
                lava: None,
                relief: Relief::new(&[], 0, &[]).expect("nothing to go wrong"),
                maps: vec![],
                map_slots: [None; 2],
                region: None,
                deposits: None,
                flat_spots: vec![],
                spots: vec![],
                bound: 0,
                key: key_of(body, radius.0, &None),
            }),
        }
    }

    /// From a data file. `name` finds the maps made when the crate was built.
    pub(crate) fn new(
        body: BodyId,
        name: &str,
        radius: Mm,
        spec: TerrainSpec,
        items: &[String],
    ) -> Result<Self, String> {
        let radius = radius.0;
        let mut maps = Vec::new();
        for map in &spec.maps {
            if maps.iter().any(|(n, _)| *n == map.name) {
                return Err(format!("two maps named {}", map.name));
            }
            let key = map.key();
            let built = BUILT_MAPS
                .iter()
                .find(|(b, m, k, _)| *b == name && *m == map.name && *k == key);
            let bytes = match built {
                Some((.., bytes)) => bytes.to_vec(),
                None => map.make(),
            };
            maps.push((map.name.clone(), Map(bytes)));
        }
        let map_slots = rules::map_names(spec.rules).map(|name| {
            name.map(|name| {
                relief::find_map(&maps, name).map_err(|e| format!("{e}, which its rules need"))
            })
            .transpose()
        });
        let map_slots = [map_slots[0].clone()?, map_slots[1].clone()?];
        let relief = Relief::new(&spec.relief, spec.seed, &maps)?;
        let mut bound = relief.bound;
        let biomes: Vec<Biome> = rules::biomes(spec.rules)
            .iter()
            .map(|&(name, colour)| Biome {
                name: name.into(),
                colour,
            })
            .collect();
        let item = |name: &str| {
            let id = items.iter().position(|n| n == name);
            id.map(|i| ItemId(i as u16))
                .ok_or(format!("unknown item {name}"))
        };
        let deposits = match &spec.deposits {
            None => None,
            Some(d) => {
                let ores = d
                    .ores
                    .iter()
                    .map(|(name, weight)| Ok((item(name)?, u64::from(*weight))))
                    .collect::<Result<Vec<_>, String>>()?;
                let fixed = d
                    .fixed
                    .iter()
                    .map(|f| Ok((point(radius, f.at)?, length_m(f.radius_m)?, item(&f.ore)?)))
                    .collect::<Result<Vec<_>, String>>()?;
                Some(Deposits {
                    total: ores.iter().map(|o| o.1).sum::<u64>().max(1),
                    ores,
                    scale: scale_for(length_m(d.spacing_m)?),
                    seed: noise::sub_seed(spec.seed, 7),
                    coverage: d.coverage_permille.min(1000),
                    fixed,
                })
            }
        };
        let flat_spots = spec
            .flat_spots
            .iter()
            .map(|s| {
                let height = s.height_m.checked_mul(1000).ok_or("height out of range")?;
                bound = bound.max(height.abs());
                Ok((point(radius, s.at)?, length_m(s.radius_m)?, height))
            })
            .collect::<Result<Vec<_>, String>>()?;
        let spots = spec
            .spots
            .iter()
            .map(|s| {
                let biome = biomes.iter().position(|b| b.name == s.biome);
                let biome = biome.ok_or(format!("no biome {}", s.biome))?;
                Ok((
                    point(radius, s.at)?,
                    length_m(s.radius_m)?,
                    BiomeId(biome as u8),
                ))
            })
            .collect::<Result<Vec<_>, String>>()?;
        let region = spec
            .region_m
            .map(|m| {
                Ok::<_, String>(Fbm::new(
                    length_m(m)?,
                    3,
                    ONE / 2,
                    noise::sub_seed(spec.seed, 3),
                ))
            })
            .transpose()?;
        let mm = |m: Option<i64>| m.map(|m| Mm(m.saturating_mul(1000)));
        Ok(Self {
            body,
            inner: Arc::new(Inner {
                radius,
                rules: Some(spec.rules),
                biomes,
                sea: mm(spec.sea_m).map(|level| (Liquid::Water, level)),
                lava: mm(spec.lava_m),
                relief,
                maps,
                map_slots,
                region,
                deposits,
                flat_spots,
                spots,
                bound,
                key: key_of(body, radius, &Some(spec.clone())),
                spec: Some(spec),
            }),
        })
    }

    /// The same terrain with every seed in it (its own and its maps') mixed with
    /// `salt`, to try other worlds. Salt 0 changes nothing. What is placed by hand
    /// (flat spots, biome spots, fixed deposits) stays, so players still start on flat
    /// plains with iron. Maps no longer match the built ones, so they are made here.
    pub(crate) fn reseeded(&self, name: &str, salt: u64, items: &[String]) -> Result<Self, String> {
        let Some(spec) = self.inner.spec.as_ref().filter(|_| salt != 0) else {
            return Ok(self.clone());
        };
        let mix = |seed: u64| hash(salt as i64, 0x5A17, 0, seed);
        let mut spec = spec.clone();
        spec.seed = mix(spec.seed);
        for map in &mut spec.maps {
            map.seed = mix(map.seed);
        }
        Self::new(self.body, name, Mm(self.inner.radius), spec, items)
    }

    pub fn body(&self) -> BodyId {
        self.body
    }

    /// The point of the surface in direction `dir` from the body's centre, in its fixed
    /// frame. `dir` may have any length but zero.
    pub fn sample(&self, dir: [i64; 3]) -> Sample {
        let inner = &*self.inner;
        let up = unit(dir);
        let p = at_radius(up, inner.radius);
        let mut found = Features::default();
        let height = inner.height(up, p, Some(&mut found));
        let spot = inner.spots.iter().find(|s| within(p, s.0, s.1).is_some());
        let (biome, liquid) = match spot {
            Some(&(.., biome)) => (biome, None),
            None => rules::place(inner, up, p, height, &found),
        };
        Sample {
            height: Mm(height),
            biome,
            liquid,
            deposit: inner.deposits.as_ref().and_then(|d| d.at(up, p)),
        }
    }

    /// The biomes put at places by hand: the biome's name, the direction of its middle
    /// (any length) and its radius in mm. For drawing that must agree with the biome.
    pub fn spots(&self) -> Vec<(&str, [i64; 3], i64)> {
        let biomes = self.biomes();
        self.inner
            .spots
            .iter()
            .map(|&(at, radius, biome)| (biomes[usize::from(biome.0)].name.as_str(), at, radius))
            .collect()
    }

    /// Only the height of [`sample`](Self::sample), which is cheaper.
    pub fn height(&self, dir: [i64; 3]) -> Mm {
        let up = unit(dir);
        Mm(self
            .inner
            .height(up, at_radius(up, self.inner.radius), None))
    }

    /// The point of the ground in a direction, in mm in the fixed frame of the body.
    pub fn ground(&self, dir: [i64; 3]) -> [i64; 3] {
        let up = unit(dir);
        let p = at_radius(up, self.inner.radius);
        at_radius(up, self.inner.radius + self.inner.height(up, p, None))
    }

    /// Different for terrains that differ in anything.
    pub(crate) fn key(&self) -> u64 {
        self.inner.key
    }

    pub fn radius(&self) -> Mm {
        Mm(self.inner.radius)
    }

    pub fn biomes(&self) -> &[Biome] {
        &self.inner.biomes
    }

    /// The biome under the surface, where there is more below it (the ocean under the
    /// ice of gelum).
    pub fn beneath(&self, dir: [i64; 3]) -> Option<BiomeId> {
        rules::beneath(&self.inner, unit(dir))
    }

    /// The level of the body's open liquid (its sea), if it has one: drawn as one
    /// sphere at this height above the radius.
    pub fn sea(&self) -> Option<(Liquid, Mm)> {
        self.inner.sea
    }

    /// No ground is further than this above or below the radius: bounds for drawing.
    pub fn relief(&self) -> Mm {
        Mm(self.inner.bound)
    }

    /// Whether anything can be built on it or stand on it: not a star or a gas giant.
    pub fn has_ground(&self) -> bool {
        self.inner.rules.is_none_or(rules::has_ground)
    }

    /// A static map by name, from 0 to 255 in a direction.
    pub fn map(&self, name: &str, dir: [i64; 3]) -> Option<u8> {
        let (_, map) = self.inner.maps.iter().find(|(n, _)| n == name)?;
        Some((map.at(dir) / 256) as u8)
    }

    /// The names of its static maps.
    pub fn map_names(&self) -> impl Iterator<Item = &str> {
        self.inner.maps.iter().map(|(n, _)| n.as_str())
    }
}

impl Inner {
    fn height(&self, up: [i64; 3], p: [i64; 3], mut found: Option<&mut Features>) -> i64 {
        let mut h = self.relief.at(up, p, &self.maps, found.as_deref_mut());
        for &(at, radius, height) in &self.flat_spots {
            if let Some(d) = within(p, at, 2 * radius) {
                let w = ONE - smoothstep(radius, 2 * radius, d);
                h = (h * (ONE - w) + height * w) >> 16;
                if w > ONE / 2
                    && let Some(found) = found.as_deref_mut()
                {
                    *found = Features::default();
                }
            }
        }
        h
    }
}

impl Deposits {
    fn at(&self, up: [i64; 3], p: [i64; 3]) -> Option<ItemId> {
        if let Some(&(.., ore)) = self.fixed.iter().find(|f| within(p, f.0, f.1).is_some()) {
            return Some(ore);
        }
        let q = noise::lattice(p, self.scale);
        let up = relief::up_of(up);
        let range = (ONE / 5, ONE * 7 / 20, ONE);
        for cell in relief::near_cells(q, up, relief::reach_of(range)) {
            let found = relief::feature(q, up, cell, self.seed, self.coverage, range);
            if found.is_some_and(|(.., w)| w > ONE / 2) {
                let mut pick = hash(cell[0], cell[1], cell[2], self.seed ^ 0xD3) % self.total;
                for &(ore, weight) in &self.ores {
                    if pick < weight {
                        return Some(ore);
                    }
                    pick -= weight;
                }
            }
        }
        None
    }
}

#[cfg(test)]
mod tests;
