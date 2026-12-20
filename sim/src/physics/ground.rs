//! The ground of a ground bubble, from the terrain: square tiles of heights around
//! what is loose, with the level of any liquid over them, and floating and swimming in
//! that liquid.
//!
//! A tile depends only on the terrain, the bubble and where the tile is, so tiles are
//! kept per thread between ticks (like ships' shapes in `solver`): a kept tile is the
//! same as a new one, and nothing about them is in the state.

use super::{Bubble, Field, Kind, Rigid};
use crate::maths_types::real::{Real, Vec3};
use crate::terrain::noise::unit;
use crate::terrain::relief::at_radius;
use crate::terrain::{Liquid, Terrain};
use crate::world::layout::Frame;
use std::cell::RefCell;
use std::sync::Arc;

/// Cells along a side of a tile, each a metre across.
const CELLS: usize = 32;
const CELL: i64 = 1000;
/// mm.
const TILE: i64 = CELLS as i64 * CELL;
/// µm. Tiles within this of something loose are put in.
const NEAR: i64 = 4_000_000;
/// Tiles kept per thread.
const KEPT: usize = 32;

/// How dense crates and robots are, in kg/m³, for floating. Robots float low.
fn density(kind: Kind) -> i64 {
    match kind {
        Kind::Crate => 500,
        Kind::Robot => 900,
    }
}

/// Half their height, in mm.
fn half_height(kind: Kind) -> i64 {
    match kind {
        Kind::Crate => super::CRATE_HALF / 1000,
        Kind::Robot => super::ROBOT_RADIUS / 1000,
    }
}

/// Fastest swim: 1.5 m/s in mm per tick, and the most it can push: 4 m/s².
fn swim_speed() -> Real {
    Real::from_ratio(1500, 60)
}
fn swim_push() -> Real {
    Real::from_ratio(4000, 3600)
}

pub(crate) struct Tile {
    /// Of every corner, a row of x for each z, in µm.
    heights: Vec<i64>,
    /// Per corner, as the heights: the liquid over it and the height of its surface,
    /// in µm.
    liquid: Vec<Option<(Liquid, i64)>>,
}

type Key = (u64, Bubble, i64, i64);

thread_local! {
    static TILES: RefCell<Vec<(Key, Arc<Tile>)>> = const { RefCell::new(Vec::new()) };
}

/// A frame in integers: origin in mm, axes in 2^-30.
struct Axes {
    origin: [i64; 3],
    axes: [[i64; 3]; 3],
}

impl Axes {
    fn new(frame: &Frame) -> Self {
        let int = |v: Vec3| [v.x, v.y, v.z].map(|c| c.to_scaled(30) as i64);
        let o = frame.origin;
        Self {
            origin: [o.x.0, o.y.0, o.z.0],
            axes: [int(frame.x), int(frame.y), int(frame.z)],
        }
    }

    /// The point at local (x, 0, z), in mm, in the frame of the body.
    fn place(&self, x: i64, z: i64) -> [i64; 3] {
        let [ax, _, az] = self.axes;
        [0, 1, 2].map(|i| self.origin[i] + ((ax[i] * x + az[i] * z) >> 30))
    }

    /// How high a point of the body's frame is above the frame, in µm.
    fn up(&self, p: [i64; 3]) -> i64 {
        let y = self.axes[1];
        let d = [0, 1, 2].map(|i| i128::from(p[i] - self.origin[i]));
        (((d[0] * i128::from(y[0]) + d[1] * i128::from(y[1]) + d[2] * i128::from(y[2])) * 1000)
            >> 30) as i64
    }
}

fn make(terrain: &Terrain, axes: &Axes, ix: i64, iz: i64) -> Tile {
    let n = CELLS + 1;
    let radius = terrain.radius().0;
    let mut heights = Vec::with_capacity(n * n);
    let mut liquid = Vec::with_capacity(n * n);
    for j in 0..n as i64 {
        for i in 0..n as i64 {
            let dir = axes.place(ix * TILE + i * CELL, iz * TILE + j * CELL);
            let sample = terrain.sample(dir);
            let up = unit(dir);
            heights.push(axes.up(at_radius(up, radius + sample.height.0)));
            liquid.push(
                sample
                    .liquid
                    .map(|(kind, level)| (kind, axes.up(at_radius(up, radius + level.0)))),
            );
        }
    }
    Tile { heights, liquid }
}

fn tile(terrain: &Terrain, axes: &Axes, bubble: Bubble, ix: i64, iz: i64) -> Arc<Tile> {
    let key = (terrain.key(), bubble, ix, iz);
    TILES.with_borrow_mut(|kept| {
        if let Some(i) = kept.iter().position(|(k, _)| *k == key) {
            let found = kept.remove(i);
            let tile = found.1.clone();
            kept.insert(0, found);
            return tile;
        }
        let tile = Arc::new(make(terrain, axes, ix, iz));
        kept.insert(0, (key, tile.clone()));
        kept.truncate(KEPT);
        tile
    })
}

/// The ground near what is loose in a ground bubble with this frame.
pub(crate) struct Ground {
    tiles: Vec<((i64, i64), Arc<Tile>)>,
}

impl Ground {
    pub fn near(terrain: &Terrain, frame: &Frame, bubble: Bubble, near: &[Rigid]) -> Self {
        let axes = Axes::new(frame);
        let mut wanted = Vec::new();
        let index = |c: i64| c.div_euclid(TILE * 1000);
        for rigid in near {
            let [x, _, z] = rigid.at;
            for ix in index(x - NEAR)..=index(x + NEAR) {
                for iz in index(z - NEAR)..=index(z + NEAR) {
                    wanted.push((ix, iz));
                }
            }
        }
        wanted.sort_unstable();
        wanted.dedup();
        let tiles = wanted
            .into_iter()
            .map(|(ix, iz)| ((ix, iz), tile(terrain, &axes, bubble, ix, iz)))
            .collect();
        Self { tiles }
    }

    /// The tiles as one heightfield, over the smallest rectangle around them (one, so
    /// that nothing catches on the edges between tiles).
    pub fn fields(&self) -> Vec<Field> {
        let Some(((x0, z0), _)) = self.tiles.first() else {
            return vec![];
        };
        let (mut lo, mut hi) = ((*x0, *z0), (*x0, *z0));
        for &((x, z), _) in &self.tiles {
            lo = (lo.0.min(x), lo.1.min(z));
            hi = (hi.0.max(x), hi.1.max(z));
        }
        let (wide, deep) = ((hi.0 - lo.0 + 1) as usize, (hi.1 - lo.1 + 1) as usize);
        let (nx, nz) = (wide * CELLS + 1, deep * CELLS + 1);
        // Where no tile is wanted, far below: nothing is near enough to touch it.
        let mut heights = vec![-(TILE * 1000); nx * nz];
        for &((x, z), ref tile) in &self.tiles {
            let (ox, oz) = ((x - lo.0) as usize * CELLS, (z - lo.1) as usize * CELLS);
            for j in 0..=CELLS {
                let row = &tile.heights[j * (CELLS + 1)..(j + 1) * (CELLS + 1)];
                let start = (oz + j) * nx + ox;
                heights[start..start + CELLS + 1].copy_from_slice(row);
            }
        }
        let middle = |lo: i64, n: usize| lo * TILE * 1000 + n as i64 * CELL * 1000 / 2;
        vec![Field {
            centre: [middle(lo.0, nx - 1), 0, middle(lo.1, nz - 1)],
            cell: CELL * 1000,
            cells: [nx - 1, nz - 1],
            heights,
        }]
    }

    /// The liquid at a point (µm), and the height of its surface: that at the nearest
    /// corner.
    pub fn liquid(&self, at: [i64; 3]) -> Option<(Liquid, i64)> {
        let size = TILE * 1000;
        let key = (at[0].div_euclid(size), at[2].div_euclid(size));
        let (_, tile) = self.tiles.iter().find(|(k, _)| *k == key)?;
        let corner = |c: i64| ((c.rem_euclid(size) + 500_000) / 1_000_000) as usize;
        tile.liquid[corner(at[2]) * (CELLS + 1) + corner(at[0])]
    }
}

/// What floating in a liquid does to something: how much of it is under (from none
/// to all of it, as 0 to 1) and its acceleration from that (buoyancy and drag), in mm
/// per tick². `felt` is what it feels, `level` the height of the surface in µm.
pub(crate) fn float(
    kind: Kind,
    rigid: &Rigid,
    felt: Vec3,
    (liquid, level): (Liquid, i64),
) -> (Real, Vec3) {
    let half = half_height(kind);
    let bottom = rigid.at[1] / 1000 - half;
    let under = Real::from_ratio((level / 1000 - bottom).clamp(0, 2 * half), 2 * half);
    if under.is_zero() {
        return (under, Vec3::default());
    }
    let lift = -felt * (under * Real::from_ratio(liquid.density(), density(kind)));
    // Drag slows it by 2/s when it is all under.
    let drag = -rigid.velocity() * (under * Real::from_ratio(1, 30));
    (under, lift + drag)
}

/// How a robot in a liquid pushes itself: towards `dir` (in thousandths of its fastest,
/// along the axes of the bubble, up and down too), and up if it `rises`.
pub(crate) fn swim(dir: [i16; 3], rises: bool, up: Vec3, vel: Vec3) -> Vec3 {
    let [x, y, z] = dir.map(|c| Real::from_ratio(c.into(), 1000));
    let mut dir = Vec3::new(x, y, z);
    if rises {
        dir = dir + up;
    }
    if dir.length() > Real::ONE {
        dir = dir.unit();
    }
    let wanted = (dir * swim_speed() - vel) * Real::from_ratio(1, 6);
    match wanted.length() > swim_push() {
        true => wanted * (swim_push() / wanted.length()),
        false => wanted,
    }
}
