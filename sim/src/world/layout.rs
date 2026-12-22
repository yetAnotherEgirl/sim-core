//! Where things stand: grids on the surface of bodies, buildings on grids, and the
//! curves of belts.
//!
//! The rest of the simulation only knows which ports are linked. Geometry decides
//! which links are possible and how long belts are, when a command is applied, and
//! never matters after that. Entities made without a position, for tests and
//! benchmarks, are simply not in here.
//!
//! All positions are in the fixed frame of a body: see [`bodies`](crate::orbits::bodies).

use crate::data::{BuildingKind, GameData, ItemId};
use crate::maths_types::fx::Mm;
use crate::maths_types::real::{Angle, Pos, Real, Vec3};
use crate::objects::{EntityId, InPort, OutPort};
use crate::orbits::bodies::{Body, BodyId, Place};
use crate::world::command::Rejection;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

/// The width of a grid cell.
pub const CELL: Mm = Mm(1000);

/// How far cells may be from the first one of their grid. Past this the ground has
/// curved away too far below.
const MAX_CELL: i32 = 1000;

/// The most foundations along one side in one command.
pub const MAX_FOUNDATIONS: u8 = 64;

/// The straight distance between the ends of a belt.
const MAX_BELT: Mm = Mm(1_000_000);

/// How deep things at an angle to each other may overlap, which hides rounding.
const SLACK: i64 = 20;

/// Nothing on the ground is larger than this.
const LARGEST: i64 = 10 * CELL.0;

/// How far above or below a grid foundations still snap to it.
const SNAP_HEIGHT: i64 = 2 * CELL.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct GridId(pub u32);

/// A cell of a grid. y is up.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct Cell {
    pub x: i32,
    pub y: i32,
    pub z: i32,
}

impl Cell {
    pub const fn new(x: i32, y: i32, z: i32) -> Self {
        Self { x, y, z }
    }

    fn plus(self, d: Dir) -> Self {
        Self {
            x: self.x + d.x,
            z: self.z + d.z,
            ..self
        }
    }
}

/// Quarter turns anticlockwise, seen from above. Only 0 to 3 are valid.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(transparent)]
pub struct Rotation(pub u8);

/// One of the four horizontal directions of a grid.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Dir {
    pub x: i32,
    pub z: i32,
}

impl Dir {
    pub const RIGHT: Self = Self { x: 1, z: 0 };
    pub const LEFT: Self = Self { x: -1, z: 0 };
    pub const FRONT: Self = Self { x: 0, z: 1 };
    pub const BACK: Self = Self { x: 0, z: -1 };

    fn turned(self, rotation: Rotation) -> Self {
        (0..rotation.0).fold(self, |d, _| Self { x: d.z, z: -d.x })
    }
}

/// How much room a building takes and where its ports are, before it is rotated.
/// Ports are in the lowest layer of cells: each is in the side of a cell that faces
/// in some direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Shape {
    /// In cells along x and z, and up.
    pub width: u8,
    pub depth: u8,
    pub height: u8,
    pub inputs: &'static [(u8, u8, Dir)],
    pub outputs: &'static [(u8, u8, Dir)],
}

/// A coordinate system that stands on a body.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Frame {
    pub origin: Pos,
    /// Unit vectors.
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
}

impl Frame {
    /// One at a point of the ground (the terrain) below or above `at`, with y straight
    /// up and x `heading` anticlockwise from east. `None` at the centre of the body.
    pub fn on_surface(body: &Body, at: Pos, heading: Angle) -> Option<Self> {
        if at == Pos::default() {
            return None;
        }
        let height = body.terrain.height([at.x.0, at.y.0, at.z.0]);
        let at = Vec3::from(at);
        let up = at.unit();
        // At the poles there is no east.
        let east = Vec3::Y.cross(up);
        let east = if east.length() < Real::scaled(1, -20) {
            Vec3::X.cross(up).cross(up).unit()
        } else {
            east.unit()
        };
        let north = up.cross(east);
        let (sin, cos) = heading.sin_cos();
        let x = east * cos + north * sin;
        Some(Self {
            origin: (up * Real::from(Mm(body.radius.0 + height.0))).to_pos(),
            x,
            y: up,
            z: x.cross(up),
        })
    }

    pub fn place(&self, local: Pos) -> Pos {
        let offset = self.x * local.x.into() + self.y * local.y.into() + self.z * local.z.into();
        self.origin + offset.to_pos()
    }

    pub fn local(&self, at: Pos) -> Pos {
        let offset = Vec3::from(at - self.origin);
        Vec3::new(offset.dot(self.x), offset.dot(self.y), offset.dot(self.z)).to_pos()
    }

    fn direction(&self, dir: Dir) -> Vec3 {
        self.x * Real::from_int(dir.x.into()) + self.z * Real::from_int(dir.z.into())
    }
}

/// Foundations that share one frame. They fill cells with y = 0, and buildings stand
/// on them. Or else a single building that stands on the ground, at any angle, and has
/// a grid to itself without any foundations.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Grid {
    pub body: BodyId,
    /// The origin is the lowest corner of cell (0, 0, 0).
    pub frame: Frame,
    pub foundations: BTreeSet<Cell>,
}

/// Where a ship stands on a docking pad, and which way is up there.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pad {
    pub place: Place,
    pub up: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Placement {
    pub kind: BuildingKind,
    pub grid: GridId,
    /// The one with the lowest coordinates.
    pub cell: Cell,
    pub rotation: Rotation,
}

impl Placement {
    /// Cells taken along x, y and z.
    pub fn size(&self) -> (i32, i32, i32) {
        let shape = self.kind.shape();
        let [w, h, d] = [shape.width, shape.height, shape.depth].map(i32::from);
        if self.rotation.0.is_multiple_of(2) {
            (w, h, d)
        } else {
            (d, h, w)
        }
    }

    /// Its lowest and highest corner, in its grid.
    pub(crate) fn corners(&self) -> [Pos; 2] {
        let (w, h, d) = self.size();
        let Cell { x, y, z } = self.cell;
        [(x, y, z), (x + w, y + h, z + d)].map(|(x, y, z)| corner_of(Cell { x, y, z }))
    }

    pub fn cells(&self) -> impl Iterator<Item = Cell> + use<> {
        let (w, h, d) = self.size();
        let Cell { x, y, z } = self.cell;
        let layer =
            move |y| (x..x + w).flat_map(move |x| (z..z + d).map(move |z| Cell { x, y, z }));
        (y..y + h).flat_map(layer)
    }

    /// The cell a port is in, and where it faces.
    fn port(&self, ports: &[(u8, u8, Dir)], port: u8) -> Option<(Cell, Dir)> {
        let &(x, z, dir) = ports.get(usize::from(port))?;
        let shape = self.kind.shape();
        let (mut x, mut z) = (i32::from(x), i32::from(z));
        let (mut w, mut d) = (i32::from(shape.width), i32::from(shape.depth));
        for _ in 0..self.rotation.0 {
            (x, z) = (z, w - 1 - x);
            (w, d) = (d, w);
        }
        let cell = Cell {
            x: self.cell.x + x,
            y: self.cell.y,
            z: self.cell.z + z,
        };
        Some((cell, dir.turned(self.rotation)))
    }
}

/// The middle of a belt: a cubic Bézier curve.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Curve {
    pub body: BodyId,
    pub points: [Pos; 4],
}

/// Straight pieces in which a curve is measured. Enough to be within a thousandth of
/// the true length for any curve between two ports.
const PIECES: i64 = 64;

impl Curve {
    /// Leaves one port and enters the other straight on.
    fn between(from: &Spot, to: &Spot) -> Self {
        let reach = (Vec3::from(to.pos) - Vec3::from(from.pos)).length();
        let reach = reach * Real::from_ratio(2, 5);
        let ahead = |spot: &Spot| spot.pos + (spot.facing * reach).to_pos();
        Self {
            body: from.body,
            points: [from.pos, ahead(from), ahead(to), to.pos],
        }
    }

    /// The point a part of the way along, which isn't the same part of the length.
    pub fn at(&self, part: Real) -> Vec3 {
        let rest = Real::ONE - part;
        let three = Real::from_int(3);
        let weights = [
            rest * rest * rest,
            three * rest * rest * part,
            three * rest * part * part,
            part * part * part,
        ];
        // From the first point, as bodies are large.
        let start = self.points[0];
        let offsets = self.points.map(|p| Vec3::from(p - start));
        let mix = offsets.into_iter().zip(weights);
        Vec3::from(start) + mix.fold(Vec3::default(), |sum, (p, w)| sum + p * w)
    }

    pub fn length(&self) -> Mm {
        let mut points = (0..=PIECES).map(|i| self.at(Real::from_ratio(i, PIECES)));
        let mut last = points.next().expect("at least one");
        let mut sum = Real::ZERO;
        for point in points {
            sum += (point - last).length();
            last = point;
        }
        sum.to_mm()
    }
}

/// Where a port is and which way it faces, outwards.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Spot {
    pub body: BodyId,
    pub pos: Pos,
    pub facing: Vec3,
}

/// What foundations at some point would become part of.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Plan {
    /// More cells of an existing grid.
    Extend(GridId, Vec<Cell>),
    NewGrid(Grid),
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(from = "Saved")]
pub struct Layout {
    grids: BTreeMap<GridId, Grid>,
    next_grid: u32,
    buildings: BTreeMap<EntityId, Placement>,
    belts: BTreeMap<EntityId, Curve>,
    /// What is in each cell. Follows from `buildings`.
    #[serde(skip)]
    taken: BTreeMap<(GridId, Cell), EntityId>,
}

#[derive(Deserialize)]
#[serde(rename = "Layout")]
struct Saved {
    grids: BTreeMap<GridId, Grid>,
    next_grid: u32,
    buildings: BTreeMap<EntityId, Placement>,
    belts: BTreeMap<EntityId, Curve>,
}

impl From<Saved> for Layout {
    fn from(saved: Saved) -> Self {
        let cells = |(&id, placement): (&EntityId, &Placement)| {
            let grid = placement.grid;
            placement.cells().map(move |cell| ((grid, cell), id))
        };
        Self {
            taken: saved.buildings.iter().flat_map(cells).collect(),
            grids: saved.grids,
            next_grid: saved.next_grid,
            buildings: saved.buildings,
            belts: saved.belts,
        }
    }
}

impl Layout {
    pub fn grids(&self) -> impl Iterator<Item = (GridId, &Grid)> {
        self.grids.iter().map(|(&id, grid)| (id, grid))
    }

    pub fn grid(&self, id: GridId) -> Option<&Grid> {
        self.grids.get(&id)
    }

    pub fn buildings(&self) -> impl Iterator<Item = (EntityId, &Placement)> {
        self.buildings
            .iter()
            .map(|(&id, placement)| (id, placement))
    }

    pub fn building(&self, id: EntityId) -> Option<&Placement> {
        self.buildings.get(&id)
    }

    /// Where ships stand on a docking pad: the middle of its top.
    pub fn pad(&self, id: EntityId) -> Option<Pad> {
        let placement = self.buildings.get(&id)?;
        if placement.kind != BuildingKind::DockingPad {
            return None;
        }
        let grid = self.grids.get(&placement.grid)?;
        let [lo, hi] = placement.corners();
        let middle = |lo: Mm, hi: Mm| (lo.0 + hi.0) / 2;
        let top = Pos::new(middle(lo.x, hi.x), hi.y.0, middle(lo.z, hi.z));
        Some(Pad {
            place: Place {
                body: grid.body,
                at: grid.frame.place(top),
            },
            up: grid.frame.y,
        })
    }

    /// The ore deposit under the middle of a building, if it has a position.
    pub fn deposit(&self, id: EntityId, data: &GameData) -> Option<Option<ItemId>> {
        let placement = self.buildings.get(&id)?;
        let grid = self.grids.get(&placement.grid)?;
        Some(deposit_under(grid, placement, data))
    }

    pub fn belts(&self) -> impl Iterator<Item = (EntityId, &Curve)> {
        self.belts.iter().map(|(&id, curve)| (id, curve))
    }

    pub fn belt(&self, id: EntityId) -> Option<&Curve> {
        self.belts.get(&id)
    }

    /// The building in a cell.
    pub fn at(&self, grid: GridId, cell: Cell) -> Option<EntityId> {
        self.taken.get(&(grid, cell)).copied()
    }

    pub fn output(&self, port: OutPort) -> Option<Spot> {
        if let Some(curve) = self.belts.get(&port.entity) {
            return (port.port == 0).then(|| end_of(curve, 3, 2));
        }
        let placement = self.buildings.get(&port.entity)?;
        let (cell, dir) = placement.port(placement.kind.shape().outputs, port.port)?;
        Some(self.spot(placement.grid, cell, dir))
    }

    pub fn input(&self, port: InPort) -> Option<Spot> {
        if let Some(curve) = self.belts.get(&port.entity) {
            return (port.port == 0).then(|| end_of(curve, 0, 1));
        }
        let placement = self.buildings.get(&port.entity)?;
        let (cell, dir) = placement.port(placement.kind.shape().inputs, port.port)?;
        Some(self.spot(placement.grid, cell, dir))
    }

    /// The middle of one side of a cell.
    fn spot(&self, grid: GridId, cell: Cell, dir: Dir) -> Spot {
        let grid = &self.grids[&grid];
        let middle = |cell: i32, dir: i32| {
            i64::from(cell) * CELL.0 + CELL.0 / 2 + i64::from(dir) * CELL.0 / 2
        };
        let local = Pos::new(
            middle(cell.x, dir.x),
            middle(cell.y, 0),
            middle(cell.z, dir.z),
        );
        Spot {
            body: grid.body,
            pos: grid.frame.place(local),
            facing: grid.frame.direction(dir),
        }
    }

    /// Where `width` by `depth` foundations around a point would go. They join a
    /// grid that they touch, and are aligned with it. Anywhere else they start one.
    pub fn plan_foundations(
        &self,
        body: BodyId,
        at: Pos,
        heading: Angle,
        (width, depth): (u8, u8),
        data: &GameData,
    ) -> Result<Plan, Rejection> {
        let sizes = 1..=MAX_FOUNDATIONS;
        if !sizes.contains(&width) || !sizes.contains(&depth) {
            return Err(Rejection::BadSize);
        }
        let on = data.bodies().get(body).ok_or(Rejection::NoSuchBody)?;
        let frame = ground_at(on, at, heading)?;
        let near = || {
            let grids = self.grids.iter();
            grids.filter(|(_, grid)| grid.body == body && !grid.foundations.is_empty())
        };

        for (&id, grid) in near() {
            let local = grid.frame.local(frame.origin);
            if local.y.0.abs() > SNAP_HEIGHT || !is_within_reach(local) {
                continue;
            }
            // Turned to the nearest quarter.
            let sideways = frame.x.dot(grid.frame.z).abs() > frame.x.dot(grid.frame.x).abs();
            let size = if sideways {
                (depth, width)
            } else {
                (width, depth)
            };
            let cells: Vec<Cell> = rectangle(local, size).collect();
            let is_old = |cell: &Cell| grid.foundations.contains(cell);
            let touches = cells.iter().any(|cell| {
                let sides = [Dir::RIGHT, Dir::LEFT, Dir::FRONT, Dir::BACK];
                is_old(cell) || sides.iter().any(|&dir| is_old(&cell.plus(dir)))
            });
            if !touches {
                continue;
            }
            let new: Vec<Cell> = cells.into_iter().filter(|cell| !is_old(cell)).collect();
            if new.is_empty() {
                return Err(Rejection::SpaceTaken);
            }
            if new.iter().any(|c| c.x.abs().max(c.z.abs()) > MAX_CELL) {
                return Err(Rejection::TooFar);
            }
            let tops = new.iter().map(|&cell| middle_of(&grid.frame, cell));
            self.check_clear(body, Some(id), tops)?;
            self.check_ground(body, &grid.frame, &new.iter().copied().collect())?;
            return Ok(Plan::Extend(id, new));
        }

        // The point is in the middle of the foundations.
        let corner = Pos::new(
            -i64::from(width) * CELL.0 / 2,
            0,
            -i64::from(depth) * CELL.0 / 2,
        );
        let origin = frame.place(corner);
        let frame = Frame { origin, ..frame };
        let cells =
            (0..width.into()).flat_map(|x| (0..depth.into()).map(move |z| Cell::new(x, 0, z)));
        let foundations: BTreeSet<Cell> = cells.collect();
        let tops = foundations.iter().map(|&cell| middle_of(&frame, cell));
        self.check_clear(body, None, tops)?;
        self.check_ground(body, &frame, &foundations)?;
        Ok(Plan::NewGrid(Grid {
            body,
            frame,
            foundations,
        }))
    }

    /// Checks that no building on the ground is in the way of foundations.
    fn check_ground(
        &self,
        body: BodyId,
        frame: &Frame,
        cells: &BTreeSet<Cell>,
    ) -> Result<(), Rejection> {
        let is_hit = self.buildings.values().any(|placement| {
            let grid = &self.grids[&placement.grid];
            grid.body == body
                && grid.foundations.is_empty()
                && is_within_reach(frame.local(grid.frame.origin))
                && overlaps(frame, |cell| cells.contains(&cell), &grid.frame, placement)
        });
        (!is_hit).then_some(()).ok_or(Rejection::SpaceTaken)
    }

    /// Where a building would stand on bare ground, with the point in its middle.
    pub fn plan_on_ground(
        &self,
        kind: BuildingKind,
        body: BodyId,
        at: Pos,
        heading: Angle,
        data: &GameData,
    ) -> Result<(Grid, Placement), Rejection> {
        let on = data.bodies().get(body).ok_or(Rejection::NoSuchBody)?;
        let frame = ground_at(on, at, heading)?;
        let placement = Placement {
            kind,
            grid: GridId(self.next_grid),
            cell: Cell::new(0, 0, 0),
            rotation: Rotation(0),
        };
        let (w, _, d) = placement.size();
        let half = |cells: i32| -i64::from(cells) * CELL.0 / 2;
        let grid = Grid {
            body,
            frame: Frame {
                origin: frame.place(Pos::new(half(w), 0, half(d))),
                ..frame
            },
            foundations: BTreeSet::new(),
        };
        self.check_around(&grid, &placement)?;
        Ok((grid, placement))
    }

    /// Checks that nothing in any other grid is in the way of a building.
    fn check_around(&self, grid: &Grid, placement: &Placement) -> Result<(), Rejection> {
        let is_hit = self.grids.iter().any(|(&id, other)| {
            if id == placement.grid || other.body != grid.body {
                return false;
            }
            let offset = other.frame.origin - grid.frame.origin;
            let is_near = |limit: i64| {
                [offset.x, offset.y, offset.z]
                    .iter()
                    .all(|c| c.0.abs() <= limit)
            };
            let is_near = if other.foundations.is_empty() {
                is_near(LARGEST)
            } else {
                is_near(MAX_BELT.0 * 2) && is_within_reach(other.frame.local(grid.frame.origin))
            };
            let is_taken = |cell: Cell| {
                other.foundations.contains(&cell) || self.taken.contains_key(&(id, cell))
            };
            is_near && overlaps(&other.frame, is_taken, &grid.frame, placement)
        });
        (!is_hit).then_some(()).ok_or(Rejection::SpaceTaken)
    }

    pub(crate) fn add_on_ground(&mut self, id: EntityId, grid: Grid, placement: Placement) {
        self.grids.insert(placement.grid, grid);
        self.next_grid += 1;
        self.add_building(id, placement);
    }

    /// Checks that no other grid is at any of these points.
    fn check_clear(
        &self,
        body: BodyId,
        own: Option<GridId>,
        points: impl Iterator<Item = Pos> + Clone,
    ) -> Result<(), Rejection> {
        for (&id, grid) in &self.grids {
            if grid.body != body || Some(id) == own {
                continue;
            }
            for point in points.clone() {
                let local = grid.frame.local(point);
                if !is_within_reach(local) {
                    break; // and so are the others, nearly
                }
                // Rotated cells can overlap without covering each other's middle.
                let around = [(0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)].map(|(x, z)| {
                    cell_at(Pos::new(
                        local.x.0 + x * CELL.0 / 2,
                        local.y.0,
                        local.z.0 + z * CELL.0 / 2,
                    ))
                });
                let is_taken = |cell: &Cell| {
                    grid.foundations.contains(cell) || self.taken.contains_key(&(id, *cell))
                };
                if around.iter().any(is_taken) {
                    return Err(Rejection::SpaceTaken);
                }
            }
        }
        Ok(())
    }

    pub(crate) fn add_foundations(&mut self, plan: Plan) {
        match plan {
            Plan::Extend(id, cells) => {
                let grid = self.grids.get_mut(&id).expect("planned on it");
                grid.foundations.extend(cells);
            }
            Plan::NewGrid(grid) => {
                self.grids.insert(GridId(self.next_grid), grid);
                self.next_grid += 1;
            }
        }
    }

    /// With its last foundation a grid is gone too.
    pub(crate) fn remove_foundation(&mut self, id: GridId, cell: Cell) -> Result<(), Rejection> {
        let grid = self.grids.get_mut(&id).ok_or(Rejection::NoSuchGrid)?;
        if !grid.foundations.contains(&cell) {
            return Err(Rejection::NoFoundation);
        }
        let above = Cell {
            y: cell.y + 1,
            ..cell
        };
        if self.taken.contains_key(&(id, above)) {
            return Err(Rejection::SpaceTaken);
        }
        grid.foundations.remove(&cell);
        if grid.foundations.is_empty() {
            self.grids.remove(&id);
        }
        Ok(())
    }

    /// Whether something could stand there. `moved` is the building itself, if it is
    /// already in the world.
    pub fn check_building(
        &self,
        placement: &Placement,
        moved: Option<EntityId>,
    ) -> Result<(), Rejection> {
        if placement.rotation.0 > 3 {
            return Err(Rejection::BadSize);
        }
        let grid = self.grids.get(&placement.grid);
        let grid = grid.ok_or(Rejection::NoSuchGrid)?;
        if grid.foundations.is_empty() {
            // The ground under a building is only for that one.
            let own = moved.and_then(|id| self.buildings.get(&id));
            let is_own =
                own.is_some_and(|own| (own.grid, own.cell) == (placement.grid, placement.cell));
            is_own.then_some(()).ok_or(Rejection::NoFoundation)?;
            return self.check_around(grid, placement);
        }
        if !placement.kind.fits_on_foundations() {
            return Err(Rejection::NeedsGround);
        }
        let Cell { x, y, z } = placement.cell;
        if y != 1 || x.abs().max(z.abs()) > MAX_CELL {
            return Err(Rejection::NoFoundation);
        }
        for cell in placement.cells() {
            let below = Cell { y: 0, ..cell };
            if !grid.foundations.contains(&below) {
                return Err(Rejection::NoFoundation);
            }
            let other = self.at(placement.grid, cell);
            if other.is_some() && other != moved {
                return Err(Rejection::SpaceTaken);
            }
        }
        Ok(())
    }

    /// The caller has checked that there is room.
    pub(crate) fn add_building(&mut self, id: EntityId, placement: Placement) {
        self.clear(id);
        let grid = placement.grid;
        self.taken
            .extend(placement.cells().map(|cell| ((grid, cell), id)));
        self.buildings.insert(id, placement);
    }

    pub(crate) fn add_belt(&mut self, id: EntityId, curve: Curve) {
        self.belts.insert(id, curve);
    }

    /// Takes away a building or belt. Does nothing if it has no position.
    pub(crate) fn remove(&mut self, id: EntityId) {
        if let Some(placement) = self.clear(id)
            && self.grids[&placement.grid].foundations.is_empty()
        {
            self.grids.remove(&placement.grid);
        }
        self.belts.remove(&id);
    }

    fn clear(&mut self, id: EntityId) -> Option<Placement> {
        let placement = self.buildings.remove(&id)?;
        for cell in placement.cells() {
            self.taken.remove(&(placement.grid, cell));
        }
        Some(placement)
    }

    fn has(&self, id: EntityId) -> bool {
        self.buildings.contains_key(&id) || self.belts.contains_key(&id)
    }

    /// Whether these ports may be linked directly: they touch, or neither has a
    /// position.
    pub fn check_direct(&self, from: OutPort, to: InPort) -> Result<(), Rejection> {
        match (self.has(from.entity), self.has(to.entity)) {
            (false, false) => Ok(()),
            (true, true) => {
                let (from, to) = (self.output(from), self.input(to));
                let touch = from
                    .zip(to)
                    .is_some_and(|(a, b)| (a.body, a.pos) == (b.body, b.pos));
                touch.then_some(()).ok_or(Rejection::PortsDontMeet)
            }
            _ => Err(Rejection::PortsDontMeet),
        }
    }

    /// Whether a belt of any length may join these: only if neither has a position.
    pub(crate) fn check_abstract(&self, from: OutPort, to: InPort) -> Result<(), Rejection> {
        let placed = self.has(from.entity) || self.has(to.entity);
        (!placed).then_some(()).ok_or(Rejection::PortsDontMeet)
    }

    /// The way a belt would go between two ports.
    pub fn plan_belt(&self, from: OutPort, to: InPort) -> Result<Curve, Rejection> {
        let spots = self.output(from).zip(self.input(to));
        let (from, to) = spots.ok_or(Rejection::NotPlaced)?;
        if from.body != to.body {
            return Err(Rejection::TooFar);
        }
        let distance = (Vec3::from(from.pos) - Vec3::from(to.pos)).length();
        if distance > MAX_BELT.into() {
            return Err(Rejection::TooFar);
        }
        Ok(Curve::between(&from, &to))
    }
}

/// The ore deposit under the middle of a building.
pub(crate) fn deposit_under(grid: &Grid, placement: &Placement, data: &GameData) -> Option<ItemId> {
    let [lo, hi] = placement.corners();
    let middle = Pos::new((lo.x.0 + hi.x.0) / 2, 0, (lo.z.0 + hi.z.0) / 2);
    let at = grid.frame.place(middle);
    let terrain = data.terrain(grid.body)?;
    terrain.sample([at.x.0, at.y.0, at.z.0]).deposit
}

/// The frame on the ground at a point where something may be built.
fn ground_at(on: &Body, at: Pos, heading: Angle) -> Result<Frame, Rejection> {
    let reach = Mm(2 * on.radius.0);
    if [at.x, at.y, at.z].iter().any(|c| *c < -reach || *c > reach) {
        return Err(Rejection::TooFar);
    }
    if !on.terrain.has_ground() {
        return Err(Rejection::NoGround);
    }
    let frame = Frame::on_surface(on, at, heading).ok_or(Rejection::TooFar)?;
    if on.terrain.sample([at.x.0, at.y.0, at.z.0]).liquid.is_some() {
        return Err(Rejection::UnderLiquid);
    }
    Ok(frame)
}

/// One end of a belt, facing away from the point next to it.
fn end_of(curve: &Curve, end: usize, next: usize) -> Spot {
    let [pos, next] = [end, next].map(|i| curve.points[i]);
    let away = Vec3::from(pos - next);
    Spot {
        body: curve.body,
        pos,
        facing: if away.length().is_zero() {
            away
        } else {
            away.unit()
        },
    }
}

fn is_within_reach(local: Pos) -> bool {
    let reach = (i64::from(MAX_CELL) + i64::from(MAX_FOUNDATIONS)) * CELL.0;
    [local.x, local.y, local.z]
        .iter()
        .all(|c| c.0.abs() <= reach)
}

pub fn cell_at(local: Pos) -> Cell {
    let [x, y, z] = [local.x, local.y, local.z].map(|c| c.0.div_euclid(CELL.0) as i32);
    Cell { x, y, z }
}

fn corner_of(cell: Cell) -> Pos {
    let [x, y, z] = [cell.x, cell.y, cell.z].map(|c| i64::from(c) * CELL.0);
    Pos::new(x, y, z)
}

/// The smallest box in one frame around a box in another, as its lowest and highest
/// corner.
fn around(inside: &Frame, [lo, hi]: [Pos; 2], frame: &Frame) -> [Pos; 2] {
    let corners = (0..8).map(|i| {
        let pick = |bit: u8, lo: Mm, hi: Mm| if i & bit == 0 { lo.0 } else { hi.0 };
        let corner = Pos::new(
            pick(1, lo.x, hi.x),
            pick(2, lo.y, hi.y),
            pick(4, lo.z, hi.z),
        );
        frame.local(inside.place(corner))
    });
    let corners: Vec<Pos> = corners.collect();
    let all = |axis: fn(&Pos) -> i64| corners.iter().map(axis);
    let ends = |axis| {
        let (lo, hi) = (all(axis).min(), all(axis).max());
        (lo.expect("has corners"), hi.expect("has corners"))
    };
    let (x, y, z) = (ends(|p| p.x.0), ends(|p| p.y.0), ends(|p| p.z.0));
    [Pos::new(x.0, y.0, z.0), Pos::new(x.1, y.1, z.1)]
}

/// Whether a building in one frame and any of the taken cells of another are in the
/// same place. Two boxes are apart if they are along an axis of either. The axes
/// between those don't matter, as both stand upright.
fn overlaps(
    frame: &Frame,
    is_taken: impl Fn(Cell) -> bool,
    inside: &Frame,
    placement: &Placement,
) -> bool {
    let own = placement.corners();
    let [lo, hi] = around(inside, own, frame);
    let first = cell_at(Pos::new(lo.x.0 + SLACK, lo.y.0 + SLACK, lo.z.0 + SLACK));
    let last = cell_at(Pos::new(hi.x.0 - SLACK, hi.y.0 - SLACK, hi.z.0 - SLACK));
    let cells = (first.x..=last.x).flat_map(|x| {
        (first.y..=last.y).flat_map(move |y| (first.z..=last.z).map(move |z| Cell { x, y, z }))
    });
    cells.filter(|cell| is_taken(*cell)).any(|cell| {
        let Cell { x, y, z } = cell;
        let corners = [cell, Cell::new(x + 1, y + 1, z + 1)].map(corner_of);
        let [lo, hi] = around(frame, corners, inside);
        let meet = |axis: fn(&Pos) -> i64| {
            axis(&lo) + SLACK < axis(&own[1]) && axis(&own[0]) + SLACK < axis(&hi)
        };
        meet(|p| p.x.0) && meet(|p| p.y.0) && meet(|p| p.z.0)
    })
}

/// The middle of the top of a cell.
fn middle_of(frame: &Frame, cell: Cell) -> Pos {
    let half = CELL.0 / 2;
    let [x, y, z] = [cell.x, cell.y, cell.z].map(|c| i64::from(c) * CELL.0 + half);
    frame.place(Pos::new(x, y, z))
}

/// Cells of the lowest layer, with a point of it in the middle.
fn rectangle(middle: Pos, (width, depth): (u8, u8)) -> impl Iterator<Item = Cell> {
    let start = |middle: Mm, size: u8| {
        let corner = middle.0 - i64::from(size) * CELL.0 / 2;
        (corner + CELL.0 / 2).div_euclid(CELL.0) as i32
    };
    let (x, z) = (start(middle.x, width), start(middle.z, depth));
    (x..x + i32::from(width))
        .flat_map(move |x| (z..z + i32::from(depth)).map(move |z| Cell::new(x, 0, z)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::data::all_kinds;

    const SOLUM: BodyId = BodyId(1);

    fn data() -> GameData {
        GameData::built_in()
    }

    /// A point of the surface, near the equator, `east` and `north` mm from a fixed one.
    fn ground(east: i64, north: i64) -> Pos {
        Pos::new(640_000_000, north, -east)
    }

    fn add(layout: &mut Layout, at: Pos, degrees: i64, size: (u8, u8)) -> Result<(), Rejection> {
        let heading = Angle::from_degrees(degrees);
        let plan = layout.plan_foundations(SOLUM, at, heading, size, &data())?;
        layout.add_foundations(plan);
        Ok(())
    }

    fn put(
        layout: &mut Layout,
        id: u32,
        kind: BuildingKind,
        (grid, x, z, turns): (u32, i32, i32, u8),
    ) -> Result<(), Rejection> {
        let placement = Placement {
            kind,
            grid: GridId(grid),
            cell: Cell::new(x, 1, z),
            rotation: Rotation(turns),
        };
        layout.check_building(&placement, None)?;
        layout.add_building(EntityId(id), placement);
        Ok(())
    }

    fn out(entity: u32, port: u8) -> OutPort {
        let entity = EntityId(entity);
        OutPort { entity, port }
    }

    fn inp(entity: u32, port: u8) -> InPort {
        let entity = EntityId(entity);
        InPort { entity, port }
    }

    #[test]
    fn shapes_fit_their_buildings() {
        for kind in all_kinds() {
            let shape = kind.shape();
            let counts = (shape.inputs.len() as u8, shape.outputs.len() as u8);
            assert_eq!(counts, kind.ports(), "{kind:?}");
            let ports = shape.inputs.iter().chain(shape.outputs);
            let mut sides = Vec::new();
            for &(x, z, dir) in ports {
                let (w, d) = (i32::from(shape.width), i32::from(shape.depth));
                let outside = (i32::from(x) + dir.x, i32::from(z) + dir.z);
                let is_inside = |(x, z)| (0..w).contains(&x) && (0..d).contains(&z);
                assert!(
                    is_inside((x.into(), z.into())) && !is_inside(outside),
                    "{kind:?}"
                );
                assert!(
                    !sides.contains(&outside),
                    "{kind:?}: two ports in one place"
                );
                sides.push(outside);
            }
        }
    }

    #[test]
    fn grids_stand_flat_on_the_surface() {
        let data = data();
        let body = data.bodies().get(SOLUM).unwrap();
        for at in [
            ground(0, 0),
            Pos::new(-1, 5, 3),
            Pos::new(0, 7, 0),
            Pos::new(0, -7, 0),
        ] {
            let frame = Frame::on_surface(body, at, Angle::from_degrees(30)).unwrap();
            let height = Vec3::from(frame.origin).length();
            let ground = body.terrain.height([at.x.0, at.y.0, at.z.0]).0;
            // The origin is a point in whole millimetres, so its length may be out by one.
            let off = height.to_int() - (640_000_000 + ground);
            assert!(off.abs() <= 1, "{off} mm at {at:?}");
            for (a, b, c) in [
                (frame.x, frame.y, frame.z),
                (frame.y, frame.z, frame.x),
                (frame.z, frame.x, frame.y),
            ] {
                let off = (a.cross(b) - c).length();
                assert!(off < Real::scaled(1, -55), "{off:?} at {at:?}");
            }
            // Even a kilometre out, only the rounding to whole millimetres shows.
            let local = Pos::new(1_000_000, 2000, -900_000);
            let off = frame.local(frame.place(local)) - local;
            assert!(
                [off.x, off.y, off.z].iter().all(|c| c.0.abs() <= 1),
                "{off:?}"
            );
        }
        assert_eq!(Frame::on_surface(body, Pos::default(), Angle::ZERO), None);
    }

    #[test]
    fn foundations_snap_to_a_grid_they_touch() {
        let mut layout = Layout::default();
        add(&mut layout, ground(0, 0), 20, (8, 8)).unwrap();
        let grid = layout.grid(GridId(0)).unwrap().clone();
        // Nearly next to it, and turned nearly a quarter.
        let beside = grid.frame.place(Pos::new(10_300, 0, 4_200));
        add(&mut layout, beside, 105, (6, 4)).unwrap();
        assert_eq!(layout.grids().count(), 1);
        let cells = &layout.grid(GridId(0)).unwrap().foundations;
        assert_eq!(cells.len(), 64 + 24);
        assert!((8..12).all(|x| (1..7).all(|z| cells.contains(&Cell::new(x, 0, z)))));
        // All there already.
        assert_eq!(
            add(&mut layout, beside, 20, (2, 2)),
            Err(Rejection::SpaceTaken)
        );

        // Further off, it is a grid of its own.
        add(&mut layout, ground(60_000, 0), 45, (8, 8)).unwrap();
        assert_eq!(layout.grids().count(), 2);
        // One that grows into the other is stopped.
        let mut east = 0;
        let stopped = loop {
            east += 8_000;
            if let Err(why) = add(&mut layout, ground(east, 0), 20, (16, 8)) {
                break why;
            }
        };
        assert_eq!(stopped, Rejection::SpaceTaken);
        assert!((30_000..60_000).contains(&east), "{east}");

        for (size, why) in [((0, 1), Rejection::BadSize), ((1, 65), Rejection::BadSize)] {
            assert_eq!(add(&mut layout, ground(0, 900_000), 0, size), Err(why));
        }
        let far = Pos::new(i64::MAX, 0, i64::MIN);
        assert_eq!(add(&mut layout, far, 0, (1, 1)), Err(Rejection::TooFar));
    }

    #[test]
    fn buildings_need_a_foundation_and_room() {
        use BuildingKind::*;
        let mut layout = Layout::default();
        add(&mut layout, ground(0, 0), 0, (8, 8)).unwrap();
        put(&mut layout, 0, Crafter, (0, 0, 0, 0)).unwrap();
        assert_eq!(
            put(&mut layout, 1, Furnace, (0, 2, 2, 0)),
            Err(Rejection::SpaceTaken)
        );
        assert_eq!(
            put(&mut layout, 1, Furnace, (0, 7, 0, 0)),
            Err(Rejection::NoFoundation)
        );
        assert_eq!(
            put(&mut layout, 1, Furnace, (1, 0, 0, 0)),
            Err(Rejection::NoSuchGrid)
        );
        assert_eq!(
            put(&mut layout, 1, Furnace, (0, 4, 4, 4)),
            Err(Rejection::BadSize)
        );
        put(&mut layout, 1, Furnace, (0, 3, 0, 0)).unwrap();

        let grid = GridId(0);
        let floor = |x, z| Cell::new(x, 0, z);
        assert_eq!(
            layout.remove_foundation(grid, floor(1, 1)),
            Err(Rejection::SpaceTaken)
        );
        assert_eq!(
            layout.remove_foundation(grid, floor(9, 1)),
            Err(Rejection::NoFoundation)
        );
        layout.remove(EntityId(0));
        assert_eq!(layout.at(grid, Cell::new(1, 1, 1)), None);
        assert_eq!(layout.at(grid, Cell::new(3, 2, 1)), Some(EntityId(1)));
        layout.remove(EntityId(1));
        for cell in layout.grid(grid).unwrap().foundations.clone() {
            layout.remove_foundation(grid, cell).unwrap();
        }
        assert_eq!(layout.grids().count(), 0);
        // The next one gets a new ID.
        add(&mut layout, ground(0, 0), 0, (1, 1)).unwrap();
        assert!(layout.grid(GridId(1)).is_some());
    }

    fn on_ground(
        layout: &mut Layout,
        id: u32,
        kind: BuildingKind,
        at: Pos,
        degrees: i64,
    ) -> Result<(), Rejection> {
        let heading = Angle::from_degrees(degrees);
        let (grid, placement) = layout.plan_on_ground(kind, SOLUM, at, heading, &data())?;
        layout.add_on_ground(EntityId(id), grid, placement);
        Ok(())
    }

    #[test]
    fn buildings_stand_on_the_ground_at_any_angle() {
        use BuildingKind::*;
        let mut layout = Layout::default();
        // 3 by 3, so its corners are 2.12 m from the middle.
        on_ground(&mut layout, 0, MiningDrill, ground(0, 0), 45).unwrap();
        let taken = Err(Rejection::SpaceTaken);
        assert_eq!(
            on_ground(&mut layout, 1, MiningDrill, ground(0, 0), 10),
            taken
        );
        // Side by side at the same angle, they fit closer than their corners reach.
        let beside = ground(2_130, 2_130);
        assert_eq!(on_ground(&mut layout, 1, MiningDrill, beside, 0), taken);
        on_ground(&mut layout, 1, MiningDrill, beside, 45).unwrap();
        // Only a corner is in the way, which none of the axes of the first one show.
        assert_eq!(
            on_ground(&mut layout, 2, Splitter, ground(2_400, 0), 0),
            taken
        );
        on_ground(&mut layout, 2, Splitter, ground(0, -2_700), 0).unwrap();
        assert_eq!(layout.grids().count(), 3);

        // It stands on the ground itself, and its ports are half a metre up.
        let spot = layout.output(out(0, 0)).unwrap();
        let height = Vec3::from(spot.pos).length().to_int() - 640_000_000;
        assert!((499..=502).contains(&height), "{height}");

        // Its ground is gone with it, and nothing else can be put there before.
        assert_eq!(
            put(&mut layout, 9, Furnace, (0, 0, 0, 0)),
            Err(Rejection::NoFoundation)
        );
        let turned = Placement {
            rotation: Rotation(1),
            ..*layout.building(EntityId(0)).unwrap()
        };
        layout.check_building(&turned, Some(EntityId(0))).unwrap();
        layout.add_building(EntityId(0), turned);
        assert!(layout.grid(GridId(0)).is_some());
        layout.remove(EntityId(0));
        assert!(layout.grid(GridId(0)).is_none());
        on_ground(&mut layout, 0, Furnace, ground(0, 0), 10).unwrap();
    }

    #[test]
    fn foundations_and_the_ground_exclude_each_other() {
        use BuildingKind::*;
        let mut layout = Layout::default();
        add(&mut layout, ground(0, 0), 0, (8, 8)).unwrap();
        let taken = Err(Rejection::SpaceTaken);
        // The edge of the foundations is 4 m east.
        assert_eq!(
            on_ground(&mut layout, 0, MiningDrill, ground(5_000, 0), 0),
            taken
        );
        assert_eq!(
            on_ground(&mut layout, 0, MiningDrill, ground(5_600, 0), 45),
            taken
        );
        on_ground(&mut layout, 0, MiningDrill, ground(6_200, 0), 45).unwrap();
        on_ground(&mut layout, 1, Splitter, ground(0, 9_000), 45).unwrap();
        // Neither more of the same grid nor a new one can cover them.
        assert_eq!(add(&mut layout, ground(8_000, 0), 0, (8, 8)), taken);
        assert_eq!(add(&mut layout, ground(0, 8_000), 0, (1, 8)), taken);
        assert_eq!(add(&mut layout, ground(0, 13_000), 30, (8, 8)), taken);
        add(&mut layout, ground(0, 15_000), 30, (8, 8)).unwrap();

        // Drills need the ground.
        assert_eq!(
            put(&mut layout, 2, MiningDrill, (0, 0, 0, 0)),
            Err(Rejection::NeedsGround)
        );
        put(&mut layout, 2, Furnace, (0, 0, 0, 0)).unwrap();
        // A belt joins the two.
        assert!(layout.plan_belt(out(0, 0), inp(2, 0)).is_ok());
        let bytes = postcard::to_allocvec(&layout).unwrap();
        assert_eq!(postcard::from_bytes(&bytes), Ok(layout));
    }

    #[test]
    fn only_ports_that_touch_link_directly() {
        use BuildingKind::*;
        // A crafter gives from the middle of its right side: cell (2, 1) of 3 by 3.
        // Turned by a quarter that is the back, and so on.
        for (turns, (x, z)) in (0..).zip([(13, 11), (11, 9), (9, 11), (11, 13)]) {
            let mut layout = Layout::default();
            add(&mut layout, ground(0, 0), 10, (24, 24)).unwrap();
            put(&mut layout, 0, Crafter, (0, 10, 10, turns)).unwrap();
            put(&mut layout, 1, Splitter, (0, x, z, turns)).unwrap();
            assert_eq!(layout.check_direct(out(0, 0), inp(1, 0)), Ok(()), "{turns}");
            put(&mut layout, 2, Splitter, (0, 20, 20, turns)).unwrap();
            let apart = layout.check_direct(out(0, 0), inp(2, 0));
            assert_eq!(apart, Err(Rejection::PortsDontMeet));
            // Without a position, only with another like it.
            assert!(layout.check_direct(out(0, 0), inp(9, 0)).is_err());
            assert!(layout.check_direct(out(8, 0), inp(9, 0)).is_ok());
            // Facing the wrong way.
            layout.remove(EntityId(1));
            put(&mut layout, 1, Splitter, (0, x, z, (turns + 1) % 4)).unwrap();
            assert!(layout.check_direct(out(0, 0), inp(1, 0)).is_err());
        }
    }

    #[test]
    fn belts_are_as_long_as_their_curve() {
        use BuildingKind::*;
        let mut layout = Layout::default();
        add(&mut layout, ground(0, 0), 0, (24, 24)).unwrap();
        put(&mut layout, 0, Storage, (0, 0, 10, 0)).unwrap();
        put(&mut layout, 1, Storage, (0, 12, 10, 0)).unwrap();
        // From x = 2 to x = 12, straight.
        let straight = layout.plan_belt(out(0, 0), inp(1, 0)).unwrap();
        assert!(
            straight.length().0.abs_diff(10_000) <= 2,
            "{:?}",
            straight.length()
        );

        // Back to where it came from, around both: much longer than the 14 m between.
        let back = layout.plan_belt(out(1, 0), inp(0, 0)).unwrap();
        assert!(back.length().0 > 16_000, "{:?}", back.length());

        // The ends of a belt are ports too, right where it was laid.
        layout.add_belt(EntityId(2), straight);
        assert!(layout.check_direct(out(0, 0), inp(2, 0)).is_ok());
        assert!(layout.check_direct(out(2, 0), inp(1, 0)).is_ok());
        assert!(layout.check_direct(out(2, 0), inp(0, 0)).is_err());

        // To a grid on ground that has curved away.
        add(&mut layout, ground(900_000, 0), 70, (8, 8)).unwrap();
        put(&mut layout, 3, Storage, (1, 3, 3, 0)).unwrap();
        let long = layout.plan_belt(out(1, 0), inp(3, 0)).unwrap();
        assert!(
            (870_000..1_000_000).contains(&long.length().0),
            "{:?}",
            long.length()
        );
        add(&mut layout, ground(1_900_000, 0), 70, (8, 8)).unwrap();
        put(&mut layout, 4, Storage, (2, 3, 3, 0)).unwrap();
        let too_long = layout.plan_belt(out(1, 0), inp(4, 0));
        assert_eq!(too_long, Err(Rejection::TooFar));
        assert_eq!(
            layout.plan_belt(out(1, 0), inp(9, 0)),
            Err(Rejection::NotPlaced)
        );
    }

    #[test]
    fn layouts_survive_saving() {
        let mut layout = Layout::default();
        add(&mut layout, ground(0, 0), 33, (8, 8)).unwrap();
        put(&mut layout, 0, BuildingKind::Crafter, (0, 1, 2, 3)).unwrap();
        put(&mut layout, 1, BuildingKind::Merger, (0, 6, 2, 1)).unwrap();
        layout.add_belt(EntityId(2), layout.plan_belt(out(0, 0), inp(1, 0)).unwrap());
        let bytes = postcard::to_allocvec(&layout).unwrap();
        assert_eq!(postcard::from_bytes(&bytes), Ok(layout.clone()));
        let text = ron::to_string(&layout).unwrap();
        assert_eq!(ron::from_str(&text), Ok(layout));
    }
}
