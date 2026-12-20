//! Physics near the player: crates and robots that fall, roll and walk, in bubbles, and
//! ships while they dock.
//!
//! A bubble is a small frame with its own origin: a spot on the ground of a body, or the
//! inside of a ship's ring. What is in it is kept in integers relative to that origin, so
//! that floats only ever see small numbers. Each tick, everything in a bubble feels
//! gravity as it is felt there ([`felt`]: real gravity less the frame's acceleration, and
//! centrifugal, Coriolis and spin-up from its turning), walks if it is a robot, and is
//! moved by rapier ([`solver`]).
//!
//! Bubbles are run every tick, also while time passes lazily: they are where the player
//! is. One on the ground where nothing moved in the last tick, and no robot wants to,
//! would do the same again, so it is left alone until a command arrives.
//!
//! - `felt`: felt gravity in a frame that accelerates and turns. Exact maths.
//! - `solver`: one tick of rapier, from integers to integers.
//! - `bubble`: the frames and the solid things of each kind of bubble, and the commands
//!   about what is in them.
//! - `ground`: the terrain under a ground bubble as heightfields, and floating and
//!   swimming in its liquids.

pub(crate) mod bubble;
pub mod felt;
mod ground;
mod solver;

use crate::maths_types::real::{Angle, Pos, Real, Vec3};
use crate::orbits::bodies::BodyId;
use crate::ships::ShipId;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Where a rigid body is and how it moves, relative to a frame.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Rigid {
    /// µm.
    pub at: [i64; 3],
    /// µm per second.
    pub vel: [i64; 3],
    /// A quaternion, in units of 2^-62: w, x, y, z.
    pub turn: [i64; 4],
    /// µrad per second.
    pub spin: [i64; 3],
}

/// 1, in units of a stored quaternion.
pub const ONE: i64 = 1 << 62;

impl Rigid {
    pub fn at_rest(at: [i64; 3]) -> Self {
        Self {
            at,
            turn: [ONE, 0, 0, 0],
            ..Self::default()
        }
    }

    /// Its position in mm.
    pub fn pos(&self) -> Vec3 {
        let [x, y, z] = self.at.map(|c| Real::from_ratio(c, 1000));
        Vec3::new(x, y, z)
    }

    /// Its velocity in mm per tick.
    pub fn velocity(&self) -> Vec3 {
        let [x, y, z] = self.vel.map(|c| Real::from_ratio(c, 60_000));
        Vec3::new(x, y, z)
    }

    pub fn set_velocity(&mut self, vel: Vec3) {
        self.vel = micro_per_second(vel, 60_000);
    }
}

/// µm per second, from mm per tick when `per` is 60 000; µm per second² from mm per
/// tick² when it is 3 600 000.
pub fn micro_per_second(v: Vec3, per: i64) -> [i64; 3] {
    [v.x, v.y, v.z].map(|c| (c * Real::from_int(per)).to_int())
}

/// A box, in µm.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cuboid {
    pub centre: [i64; 3],
    pub half: [i64; 3],
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Shape {
    /// Radius in µm.
    Ball {
        radius: i64,
    },
    Boxes(Vec<Cuboid>),
}

/// Something that never moves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Solid {
    pub centre: [i64; 3],
    pub half: [i64; 3],
    pub turn: [i64; 4],
}

/// Ground as heights on a grid of square cells, centred on `centre`, with `cells`
/// cells along x and z, each `cell` across. Heights are of every corner, a row of x
/// for each z in turn, from the lowest x and z. All in µm.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Field {
    pub centre: [i64; 3],
    pub cell: i64,
    pub cells: [usize; 2],
    pub heights: Vec<i64>,
}

/// Something that physics moves for a tick.
#[derive(Clone, Debug)]
pub(crate) struct Mover {
    pub rigid: Rigid,
    pub shape: Shape,
    pub mass_g: i64,
    /// Never turns: walking robots, and ships held level by their thrusters.
    pub upright: bool,
    /// Without friction: robots, which their walking moves instead.
    pub slippery: bool,
    /// Every acceleration on it, in µm per second².
    pub accel: [i64; 3],
    /// The part of it that is felt gravity: down, for whether it stands on something.
    pub felt: [i64; 3],
}

pub(crate) struct Moved {
    pub rigid: Rigid,
    /// Whether it touches something below it.
    pub grounded: bool,
}

/// Moves on by a tick, among solids and ground that don't move.
pub(crate) fn step(solids: &[Solid], fields: &[Field], movers: &[Mover]) -> Vec<Moved> {
    solver::step(solids, fields, movers)
}

/// Assigned in the order things are made, and never reused.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct ThingId(pub u32);

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Kind {
    /// A box half a metre wide.
    Crate,
    /// One that a player can possess: a ball, kept upright, that walks.
    Robot,
    // Only append: saves and logs store the position.
}

/// Half the side of a crate, in µm.
pub const CRATE_HALF: i64 = 250_000;
const CRATE_GRAMS: i64 = 40_000;
/// In µm.
pub const ROBOT_RADIUS: i64 = 400_000;
const ROBOT_GRAMS: i64 = 80_000;

impl Kind {
    fn shape(self) -> Shape {
        match self {
            Self::Crate => Shape::Boxes(vec![Cuboid {
                centre: [0; 3],
                half: [CRATE_HALF; 3],
            }]),
            Self::Robot => Shape::Ball {
                radius: ROBOT_RADIUS,
            },
        }
    }

    fn grams(self) -> i64 {
        match self {
            Self::Crate => CRATE_GRAMS,
            Self::Robot => ROBOT_GRAMS,
        }
    }
}

/// The frame that something loose is in.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Bubble {
    /// A flat piece of ground: the frame on the surface at `origin` (in the fixed frame
    /// of the body), with y up and x `heading` anticlockwise from east.
    Ground {
        body: BodyId,
        origin: Pos,
        heading: Angle,
    },
    /// Inside a ring, turning with it: the origin on the ship's axis in the middle of
    /// the ring, y along the axis.
    Ring { ship: ShipId, ring: u8 },
    // Only append: saves and logs store the position.
}

/// What a robot is asked to do: walk this way, in thousandths of its fastest, along the
/// axes of its bubble (only the part along the floor counts), and maybe jump.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Walk {
    pub dir: [i16; 3],
    pub jump: bool,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Thing {
    pub kind: Kind,
    pub bubble: Bubble,
    pub rigid: Rigid,
    pub walk: Walk,
    /// Whether it stood on something after the last tick.
    pub grounded: bool,
    /// Whether the last tick changed nothing about it.
    pub still: bool,
}

/// Every crate and robot, by ID.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Things {
    things: BTreeMap<ThingId, Thing>,
    next: u32,
}

impl Things {
    pub fn is_empty(&self) -> bool {
        self.things.is_empty() && self.next == 0
    }

    pub fn get(&self, id: ThingId) -> Option<&Thing> {
        self.things.get(&id)
    }

    pub fn iter(&self) -> impl Iterator<Item = (ThingId, &Thing)> {
        self.things.iter().map(|(&id, thing)| (id, thing))
    }

    pub(crate) fn insert(&mut self, thing: Thing) -> ThingId {
        let id = ThingId(self.next);
        self.next += 1;
        self.things.insert(id, thing);
        id
    }

    pub(crate) fn get_mut(&mut self, id: ThingId) -> Option<&mut Thing> {
        self.things.get_mut(&id)
    }

    pub(crate) fn remove(&mut self, id: ThingId) -> Option<Thing> {
        self.things.remove(&id)
    }

    pub(crate) fn retain(&mut self, keep: impl FnMut(&ThingId, &mut Thing) -> bool) {
        self.things.retain(keep);
    }

    /// After anything that may change a bubble, such as a command.
    pub(crate) fn wake(&mut self) {
        for thing in self.things.values_mut() {
            thing.still = false;
        }
    }

    /// The bubbles that have something in them, each with what is in it, in the order
    /// of the first thing in each.
    pub(crate) fn bubbles(&self) -> Vec<(Bubble, Vec<ThingId>)> {
        let mut bubbles: Vec<(Bubble, Vec<ThingId>)> = Vec::new();
        for (&id, thing) in &self.things {
            match bubbles.iter_mut().find(|(b, _)| *b == thing.bubble) {
                Some((_, ids)) => ids.push(id),
                None => bubbles.push((thing.bubble, vec![id])),
            }
        }
        bubbles
    }

    /// Whether running a tick would change nothing: whether time can pass without it.
    pub fn is_resting(&self) -> bool {
        self.things.values().all(|thing| {
            let wants = thing.walk != Walk::default();
            matches!(thing.bubble, Bubble::Ground { .. }) && thing.still && !wants
        })
    }
}
