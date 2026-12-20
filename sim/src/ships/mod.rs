//! Ships: grids of blocks on a rigid body, that fly between docking pads.
//!
//! A ship isn't an entity. Only its hold is: a [`Storage`](crate::objects::Storage) that
//! is linked to a pad while the ship is docked there. Its motion depends on nothing but
//! its own state, its orders and the orbits of bodies, so it can be run on a clock of
//! its own, like an island. Docking and leaving change links, so they happen at ticks
//! known in advance, which stop [`World::pass_to`](crate::World::pass_to) as commands do.
//!
//! - `design`: blocks and parts, and the mass, balance and drive that follow from them.
//! - `flight`: one tick of motion: guidance, turning, the drive, spheres of influence.
//! - `route`: planning flights between pads, and when the way is clear to leave.
//! - `insertion`: planning flights into a stable orbit around a body.
//! - `track`: where ships will be, to draw their ways and find close approaches.
//! - `plan`: a whole flight, run once when it starts, to rebuild any tick of it from.
//! - `orders`: what commands and events at known ticks do to ships.
//! - `spin`: how rings turn.
//! - `dock`: the last few metres onto a pad, moved by physics.

pub mod design;
pub mod dock;
pub mod flight;
pub mod insertion;
pub mod orders;
pub mod plan;
pub mod route;
pub mod spin;
pub mod track;

use crate::maths_types::real::Vec3;
use crate::maths_types::rotation::Quat;
use crate::maths_types::time::Tick;
use crate::objects::EntityId;
use crate::orbits::bodies::{Bodies, BodyId, Place};
use crate::orbits::orbit::{Conic, FreeBody, State};
use crate::physics::Rigid;
use design::{Design, DriveMode, Specs};
use insertion::{Burn, OrbitTarget};
use serde::{Deserialize, Serialize};
use spin::Spin;
use std::collections::BTreeMap;
use std::sync::Arc;

/// Assigned in the order ships are built and never reused.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct ShipId(pub u32);

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Ship {
    pub design: Arc<Design>,
    pub specs: Specs,
    pub hold: Option<EntityId>,
    /// Propellant aboard, in mg.
    pub propellant: u64,
    /// Items in the hold when it left: they count for its mass.
    pub cargo: u64,
    pub mode: DriveMode,
    pub motion: Motion,
    pub route: Option<Route>,
    /// Set while a player flies it by hand. A route waits until then.
    pub manual: Option<Manual>,
    /// How each ring of its design turns.
    pub spins: Vec<Spin>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Motion {
    /// Standing still on the ground or a pad, and turning with the body.
    Landed {
        /// Where its origin is, in the fixed frame of the body.
        place: Place,
        /// Its attitude in that frame, as for [`Attitude::turn`].
        turn: [i64; 4],
        pad: Option<EntityId>,
    },
    /// Moved tick by tick, relative to the body whose pull counts.
    Flying {
        frame: BodyId,
        body: FreeBody,
        attitude: Attitude,
        /// What the drive pushed it by in the last tick, in mm per tick², in units of
        /// 2^-40: what is felt aboard.
        push: [i64; 3],
    },
    /// With the drive off and not turning: on rails until `next`, when it crosses into
    /// another sphere of influence, reaches the ground, or is looked at again.
    Coasting {
        frame: BodyId,
        conic: Conic,
        turn: [i64; 4],
        next: Tick,
    },
    /// Over a pad, moved by physics until it stands on it.
    Docking {
        pad: EntityId,
        /// The middle of the top of the pad, in the fixed frame of its body.
        place: Place,
        /// The axes of the pad, y up, in that frame: a quaternion in units of 2^-62.
        axes: [i64; 4],
        /// The ship's origin, relative to the pad.
        rigid: Rigid,
    },
    // Only append: saves store the position.
}

/// Which way a ship faces and how fast it turns, along the axes of the still frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Attitude {
    /// A quaternion, in units of 2^-62.
    pub turn: [i64; 4],
    /// Radians per tick, in units of 2^-50.
    pub spin: [i64; 3],
}

/// What a ship does at a stop.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Cargo {
    /// Takes in what the pad gives out.
    Load,
    /// Gives what it holds to the pad.
    Unload,
    // Only append: saves and logs store the position.
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Stop {
    pub pad: EntityId,
    pub cargo: Cargo,
    /// The least time to stay docked. It may wait longer for a clear way to the next.
    pub dwell: Tick,
}

/// Stops visited in turn, for ever.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Route {
    pub stops: Vec<Stop>,
    /// The acceleration that flights are planned for at most, in mm/s², besides what
    /// it takes to hold the ship up against gravity.
    pub cruise: u32,
    /// The stop it is docked at or flying to.
    pub at: u16,
    pub phase: Phase,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Phase {
    /// Linked to the pad of the stop. Leaves at `leave`, if the way is clear then.
    /// A ship given a route away from the ground waits like this too, coasting.
    Docked { leave: Tick },
    /// Starts docking when the last leg ends, if it is close enough to the pad.
    Flying {
        legs: Vec<Leg>,
        leg: u16,
        /// Where the leg ends, relative to the body whose pull counts: worked out once
        /// for each leg and sphere of influence.
        aim: Option<Aim>,
    },
    /// Settling onto the pad. Docked at `until` if it stands on it then.
    Docking { until: Tick },
    /// Flying into an orbit: the burns in turn, coasting between them. When the last
    /// ends it leaves the route and coasts on in the orbit. A route flying into an
    /// orbit has no stops.
    Orbit {
        target: OrbitTarget,
        burns: Vec<Burn>,
        burn: u16,
        aim: Option<Aim>,
    },
    // Only append: saves store the position.
}

/// Part of a flight: to be at a point that turns with a body, at a tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Leg {
    pub to: Place,
    pub arrive: Tick,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Aim {
    pub frame: BodyId,
    pub target: State,
}

/// Flying by hand.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Manual {
    /// In thousandths.
    pub throttle: u16,
    /// How fast to turn around the ship's own x, y and z axes, in thousandths of the
    /// fastest it can.
    pub turn: [i16; 3],
}

impl Manual {
    pub fn is_idle(&self) -> bool {
        self.throttle == 0 && self.turn == [0; 3]
    }
}

/// Every ship, by ID.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Ships {
    ships: BTreeMap<ShipId, Ship>,
    next: u32,
}

impl Ships {
    pub fn is_empty(&self) -> bool {
        self.ships.is_empty() && self.next == 0
    }

    pub fn contains(&self, id: ShipId) -> bool {
        self.ships.contains_key(&id)
    }

    pub fn get(&self, id: ShipId) -> Option<&Ship> {
        self.ships.get(&id)
    }

    pub(crate) fn get_mut(&mut self, id: ShipId) -> Option<&mut Ship> {
        self.ships.get_mut(&id)
    }

    pub fn iter(&self) -> impl Iterator<Item = (ShipId, &Ship)> {
        self.ships.iter().map(|(&id, ship)| (id, ship))
    }

    pub fn ids(&self) -> impl Iterator<Item = ShipId> + '_ {
        self.ships.keys().copied()
    }

    pub(crate) fn insert(&mut self, ship: Ship) -> ShipId {
        let id = ShipId(self.next);
        self.next += 1;
        self.ships.insert(id, ship);
        id
    }

    pub(crate) fn remove(&mut self, id: ShipId) -> Option<Ship> {
        self.ships.remove(&id)
    }

    /// The ship whose hold an entity is.
    pub fn with_hold(&self, hold: EntityId) -> Option<ShipId> {
        self.iter()
            .find(|(_, ship)| ship.hold == Some(hold))
            .map(|(id, _)| id)
    }

    /// The ship standing on a pad.
    pub fn on_pad(&self, pad: EntityId) -> Option<ShipId> {
        let is_on =
            |ship: &Ship| matches!(ship.motion, Motion::Landed { pad: Some(p), .. } if p == pad);
        self.iter().find(|(_, ship)| is_on(ship)).map(|(id, _)| id)
    }

    /// The first tick from `now` on at which one of them docks or leaves.
    pub fn next_due(&self) -> Option<Tick> {
        self.ships.values().filter_map(Ship::due).min()
    }
}

impl Ship {
    /// The body whose pull counts for it, or that it stands on.
    pub fn frame(&self) -> BodyId {
        match &self.motion {
            Motion::Landed { place, .. } | Motion::Docking { place, .. } => place.body,
            Motion::Flying { frame, .. } | Motion::Coasting { frame, .. } => *frame,
        }
    }

    /// When it next docks or leaves: the only times it changes anything else.
    pub fn due(&self) -> Option<Tick> {
        if self.manual.is_some() {
            return None;
        }
        match &self.route.as_ref()?.phase {
            Phase::Docked { leave } => Some(*leave),
            Phase::Flying { legs, .. } => legs.last().map(|leg| leg.arrive),
            Phase::Docking { until } => Some(*until),
            Phase::Orbit { burns, .. } => burns.last().map(|burn| burn.arrive),
        }
    }

    /// The burns of the flight into orbit it is on, if it is on one.
    pub fn burns(&self) -> &[Burn] {
        match self.route.as_ref().map(|route| &route.phase) {
            Some(Phase::Orbit { burns, .. }) => burns,
            _ => &[],
        }
    }

    /// Whether one of its burns into orbit runs during tick `now`.
    pub fn burn_due(&self, now: Tick) -> bool {
        self.burns()
            .iter()
            .any(|b| b.start <= now && now < b.arrive)
    }

    /// The first tick from `now` on at which one of its burns into orbit starts.
    pub fn next_burn(&self, now: Tick) -> Option<Tick> {
        self.burns()
            .iter()
            .map(|b| b.start)
            .find(|&start| start >= now)
    }

    /// Whether nothing guides it during tick `now`: it has no route, or is between
    /// burns into orbit. It may then coast.
    pub fn is_unguided(&self, now: Tick) -> bool {
        match self.route.as_ref().map(|route| &route.phase) {
            None => true,
            Some(Phase::Orbit { .. }) => !self.burn_due(now),
            // Away from the ground, it waits for a clear way on rails.
            Some(Phase::Docked { .. }) => self.landed_at().is_none(),
            Some(_) => false,
        }
    }

    /// Where it is relative to the body whose pull counts. Something on the ground turns
    /// with it.
    pub fn state(&self, bodies: &Bodies, tick: Tick) -> (BodyId, State) {
        match &self.motion {
            Motion::Landed { place, .. } => {
                (place.body, bodies.place_state(*place, tick, place.body))
            }
            Motion::Flying { frame, body, .. } => (*frame, body.state()),
            Motion::Coasting { frame, conic, .. } => (*frame, conic.at(tick)),
            Motion::Docking {
                place, axes, rigid, ..
            } => (place.body, dock::state(bodies, *place, *axes, rigid, tick)),
        }
    }

    /// Its position in the still frame, and its attitude along the axes of that frame.
    /// The ship has to have been run up to `tick`.
    pub fn locate(&self, bodies: &Bodies, tick: Tick) -> (Vec3, Quat) {
        let (frame, state) = self.state(bodies, tick);
        let at = bodies.state(frame, tick).pos + state.pos;
        let turn = match &self.motion {
            Motion::Landed { place, turn, .. } => {
                let facing = Quat::around(Vec3::Y, bodies.facing(place.body, tick));
                facing * Quat::from_units(*turn)
            }
            Motion::Flying { attitude, .. } => Quat::from_units(attitude.turn),
            Motion::Coasting { turn, .. } => Quat::from_units(*turn),
            Motion::Docking {
                place, axes, rigid, ..
            } => {
                let facing = Quat::around(Vec3::Y, bodies.facing(place.body, tick));
                facing * Quat::from_units(*axes) * Quat::from_units(rigid.turn)
            }
        };
        (at, turn)
    }

    /// Where it stands, if it does: the place in the fixed frame of a body.
    pub fn landed_at(&self) -> Option<(Place, Option<EntityId>)> {
        match self.motion {
            Motion::Landed { place, pad, .. } => Some((place, pad)),
            _ => None,
        }
    }
}
