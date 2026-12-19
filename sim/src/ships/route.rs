//! Planning flights between pads: their legs, how long each takes, and when the way is
//! clear to leave.
//!
//! A flight from the ground goes straight up to a *gate* high above the pad, across to
//! the gate above the next pad, and down to a point just above that pad, where it docks.
//! Each leg is timed so that the guidance, flown as planned, never asks for more than the
//! route's cruise acceleration besides holding up against gravity. Gates and pads turn
//! with their bodies, and the guidance aims at where they will be.
//!
//! The way across has to miss every body. That depends on where things are when the ship
//! leaves, so a ship waits on its pad until a departure is clear, which is found in
//! advance like a watch.

use super::Leg;
use super::design::{DriveMode, ShipData, Specs};
use super::flight::guidance;
use crate::maths_types::real::{Real, Vec3};
use crate::maths_types::time::{TICKS_PER_SECOND, Tick};
use crate::orbits::bodies::{Bodies, BodyId, Place};
use crate::orbits::orbit::{State, gravity};
use crate::orbits::solve::next_change;
use crate::world::layout::Pad;

/// How close a ship has to be to the point above its pad, and how fast relative to it, to
/// dock there when its flight ends. In mm, and mm per tick.
pub const CAPTURE_DISTANCE: i64 = 200_000;
pub const CAPTURE_SPEED: i64 = 20_000 / TICKS_PER_SECOND as i64;

/// Flights end this far above the pad, in mm.
pub const APPROACH: i64 = 20_000;

/// How often to look for a clear departure, and for how long at most.
const LOOK_EVERY: Tick = 2 * 60 * TICKS_PER_SECOND;
const LOOK_FOR: Tick = 2 * 24 * 60 * 60 * TICKS_PER_SECOND;

/// Points along a leg at which to check that it misses every body.
const SAMPLES: i64 = 32;

/// Where a flight starts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Start {
    /// On the ground, or anything else that turns with a body.
    At(Place),
    /// Moving, relative to the body whose pull counts.
    Moving { frame: BodyId, state: State },
}

/// A leg as it was planned: where it starts and with what speed, relative to `frame`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Planned {
    pub leg: Leg,
    pub frame: BodyId,
    pub from: State,
    pub start: Tick,
}

/// High above a place, by a fifth of the radius of its body: clear of the ground.
pub fn gate(bodies: &Bodies, place: Place) -> Place {
    let radius = bodies
        .get(place.body)
        .map_or(Real::ZERO, |b| Real::from(b.radius));
    let up = Vec3::from(place.at).unit();
    Place {
        at: (Vec3::from(place.at) + up * (radius / Real::from_int(5))).to_pos(),
        ..place
    }
}

/// Where a flight to a pad ends.
pub fn approach(pad: &Pad) -> Place {
    let above = pad.up * Real::from_int(APPROACH);
    Place {
        at: (Vec3::from(pad.place.at) + above).to_pos(),
        ..pad.place
    }
}

/// The acceleration that the guidance asks for at the start and at the end of a leg
/// flown as planned: the most it ever does, as it changes evenly in between.
fn peak(from: State, to: State, ticks: Tick) -> Real {
    let start = guidance(from, to, ticks);
    let t = Real::from_int(ticks as i64);
    let miss = to.pos - (from.pos + from.vel * t);
    let slip = to.vel - from.vel;
    let end = slip * (Real::from_int(4) / t) - miss * (Real::from_int(6) / t.squared());
    start.length().max(end.length())
}

/// The fewest ticks, from `from` at `start`, to be at `to` on its arrival without ever
/// asking for more than `cruise`. Found by halving, so the same everywhere.
pub fn leg_ticks(
    bodies: &Bodies,
    frame: BodyId,
    from: State,
    start: Tick,
    to: Place,
    cruise: Real,
) -> Tick {
    let fits = |ticks: Tick| {
        let target = bodies.place_state(to, start + ticks, frame);
        peak(from, target, ticks) <= cruise
    };
    let mut high = TICKS_PER_SECOND;
    while !fits(high) && high < 1 << 32 {
        high *= 2;
    }
    let mut low = high / 2;
    while high - low > 1 {
        let middle = low + (high - low) / 2;
        if fits(middle) {
            high = middle;
        } else {
            low = middle;
        }
    }
    high
}

/// The legs of a flight to a pad.
pub fn legs(bodies: &Bodies, start: Start, depart: Tick, pad: &Pad, cruise: Real) -> Vec<Planned> {
    let mut targets = Vec::new();
    let (mut frame, mut from) = match start {
        Start::At(place) => {
            targets.push(gate(bodies, place));
            (place.body, bodies.place_state(place, depart, place.body))
        }
        Start::Moving { frame, state } => (frame, state),
    };
    targets.push(gate(bodies, pad.place));
    targets.push(approach(pad));
    let mut planned = Vec::new();
    let mut tick = depart;
    for to in targets {
        let ticks = leg_ticks(bodies, frame, from, tick, to, cruise);
        let leg = Leg {
            to,
            arrive: tick + ticks,
        };
        planned.push(Planned {
            leg,
            frame,
            from,
            start: tick,
        });
        tick = leg.arrive;
        frame = to.body;
        from = bodies.place_state(to, tick, frame);
    }
    planned
}

/// Where a leg flown as planned is, some ticks after it started.
fn along(planned: &Planned, bodies: &Bodies, ticks: Tick) -> State {
    let Planned {
        leg,
        frame,
        from,
        start,
    } = *planned;
    let to = bodies.place_state(leg.to, leg.arrive, frame);
    let total = leg.arrive - start;
    let t = Real::from_int(total as i64);
    let first = guidance(from, to, total);
    let miss = to.pos - (from.pos + from.vel * t);
    let slip = to.vel - from.vel;
    let last = slip * (Real::from_int(4) / t) - miss * (Real::from_int(6) / t.squared());
    let jerk = (last - first) * (Real::ONE / t);
    let s = Real::from_int(ticks as i64);
    let pos = from.pos
        + from.vel * s
        + first * (s.squared() * Real::HALF)
        + jerk * (s.squared() * s / Real::from_int(6));
    let vel = from.vel + first * s + jerk * (s.squared() * Real::HALF);
    State { pos, vel }
}

/// Whether the legs that go from gate to gate keep clear of every body near them. Those
/// that start or end on the ground go straight up or down.
pub fn is_clear(bodies: &Bodies, start: Start, planned: &[Planned]) -> bool {
    let from_ground = matches!(start, Start::At(_));
    let middle = planned.iter().enumerate().filter(|&(i, _)| {
        let is_first = i == 0 && from_ground;
        !is_first && i + 1 < planned.len()
    });
    middle.into_iter().all(|(_, planned)| {
        let frame = planned.frame;
        let parent = bodies.get(frame).and_then(|b| b.orbit).map(|(id, _)| id);
        let near: Vec<BodyId> = [frame]
            .into_iter()
            .chain(parent)
            .chain(bodies.moons_of(frame).map(|(id, _)| id))
            .collect();
        let total = planned.leg.arrive - planned.start;
        (1..SAMPLES).all(|k| {
            let ticks = total * k as u64 / SAMPLES as u64;
            let at = along(planned, bodies, ticks).pos;
            let tick = planned.start + ticks;
            near.iter().all(|&id| {
                let centre = bodies.state(id, tick).pos - bodies.state(frame, tick).pos;
                let radius = Real::from(bodies.get(id).expect("listed").radius);
                (at - centre).length() >= radius * Real::from_ratio(21, 20)
            })
        })
    })
}

/// The first tick from `earliest` on at which a flight from `place` to `pad` is clear.
/// If there is none for a long time, the end of that time, to look again then.
pub fn departure(bodies: &Bodies, place: Place, earliest: Tick, pad: &Pad, cruise: Real) -> Tick {
    let clear = |tick| {
        let start = Start::At(place);
        is_clear(bodies, start, &legs(bodies, start, tick, pad, cruise))
    };
    if clear(earliest) {
        return earliest;
    }
    let until = earliest.saturating_add(LOOK_FOR);
    next_change(earliest, until, LOOK_EVERY, clear).unwrap_or(until)
}

/// What a flight is expected to take, worked out from its legs flown as planned and
/// the rocket equation. The flight plan has the true figures once it has started.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Estimate {
    /// From leaving to docking.
    pub ticks: Tick,
    /// When the longest leg turns from speeding up to slowing down.
    pub flip: Tick,
    /// mm per tick, including what holds it up against gravity.
    pub delta_v: Real,
    /// mg.
    pub propellant: Real,
}

/// Points per leg at which the acceleration is added up.
const ESTIMATE_STEPS: i64 = 64;

pub fn estimate(
    bodies: &Bodies,
    planned: &[Planned],
    specs: &Specs,
    mode: DriveMode,
    propellant: u64,
    cargo: u64,
    data: &ShipData,
) -> Option<Estimate> {
    let first = planned.first()?;
    let last = planned.last()?;
    let mut delta_v = Real::ZERO;
    let longest = planned.iter().max_by_key(|p| p.leg.arrive - p.start)?;
    for leg in planned {
        let mu = bodies.get(leg.frame)?.mu;
        let to = bodies.place_state(leg.leg.to, leg.leg.arrive, leg.frame);
        let total = leg.leg.arrive - leg.start;
        let step = Real::from_ratio(total as i64, ESTIMATE_STEPS);
        for k in 0..ESTIMATE_STEPS {
            let ticks = total * k as u64 / ESTIMATE_STEPS as u64;
            let state = along(leg, bodies, ticks);
            let push = guidance(state, to, (total - ticks).max(1)) - gravity(mu, state.pos);
            delta_v += push.length() * step;
        }
    }
    Some(Estimate {
        ticks: last.leg.arrive - first.start,
        flip: longest.start + (longest.leg.arrive - longest.start) / 2,
        delta_v,
        propellant: specs.propellant_for(mode, delta_v, propellant, cargo, data),
    })
}
