//! Where ships will be: their ways ahead, to draw them, and close approaches between a
//! ship's way and bodies and other ships. Only for showing players: nothing here
//! decides a result, and it may be a little off where it comes from drawing poses.
//!
//! The ways come from [`World::ship_ahead`](crate::World::ship_ahead), which reads
//! flight plans as far as they have been run, then orbits and places. This file only
//! compares them, sample by sample, so it costs what is asked for: the samples of one
//! ship times the bodies and ships near it.

use super::ShipId;
use crate::maths_types::real::{Real, Vec3};
use crate::maths_types::time::Tick;
use crate::orbits::bodies::{Bodies, BodyId};
use crate::orbits::orbit::Conic;
use crate::orbits::patched::{is_underground, next_crossing, switch};

/// What a ship's way comes close to.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Near {
    Body(BodyId),
    Ship(ShipId),
}

/// The closest a ship's way comes to something, in the span looked at.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Approach {
    pub with: Near,
    pub tick: Tick,
    /// For a body, above its surface; for a ship, between their origins. In mm.
    pub distance: Real,
    /// Where the ship is then, relative to the body whose pull counts, and that body.
    pub frame: BodyId,
    pub at: Vec3,
}

/// Where a ship's way goes from one sphere of influence into another.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Crossing {
    pub tick: Tick,
    pub from: BodyId,
    pub to: BodyId,
    /// Where, relative to `to`.
    pub at: Vec3,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Intercepts {
    /// Up to when the ship's way is known and was looked at.
    pub until: Tick,
    /// Ordered by tick.
    pub crossings: Vec<Crossing>,
    /// Bodies first, by ID, then the nearest ships, nearest first.
    pub approaches: Vec<Approach>,
}

/// A stretch of a way ahead coasted on a conic, from one tick to another.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Leg {
    pub frame: BodyId,
    pub conic: Conic,
    pub from: Tick,
    pub to: Tick,
}

/// Where a way made of legs is at a tick: the last leg that holds it.
pub fn on_legs(legs: &[Leg], tick: Tick) -> Option<(BodyId, Vec3)> {
    let leg = legs.iter().rev().find(|l| l.from <= tick && tick <= l.to)?;
    Some((leg.frame, leg.conic.at(tick).pos))
}

/// Adds the legs of coasting on `conic` around `frame` from `from` up to `until`, from
/// one sphere of influence into the next, up to the ground if it gets there.
pub fn coast(
    bodies: &Bodies,
    (mut frame, mut conic): (BodyId, Conic),
    mut from: Tick,
    until: Tick,
    legs: &mut Vec<Leg>,
) {
    // More spheres than this in one look ahead would be a way that goes round in them.
    for _ in 0..8 {
        let Some(tick) = next_crossing(bodies, frame, &conic, from + 1, until) else {
            legs.push(Leg {
                frame,
                conic,
                from,
                to: until,
            });
            return;
        };
        legs.push(Leg {
            frame,
            conic,
            from,
            to: tick,
        });
        let state = conic.at(tick);
        if is_underground(bodies, frame, &state, tick) {
            return;
        }
        let Some((next, state)) = switch(bodies, frame, state, tick) else {
            return;
        };
        let Some(next_conic) = bodies
            .get(next)
            .and_then(|b| Conic::from_state(b.mu, state, tick))
        else {
            return;
        };
        (frame, conic, from) = (next, next_conic, tick);
    }
}

/// Samples of a way over a span.
pub const SAMPLES: u64 = 256;
/// Each closest sample is looked at again this finely on either side.
const REFINE: u64 = 16;
/// The most ships reported.
const SHIPS: usize = 8;
/// Ships further than this at their closest aren't reported, in mm.
const SHIP_RANGE: i64 = 1_000_000_000;

/// Finds close approaches and crossings along a ship's way. `ahead(ship, tick)` is
/// where a ship is expected to be at a tick, relative to a body; `others` are the ships
/// to compare with; `near` the bodies.
pub fn intercepts(
    bodies: &Bodies,
    ship: ShipId,
    from: Tick,
    until: Tick,
    near: &[BodyId],
    others: &[ShipId],
    ahead: &impl Fn(ShipId, Tick) -> Option<(BodyId, Vec3)>,
) -> Intercepts {
    let span = until.saturating_sub(from);
    let ticks: Vec<Tick> = (0..=SAMPLES).map(|k| from + span * k / SAMPLES).collect();
    let absolute = |bodies: &Bodies, (frame, at): (BodyId, Vec3), tick: Tick| {
        bodies.state(frame, tick).pos + at
    };
    let own: Vec<Option<(BodyId, Vec3)>> = ticks.iter().map(|&t| ahead(ship, t)).collect();
    let known = own.iter().take_while(|p| p.is_some()).count();
    let mut found = Intercepts {
        until: match known {
            0 => from,
            n => ticks[n - 1],
        },
        ..Intercepts::default()
    };
    if known < 2 {
        return found;
    }
    let own: Vec<(BodyId, Vec3)> = own.into_iter().flatten().take(known).collect();
    let ticks = &ticks[..known];

    // Crossings, narrowed down by halving.
    for k in 1..known {
        let (before, after) = (own[k - 1].0, own[k].0);
        if before == after {
            continue;
        }
        let (mut low, mut high) = (ticks[k - 1], ticks[k]);
        let mut last = own[k];
        while high - low > 1 {
            let middle = low + (high - low) / 2;
            match ahead(ship, middle) {
                Some(seen) if seen.0 == before => low = middle,
                Some(seen) => {
                    high = middle;
                    last = seen;
                }
                None => break,
            }
        }
        found.crossings.push(Crossing {
            tick: high,
            from: before,
            to: last.0,
            at: last.1,
        });
    }

    // The closest sample, then a finer look on either side of it.
    let closest =
        |found: &mut Vec<Approach>, with: Near, distance: &dyn Fn(Tick, Vec3) -> Option<Real>| {
            let mut best: Option<(usize, Real)> = None;
            for k in 0..known {
                let here = absolute(bodies, own[k], ticks[k]);
                if let Some(d) = distance(ticks[k], here)
                    && best.is_none_or(|(_, b)| d < b)
                {
                    best = Some((k, d));
                }
            }
            let (k, mut least) = best?;
            let (mut tick, mut at) = (ticks[k], own[k]);
            let (low, high) = (ticks[k.saturating_sub(1)], ticks[(k + 1).min(known - 1)]);
            for j in 0..=2 * REFINE {
                let t = low + (high - low) * j / (2 * REFINE);
                let Some(seen) = ahead(ship, t) else {
                    continue;
                };
                if let Some(d) = distance(t, absolute(bodies, seen, t))
                    && d < least
                {
                    (least, tick, at) = (d, t, seen);
                }
            }
            found.push(Approach {
                with,
                tick,
                distance: least,
                frame: at.0,
                at: at.1,
            });
            Some(())
        };
    for &body in near {
        let Some(radius) = bodies.get(body).map(|b| Real::from(b.radius)) else {
            continue;
        };
        let distance =
            |t: Tick, here: Vec3| Some((here - bodies.state(body, t).pos).length() - radius);
        closest(&mut found.approaches, Near::Body(body), &distance);
    }
    let mut ships = Vec::new();
    for &other in others.iter().filter(|&&other| other != ship) {
        let distance = |t: Tick, here: Vec3| {
            let seen = ahead(other, t)?;
            Some((here - absolute(bodies, seen, t)).length())
        };
        closest(&mut ships, Near::Ship(other), &distance);
    }
    ships.retain(|a| a.distance <= Real::from_int(SHIP_RANGE));
    ships.sort_by_key(|a| (a.distance, a.with));
    ships.truncate(SHIPS);
    found.approaches.extend(ships);
    found
}
