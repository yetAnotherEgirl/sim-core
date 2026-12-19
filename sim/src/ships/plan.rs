//! Flight plans: a whole flight run once, tick by tick with the same code as ever, when
//! it starts. The ship at any tick of it is then rebuilt from the nearest checkpoint, and
//! is exactly what running every tick would give.
//!
//! A plan isn't part of the world's state. It only holds as long as nothing tells the
//! ship otherwise, and can be made again at any time from the ship as it is.

use super::Ship;
use super::design::ShipData;
use crate::maths_types::real::Real;
use crate::maths_types::time::Tick;
use crate::orbits::bodies::Bodies;

/// Ticks between checkpoints. Rebuilding a tick takes at most this many.
pub const EVERY: Tick = 256;

/// What a flight took, added up from every tick of it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Summary {
    /// Ticks with the drive on.
    pub burn: Tick,
    /// From the push of the drive, in mm per tick.
    pub delta_v: Real,
    /// mg.
    pub used: u64,
    /// When the guidance first started slowing it down towards the end of a leg, after
    /// speeding it up: where it turns round, on the way across.
    pub flip: Option<Tick>,
    /// The hardest push of the drive, in mm per tick².
    pub peak: Real,
    /// The most that the guidance asked for on the longest leg, besides holding up
    /// against gravity, in mm per tick².
    pub cruise: Real,
}

#[derive(Clone, Debug)]
pub struct FlightPlan {
    pub start: Tick,
    pub end: Tick,
    /// The ship at `start`, then every [`EVERY`] ticks.
    checkpoints: Vec<Ship>,
    pub summary: Summary,
}

impl FlightPlan {
    /// Runs a ship from `start` to `end`.
    pub fn new(ship: &Ship, start: Tick, end: Tick, bodies: &Bodies, data: &ShipData) -> Self {
        let longest = longest_leg(ship);
        let mut ship = ship.clone();
        let mut checkpoints = vec![ship.clone()];
        let mut summary = Summary::default();
        let mut was_braking = false;
        for now in start..end {
            let report = ship.advance(now, bodies, data);
            if report.used > 0 {
                summary.burn += 1;
            }
            summary.delta_v += report.thrust;
            summary.used += report.used;
            summary.peak = summary.peak.max(report.thrust);
            if longest.is_some_and(|(from, to)| (from..to).contains(&now)) {
                summary.cruise = summary.cruise.max(report.guided);
                if report.braking
                    && !was_braking
                    && summary.flip.is_none()
                    && now > from_of(longest)
                {
                    summary.flip = Some(now);
                }
                was_braking = report.braking;
            }
            if (now + 1 - start).is_multiple_of(EVERY) {
                checkpoints.push(ship.clone());
            }
        }
        Self {
            start,
            end,
            checkpoints,
            summary,
        }
    }

    /// The last checkpoint at or before `tick`, if the plan covers it.
    pub fn checkpoint(&self, tick: Tick) -> Option<(Tick, &Ship)> {
        if tick < self.start || tick > self.end {
            return None;
        }
        let index = ((tick - self.start) / EVERY) as usize;
        let ship = self.checkpoints.get(index)?;
        Some((self.start + index as Tick * EVERY, ship))
    }

    /// The ship at a tick that the plan covers.
    pub fn at(&self, tick: Tick, bodies: &Bodies, data: &ShipData) -> Option<Ship> {
        let (from, ship) = self.checkpoint(tick)?;
        let mut ship = ship.clone();
        ship.run(from, tick, bodies, data);
        Some(ship)
    }
}

/// The start and end of the longest leg of the flight a ship is on.
fn longest_leg(ship: &Ship) -> Option<(Tick, Tick)> {
    let super::Phase::Flying { legs, .. } = &ship.route.as_ref()?.phase else {
        return None;
    };
    let starts = std::iter::once(0).chain(legs.iter().map(|leg| leg.arrive));
    starts
        .zip(legs.iter().map(|leg| leg.arrive))
        .skip(1)
        .max_by_key(|(from, to)| to - from)
}

fn from_of(span: Option<(Tick, Tick)>) -> Tick {
    span.map_or(0, |(from, _)| from)
}
