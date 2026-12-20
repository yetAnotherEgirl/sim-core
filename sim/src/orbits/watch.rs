//! Watches: scheduled reactions to things that follow from orbits alone.
//!
//! When one is made, the tick at which it will change is solved in advance, and
//! nothing happens until then.

use crate::maths_types::fx::Mm;
use crate::maths_types::real::Real;
use crate::maths_types::time::{TICKS_PER_SECOND, Tick};
use crate::orbits::bodies::{Bodies, BodyId, Place};
use crate::orbits::solve::next_change;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct WatchId(pub u32);

/// Something that is either so or not so at any tick.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Watch {
    /// No body is in the way between two places. From the ground, to the centre of
    /// another body: that it is above the horizon.
    InSight {
        from: Place,
        to: Place,
    },
    InRange {
        from: Place,
        to: Place,
        within: Mm,
    },
    /// Now is the time to leave on the cheapest way to another body. Holds for
    /// [`WINDOW`] ticks.
    LaunchWindow {
        from: BodyId,
        to: BodyId,
    },
}

/// How long a launch window is open.
pub const WINDOW: Tick = 60 * TICKS_PER_SECOND;

/// Looks per shortest period of anything involved, and how many to take at once.
const LOOKS: Tick = 64;
const MOST_LOOKS: Tick = 1024;

/// A watch and when it needs attention.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Watched {
    pub watch: Watch,
    pub holds: bool,
    /// The tick at which it changes, or if nothing was found to change until then,
    /// from which to look further. `None` if it never does.
    pub next: Option<Tick>,
}

impl Watch {
    /// Whether everything in it exists.
    pub fn is_valid(&self, bodies: &Bodies) -> bool {
        match self {
            Self::InSight { from, to } | Self::InRange { from, to, .. } => {
                let limit = Mm(1 << 56);
                [from, to].iter().all(|place| {
                    let at = place.at;
                    bodies.get(place.body).is_some()
                        && [at.x, at.y, at.z].iter().all(|c| -limit < *c && *c < limit)
                })
            }
            Self::LaunchWindow { from, to } => bodies.next_transfer(*from, *to, 0).is_some(),
        }
    }

    pub fn holds(&self, bodies: &Bodies, tick: Tick) -> bool {
        match *self {
            Self::InSight { from, to } => bodies.in_sight(from, to, tick),
            Self::InRange { from, to, within } => {
                bodies.distance(from, to, tick) <= Real::from(within)
            }
            Self::LaunchWindow { from, to } => {
                let window = bodies.next_transfer(from, to, tick.saturating_sub(WINDOW));
                window.is_some_and(|window| window.depart <= tick)
            }
        }
    }

    /// Starts watching at `now`.
    pub fn start(self, bodies: &Bodies, now: Tick) -> Watched {
        let mut watched = Watched {
            holds: self.holds(bodies, now),
            watch: self,
            next: None,
        };
        watched.next = watched.solve(bodies, now);
        watched
    }

    fn step(&self, bodies: &Bodies) -> Option<Tick> {
        let [a, b] = match self {
            Self::InSight { from, to } | Self::InRange { from, to, .. } => [from.body, to.body],
            Self::LaunchWindow { from, to } => [*from, *to],
        };
        let shortest = bodies.shortest_period(a).min(bodies.shortest_period(b));
        // With nothing moving, nothing will ever change.
        (shortest < Tick::MAX).then(|| (shortest / LOOKS).max(1))
    }
}

impl Watched {
    /// Handles the tick `next`. Returns whether the answer changed.
    pub fn pass(&mut self, bodies: &Bodies) -> bool {
        let Some(now) = self.next else { return false };
        let holds = self.watch.holds(bodies, now);
        let changed = holds != self.holds;
        self.holds = holds;
        self.next = self.solve(bodies, now);
        changed
    }

    fn solve(&self, bodies: &Bodies, now: Tick) -> Option<Tick> {
        if let Watch::LaunchWindow { from, to } = self.watch {
            // Windows are short compared with the time between them, so looking every
            // so often could miss one. But their start can be worked out.
            let after = now.saturating_sub(if self.holds { WINDOW } else { 0 });
            let depart = bodies.next_transfer(from, to, after)?.depart;
            let next = if self.holds { depart + WINDOW } else { depart };
            return Some(next.max(now + 1));
        }
        let step = self.watch.step(bodies)?;
        let until = now.checked_add(step.checked_mul(MOST_LOOKS)?)?;
        let holds = |tick| self.watch.holds(bodies, tick);
        Some(next_change(now, until, step, holds).unwrap_or(until))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::data::GameData;
    use crate::maths_types::real::Pos;

    /// Every tick of the answer would take too long, so a regular sample, and every
    /// tick around each change.
    #[track_caller]
    fn check(watch: Watch, bodies: &Bodies, until: Tick) -> Vec<(Tick, bool)> {
        assert!(watch.is_valid(bodies));
        let mut watched = watch.clone().start(bodies, 0);
        let mut changes = Vec::new();
        while let Some(next) = watched.next.filter(|&next| next < until) {
            let from = changes.last().map_or(0, |change: &(Tick, bool)| change.0);
            for tick in (from..next)
                .step_by(997)
                .chain(next.saturating_sub(5)..next)
            {
                let tick = tick.max(from);
                assert_eq!(
                    watch.holds(bodies, tick),
                    watched.holds,
                    "{watch:?} at {tick}"
                );
            }
            if watched.pass(bodies) {
                changes.push((next, watched.holds));
            }
        }
        changes
    }

    #[test]
    fn changes_are_found_on_the_tick() {
        let data = GameData::built_in();
        let bodies = data.bodies();
        let [star, planet, moon] =
            ["fornax", "solum", "pulvaris"].map(|name| bodies.find(name).unwrap());
        let centre = |body| Place {
            body,
            at: Pos::default(),
        };
        let base = Place {
            body: planet,
            at: Pos::new(640_000_000, 0, 0),
        };
        const DAY: Tick = 432_000;

        // Day and night. The sun moves back 1/8 of a turn per day, as a year has 8.
        let days = check(
            Watch::InSight {
                from: base,
                to: centre(star),
            },
            bodies,
            10 * DAY,
        );
        // Inner planets passing in front of fornax may hide its centre for a moment.
        assert!((16..=21).contains(&days.len()), "{days:?}");
        assert!(days.windows(2).all(|pair| pair[0].1 != pair[1].1));
        // The moon goes round faster than the sun does, so it rises less often.
        let moons = check(
            Watch::InSight {
                from: base,
                to: centre(moon),
            },
            bodies,
            10 * DAY,
        );
        assert!((8..=10).contains(&moons.len()), "{moons:?}");

        let within = Mm(2_300_000_000);
        let near = Watch::InRange {
            from: base,
            to: centre(moon),
            within,
        };
        assert!(check(near, bodies, 10 * DAY).len() >= 8);
        // Out of reach for good.
        let never = Watch::InRange {
            from: base,
            to: centre(moon),
            within: Mm(1),
        };
        assert_eq!(check(never, bodies, 10 * DAY), []);

        let windows = check(
            Watch::LaunchWindow {
                from: planet,
                to: moon,
            },
            bodies,
            DAY,
        );
        assert!(windows.len() >= 6, "{windows:?}");
        for pair in windows.windows(2).filter(|pair| pair[0].1) {
            assert_eq!(pair[1].0 - pair[0].0, WINDOW);
        }
        let nowhere = Watch::LaunchWindow {
            from: star,
            to: moon,
        };
        assert!(!nowhere.is_valid(bodies));
    }
}
