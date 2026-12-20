//! Flight plans: a whole flight run once, tick by tick with the same code as ever, from
//! when it starts. The ship at any tick of it is then rebuilt from the nearest checkpoint,
//! and is exactly what running every tick would give.
//!
//! A plan is run on the worker pool (`crate::pool`), a slice at a time, and what it has
//! done so far can be used while it goes on. So starting a flight costs nothing at once,
//! and needing a tick that it hasn't reached yet means waiting for it.
//!
//! A plan isn't part of the world's state. It only holds as long as nothing tells the
//! ship otherwise, and can be made again at any time from the ship as it is.

use super::flight::Report;
use super::{Phase, Ship};
use crate::data::GameData;
use crate::maths_types::real::{Real, Vec3};
use crate::maths_types::rotation::Quat;
use crate::maths_types::time::Tick;
use crate::orbits::bodies::{Bodies, BodyId};
use crate::pool::{self, Job};
use crate::ships::design::ShipData;
use std::sync::{Arc, Condvar, Mutex, MutexGuard};

/// Ticks between checkpoints. Rebuilding a tick takes at most this many.
pub const EVERY: Tick = 256;
/// Ticks between poses kept for drawing.
pub const POSE_EVERY: Tick = 16;
/// Ticks run between letting others see how far it got. A multiple of `POSE_EVERY`.
const PUBLISH_EVERY: Tick = 64;
/// Ticks run before going back in the queue, so that every plan moves on.
const SLICE: Tick = 4096;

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

/// Where a ship is, to draw it: its origin in the still frame, its attitude, and the
/// body whose pull counts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pose {
    pub at: Vec3,
    pub turn: Quat,
    pub frame: BodyId,
}

impl Pose {
    pub fn of(ship: &Ship, bodies: &Bodies, tick: Tick) -> Self {
        let (at, turn) = ship.locate(bodies, tick);
        Self {
            at,
            turn,
            frame: ship.frame(),
        }
    }

    /// `n / d` of the way from this to `other`. Only for drawing: it isn't where the
    /// ship is, but near.
    fn towards(self, other: Self, n: i64, d: i64) -> Self {
        let at = self.at + (other.at - self.at) * Real::from_ratio(n, d);
        let (a, mut b) = (self.turn.to_units(), other.turn.to_units());
        // The shorter way round.
        let dot: i128 = (0..4)
            .map(|i| (i128::from(a[i]) * i128::from(b[i])) >> 62)
            .sum();
        if dot < 0 {
            b = b.map(|c| -c);
        }
        let mix = |i: usize| {
            let sum = i128::from(a[i]) * i128::from(d - n) + i128::from(b[i]) * i128::from(n);
            i64::try_from(sum / i128::from(d)).expect("between two units")
        };
        let turn = Quat::from_units([mix(0), mix(1), mix(2), mix(3)]).normalized();
        Self {
            at,
            turn,
            frame: self.frame,
        }
    }
}

/// What the worker running a plan needs between slices.
#[derive(Debug)]
struct Builder {
    ship: Ship,
    /// The tick the ship is at.
    now: Tick,
    data: Arc<GameData>,
    summary: Summary,
    was_braking: bool,
    longest: Option<(Tick, Tick)>,
}

/// What others can see of a plan as it is made.
#[derive(Debug, Default)]
struct Progress {
    /// Every tick up to here is known.
    reached: Tick,
    /// The ship at `start`, then every [`EVERY`] ticks.
    checkpoints: Vec<Ship>,
    /// Where it is at `start`, then every [`POSE_EVERY`] ticks, and at `end`.
    poses: Vec<Pose>,
    /// Once it is done.
    summary: Option<Summary>,
    /// The ship at `end`, once it is done: what is due then needs it exactly.
    last: Option<Ship>,
    /// Whether running it panicked, which waiting then does too.
    failed: bool,
}

#[derive(Debug)]
pub struct FlightPlan {
    pub start: Tick,
    pub end: Tick,
    /// Ends at `end` only as it has to end somewhere: see [`FlightPlan::start`].
    pub horizon: bool,
    builder: Mutex<Option<Builder>>,
    progress: Mutex<Progress>,
    changed: Condvar,
}

impl FlightPlan {
    /// Starts running a ship from `start` to `end` on the worker pool.
    /// `horizon` says it ends there only because it has to end somewhere, as for a ship
    /// flown by hand, rather than at something due.
    pub fn start(
        ship: &Ship,
        start: Tick,
        end: Tick,
        horizon: bool,
        data: Arc<GameData>,
    ) -> Arc<Self> {
        let pose = Pose::of(ship, data.bodies(), start);
        let plan = Arc::new(Self {
            start,
            end,
            horizon,
            builder: Mutex::new(Some(Builder {
                ship: ship.clone(),
                now: start,
                data,
                summary: Summary::default(),
                was_braking: false,
                longest: longest_leg(ship),
            })),
            progress: Mutex::new(Progress {
                reached: start,
                checkpoints: vec![ship.clone()],
                poses: vec![pose],
                ..Progress::default()
            }),
            changed: Condvar::new(),
        });
        let job: Arc<dyn Job> = plan.clone();
        pool::submit(&job);
        plan
    }

    fn progress(&self) -> MutexGuard<'_, Progress> {
        self.progress.lock().expect("never poisoned")
    }

    /// Every tick up to this one is known.
    pub fn reached(&self) -> Tick {
        self.progress().reached
    }

    pub fn is_done(&self) -> bool {
        self.progress().summary.is_some()
    }

    /// Whether running it panicked. Running the ship itself then panics in the same way,
    /// where it can be seen.
    pub fn has_failed(&self) -> bool {
        self.progress().failed
    }

    /// Waits until the plan has reached `tick`, or its end.
    fn wait_for(&self, tick: Tick) -> MutexGuard<'_, Progress> {
        let tick = tick.min(self.end);
        let mut progress = self.progress();
        while progress.reached < tick {
            assert!(!progress.failed, "making a flight plan failed");
            progress = self.changed.wait(progress).expect("never poisoned");
        }
        progress
    }

    /// The tick of the last checkpoint at or before `tick`: one every [`EVERY`] ticks
    /// from the start, and one at the end.
    pub fn checkpoint_tick(&self, tick: Tick) -> Tick {
        match tick == self.end {
            true => self.end,
            false => self.start + (tick - self.start) / EVERY * EVERY,
        }
    }

    /// The last checkpoint at or before `tick`, if the plan covers it. Waits until the
    /// plan has got that far.
    pub fn checkpoint(&self, tick: Tick) -> Option<(Tick, Ship)> {
        if tick < self.start || tick > self.end {
            return None;
        }
        if tick == self.end {
            let ship = self.wait_for(self.end).last.clone()?;
            return Some((self.end, ship));
        }
        let index = ((tick - self.start) / EVERY) as usize;
        let progress = self.wait_for(self.start + index as Tick * EVERY);
        let ship = progress.checkpoints.get(index)?.clone();
        Some((self.start + index as Tick * EVERY, ship))
    }

    /// The ship at a tick that the plan covers. Waits until the plan has got that far.
    pub fn at(&self, tick: Tick, bodies: &Bodies, data: &ShipData) -> Option<Ship> {
        let (from, mut ship) = self.checkpoint(tick)?;
        ship.run(from, tick, bodies, data);
        Some(ship)
    }

    /// What the whole flight took. Waits until the plan is done.
    pub fn summary(&self) -> Summary {
        self.wait_for(self.end)
            .summary
            .expect("done when it reaches its end")
    }

    /// The same, if the plan is done.
    pub fn summary_if_done(&self) -> Option<Summary> {
        self.progress().summary
    }

    /// Where the ship is at `tick`, to draw it, if the plan has got that far. Between
    /// two poses kept, it is somewhere between them, near where the ship really is.
    pub fn pose(&self, tick: Tick) -> Option<Pose> {
        if tick < self.start || tick > self.end {
            return None;
        }
        let progress = self.progress();
        if tick > progress.reached {
            return None;
        }
        let index = ((tick - self.start) / POSE_EVERY) as usize;
        let before = *progress.poses.get(index)?;
        let from = self.start + index as Tick * POSE_EVERY;
        let to = (from + POSE_EVERY).min(self.end);
        match progress.poses.get(index + 1) {
            Some(&after) if tick > from => {
                Some(before.towards(after, (tick - from) as i64, (to - from) as i64))
            }
            _ => Some(before),
        }
    }
}

impl Job for FlightPlan {
    fn priority(&self) -> Tick {
        self.reached()
    }

    fn work(&self) -> bool {
        let mut builder = self.builder.lock().expect("never poisoned");
        let Some(b) = builder.as_mut() else {
            return false;
        };
        let data = Arc::clone(&b.data);
        let (bodies, parts) = (data.bodies(), data.ships().expect("ships fly"));
        let until = (b.now + SLICE).min(self.end);
        let (mut checkpoints, mut poses) = (Vec::new(), Vec::new());
        while b.now < until {
            let now = b.now;
            // As `Ship::run` does it, for a plan that coasts or lands.
            let report = match b.ship.runs_at(now) {
                true => b.ship.advance(now, bodies, parts),
                false => Report::default(),
            };
            if report.used > 0 {
                b.summary.burn += 1;
            }
            b.summary.delta_v += report.thrust;
            b.summary.used += report.used;
            b.summary.peak = b.summary.peak.max(report.thrust);
            if b.longest
                .is_some_and(|(from, to)| (from..to).contains(&now))
            {
                b.summary.cruise = b.summary.cruise.max(report.guided);
                if report.braking
                    && !b.was_braking
                    && b.summary.flip.is_none()
                    && now > from_of(b.longest)
                {
                    b.summary.flip = Some(now);
                }
                b.was_braking = report.braking;
            }
            b.now += 1;
            let ran = b.now - self.start;
            if ran.is_multiple_of(EVERY) {
                checkpoints.push(b.ship.clone());
            }
            if ran.is_multiple_of(POSE_EVERY) || b.now == self.end {
                poses.push(Pose::of(&b.ship, bodies, b.now));
            }
            if ran.is_multiple_of(PUBLISH_EVERY) || b.now == until {
                let mut progress = self.progress();
                progress.reached = b.now;
                progress.checkpoints.append(&mut checkpoints);
                progress.poses.append(&mut poses);
                if b.now == self.end {
                    progress.summary = Some(b.summary);
                    progress.last = Some(b.ship.clone());
                }
                self.changed.notify_all();
            }
        }
        if b.now == self.end {
            *builder = None;
            return false;
        }
        true
    }

    fn fail(&self) {
        self.progress().failed = true;
        self.changed.notify_all();
    }
}

/// The start and end of the longest leg of the flight a ship is on.
fn longest_leg(ship: &Ship) -> Option<(Tick, Tick)> {
    let Phase::Flying { legs, .. } = &ship.route.as_ref()?.phase else {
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
