//! One tick of a ship's motion.
//!
//! A flying ship is moved with velocity Verlet, pulled by the body whose sphere of
//! influence it is in and pushed by its drive along its +y axis. It turns with a limited
//! angular acceleration, from the torque of its gyroscopes over its moment of inertia,
//! up to a fastest rate; the drive pushes only as much as the way it faces allows.
//!
//! On a route it is guided to the end of each leg with the minimum-energy law: from what
//! is still missing in position and speed with `t` ticks to go, accelerate by
//! 6 (miss in position) ÷ t² - 2 (miss in speed) ÷ t, and also hold up against gravity.
//! Flown open-loop that acceleration changes evenly from start to end, and closed-loop
//! it corrects for whatever the drive could not do.
//!
//! With the drive off and not turning, a ship coasts on a [`Conic`], which needs no work
//! until it crosses into another sphere of influence or reaches the ground.

use super::design::ShipData;
use super::spin::radians;
use super::{Aim, Attitude, Motion, Phase, Ship};
use crate::maths_types::fx::Mm;
use crate::maths_types::real::{Real, Vec3};
use crate::maths_types::rotation::Quat;
use crate::maths_types::time::{TICKS_PER_SECOND, Tick};
use crate::orbits::bodies::{Bodies, BodyId, Place};
use crate::orbits::orbit::{Conic, FreeBody, State, gravity};
use crate::orbits::patched::{ground_height, is_underground, next_crossing, switch};

/// Units of a stored rate of turning: 2^-50 radians per tick.
const SPIN_BITS: i32 = 50;

/// How far ahead to look for where a coasting ship crosses, at once.
const LOOK_AHEAD: Tick = 24 * 60 * 60 * TICKS_PER_SECOND;

impl Attitude {
    pub fn new(turn: Quat, spin: Vec3) -> Self {
        let spin = [spin.x, spin.y, spin.z].map(|c| c.to_scaled(SPIN_BITS) as i64);
        Self {
            turn: turn.to_units(),
            spin,
        }
    }

    pub fn quat(&self) -> Quat {
        Quat::from_units(self.turn)
    }

    pub fn spin(&self) -> Vec3 {
        let [x, y, z] = self.spin.map(|c| Real::scaled(c.into(), -SPIN_BITS));
        Vec3::new(x, y, z)
    }
}

/// What one tick of flight did, for flight plans to add up.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Report {
    /// The push of the drive, in mm per tick².
    pub thrust: Real,
    /// Propellant used, in mg.
    pub used: u64,
    /// Whether the guidance was slowing it down towards where the leg ends.
    pub braking: bool,
    /// The acceleration that the guidance asked for, besides holding up against gravity.
    pub guided: Real,
}

/// mm per tick² from mm/s².
pub fn per_tick_squared(mm_per_second_squared: i64) -> Real {
    let ticks = TICKS_PER_SECOND as i64;
    Real::from_ratio(mm_per_second_squared, ticks * ticks)
}

/// The acceleration that takes something from `from` to `to` in `ticks`, with what it
/// still misses then, as the minimum-energy law asks for it now.
pub fn guidance(from: State, to: State, ticks: Tick) -> Vec3 {
    let t = Real::from_int(ticks as i64);
    let miss = to.pos - (from.pos + from.vel * t);
    let slip = to.vel - from.vel;
    miss * (Real::from_int(6) / t.squared()) - slip * (Real::TWO / t)
}

impl Ship {
    /// Runs the motion of tick `now`, as [`World::step`](crate::World::step) does. Docking
    /// and leaving are not done here.
    pub fn advance(&mut self, now: Tick, bodies: &Bodies, data: &ShipData) -> Report {
        let is_steered = self.manual.is_some_and(|m| !m.is_idle()) || self.rings_push(now);
        match &self.motion {
            Motion::Docking { .. } => return self.dock_step(bodies, data),
            Motion::Landed { .. } => {
                if !self.manual.is_some_and(|m| m.throttle > 0) {
                    return Report::default();
                }
                self.lift_off(now, bodies);
            }
            Motion::Coasting { next, .. } => {
                if is_steered || self.burn_due(now) {
                    let (frame, state) = self.state(bodies, now);
                    let turn = self.attitude().quat();
                    self.motion = flying(frame, state, Attitude::new(turn, Vec3::default()));
                } else {
                    if *next == now {
                        self.cross(now, bodies);
                    }
                    return Report::default();
                }
            }
            Motion::Flying { .. } => {}
        }
        self.fly(now, bodies, data)
    }

    /// Runs every tick from `from` up to `to`, but skips over those where nothing can
    /// happen. Returns how many ticks it ran, and how many of them docking.
    pub fn run(&mut self, from: Tick, to: Tick, bodies: &Bodies, data: &ShipData) -> (u64, u64) {
        let mut now = from;
        let (mut ran, mut docking) = (0, 0);
        while now < to {
            let is_steered = self.manual.is_some_and(|m| !m.is_idle()) || self.rings_push(now);
            match self.motion {
                Motion::Landed { .. } if !self.manual.is_some_and(|m| m.throttle > 0) => break,
                Motion::Coasting { next, .. } if !is_steered => {
                    if next >= to {
                        break;
                    }
                    now = next;
                }
                Motion::Docking { .. } => docking += 1,
                _ => {}
            }
            self.advance(now, bodies, data);
            ran += 1;
            now += 1;
        }
        (ran, docking)
    }

    /// Whether [`run`](Self::run) runs it tick by tick from `now` on, rather than leaving
    /// it on rails or on the ground.
    pub fn runs_every_tick(&self, now: Tick) -> bool {
        let is_steered = self.manual.is_some_and(|m| !m.is_idle()) || self.rings_push(now);
        match self.motion {
            Motion::Landed { .. } => self.manual.is_some_and(|m| m.throttle > 0),
            Motion::Coasting { .. } => is_steered || self.burn_due(now),
            Motion::Flying { .. } | Motion::Docking { .. } => true,
        }
    }

    /// Whether [`run`](Self::run) advances it during tick `now`: as
    /// [`runs_every_tick`](Self::runs_every_tick), or a coasting ship at its next event.
    pub fn runs_at(&self, now: Tick) -> bool {
        match self.motion {
            Motion::Coasting { next, .. } if !self.runs_every_tick(now) => next <= now,
            _ => self.runs_every_tick(now),
        }
    }

    /// Which way it faces now, as for [`Attitude::turn`].
    pub(crate) fn attitude_turn(&self) -> [i64; 4] {
        self.attitude().turn
    }

    /// Its attitude now, along the axes of its frame, if it isn't on the ground.
    fn attitude(&self) -> Attitude {
        match self.motion {
            Motion::Flying { attitude, .. } => attitude,
            Motion::Coasting { turn, .. } | Motion::Landed { turn, .. } => {
                Attitude { turn, spin: [0; 3] }
            }
            // Never asked for: docking ships aren't steered.
            Motion::Docking { axes, .. } => Attitude {
                turn: axes,
                spin: [0; 3],
            },
        }
    }

    /// Whether its rings change their rate during tick `now` with a torque that doesn't
    /// cancel out, which turns the ship the other way.
    pub fn rings_push(&self, now: Tick) -> bool {
        !self.ring_torque(now).is_zero()
    }

    /// Σ I Δω of the rings during tick `now`, in kg m² radians per tick.
    fn ring_torque(&self, now: Tick) -> Real {
        let changes = self.spins.iter().map(|spin| spin.change_during(now));
        let inertia = self.specs.ring_inertia.iter();
        let each = changes.zip(inertia).map(|(change, i)| *i * radians(change));
        each.fold(Real::ZERO, |sum, t| sum + t)
    }

    /// From standing on the ground to flying, at the same place and speed.
    pub(crate) fn lift_off(&mut self, now: Tick, bodies: &Bodies) {
        let Motion::Landed { place, turn, .. } = self.motion else {
            return;
        };
        let state = bodies.place_state(place, now, place.body);
        let facing = Quat::around(Vec3::Y, bodies.facing(place.body, now));
        let spin = Vec3::Y * bodies.spin_rate(place.body);
        let attitude = Attitude::new(facing * Quat::from_units(turn), spin);
        self.motion = flying(place.body, state, attitude);
    }

    /// Comes to rest on the ground below where it is.
    fn land(&mut self, frame: BodyId, state: State, turn: Quat, now: Tick, bodies: &Bodies) {
        let radius = bodies.get(frame).expect("its frame").radius;
        let ground = ground_height(bodies, frame, state.pos, now);
        let below = state.pos.unit() * Real::from(Mm(radius.0 + ground.0));
        let back = Quat::around(Vec3::Y, -bodies.facing(frame, now));
        self.motion = Motion::Landed {
            place: Place {
                body: frame,
                at: bodies
                    .seen_from(frame, bodies.state(frame, now).pos + below, now)
                    .to_pos(),
            },
            turn: (back * turn).to_units(),
            pad: None,
        };
    }

    /// Starts coasting from where it is, or goes on flying if that isn't on a conic.
    /// It is looked at again when its next burn into orbit starts, if it has one.
    pub(crate) fn coast(
        &mut self,
        frame: BodyId,
        state: State,
        turn: Quat,
        now: Tick,
        bodies: &Bodies,
    ) {
        let mu = bodies.get(frame).expect("its frame").mu;
        let Some(conic) = Conic::from_state(mu, state, now) else {
            self.motion = flying(frame, state, Attitude::new(turn, Vec3::default()));
            return;
        };
        let until = now.saturating_add(LOOK_AHEAD);
        let until = self.next_burn(now).map_or(until, |start| start.min(until));
        let next = next_crossing(bodies, frame, &conic, now + 1, until).unwrap_or(until);
        self.motion = Motion::Coasting {
            frame,
            conic,
            turn: turn.to_units(),
            next,
        };
    }

    /// What happens at the `next` tick of a coasting ship.
    fn cross(&mut self, now: Tick, bodies: &Bodies) {
        let Motion::Coasting {
            frame, conic, turn, ..
        } = self.motion
        else {
            return;
        };
        let state = conic.at(now);
        let turn = Quat::from_units(turn);
        if is_underground(bodies, frame, &state, now) {
            self.land(frame, state, turn, now, bodies);
            return;
        }
        let (frame, state) = switch(bodies, frame, state, now).unwrap_or((frame, state));
        self.coast(frame, state, turn, now, bodies);
    }

    fn fly(&mut self, now: Tick, bodies: &Bodies, data: &ShipData) -> Report {
        let Motion::Flying {
            frame,
            body,
            attitude,
            ..
        } = self.motion
        else {
            return Report::default();
        };
        let mu = bodies.get(frame).expect("its frame").mu;
        let state = body.state();
        let pull = gravity(mu, state.pos);
        let mass = self.specs.mass(self.propellant, self.cargo, data);
        let drive = self.specs.drive(self.mode, data);
        // mm per tick² at full throttle.
        let most = drive.thrust / mass;
        let (inertia, axial) = self.specs.inertias(self.propellant, self.cargo, data);
        let ticks = Real::from_int(TICKS_PER_SECOND as i64);
        let alpha = self.specs.torque / inertia / ticks.squared();
        let fastest = data.max_turn();

        let turn = attitude.quat();
        let forward = turn.rotate(Vec3::Y);
        // What the rings' motors push them by, they push the hull back by.
        let spin = attitude.spin() - forward * (self.ring_torque(now) / axial);
        let mut report = Report::default();
        // The way to face and how hard to push, or for a hand-flown ship the rate of
        // turning and the throttle.
        let guided = match self.manual {
            Some(_) => None,
            None => self.guide(now, frame, state, bodies),
        };
        let (wanted_spin, throttle) = match (self.manual, guided) {
            (Some(manual), _) => {
                let [x, y, z] = manual.turn.map(|c| Real::from_ratio(c.into(), 1000));
                let own = Vec3::new(x, y, z) * fastest;
                (
                    turn.rotate(own),
                    Throttle::Fixed(Real::from_ratio(manual.throttle.into(), 1000)),
                )
            }
            (None, Some((guided, braking))) => {
                report.braking = braking;
                report.guided = guided.length();
                let wanted = guided - pull;
                let spin = spin_towards(forward, wanted, alpha, fastest);
                (spin, Throttle::Along(wanted))
            }
            (None, None) => (Vec3::default(), Throttle::Fixed(Real::ZERO)),
        };
        // Turns towards the rate it wants, as fast as its gyroscopes can.
        let change = wanted_spin - spin;
        let size = change.length();
        let change = match size > alpha {
            true => change * (alpha / size),
            false => change,
        };
        let spin = spin + change;
        let turn = turn.spun(spin);
        let forward = turn.rotate(Vec3::Y);

        let part = match throttle {
            Throttle::Fixed(part) => part,
            Throttle::Along(wanted) if most.is_zero() => {
                let _ = wanted;
                Real::ZERO
            }
            Throttle::Along(wanted) => (wanted.dot(forward) / most).max(Real::ZERO).min(Real::ONE),
        };
        let flow = drive.flow * part;
        let (part, used) = match flow.to_int() as u64 {
            used if used <= self.propellant => (part, used),
            _ if drive.flow.is_zero() => (Real::ZERO, 0),
            _ => (
                Real::from_int(self.propellant as i64) / drive.flow,
                self.propellant,
            ),
        };
        self.propellant -= used;
        report.used = used;
        report.thrust = most * part;
        let push = forward * report.thrust;

        let mut body = body;
        body.step(push, |pos| gravity(mu, pos));
        let after = now + 1;
        let state = body.state();
        if is_underground(bodies, frame, &state, after) {
            self.land(frame, state, turn, after, bodies);
            return report;
        }
        let (frame, body) = match switch(bodies, frame, state, after) {
            Some((frame, state)) => (frame, FreeBody::new(state)),
            None => (frame, body),
        };
        let is_unguided = self.is_unguided(after);
        let spin = match self.manual.is_none() && is_unguided && spin.length() <= alpha {
            // Comes to rest, so that it can coast.
            true => Vec3::default(),
            false => spin,
        };
        let attitude = Attitude::new(turn, spin);
        // A route waits while a player flies it.
        let is_idle = match self.manual {
            Some(manual) => manual.is_idle(),
            None => is_unguided,
        };
        if is_idle && attitude.spin == [0; 3] && used == 0 && !self.rings_push(after) {
            self.coast(frame, body.state(), attitude.quat(), after, bodies);
        } else {
            let push = [push.x, push.y, push.z].map(|c| c.to_scaled(PUSH_BITS) as i64);
            self.motion = Motion::Flying {
                frame,
                body,
                attitude,
                push,
            };
        }
        report
    }

    /// What a ship on a route asks for: an acceleration besides gravity, and whether
    /// that slows it down towards the end of its leg.
    fn guide(
        &mut self,
        now: Tick,
        frame: BodyId,
        state: State,
        bodies: &Bodies,
    ) -> Option<(Vec3, bool)> {
        let route = self.route.as_mut()?;
        if let Phase::Orbit {
            burns, burn, aim, ..
        } = &mut route.phase
        {
            while usize::from(*burn) + 1 < burns.len() && burns[usize::from(*burn)].arrive <= now {
                *burn += 1;
                *aim = None;
            }
            let Burn {
                start, arrive, to, ..
            } = burns[usize::from(*burn)];
            if now < start || now >= arrive {
                return None;
            }
            let target = match aim {
                Some(aim) if aim.frame == frame => aim.target,
                _ => {
                    let target = to.state(bodies, arrive, frame);
                    *aim = Some(Aim { frame, target });
                    target
                }
            };
            let guided = guidance(state, target, arrive - now);
            let braking = guided.dot(target.pos - state.pos).is_negative();
            return Some((guided, braking));
        }
        let Phase::Flying { legs, leg, aim } = &mut route.phase else {
            return None;
        };
        while usize::from(*leg) + 1 < legs.len() && legs[usize::from(*leg)].arrive <= now {
            *leg += 1;
            *aim = None;
        }
        let Leg { to, arrive } = legs[usize::from(*leg)];
        let target = match aim {
            Some(aim) if aim.frame == frame => aim.target,
            _ => {
                let target = bodies.place_state(to, arrive, frame);
                *aim = Some(Aim { frame, target });
                target
            }
        };
        let left = arrive.saturating_sub(now).max(1);
        let guided = guidance(state, target, left);
        let braking = guided.dot(target.pos - state.pos).is_negative();
        Some((guided, braking))
    }
}

use super::Leg;
use super::insertion::Burn;

enum Throttle {
    Fixed(Real),
    /// As much of this acceleration as the way it faces gives.
    Along(Vec3),
}

pub(crate) fn flying(frame: BodyId, state: State, attitude: Attitude) -> Motion {
    Motion::Flying {
        frame,
        body: FreeBody::new(state),
        attitude,
        push: [0; 3],
    }
}

/// Units of the stored push of a drive: 2^-40 mm per tick².
pub const PUSH_BITS: i32 = 40;

/// The rate of turning that brings the +y axis round to `towards` soonest, slowing down
/// in time to stop there: at most the square root of 2 α θ for what is left of the angle.
fn spin_towards(forward: Vec3, towards: Vec3, alpha: Real, fastest: Real) -> Vec3 {
    let size = towards.length();
    if size < Real::scaled(1, -30) {
        return Vec3::default();
    }
    let towards = towards * (Real::ONE / size);
    let cos = forward.dot(towards);
    // The chord is close to the angle when it is small, which is when it matters.
    let chord = (Real::TWO * (Real::ONE - cos)).max(Real::ZERO).sqrt();
    if chord.is_zero() {
        return Vec3::default();
    }
    let axis = forward.cross(towards);
    let axis = if axis.length() < Real::scaled(1, -30) {
        // Straight behind: any way round will do.
        let across = forward.cross(Vec3::X);
        if across.length() < Real::HALF {
            forward.cross(Vec3::Z).unit()
        } else {
            across.unit()
        }
    } else {
        axis.unit()
    };
    axis * (Real::TWO * alpha * chord).sqrt().min(fastest)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn guidance_ends_where_it_aims() {
        // Open loop, the acceleration changes evenly, and the end is met exactly.
        let from = State {
            pos: Vec3::new(Real::ZERO, Real::ZERO, Real::ZERO),
            vel: Vec3::new(Real::from_int(3), Real::ZERO, Real::ZERO),
        };
        let to = State {
            pos: Vec3::new(Real::from_int(100_000), Real::from_int(-20_000), Real::ZERO),
            vel: Vec3::new(Real::ZERO, Real::ONE, Real::ZERO),
        };
        let ticks = 1000;
        let mut state = from;
        for now in 0..ticks {
            let a = guidance(state, to, ticks - now);
            state.pos = state.pos + state.vel + a * Real::HALF;
            state.vel = state.vel + a;
        }
        assert!(
            (state.pos - to.pos).length() < Real::from_int(1),
            "{state:?}"
        );
        assert!(
            (state.vel - to.vel).length() < Real::scaled(1, -10),
            "{state:?}"
        );
    }

    #[test]
    fn turning_slows_down_in_time() {
        let alpha = Real::from_ratio(1, 10_000);
        let fastest = Real::from_ratio(1, 100);
        let mut turn = Quat::IDENTITY;
        let mut spin = Vec3::default();
        let towards = Vec3::new(Real::ONE, Real::ZERO, Real::from_int(-1));
        for _ in 0..2000 {
            let forward = turn.rotate(Vec3::Y);
            let wanted = spin_towards(forward, towards, alpha, fastest);
            let change = wanted - spin;
            let size = change.length();
            spin = spin
                + if size > alpha {
                    change * (alpha / size)
                } else {
                    change
                };
            turn = turn.spun(spin);
        }
        let forward = turn.rotate(Vec3::Y);
        assert!(
            (forward - towards.unit()).length() < Real::from_ratio(1, 1000),
            "{forward:?}"
        );
        assert!(spin.length() < alpha * Real::from_int(2));
        // Straight behind, it still turns.
        let wanted = spin_towards(Vec3::Y, -Vec3::Y, alpha, fastest);
        assert_eq!(wanted.length(), fastest);
    }
}
