//! Flying into a stable orbit around a body, as players would plan it on a map: a few
//! burns, coasting on rails between them, by patched conics.
//!
//! - From the ground, an *ascent* flies straight into a circle around the body: the
//!   target orbit itself, or a low parking orbit if it is going elsewhere.
//! - Around one body, a *plane change* at a node (at the highest point of an ellipse
//!   when going over the poles) and a Hohmann *transfer* and *circularisation* between
//!   the heights.
//! - To a moon: a *transfer* half way round an ellipse whose highest point the moon
//!   reaches at the same time, passing on its inner side so that it falls round it the
//!   way it turns, timed by phasing and refined until its lowest point is at the right
//!   height; then a *capture* at that point, into the circle or (to change plane on the
//!   way) into an ellipse first.
//! - From a moon: an *escape* timed so that it leaves backwards along the moon's way and
//!   falls to the planet, refined until its lowest point there is at the right height.
//!
//! Each burn is planned as a change of speed at an instant, then flown as a burn
//! centred on it, guided from where the ship is before it to where it will be on the
//! new orbit after it, as fast as the route's cruise acceleration allows. All of it is
//! worked out once, when the order is given, from integers and [`Real`]s, so it is the
//! same everywhere; the guidance is closed-loop and makes up for what the instant
//! changes leave out.

use super::design::{DriveMode, ShipData, Specs};
use super::flight::{guidance, per_tick_squared};
use super::route::{Start, ticks_for};
use crate::maths_types::fx::Mm;
use crate::maths_types::real::{Angle, Real, Vec3};
use crate::maths_types::time::{TICKS_PER_SECOND, Tick};
use crate::orbits::bodies::{Bodies, BodyId, Place};
use crate::orbits::orbit::{Conic, Orbit, State, gravity};
use crate::orbits::patched::{is_underground, next_crossing, switch};
use crate::orbits::solve::next_change;
use crate::world::command::Rejection;
use serde::{Deserialize, Serialize};

/// Which way round a body an orbit goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Plane {
    /// Around the equator, the way the body turns.
    Equatorial,
    /// Over both poles.
    Polar,
    // Only append: saves and logs store the position.
}

/// A circular orbit to fly into.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct OrbitTarget {
    pub body: BodyId,
    /// Above the radius of the body.
    pub altitude: Mm,
    pub plane: Plane,
}

/// What a burn is for, to tell players.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum BurnKind {
    /// From the ground into a circle.
    Ascent,
    /// Onto an ellipse that reaches another height, or a moon.
    Transfer,
    /// Onto a circle.
    Circularise,
    /// At the lowest point near a body that it came to from elsewhere, into an ellipse
    /// around it.
    Capture,
    /// Into another plane, such as over the poles.
    PlaneChange,
    /// Out of a moon's sphere of influence, to fall to its planet.
    Escape,
    // Only append: saves store the position.
}

/// Where a burn aims, relative to a body, at the tick it ends.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Target {
    /// A point that turns with a body.
    Place(Place),
    /// Where something on this conic around a body is.
    Conic { around: BodyId, conic: Conic },
    // Only append: saves store the position.
}

impl Target {
    /// Position and speed at `tick`, relative to `frame`, along the axes of the still
    /// frame.
    pub fn state(&self, bodies: &Bodies, tick: Tick, frame: BodyId) -> State {
        match *self {
            Self::Place(place) => bodies.place_state(place, tick, frame),
            Self::Conic { around, conic } => {
                let own = conic.at(tick);
                if around == frame {
                    return own;
                }
                let [body, other] = [around, frame].map(|id| bodies.state(id, tick));
                State {
                    pos: body.pos - other.pos + own.pos,
                    vel: body.vel - other.vel + own.vel,
                }
            }
        }
    }
}

/// One burn: from `start`, guided to be where `to` says at `arrive`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Burn {
    pub kind: BurnKind,
    pub start: Tick,
    pub arrive: Tick,
    pub to: Target,
}

/// Coasting on a conic around a body, between two ticks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Coast {
    pub frame: BodyId,
    pub conic: Conic,
    pub from: Tick,
    pub to: Tick,
}

/// A flight into orbit, as planned.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Flight {
    pub burns: Vec<Burn>,
    /// Where each burn starts from, as planned, and the body it is relative to.
    pub from: Vec<(BodyId, State)>,
    /// The coasting before and between the burns.
    pub coasts: Vec<Coast>,
    /// The body of the orbit it ends in, and that orbit.
    pub around: BodyId,
    pub orbit: Orbit,
}

/// The first burn starts at least this long after the order, so that it can turn.
const LEAD: Tick = 30 * TICKS_PER_SECOND;
/// Half a burn is at least this long: what it takes to turn round.
const TURN: Tick = 30 * TICKS_PER_SECOND;
/// Ways round the circle ahead of the pad to try for the end of an ascent, in degrees.
const AHEAD: [i64; 8] = [10, 15, 20, 30, 45, 60, 90, 120];
/// A capture ellipse reaches out to this many times the orbit's radius at most, and
/// to half the sphere of influence, and stays clear of the moons' spheres.
const CAPTURE_REACH: i64 = 3;
/// The highest orbit allowed, in tenths of the sphere of influence.
const HIGHEST_TENTHS: i64 = 9;
/// How many times to refine a transfer to a moon or an escape from one.
const REFINE: usize = 10;
/// How many launch windows to try.
const WINDOWS: usize = 3;
/// How close heights have to be to count as the same, as a part of them.
fn close_part() -> Real {
    Real::from_ratio(1, 200)
}

/// The planet whose system a body is part of: itself or what it goes round, unless
/// that is the star. `None` for the star.
pub fn system(bodies: &Bodies, id: BodyId) -> Option<BodyId> {
    let mut id = id;
    loop {
        let (around, _) = bodies.get(id)?.orbit?;
        if bodies.get(around)?.orbit.is_none() {
            return Some(id);
        }
        id = around;
    }
}

/// The lowest altitude allowed around a body, in mm: clear of its highest ground by a
/// fiftieth of its radius.
pub fn lowest_altitude(bodies: &Bodies, body: BodyId, relief: Mm) -> Real {
    let radius = bodies
        .get(body)
        .map_or(Real::ZERO, |b| Real::from(b.radius));
    Real::from(relief) + radius / Real::from_int(50)
}

/// Checks that an orbit can be flown into at all, and gives its radius.
pub fn radius_of(bodies: &Bodies, target: OrbitTarget, relief: Mm) -> Result<Real, Rejection> {
    let body = bodies.get(target.body).ok_or(Rejection::NoSuchBody)?;
    let (Some(soi), Some(_)) = (body.soi, body.orbit) else {
        return Err(Rejection::BadOrbit);
    };
    let altitude = Real::from(target.altitude);
    let radius = Real::from(body.radius) + altitude;
    let highest = Real::from(soi) * Real::from_ratio(HIGHEST_TENTHS, 10);
    if altitude < lowest_altitude(bodies, target.body, relief) || radius > highest {
        return Err(Rejection::BadOrbit);
    }
    Ok(radius)
}

/// The orbit through a state, if it is closed and stays clear of the ground, inside
/// the sphere of influence and below the moons: somewhere to wait on rails.
pub fn safe_orbit(
    bodies: &Bodies,
    frame: BodyId,
    mu: Real,
    state: State,
    tick: Tick,
) -> Option<Conic> {
    let Some(Conic::Closed(orbit)) = Conic::from_state(mu, state, tick) else {
        return None;
    };
    let body = bodies.get(frame)?;
    let e = orbit.eccentricity();
    let low = orbit.radius() * (Real::ONE - e);
    let high = orbit.radius() * (Real::ONE + e);
    let clear = low > Real::from(body.radius) * Real::from_ratio(21, 20);
    let inside = body.soi.is_none_or(|soi| high < Real::from(soi));
    let moons = bodies
        .moons_of(frame)
        .all(|(_, moon)| match (moon.soi, moon.orbit) {
            (Some(soi), Some((_, around))) => high < around.radius() - Real::from(soi),
            _ => true,
        });
    (clear && inside && moons).then_some(Conic::Closed(orbit))
}

/// The radius of a low circle to wait in around a body on the way elsewhere.
fn parking(bodies: &Bodies, body: BodyId) -> Real {
    let radius = Real::from(bodies.get(body).expect("checked").radius);
    radius * Real::from_ratio(11, 10)
}

/// The furthest a capture ellipse around a body may reach for an orbit of `radius`.
fn reach(bodies: &Bodies, body: BodyId, radius: Real) -> Real {
    let soi = Real::from(bodies.get(body).and_then(|b| b.soi).expect("checked"));
    let mut reach = (radius * Real::from_int(CAPTURE_REACH)).min(soi * Real::HALF);
    for (_, moon) in bodies.moons_of(body) {
        if let (Some(soi), Some((_, orbit))) = (moon.soi, moon.orbit) {
            let inner = (orbit.radius() - Real::from(soi)) * Real::from_ratio(9, 10);
            reach = reach.min(inner);
        }
    }
    reach.max(radius)
}

/// Plans a flight into a circular orbit. `relief` is how high the ground of the target
/// body reaches, and `cruise` limits the push of each burn, as for a route.
pub fn plan(
    bodies: &Bodies,
    start: Start,
    now: Tick,
    target: OrbitTarget,
    relief: Mm,
    cruise: Real,
) -> Result<Flight, Rejection> {
    let radius = radius_of(bodies, target, relief)?;
    let frame = match start {
        Start::At(place) => place.body,
        Start::Moving { frame, .. } => frame,
    };
    let home = system(bodies, frame);
    if home.is_none() || home != system(bodies, target.body) {
        return Err(Rejection::OutOfReach);
    }
    let mut b = match start {
        Start::At(place) => {
            let (plane, r) = match place.body == target.body {
                true => (target.plane, radius),
                false => (Plane::Equatorial, parking(bodies, place.body)),
            };
            let from = bodies.place_state(place, now, place.body);
            ascent(bodies, place.body, from, now, plane, r, cruise)?
        }
        Start::Moving { frame, state } => {
            let body = bodies.get(frame).ok_or(Rejection::NoSuchBody)?;
            let conic = Conic::from_state(body.mu, state, now).ok_or(Rejection::NoClearWay)?;
            // Low, as on a hop between pads, it climbs on from where it is.
            let (low, _) = lowest(body.mu, state);
            if low < Real::from(body.radius) * Real::from_ratio(21, 20) {
                let (plane, r) = match frame == target.body {
                    true => (target.plane, radius),
                    false => (Plane::Equatorial, parking(bodies, frame)),
                };
                ascent(bodies, frame, state, now, plane, r, cruise)?
            } else {
                Builder::new(bodies, cruise, frame, conic, now)
            }
        }
    };
    // Through the system, a body at a time.
    for _ in 0..4 {
        if b.frame == target.body {
            b.arrive(target.plane, radius)?;
            b.round_off(target.plane, radius)?;
            return b.finish();
        }
        let parent = bodies.get(b.frame).and_then(|f| f.orbit).map(|(p, _)| p);
        let is_moon = |id: BodyId| bodies.get(id).and_then(|m| m.orbit).map(|(p, _)| p);
        if is_moon(target.body) == Some(b.frame) {
            b.reach_moon(target.body, radius)?;
        } else if let Some(parent) = parent {
            let goal = match parent == target.body {
                true => radius,
                false => parking(bodies, parent),
            };
            b.escape(parent, goal)?;
            if parent != target.body {
                b.arrive(Plane::Equatorial, goal)?;
                b.round_off(Plane::Equatorial, goal)?;
            }
        } else {
            return Err(Rejection::OutOfReach);
        }
    }
    Err(Rejection::OutOfReach)
}

/// The direction of a point in the plane of the equator, anticlockwise seen from the
/// north, as bodies go round.
fn angle_of(v: Vec3) -> Angle {
    Angle::atan2(-v.z, v.x)
}

fn acos(x: Real) -> Angle {
    let x = x.max(-Real::ONE).min(Real::ONE);
    Angle::atan2((Real::ONE - x.squared()).max(Real::ZERO).sqrt(), x)
}

/// A signed angle, as a part of a turn either way.
fn signed(angle: Angle) -> i64 {
    angle.0 as i64
}

/// The lowest distance of the conic through a state, and whether it goes round the
/// way bodies turn.
fn lowest(mu: Real, state: State) -> (Real, bool) {
    let momentum = state.pos.cross(state.vel);
    let towards = state.vel.cross(momentum) * (Real::ONE / mu) - state.pos.unit();
    let e = towards.length();
    let semi_latus = momentum.dot(momentum) / mu;
    (semi_latus / (Real::ONE + e), !momentum.y.is_negative())
}

/// The speed at distance `r` on an ellipse between distances `r` and `other`.
fn ellipse_speed(mu: Real, r: Real, other: Real) -> Real {
    (Real::TWO * mu * other / (r * (r + other))).sqrt()
}

/// The unit vector square to `normal` and to the direction of `pos`: the way something
/// at `pos` going round `normal` anticlockwise moves.
fn along(normal: Vec3, pos: Vec3) -> Vec3 {
    let way = normal.cross(pos.unit());
    match way.length().is_zero() {
        true => normal.cross(Vec3::X).unit(),
        false => way.unit(),
    }
}

/// The axis of an orbit over the poles through a point, the way round closest to
/// `momentum`.
fn polar_normal(pos: Vec3, momentum: Vec3) -> Vec3 {
    let flat = Vec3::new(pos.x, Real::ZERO, pos.z);
    let flat = match flat.length().is_zero() {
        true => Vec3::X,
        false => flat.unit(),
    };
    let normal = flat.cross(Vec3::Y);
    match normal.dot(momentum).is_negative() {
        true => -normal,
        false => normal,
    }
}

/// Whether a conic's plane is the one wanted, within half a degree.
fn plane_fits(plane: Plane, normal: Vec3) -> bool {
    let sin = Real::from_ratio(87, 10_000);
    let normal = normal.unit();
    match plane {
        Plane::Equatorial => normal.y > Real::ONE - Real::from_ratio(4, 100_000),
        Plane::Polar => normal.y.abs() < sin,
    }
}

/// A flight as it is being planned: the burns so far, and the conic it coasts on
/// after them.
#[derive(Clone)]
struct Builder<'a> {
    bodies: &'a Bodies,
    cruise: Real,
    burns: Vec<Burn>,
    from: Vec<(BodyId, State)>,
    coasts: Vec<Coast>,
    frame: BodyId,
    conic: Conic,
    /// The next burn may start at this tick at the earliest.
    tick: Tick,
}

impl<'a> Builder<'a> {
    fn new(bodies: &'a Bodies, cruise: Real, frame: BodyId, conic: Conic, tick: Tick) -> Self {
        Self {
            bodies,
            cruise,
            burns: Vec::new(),
            from: Vec::new(),
            coasts: Vec::new(),
            frame,
            conic,
            tick,
        }
    }

    fn mu(&self, id: BodyId) -> Real {
        self.bodies.get(id).expect("in the system").mu
    }

    /// A burn centred on `at`, or as soon after it as the last one allows, from the
    /// conic it is on to the one that the speed `aim` gives for where it is then.
    fn burn(
        &mut self,
        kind: BurnKind,
        at: Tick,
        aim: impl Fn(State) -> Vec3,
    ) -> Result<(), Rejection> {
        let mu = self.mu(self.frame);
        let probe = self.conic.at(at.max(self.tick));
        let change = (aim(probe) - probe.vel).length();
        // A constant push of `cruise` for the change.
        // It has to turn first, which the guidance makes up for later.
        let half = (change / (self.cruise * Real::TWO)).to_int().unsigned_abs() + TURN;
        let at = at.max(self.tick + half);
        self.coast_to(at - half)?;
        let state = self.conic.at(at);
        let after = State {
            pos: state.pos,
            vel: aim(state),
        };
        let after = Conic::from_state(mu, after, at).ok_or(Rejection::NoClearWay)?;
        let start = at - half;
        self.from.push((self.frame, self.conic.at(start)));
        self.burns.push(Burn {
            kind,
            start,
            arrive: at + half,
            to: Target::Conic {
                around: self.frame,
                conic: after,
            },
        });
        self.conic = after;
        self.tick = at + half;
        Ok(())
    }

    /// Coasts to its first crossing into another sphere of influence before `until`, if
    /// there is one. Reaching the ground is no way to fly.
    fn cross(&mut self, until: Tick) -> Result<bool, Rejection> {
        let Some(t) = next_crossing(self.bodies, self.frame, &self.conic, self.tick + 1, until)
        else {
            return Ok(false);
        };
        let state = self.conic.at(t);
        if is_underground(self.bodies, self.frame, &state, t) {
            return Err(Rejection::NoClearWay);
        }
        let (frame, state) =
            switch(self.bodies, self.frame, state, t).ok_or(Rejection::NoClearWay)?;
        self.coasts.push(Coast {
            frame: self.frame,
            conic: self.conic,
            from: self.tick,
            to: t,
        });
        self.frame = frame;
        self.conic = Conic::from_state(self.mu(frame), state, t).ok_or(Rejection::NoClearWay)?;
        self.tick = t;
        Ok(true)
    }

    /// Coasts on to `until`, which must not take it elsewhere.
    fn coast_to(&mut self, until: Tick) -> Result<(), Rejection> {
        if until <= self.tick {
            return Ok(());
        }
        if self.cross(until)? {
            return Err(Rejection::NoClearWay);
        }
        self.coasts.push(Coast {
            frame: self.frame,
            conic: self.conic,
            from: self.tick,
            to: until,
        });
        self.tick = until;
        Ok(())
    }

    /// Having come from elsewhere, or on a wide ellipse: at the lowest point, into the
    /// circle there if the plane is right, or else into an ellipse from which the
    /// plane is cheap to change.
    fn arrive(&mut self, plane: Plane, radius: Real) -> Result<(), Rejection> {
        let reach = reach(self.bodies, self.frame, radius);
        let wide = match self.conic {
            Conic::Open(_) => true,
            Conic::Closed(orbit) => {
                orbit.radius() * (Real::ONE + orbit.eccentricity())
                    > reach * (Real::ONE + close_part())
            }
        };
        if !wide {
            return Ok(());
        }
        let at = self
            .conic
            .next_lowest(self.tick + LEAD)
            .ok_or(Rejection::NoClearWay)?;
        let mu = self.mu(self.frame);
        let normal = self.conic.normal();
        let fits = plane_fits(plane, normal);
        let kind = match fits {
            true => BurnKind::Circularise,
            false => BurnKind::Capture,
        };
        self.burn(kind, at, |s| {
            let r = s.pos.length();
            let speed = match fits {
                true => (mu / r).sqrt(),
                false => ellipse_speed(mu, r, reach.max(r)),
            };
            along(normal, s.pos) * speed
        })
    }

    /// Changes plane and height around the body it is near, until it is on the circle.
    fn round_off(&mut self, plane: Plane, radius: Real) -> Result<(), Rejection> {
        let mu = self.mu(self.frame);
        let near = |r: Real| (r - radius).abs() <= radius * close_part();
        for _ in 0..4 {
            let orbit = match self.conic {
                Conic::Closed(orbit) => orbit,
                Conic::Open(_) => {
                    // Escaping: round onto a circle first, where it is.
                    let normal = self.conic.normal();
                    let at = self.tick + LEAD;
                    self.burn(BurnKind::Circularise, at, |s| {
                        along(normal, s.pos) * (mu / s.pos.length()).sqrt()
                    })?;
                    continue;
                }
            };
            let e = orbit.eccentricity();
            let (low, high) = (
                orbit.radius() * (Real::ONE - e),
                orbit.radius() * (Real::ONE + e),
            );
            let normal = orbit.normal();
            let fits = plane_fits(plane, normal);
            if fits && near(low) && near(high) {
                return Ok(());
            }
            let round = e < Real::from_ratio(1, 1000);
            let soon = self.tick + LEAD;
            let at = match (fits, plane) {
                (true, _) if round => soon,
                (true, _) => orbit.next_lowest(soon).min(orbit.next_highest(soon)),
                // Cheapest where it is slowest.
                (false, Plane::Polar) if round => soon,
                (false, Plane::Polar) => orbit.next_highest(soon),
                (false, Plane::Equatorial) => {
                    let period = orbit.period().max(64);
                    let north = |t: Tick| !orbit.at(t).pos.y.is_negative();
                    next_change(soon, soon + period, period / 64, north).unwrap_or(soon)
                }
            };
            let kind = match (fits, near(self.conic.at(at).pos.length())) {
                (false, _) => BurnKind::PlaneChange,
                (true, true) => BurnKind::Circularise,
                (true, false) => BurnKind::Transfer,
            };
            self.burn(kind, at, |s| {
                let r = s.pos.length();
                let axis = match (fits, plane) {
                    (true, _) => normal,
                    (false, Plane::Equatorial) => Vec3::Y,
                    (false, Plane::Polar) => polar_normal(s.pos, normal),
                };
                let speed = match near(r) {
                    true => (mu / r).sqrt(),
                    false => ellipse_speed(mu, r, radius),
                };
                along(axis, s.pos) * speed
            })?;
        }
        let orbit = match self.conic {
            Conic::Closed(orbit) => orbit,
            Conic::Open(_) => return Err(Rejection::NoClearWay),
        };
        let e = orbit.eccentricity();
        let ok = near(orbit.radius() * (Real::ONE - e)) && near(orbit.radius() * (Real::ONE + e));
        match ok && plane_fits(plane, orbit.normal()) {
            true => Ok(()),
            false => Err(Rejection::NoClearWay),
        }
    }

    /// From an orbit around a planet to a moon of it: out on an ellipse that reaches
    /// beyond the moon's way, crossing it when the moon is just ahead or behind, by as
    /// much as puts its lowest point around the moon at `radius`, going round the way it
    /// turns. Crossing rather than meeting it at the top keeps it fast enough there not
    /// to be pulled into the moon.
    fn reach_moon(&mut self, moon: BodyId, radius: Real) -> Result<(), Rejection> {
        let bodies = self.bodies;
        self.round_off(Plane::Equatorial, self.conic.at(self.tick).pos.length())?;
        let planet = self.frame;
        let mu = self.mu(planet);
        let mu_moon = self.mu(moon);
        let (_, moon_orbit) = bodies.get(moon).and_then(|m| m.orbit).expect("a moon");
        let soi = Real::from(bodies.get(moon).and_then(|m| m.soi).expect("checked"));
        let a = moon_orbit.radius();
        let ship = match self.conic {
            Conic::Closed(orbit) => orbit,
            Conic::Open(_) => return Err(Rejection::NoClearWay),
        };
        let r0 = ship.radius();
        // The top of the ellipse: half as far again as the moon, if that stays in the
        // planet's sphere and clear of the moons beyond.
        let mut top = a * Real::from_ratio(3, 2);
        if let Some(edge) = bodies.get(planet).and_then(|p| p.soi) {
            top = top.min(Real::from(edge) * Real::from_ratio(9, 10));
        }
        for (id, other) in bodies.moons_of(planet) {
            if let (Some(s), Some((_, o))) = (other.soi, other.orbit)
                && id != moon
                && o.radius() > a
            {
                top = top.min((o.radius() - Real::from(s)) * Real::from_ratio(9, 10));
            }
        }
        if top <= a + soi {
            top = a + soi;
        }
        // How long after leaving it crosses the moon's way, and how far round.
        let out = State {
            pos: Vec3::X * r0,
            vel: along(Vec3::Y, Vec3::X) * ellipse_speed(mu, r0, top),
        };
        let ellipse = Orbit::from_state(mu, out, 0).ok_or(Rejection::NoClearWay)?;
        let half = ellipse.period() / 2;
        let outside = |t: Tick| ellipse.at(t).pos.length() >= a;
        let cross =
            next_change(0, half, (half / 64).max(1), outside).ok_or(Rejection::NoClearWay)?;
        let turned = angle_of(ellipse.at(cross).pos);
        let synodic = {
            let (p, q) = (ship.period(), moon_orbit.period());
            p * q / p.abs_diff(q).max(1)
        };
        let step = (ship.period().min(synodic) / 32).max(1);
        // When the moon will be `offset` ahead of where the ship crosses its way.
        let window = |offset: Angle, after: Tick, skip: usize| -> Option<Tick> {
            let lead = |t: Tick| {
                let here = angle_of(self.conic.at(t).pos);
                let there = angle_of(moon_orbit.at(t + cross).pos);
                signed(there - here - turned - offset)
            };
            let mut tick = after;
            let mut found = 0;
            let until = after + 3 * synodic + ship.period();
            loop {
                tick = next_change(tick, until, step, |t| lead(t) >= 0)?;
                if lead(tick).unsigned_abs() < 1 << 60 {
                    if found == skip {
                        return Some(tick);
                    }
                    found += 1;
                }
            }
        };
        // Where it goes for an offset, in radians, and how far its lowest point around
        // the moon is from `radius`: negative if it would go round the wrong way.
        let fly = |offset: Real, skip: usize| -> Option<(Builder<'a>, Real)> {
            let depart = window(Angle::from_radians(offset), self.tick + LEAD, skip)?;
            let mut b = self.clone();
            b.burn(BurnKind::Transfer, depart, |s| {
                along(Vec3::Y, s.pos) * ellipse_speed(mu, s.pos.length(), top)
            })
            .ok()?;
            let until = b.tick + 2 * cross;
            let crossed = b.cross(until);
            if crossed != Ok(true) || b.frame != moon {
                return None;
            }
            let (low, prograde) = lowest(mu_moon, b.conic.at(b.tick));
            let signed = if prograde { low } else { -low };
            Some((b, signed - radius))
        };
        let wide = soi / a;
        for skip in 0..WINDOWS {
            let found = solve(
                -wide,
                wide,
                |offset| fly(offset, skip),
                radius * Real::from_ratio(1, 100),
            );
            if let Some(b) = found {
                *self = b;
                return Ok(());
            }
        }
        Err(Rejection::NoClearWay)
    }

    /// From an orbit around a moon out to its planet, falling there to a lowest point
    /// at `radius`.
    fn escape(&mut self, planet: BodyId, radius: Real) -> Result<(), Rejection> {
        let bodies = self.bodies;
        self.round_off(Plane::Equatorial, self.conic.at(self.tick).pos.length())?;
        let moon = self.frame;
        let mu = self.mu(planet);
        let mu_moon = self.mu(moon);
        let (_, moon_orbit) = bodies.get(moon).and_then(|m| m.orbit).expect("a moon");
        let a = moon_orbit.radius();
        let ship = match self.conic {
            Conic::Closed(orbit) => orbit,
            Conic::Open(_) => return Err(Rejection::NoClearWay),
        };
        let r0 = ship.radius();
        // Leaving a small moon, it is still fast as it crosses the edge of its sphere,
        // so it leaves only a little faster than escaping, and is aimed by when: from
        // straight backwards along the moon's way (lowest) round to sideways.
        let excess = ((mu / a).sqrt() - ellipse_speed(mu, a, radius)) * Real::from_ratio(1, 4);
        let e = Real::ONE + r0 * excess.squared() / mu_moon;
        let turn = acos(-Real::ONE / e);
        let window = |aside: Angle, after: Tick, skip: usize| -> Option<Tick> {
            let off = |t: Tick| {
                let moon_now = moon_orbit.at(t).pos;
                let backwards = -along(Vec3::Y, moon_now);
                let lowest_at = backwards.turned(aside - turn);
                signed(angle_of(self.conic.at(t).pos) - angle_of(lowest_at))
            };
            let step = (ship.period() / 32).max(1);
            let until = after + 3 * ship.period();
            let mut tick = after;
            let mut found = 0;
            loop {
                tick = next_change(tick, until, step, |t| off(t) >= 0)?;
                if off(tick).unsigned_abs() < 1 << 60 {
                    if found == skip {
                        return Some(tick);
                    }
                    found += 1;
                }
            }
        };
        let fly = |aside: Real, skip: usize| -> Option<(Builder<'a>, Real)> {
            let depart = window(Angle::from_radians(aside), self.tick + LEAD, skip)?;
            let mut b = self.clone();
            b.burn(BurnKind::Escape, depart, |s| {
                let r = s.pos.length();
                along(Vec3::Y, s.pos) * (excess.squared() + Real::TWO * mu_moon / r).sqrt()
            })
            .ok()?;
            let until = b.tick + moon_orbit.period();
            if b.cross(until) != Ok(true) || b.frame != planet {
                return None;
            }
            let (low, _) = lowest(mu, b.conic.at(b.tick));
            Some((b, low - radius))
        };
        for skip in 0..WINDOWS {
            let found = solve(
                -Real::from_int(3),
                Real::from_int(3),
                |aside| fly(aside, skip),
                radius * Real::from_ratio(1, 100),
            );
            if let Some(b) = found {
                *self = b;
                return Ok(());
            }
        }
        Err(Rejection::NoClearWay)
    }

    fn finish(self) -> Result<Flight, Rejection> {
        let Conic::Closed(orbit) = self.conic else {
            return Err(Rejection::NoClearWay);
        };
        if self.burns.is_empty() {
            // Already there.
            return Err(Rejection::BadOrbit);
        }
        Ok(Flight {
            burns: self.burns,
            from: self.from,
            coasts: self.coasts,
            around: self.frame,
            orbit,
        })
    }
}

/// Points of a grid between `low` and `high` at which to look for a sign change.
const GRID: i64 = 24;

/// Where `f` is zero, within `tolerance`, between `low` and `high`: the first change
/// of sign on a grid, then narrowed down between the two sides. `None` where `f` has
/// no answer.
fn solve<T>(
    low: Real,
    high: Real,
    f: impl Fn(Real) -> Option<(T, Real)>,
    tolerance: Real,
) -> Option<T> {
    let at = |k: i64| low + (high - low) * Real::from_ratio(k, GRID);
    let mut last: Option<(Real, Real)> = None;
    for k in 0..=GRID {
        let x = at(k);
        let Some((found, y)) = f(x) else {
            last = None;
            continue;
        };
        if y.abs() <= tolerance {
            return Some(found);
        }
        if let Some((x0, y0)) = last
            && y0.is_negative() != y.is_negative()
        {
            // Regula falsi, halving when it stalls.
            let (mut a, mut fa, mut b, mut fb) = (x0, y0, x, y);
            for i in 0..REFINE * 3 {
                let m = match i % 3 {
                    2 => (a + b) * Real::HALF,
                    _ => b - fb * (b - a) / (fb - fa),
                };
                let (found, fm) = f(m)?;
                if fm.abs() <= tolerance {
                    return Some(found);
                }
                if fm.is_negative() == fa.is_negative() {
                    (a, fa) = (m, fm);
                } else {
                    (b, fb) = (m, fm);
                }
            }
            return None;
        }
        last = Some((x, y));
    }
    None
}

/// From the ground, or low over it, straight into a circle around the same body, ending some way round
/// ahead of where it starts: the way that takes least, of those that stay clear of
/// the ground.
fn ascent<'a>(
    bodies: &'a Bodies,
    frame: BodyId,
    from: State,
    now: Tick,
    plane: Plane,
    radius: Real,
    cruise: Real,
) -> Result<Builder<'a>, Rejection> {
    let body = bodies.get(frame).ok_or(Rejection::NoSuchBody)?;
    let (mu, ground) = (body.mu, Real::from(body.radius));
    let momentum = from.pos.cross(from.vel);
    let normal = match plane {
        Plane::Equatorial => Vec3::Y,
        Plane::Polar => polar_normal(from.pos, momentum),
    };
    let flat = from.pos - normal * normal.dot(from.pos);
    let here = match flat.length().is_zero() {
        true => along(normal, Vec3::X),
        false => flat.unit(),
    };
    let way = along(normal, here);
    let speed = (mu / radius).sqrt();
    // Fighting gravity all the way up costs, so the ascent pushes at least as hard as
    // gravity at the ground.
    let push = cruise.max(mu / ground.squared());
    let mut best: Option<(Real, Builder<'a>)> = None;
    for degrees in AHEAD {
        let (sin, cos) = Angle::from_degrees(degrees).sin_cos();
        let at = here * cos + way * sin;
        let end = State {
            pos: at * radius,
            vel: along(normal, at) * speed,
        };
        let ticks = ticks_for(from, now, push, |_| end);
        let clear = (1..32).all(|k| {
            let s = ticks * k / 32;
            along_burn(from, end, ticks, s).0.pos.length() > ground
        });
        if !clear {
            continue;
        }
        let cost = (0..64).fold(Real::ZERO, |sum, k| {
            let s = ticks * k / 64;
            let (state, guided) = along_burn(from, end, ticks, s);
            sum + (guided - gravity(mu, state.pos)).length()
        }) * Real::from_ratio(ticks as i64, 64);
        if best.as_ref().is_some_and(|(least, _)| *least <= cost) {
            continue;
        }
        let arrive = now + ticks;
        let conic = Conic::from_state(mu, end, arrive).ok_or(Rejection::NoClearWay)?;
        let mut b = Builder::new(bodies, cruise, frame, conic, arrive);
        b.from.push((frame, from));
        b.burns.push(Burn {
            kind: BurnKind::Ascent,
            start: now,
            arrive,
            to: Target::Conic {
                around: frame,
                conic,
            },
        });
        best = Some((cost, b));
    }
    best.map(|(_, b)| b).ok_or(Rejection::NoClearWay)
}

/// Where a burn flown as planned is, `s` ticks after it started: the guidance gives an
/// acceleration besides gravity that changes evenly, so the way is a cubic.
pub fn along_burn(from: State, to: State, total: Tick, s: Tick) -> (State, Vec3) {
    let t = Real::from_int(total as i64);
    let first = guidance(from, to, total);
    let miss = to.pos - (from.pos + from.vel * t);
    let slip = to.vel - from.vel;
    let last = slip * (Real::from_int(4) / t) - miss * (Real::from_int(6) / t.squared());
    let jerk = (last - first) * (Real::ONE / t);
    let s = Real::from_int(s as i64);
    let pos = from.pos
        + from.vel * s
        + first * (s.squared() * Real::HALF)
        + jerk * (s.squared() * s / Real::from_int(6));
    let vel = from.vel + first * s + jerk * (s.squared() * Real::HALF);
    (State { pos, vel }, first + jerk * s)
}

/// What a burn is expected to take, worked out from its way flown as planned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BurnInfo {
    pub kind: BurnKind,
    pub start: Tick,
    pub arrive: Tick,
    /// The body whose pull counts where it starts.
    pub frame: BodyId,
    /// mm per tick, from the drive, including what holds it up against gravity.
    pub delta_v: Real,
    /// The sum of every push, in mm per tick: its direction is the way the burn
    /// mostly pushes.
    pub push: Vec3,
    /// That direction, along the ship's way (prograde), square to its orbit (normal)
    /// and away from the body (radial), as parts of one.
    pub prograde: Real,
    pub normal: Real,
    pub radial: Real,
    /// When it turns from speeding up to slowing down, if it does.
    pub flip: Option<Tick>,
    /// The hardest push the guidance asks for, besides gravity, in mm per tick².
    pub peak: Real,
}

/// Points per burn at which its push is added up.
const ESTIMATE_STEPS: u64 = 64;

/// What each burn of a flight is expected to take.
pub fn burns_info(bodies: &Bodies, flight: &Flight) -> Vec<BurnInfo> {
    flight
        .burns
        .iter()
        .zip(&flight.from)
        .map(|(burn, &(frame, from))| {
            let mu = bodies.get(frame).expect("its frame").mu;
            let to = burn.to.state(bodies, burn.arrive, frame);
            let total = (burn.arrive - burn.start).max(1);
            let step = Real::from_ratio(total as i64, ESTIMATE_STEPS as i64);
            let mut delta_v = Real::ZERO;
            let mut push = Vec3::default();
            let mut peak = Real::ZERO;
            let mut flip = None;
            let (_, first) = along_burn(from, to, total, 0);
            for k in 0..ESTIMATE_STEPS {
                let s = total * k / ESTIMATE_STEPS;
                let (state, guided) = along_burn(from, to, total, s);
                let a = guided - gravity(mu, state.pos);
                delta_v += a.length() * step;
                push = push + a * step;
                peak = peak.max(guided.length());
                if flip.is_none() && guided.dot(first).is_negative() {
                    flip = Some(burn.start + s);
                }
            }
            let prograde_way = from.vel.unit();
            let normal_way = from.pos.cross(from.vel).unit();
            let radial_way = from.pos.unit();
            let size = push.length();
            let part = |way: Vec3| match size.is_zero() {
                true => Real::ZERO,
                false => push.dot(way) / size,
            };
            BurnInfo {
                kind: burn.kind,
                start: burn.start,
                arrive: burn.arrive,
                frame,
                delta_v,
                push,
                prograde: part(prograde_way),
                normal: part(normal_way),
                radial: part(radial_way),
                flip,
                peak,
            }
        })
        .collect()
}

/// Whether a ship can fly it: enough propellant for the Δv, and a drive strong enough
/// for the hardest push. Returns the propellant it is expected to use, in mg.
pub fn check(
    infos: &[BurnInfo],
    specs: &Specs,
    mode: DriveMode,
    propellant: u64,
    cargo: u64,
    data: &ShipData,
) -> Result<Real, Rejection> {
    let delta_v = infos.iter().fold(Real::ZERO, |sum, b| sum + b.delta_v);
    let needed = specs.propellant_for(mode, delta_v, propellant, cargo, data);
    if needed > Real::from_int(propellant as i64) {
        return Err(Rejection::OutOfReach);
    }
    let drive = specs.drive(mode, data);
    let most = drive.thrust / specs.mass(propellant, cargo, data);
    // What the guidance asks for, besides holding up against gravity.
    let hardest = infos.iter().map(|b| b.peak).max().unwrap_or(Real::ZERO);
    if hardest > most {
        return Err(Rejection::OutOfReach);
    }
    Ok(needed)
}

/// A point of a way, to draw it: relative to the middle of the body whose pull counts
/// there, along the axes of the still frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PathPoint {
    pub tick: Tick,
    pub frame: BodyId,
    pub at: Vec3,
}

/// The body whose sphere of influence a point in the still frame is in, from `frame`
/// outwards and inwards, and where it is relative to it.
pub fn seen_in(bodies: &Bodies, frame: BodyId, absolute: State, tick: Tick) -> (BodyId, State) {
    let own = bodies.state(frame, tick);
    let mut frame = frame;
    let mut state = State {
        pos: absolute.pos - own.pos,
        vel: absolute.vel - own.vel,
    };
    for _ in 0..4 {
        match switch(bodies, frame, state, tick) {
            Some((next, again)) => (frame, state) = (next, again),
            None => break,
        }
    }
    (frame, state)
}

/// Points along a planned flight and once round the orbit it ends in, to draw it.
pub fn path(bodies: &Bodies, flight: &Flight) -> Vec<PathPoint> {
    const PER_BURN: u64 = 16;
    const PER_COAST: u64 = 48;
    const AROUND: u64 = 64;
    let mut parts: Vec<(Tick, PathPoint)> = Vec::new();
    let mut put = |frame: BodyId, state: State, tick: Tick| {
        let own = bodies.state(frame, tick);
        let absolute = State {
            pos: own.pos + state.pos,
            vel: own.vel + state.vel,
        };
        let (frame, state) = seen_in(bodies, frame, absolute, tick);
        parts.push((
            tick,
            PathPoint {
                tick,
                frame,
                at: state.pos,
            },
        ));
    };
    for (burn, &(frame, from)) in flight.burns.iter().zip(&flight.from) {
        let to = burn.to.state(bodies, burn.arrive, frame);
        let total = (burn.arrive - burn.start).max(1);
        for k in 0..=PER_BURN {
            let s = total * k / PER_BURN;
            put(frame, along_burn(from, to, total, s).0, burn.start + s);
        }
    }
    for coast in &flight.coasts {
        let span = coast.to.saturating_sub(coast.from);
        for k in 0..=PER_COAST {
            let tick = coast.from + span * k / PER_COAST;
            put(coast.frame, coast.conic.at(tick), tick);
        }
    }
    parts.sort_by_key(|(tick, _)| *tick);
    let mut points: Vec<PathPoint> = parts.into_iter().map(|(_, p)| p).collect();
    let end = flight.burns.last().map_or(0, |b| b.arrive);
    let period = flight.orbit.period();
    for k in 0..=AROUND {
        let tick = end + period * k / AROUND;
        points.push(PathPoint {
            tick,
            frame: flight.around,
            at: flight.orbit.at(tick).pos,
        });
    }
    points
}

/// The cruise acceleration of a command, in mm per tick².
pub fn cruise_of(mm_per_second_squared: u32) -> Real {
    per_tick_squared(mm_per_second_squared.into())
}
