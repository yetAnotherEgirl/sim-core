//! Motion under the pull of one body: [`Orbit`], a formula for the position at any
//! tick, and [`FreeBody`], which is moved tick by tick and so can also be pushed.
//!
//! Positions are in mm and speeds in mm per tick, relative to the centre of the body
//! that pulls. Its pull `mu` is in mm³ per tick².

use crate::maths_types::real::{Angle, Real, Vec3};
use crate::maths_types::time::{TICKS_PER_SECOND, Tick};
use serde::{Deserialize, Serialize};

/// Converts a gravitational parameter from m³/s².
pub fn mu_per_tick(mu: i64) -> Real {
    let ticks = TICKS_PER_SECOND as i64;
    Real::from_int(mu) * Real::from_ratio(1_000_000_000, ticks * ticks)
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct State {
    pub pos: Vec3,
    pub vel: Vec3,
}

/// A closed orbit: a circle or an ellipse. One that escapes is a [`Hyperbola`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Orbit {
    mu: Real,
    /// Half the long axis.
    radius: Real,
    eccentricity: Real,
    /// Unit vectors towards the lowest point, and a quarter turn ahead of it.
    lowest: Vec3,
    ahead: Vec3,
    /// Turns per tick, on average.
    motion: Real,
    /// The mean anomaly at `epoch`.
    anomaly: Angle,
    epoch: Tick,
}

impl Orbit {
    /// A circle around the equator, anticlockwise seen from the north. `start` is
    /// where it is at tick 0.
    pub fn circular(mu: Real, radius: Real, start: Angle) -> Self {
        Self {
            mu,
            radius,
            eccentricity: Real::ZERO,
            lowest: Vec3::X,
            ahead: -Vec3::Z,
            motion: mean_motion(mu, radius),
            anomaly: start,
            epoch: 0,
        }
    }

    /// The orbit that something with this position and speed at `tick` is in. `None`
    /// if it escapes or falls straight down.
    pub fn from_state(mu: Real, state: State, tick: Tick) -> Option<Self> {
        let State { pos, vel } = state;
        let distance = pos.length();
        let momentum = pos.cross(vel);
        if distance.is_zero() || momentum.length().is_zero() {
            return None;
        }
        let inverse = Real::TWO / distance - vel.dot(vel) / mu;
        if inverse <= Real::ZERO {
            return None;
        }
        let radius = Real::ONE / inverse;
        let towards_lowest = vel.cross(momentum) * (Real::ONE / mu) - pos.unit();
        let mut eccentricity = towards_lowest.length();
        let lowest = if eccentricity < Real::scaled(1, -50) {
            // A circle has no lowest point, so any will do.
            eccentricity = Real::ZERO;
            pos.unit()
        } else {
            towards_lowest.unit()
        };
        if eccentricity >= Real::ONE {
            return None; // by rounding only
        }
        let ahead = momentum.unit().cross(lowest);
        let flatness = (Real::ONE - eccentricity.squared()).sqrt();
        let eccentric = Angle::atan2(
            pos.dot(ahead) / (radius * flatness),
            pos.dot(lowest) / radius + eccentricity,
        );
        let sin = eccentric.sin_cos().0;
        Some(Self {
            mu,
            radius,
            eccentricity,
            lowest,
            ahead,
            motion: mean_motion(mu, radius),
            anomaly: eccentric - Angle::from_radians(eccentricity * sin),
            epoch: tick,
        })
    }

    /// Half the long axis. For a circle, its radius.
    pub fn radius(&self) -> Real {
        self.radius
    }

    pub fn eccentricity(&self) -> Real {
        self.eccentricity
    }

    pub fn mu(&self) -> Real {
        self.mu
    }

    /// Towards the lowest point. For a circle, where it was at its epoch.
    pub fn lowest(&self) -> Vec3 {
        self.lowest
    }

    /// Square to the plane it goes round in, the way that it goes round anticlockwise
    /// seen from the end it points to.
    pub fn normal(&self) -> Vec3 {
        self.lowest.cross(self.ahead)
    }

    /// The first tick from `after` on at which it is at its lowest point.
    pub fn next_lowest(&self, after: Tick) -> Tick {
        self.next_at(after, Angle::ZERO)
    }

    /// The first tick from `after` on at which it is at its highest point.
    pub fn next_highest(&self, after: Tick) -> Tick {
        self.next_at(after, Angle::HALF)
    }

    /// The first tick from `after` on at which the mean anomaly is about `anomaly`.
    fn next_at(&self, after: Tick, anomaly: Angle) -> Tick {
        // Forwards, so a part of a turn from 0 up to 1.
        let left = Real::scaled((anomaly - self.mean_anomaly(after)).0.into(), -64);
        after + (left / self.motion).to_int().unsigned_abs()
    }

    /// Its tilt from the equator of the body: 0 for one that goes round the way bodies
    /// turn, a quarter turn over the poles, and half a turn the other way round.
    pub fn inclination(&self) -> Angle {
        let normal = self.normal();
        let across = Vec3::new(normal.x, Real::ZERO, normal.z).length();
        Angle::atan2(across, normal.y)
    }

    /// Radians of the mean anomaly per tick: for a circle, how fast it goes round.
    pub fn angular_rate(&self) -> Real {
        self.motion * Real::TAU
    }

    /// In ticks, rounded.
    pub fn period(&self) -> Tick {
        (Real::ONE / self.motion).to_int().unsigned_abs()
    }

    /// The angle that grows evenly. For a circle, the direction it is in.
    pub fn mean_anomaly(&self, tick: Tick) -> Angle {
        // Whole turns wrap round, so no time is too long to be exact.
        let motion = (self.motion.to_scaled(126) as u128) << 2;
        let turned = motion.wrapping_mul(tick.abs_diff(self.epoch).into());
        let turned = Angle((turned >> 64) as u64);
        if tick >= self.epoch {
            self.anomaly + turned
        } else {
            self.anomaly - turned
        }
    }

    pub fn at(&self, tick: Tick) -> State {
        let e = self.eccentricity;
        let (sin, cos) = self.eccentric_anomaly(tick).sin_cos();
        let flatness = (Real::ONE - e.squared()).sqrt();
        let pos = self.lowest * (cos - e) + self.ahead * (flatness * sin);
        let vel = self.ahead * (flatness * cos) - self.lowest * sin;
        let speed = self.radius * self.motion * Real::TAU / (Real::ONE - e * cos);
        State {
            pos: pos * self.radius,
            vel: vel * speed,
        }
    }

    /// Solves Kepler's equation, `E - e sin E = M`.
    fn eccentric_anomaly(&self, tick: Tick) -> Angle {
        let mean = self.mean_anomaly(tick);
        let e = self.eccentricity;
        if e.is_zero() {
            return mean;
        }
        let m = mean.to_radians();
        let nudge = e * Real::from_ratio(85, 100);
        let mut x = if m.is_negative() {
            m - nudge
        } else {
            m + nudge
        };
        // From there, Newton's method converges for every e below 1.
        for _ in 0..50 {
            let (sin, cos) = Angle::from_radians(x).sin_cos();
            let step = (x - e * sin - m) / (Real::ONE - e * cos);
            x = x - step;
            if step.abs() < Real::scaled(1, -58) {
                break;
            }
        }
        Angle::from_radians(x)
    }
}

/// An open orbit, of something that escapes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Hyperbola {
    mu: Real,
    /// Half the distance between the two branches at their closest: from the lowest
    /// point to where the asymptotes cross.
    radius: Real,
    eccentricity: Real,
    lowest: Vec3,
    ahead: Vec3,
    /// Radians of the mean anomaly per tick.
    motion: Real,
    /// The mean anomaly at `epoch`, in radians. Negative before the lowest point.
    anomaly: Real,
    epoch: Tick,
}

impl Hyperbola {
    /// `None` unless it escapes, or if it falls straight down.
    pub fn from_state(mu: Real, state: State, tick: Tick) -> Option<Self> {
        let State { pos, vel } = state;
        let distance = pos.length();
        let momentum = pos.cross(vel);
        if distance.is_zero() || momentum.length().is_zero() {
            return None;
        }
        let inverse = Real::TWO / distance - vel.dot(vel) / mu;
        if inverse >= Real::ZERO {
            return None;
        }
        let radius = -Real::ONE / inverse;
        let towards_lowest = vel.cross(momentum) * (Real::ONE / mu) - pos.unit();
        let eccentricity = towards_lowest.length();
        if eccentricity <= Real::ONE {
            return None; // by rounding only
        }
        let lowest = towards_lowest.unit();
        let ahead = momentum.unit().cross(lowest);
        let sinh = pos.dot(vel) / (eccentricity * (mu * radius).sqrt());
        let eccentric = sinh.asinh();
        Some(Self {
            mu,
            radius,
            eccentricity,
            lowest,
            ahead,
            motion: (mu / radius).sqrt() / radius,
            anomaly: eccentricity * sinh - eccentric,
            epoch: tick,
        })
    }

    pub fn eccentricity(&self) -> Real {
        self.eccentricity
    }

    /// The tick at which it is at its lowest point, if that isn't before tick 0.
    pub fn lowest_tick(&self) -> Option<Tick> {
        let since = (self.anomaly / self.motion).to_int();
        Tick::try_from(i128::from(self.epoch) - i128::from(since)).ok()
    }

    pub fn normal(&self) -> Vec3 {
        self.lowest.cross(self.ahead)
    }

    pub fn at(&self, tick: Tick) -> State {
        let e = self.eccentricity;
        let since = i128::from(tick) - i128::from(self.epoch);
        let mean = self.anomaly + self.motion * Real::scaled(since, 0);
        // Solves e sinh H - H = M with Newton's method, from a guess that is close for
        // large M as well as small.
        let guess = (Real::TWO * mean.abs() / e + Real::from_ratio(18, 10)).ln();
        let mut h = if mean.is_negative() { -guess } else { guess };
        for _ in 0..100 {
            let (sinh, cosh) = (h.sinh(), h.cosh());
            let step = (e * sinh - h - mean) / (e * cosh - Real::ONE);
            h = h - step;
            if step.abs() < Real::scaled(1, -56) * (Real::ONE + h.abs()) {
                break;
            }
        }
        let (sinh, cosh) = (h.sinh(), h.cosh());
        let across = self.radius * (e.squared() - Real::ONE).sqrt();
        let pos = self.lowest * (self.radius * (e - cosh)) + self.ahead * (across * sinh);
        let rate = self.motion / (e * cosh - Real::ONE);
        let vel = (self.ahead * (across * cosh) - self.lowest * (self.radius * sinh)) * rate;
        State { pos, vel }
    }
}

/// Any orbit that doesn't fall straight down.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Conic {
    Closed(Orbit),
    Open(Hyperbola),
}

impl Conic {
    /// `None` if it falls straight down, or escapes exactly.
    pub fn from_state(mu: Real, state: State, tick: Tick) -> Option<Self> {
        match Orbit::from_state(mu, state, tick) {
            Some(orbit) => Some(Self::Closed(orbit)),
            None => Hyperbola::from_state(mu, state, tick).map(Self::Open),
        }
    }

    pub fn at(&self, tick: Tick) -> State {
        match self {
            Self::Closed(orbit) => orbit.at(tick),
            Self::Open(hyperbola) => hyperbola.at(tick),
        }
    }

    /// The first tick from `after` on at which it is at its lowest point, if it gets
    /// there again.
    pub fn next_lowest(&self, after: Tick) -> Option<Tick> {
        match self {
            Self::Closed(orbit) => Some(orbit.next_lowest(after)),
            Self::Open(hyperbola) => hyperbola.lowest_tick().filter(|&t| t >= after),
        }
    }

    /// Square to the plane it goes round in.
    pub fn normal(&self) -> Vec3 {
        match self {
            Self::Closed(orbit) => orbit.normal(),
            Self::Open(hyperbola) => hyperbola.normal(),
        }
    }
}

/// Turns per tick, from Kepler's third law.
fn mean_motion(mu: Real, radius: Real) -> Real {
    (mu / radius).sqrt() / (radius * Real::TAU)
}

/// The acceleration at `pos`, in mm per tick².
pub fn gravity(mu: Real, pos: Vec3) -> Vec3 {
    let squared = pos.dot(pos);
    pos * -(mu / (squared * squared.sqrt()))
}

/// Something moved tick by tick, with velocity Verlet. Kept in integers: positions in
/// units of 2^-10 mm, speeds in units of 2^-44 mm per tick.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct FreeBody {
    pos: [i64; 3],
    vel: [i64; 3],
}

/// Leaves room for 9 billion km, so that even a ship that is never stopped takes weeks
/// of game time to get out of range.
const POS_BITS: i32 = 10;
const VEL_BITS: i32 = 44;

impl FreeBody {
    /// Panics if it is further than about 9 billion km away, or faster than
    /// about thirty thousand km/s.
    #[track_caller]
    pub fn new(state: State) -> Self {
        Self {
            pos: to_units(state.pos, POS_BITS),
            vel: to_units(state.vel, VEL_BITS),
        }
    }

    pub fn state(&self) -> State {
        State {
            pos: from_units(self.pos, POS_BITS),
            vel: from_units(self.vel, VEL_BITS),
        }
    }

    /// Runs `ticks` steps. `acceleration` gives mm per tick² at a position, and must
    /// depend on nothing else. Any way of splitting up the ticks gives the same.
    pub fn run(&mut self, ticks: Tick, acceleration: impl Fn(Vec3) -> Vec3) {
        // Half of the speed gained in a whole tick at this position.
        let half_gain = |pos| to_units(acceleration(pos) * Real::HALF, VEL_BITS);
        let mut gain = half_gain(self.state().pos);
        for _ in 0..ticks {
            for (i, gain) in gain.into_iter().enumerate() {
                self.vel[i] += gain;
                // Rounded to nearest, with ties away from zero, so that errors don't
                // add up in one direction.
                let shift = VEL_BITS - POS_BITS;
                let moved = (self.vel[i].unsigned_abs() + (1 << (shift - 1))) >> shift;
                self.pos[i] += moved as i64 * self.vel[i].signum();
            }
            gain = half_gain(from_units(self.pos, POS_BITS));
            for (vel, gain) in self.vel.iter_mut().zip(gain) {
                *vel += gain;
            }
        }
    }

    /// Runs one step, like [`run`](Self::run), with a push of `push` mm per tick² all
    /// through it as well.
    pub fn step(&mut self, push: Vec3, acceleration: impl Fn(Vec3) -> Vec3) {
        let half_gain = |pos| to_units((acceleration(pos) + push) * Real::HALF, VEL_BITS);
        let gain = half_gain(self.state().pos);
        for (i, gain) in gain.into_iter().enumerate() {
            self.vel[i] += gain;
            let shift = VEL_BITS - POS_BITS;
            let moved = (self.vel[i].unsigned_abs() + (1 << (shift - 1))) >> shift;
            self.pos[i] += moved as i64 * self.vel[i].signum();
        }
        let gain = half_gain(from_units(self.pos, POS_BITS));
        for (vel, gain) in self.vel.iter_mut().zip(gain) {
            *vel += gain;
        }
    }
}

#[track_caller]
fn to_units(v: Vec3, bits: i32) -> [i64; 3] {
    [v.x, v.y, v.z].map(|c| i64::try_from(c.to_scaled(bits)).expect("in range"))
}

fn from_units(v: [i64; 3], bits: i32) -> Vec3 {
    let [x, y, z] = v.map(|c| Real::scaled(c.into(), -bits));
    Vec3::new(x, y, z)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    /// Solum's.
    fn mu() -> Real {
        mu_per_tick(4_018_000_000_000)
    }

    fn km(n: i64) -> Real {
        Real::from_int(n * 1_000_000)
    }

    fn far_apart(a: State, b: State) -> (Real, Real) {
        ((a.pos - b.pos).length(), (a.vel - b.vel).length())
    }

    #[test]
    fn a_circle_keeps_its_height_and_speed() {
        let orbit = Orbit::circular(mu(), km(704), Angle::ZERO);
        // 2 pi sqrt(r³ / mu) is 1851.5 s.
        assert_eq!(orbit.period() / TICKS_PER_SECOND, 1851);
        for tick in [0, 1, 1000, 12_345_678, Tick::MAX] {
            let State { pos, vel } = orbit.at(tick);
            assert_eq!(pos.length().to_int(), km(704).to_int());
            // 2389 m/s is 39817 mm per tick.
            assert_eq!(vel.length().to_int(), 39_817);
            assert!(pos.dot(vel).abs() < Real::ONE);
        }
        let quarter = orbit.at(orbit.period() / 4).pos;
        assert!(quarter.z < -km(703), "anticlockwise from the north");
    }

    /// The first exit test of milestone 5: a million ticks, about nine orbits.
    #[test]
    #[cfg_attr(debug_assertions, ignore)]
    fn a_million_ticks_of_verlet_stay_on_the_kepler_orbit() {
        const TOLERANCE_MM: i64 = 100;
        let low = Orbit::circular(mu(), km(704), Angle::from_degrees(20));
        // Tilted, and up to 2400 km out, towards Pulvaris.
        let mut state = low.at(0);
        state.vel = state.vel * Real::from_ratio(124, 100);
        state.vel.y = Real::from_int(9000);
        let high = Orbit::from_state(mu(), state, 0).unwrap();
        assert!(high.eccentricity() > Real::from_ratio(1, 2));

        for (name, orbit) in [("low", low), ("high", high)] {
            let mut body = FreeBody::new(orbit.at(0));
            let mut worst = Real::ZERO;
            for tick in (10_000..=1_000_000).step_by(10_000) {
                body.run(10_000, |pos| gravity(mu(), pos));
                worst = worst.max(far_apart(body.state(), orbit.at(tick)).0);
            }
            println!("{name}: at most {} mm off", worst.to_int());
            assert!(worst < Real::from_int(TOLERANCE_MM), "{name}: {worst:?}");
        }
    }

    #[test]
    fn runs_can_be_split_anywhere() {
        let start = FreeBody::new(Orbit::circular(mu(), km(704), Angle::ZERO).at(0));
        let pull = |pos| gravity(mu(), pos);
        let mut whole = start;
        whole.run(1000, pull);
        let mut parts = start;
        for ticks in [1, 0, 2, 600, 397] {
            parts.run(ticks, pull);
        }
        assert_eq!(whole, parts);
        // Saved states depend on these bits.
        assert_eq!(crate::world::hash::stable_hash(&whole), BITS_AFTER_1000);
    }
    const BITS_AFTER_1000: u64 = 8_751_696_113_621_549_212;

    #[test]
    fn open_orbits_are_refused() {
        let circle = Orbit::circular(mu(), km(704), Angle::ZERO).at(0);
        let faster = |percent| State {
            vel: circle.vel * Real::from_ratio(percent, 100),
            ..circle
        };
        // Escape speed is the square root of 2 times that of a circle.
        assert!(Orbit::from_state(mu(), faster(141), 0).is_some());
        assert!(Orbit::from_state(mu(), faster(142), 0).is_none());
        assert!(Orbit::from_state(mu(), faster(0), 0).is_none());
    }

    #[test]
    fn escaping_follows_a_hyperbola() {
        let circle = Orbit::circular(mu(), km(704), Angle::from_degrees(10)).at(0);
        let mut state = circle;
        state.vel = state.vel * Real::from_ratio(160, 100);
        state.vel.y = Real::from_int(5000);
        let Some(Conic::Open(open)) = Conic::from_state(mu(), state, 1000) else {
            panic!("not open");
        };
        assert!(open.eccentricity() > Real::ONE);
        let (off, slip) = far_apart(open.at(1000), state);
        assert!(
            off < Real::scaled(1, -8) && slip < Real::scaled(1, -20),
            "{off:?} {slip:?}"
        );
        // Verlet agrees for an hour, through the lowest point and out to many radii.
        let mut body = FreeBody::new(state);
        for tick in (1000..=217_000).step_by(6000).skip(1) {
            body.run(6000, |pos| gravity(mu(), pos));
            let (off, _) = far_apart(body.state(), open.at(tick));
            assert!(off < Real::from_int(200), "{tick}: {off:?}");
        }
        // Before the epoch too, and from the other side.
        let earlier = open.at(0);
        let again = Hyperbola::from_state(mu(), earlier, 0).unwrap();
        let (off, slip) = far_apart(again.at(1000), state);
        assert!(
            off < Real::ONE && slip < Real::scaled(1, -10),
            "{off:?} {slip:?}"
        );
        assert!(Hyperbola::from_state(mu(), circle, 0).is_none());
        assert!(matches!(
            Conic::from_state(mu(), circle, 0),
            Some(Conic::Closed(_))
        ));
    }

    proptest! {
        /// Position and speed, to elements, and back, at any time before or after.
        #[test]
        fn elements_survive_the_round_trip(
            distance in 650i64..3500,
            direction in prop::array::uniform3(-1000i64..1000),
            percent in 30i64..139,
            tick in 0u64..1 << 50,
            later in 0u64..10_000_000,
        ) {
            let direction = Vec3::new(
                Real::from_int(direction[0]),
                Real::from_int(direction[1]),
                Real::from_int(direction[2]),
            );
            let pos = Vec3::new(km(distance), km(100), Real::ZERO);
            prop_assume!(pos.cross(direction).length() > km(50_000));
            let circular = (mu() / pos.length()).sqrt();
            let vel = direction.unit() * (circular * Real::from_ratio(percent, 100));
            let state = State { pos, vel };
            let orbit = Orbit::from_state(mu(), state, tick).unwrap();
            let (off, slip) = far_apart(orbit.at(tick), state);
            prop_assert!(off < Real::scaled(1, -10) && slip < Real::scaled(1, -20), "{off:?} {slip:?}");

            let other = orbit.at(tick + later);
            let again = Orbit::from_state(mu(), other, tick + later).unwrap();
            let (off, slip) = far_apart(again.at(tick), state);
            prop_assert!(off < Real::scaled(1, -5) && slip < Real::scaled(1, -15), "{off:?} {slip:?}");
            // Energy is what the size of the orbit says it is.
            let energy = |s: State| s.vel.dot(s.vel) * Real::HALF - mu() / s.pos.length();
            let ratio = energy(other) / energy(state);
            prop_assert!((ratio - Real::ONE).abs() < Real::scaled(1, -45));
        }
    }
}
