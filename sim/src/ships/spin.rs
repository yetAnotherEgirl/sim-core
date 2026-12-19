//! How a ring turns: towards a target rate with a fixed angular acceleration, then
//! steadily. Its angle at any tick is a closed form in integers, so a ring that turns for
//! days costs nothing to look up, and is the same however it is looked at.
//!
//! Each tick the rate changes first, then the angle moves by the new rate, as in the
//! integrators elsewhere.

use crate::maths_types::real::{Angle, Real};
use crate::maths_types::time::{TICKS_PER_SECOND, Tick};
use serde::{Deserialize, Serialize};

/// Rates are in 2^-64 turns per tick, and accelerations in 2^-64 turns per tick².
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Spin {
    /// When the rate last began to change.
    pub since: Tick,
    /// At `since`.
    pub angle: Angle,
    pub rate: i64,
    pub target: i64,
    /// Always at least 0.
    pub accel: i64,
}

/// A rate from revolutions per minute.
pub fn from_rpm(rpm: i64) -> i64 {
    let per_tick = 60 * TICKS_PER_SECOND as i128;
    ((i128::from(rpm) << 64) / per_tick) as i64
}

/// A change of rate from rpm per minute.
pub fn accel_from(rpm_per_minute: i64) -> i64 {
    let per_tick = 60 * TICKS_PER_SECOND as i128;
    ((i128::from(rpm_per_minute) << 64) / (per_tick * per_tick)) as i64
}

/// Radians per tick from a rate.
pub fn radians(rate: i64) -> Real {
    Real::scaled(rate.into(), -64) * Real::TAU
}

impl Spin {
    /// Ticks after `since` with a full change of rate.
    fn full(&self) -> i128 {
        let need = (i128::from(self.target) - i128::from(self.rate)).abs();
        match self.accel {
            0 => 0,
            a => need / i128::from(a),
        }
    }

    /// The rate after `k` ticks.
    fn rate_after(&self, k: i128) -> i64 {
        let need = i128::from(self.target) - i128::from(self.rate);
        let change = (i128::from(self.accel) * k).min(need.abs());
        (i128::from(self.rate) + change * need.signum()) as i64
    }

    /// Its angle and rate at a tick from `since` on.
    pub fn at(&self, tick: Tick) -> (Angle, i64) {
        let dt = i128::from(tick.saturating_sub(self.since));
        if dt == 0 {
            return (self.angle, self.rate);
        }
        let full = self.full();
        let sign = (i128::from(self.target) - i128::from(self.rate)).signum();
        let m = dt.min(full);
        let a = i128::from(self.accel);
        // Σ of the rates of ticks 1 to m, then those after, which are at the target.
        let sum = m * i128::from(self.rate)
            + sign * a * m * (m + 1) / 2
            + (dt - full).max(0) * i128::from(self.target);
        let angle = Angle(self.angle.0.wrapping_add(sum as u64));
        (angle, self.rate_after(dt))
    }

    /// The change of rate during tick `tick`: what the ring's motors turn the ship by.
    pub fn change_during(&self, tick: Tick) -> i64 {
        if tick < self.since {
            return 0;
        }
        let k = i128::from(tick - self.since);
        self.rate_after(k + 1) - self.rate_after(k)
    }

    /// The first tick from which the rate no longer changes.
    pub fn steady_from(&self) -> Tick {
        let need = (i128::from(self.target) - i128::from(self.rate)).abs();
        let ticks = match self.accel {
            0 => 0,
            a => (need + i128::from(a) - 1) / i128::from(a),
        };
        self.since + ticks as Tick
    }

    /// From `now` on, changes its rate towards `target`.
    pub fn set(&mut self, now: Tick, target: i64, accel: i64) {
        let (angle, rate) = self.at(now);
        *self = Self {
            since: now,
            angle,
            rate,
            target,
            accel,
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every tick, as the closed form says it goes.
    fn ticked(spin: &Spin, until: Tick) -> (Angle, i64) {
        let (mut angle, mut rate) = (spin.angle, spin.rate);
        for k in 0..i128::from(until - spin.since) {
            rate = spin.rate_after(k + 1);
            angle = Angle(angle.0.wrapping_add(rate as u64));
        }
        (angle, rate)
    }

    #[test]
    fn the_closed_form_is_every_tick() {
        let mut spin = Spin::default();
        spin.set(100, from_rpm(9), accel_from(3));
        // Three minutes to reach the rate, at 3 rpm a minute.
        let reach = spin.steady_from() - 100;
        assert!((10_799..=10_801).contains(&reach), "{reach}");
        for tick in [
            100, 101, 102, 5000, 10_899, 10_900, 10_901, 20_000, 1_000_000,
        ] {
            assert_eq!(spin.at(tick), ticked(&spin, tick), "{tick}");
        }
        // Slows down to turning the other way, from the middle of speeding up.
        spin.set(3000, from_rpm(-4), accel_from(3));
        for tick in [3000, 3001, 9000, 30_000] {
            assert_eq!(spin.at(tick), ticked(&spin, tick), "{tick}");
        }
        assert_eq!(spin.at(30_000).1, from_rpm(-4));
        let changes: i64 = (3000..30_000).map(|t| spin.change_during(t)).sum();
        assert_eq!(changes, from_rpm(-4) - spin.rate);
    }

    #[test]
    fn steady_turning_goes_round() {
        let spin = Spin {
            rate: from_rpm(1),
            target: from_rpm(1),
            accel: 1,
            ..Spin::default()
        };
        // One turn a minute, but for rounding of the rate.
        let (angle, _) = spin.at(60 * TICKS_PER_SECOND);
        assert!(
            angle.0 < 1 << 20 || angle.0 > u64::MAX - (1 << 20),
            "{angle:?}"
        );
        assert_eq!(spin.change_during(500), 0);
    }
}
