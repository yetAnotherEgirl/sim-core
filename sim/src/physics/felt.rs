//! Felt gravity: what something loose feels in a frame that may accelerate and turn,
//! such as the floor of a ship's ring, or the ground of a turning planet.
//!
//! In a frame whose origin accelerates by `a` besides gravity, turning at ω that changes
//! by α, something at r moving at v relative to it feels
//!
//! g_felt = g - a - ω × (ω × r) - 2 ω × v - α × r
//!
//! the last three being centrifugal, Coriolis and the spin-up (Euler) terms. The first two
//! are the same everywhere in a small frame, and are given together as `uniform`. Exact
//! maths, in mm and ticks, so it adds nothing that differs between platforms.

use crate::maths_types::real::{Real, Vec3};

/// How a frame moves, along its own axes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FrameMotion {
    /// Gravity at the origin less the acceleration of the origin, in mm per tick².
    pub uniform: Vec3,
    /// How fast the frame turns, in radians per tick.
    pub spin: Vec3,
    /// How fast that changes, in radians per tick².
    pub spin_change: Vec3,
}

impl FrameMotion {
    /// What something at `at` (mm) moving at `vel` (mm per tick) feels, in mm per tick².
    pub fn felt(&self, at: Vec3, vel: Vec3) -> Vec3 {
        let w = self.spin;
        self.uniform - w.cross(w.cross(at)) - w.cross(vel) * Real::TWO - self.spin_change.cross(at)
    }

    /// The same motion along other axes: those whose directions, in these axes, are
    /// `x`, `y` and `z`.
    pub fn along(&self, [x, y, z]: [Vec3; 3]) -> Self {
        let turn = |v: Vec3| Vec3::new(v.dot(x), v.dot(y), v.dot(z));
        Self {
            uniform: turn(self.uniform),
            spin: turn(self.spin),
            spin_change: turn(self.spin_change),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_spinning_floor_feels_like_gravity() {
        // 1 rad/s at 10 m: 10 m/s² outwards, and sideways for something moving out.
        let per_tick = Real::from_ratio(1, 60);
        let frame = FrameMotion {
            spin: Vec3::Y * per_tick,
            ..FrameMotion::default()
        };
        let at = Vec3::new(Real::from_int(10_000), Real::ZERO, Real::ZERO);
        let felt = frame.felt(at, Vec3::default());
        let per_second = |a: Real| (a * Real::from_int(3600)).to_int();
        assert_eq!(per_second(felt.x), 10_000);
        assert_eq!(per_second(felt.z), 0);
        // Moving outwards at 1 m/s: Coriolis pushes it back against the spin, 2 m/s².
        let out = Vec3::X * Real::from_ratio(1000, 60);
        let felt = frame.felt(at, out);
        assert_eq!(per_second(felt.z), 2000);
        // Spinning up, the floor pushes forward: what is left behind feels it.
        let frame = FrameMotion {
            spin_change: Vec3::Y * per_tick * per_tick,
            ..FrameMotion::default()
        };
        assert_eq!(per_second(frame.felt(at, Vec3::default()).z), 10_000);
    }
}
