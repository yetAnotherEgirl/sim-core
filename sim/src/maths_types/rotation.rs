//! Rotations in three dimensions, for the attitude of ships and what is aboard.
//!
//! Worked out with [`Real`]s. State that is kept from tick to tick stores them as
//! integers with a fixed unit: see [`Quat::to_units`].

use crate::maths_types::real::{Angle, Real, Vec3};
use serde::{Deserialize, Serialize};
use std::ops::Mul;

/// A unit quaternion: a turn by some angle around some axis.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Quat {
    pub w: Real,
    pub x: Real,
    pub y: Real,
    pub z: Real,
}

/// Units of a stored quaternion: 2^-62, so that 1 still fits.
const UNIT_BITS: i32 = 62;

impl Quat {
    pub const IDENTITY: Self = Self {
        w: Real::ONE,
        x: Real::ZERO,
        y: Real::ZERO,
        z: Real::ZERO,
    };

    /// A turn by `angle` anticlockwise around a unit `axis`, seen from where it points.
    pub fn around(axis: Vec3, angle: Angle) -> Self {
        let half = Angle(angle.0 / 2);
        // Half of more than a half turn is more than a quarter.
        let (sin, cos) = half.sin_cos();
        Self {
            w: cos,
            x: axis.x * sin,
            y: axis.y * sin,
            z: axis.z * sin,
        }
    }

    /// The turn that takes the axes x, y and z to these unit vectors, which must be at
    /// right angles to each other, as x × y = z.
    pub fn from_axes(x: Vec3, y: Vec3, z: Vec3) -> Self {
        // Shepperd's method: from the largest of the four, so nothing is divided by little.
        let trace = x.x + y.y + z.z;
        let quarter = Real::from_ratio(1, 4);
        let q = if trace > Real::ZERO {
            let s = (trace + Real::ONE).sqrt() * Real::TWO;
            Self {
                w: quarter * s,
                x: (y.z - z.y) / s,
                y: (z.x - x.z) / s,
                z: (x.y - y.x) / s,
            }
        } else if x.x > y.y && x.x > z.z {
            let s = (Real::ONE + x.x - y.y - z.z).sqrt() * Real::TWO;
            Self {
                w: (y.z - z.y) / s,
                x: quarter * s,
                y: (y.x + x.y) / s,
                z: (z.x + x.z) / s,
            }
        } else if y.y > z.z {
            let s = (Real::ONE + y.y - x.x - z.z).sqrt() * Real::TWO;
            Self {
                w: (z.x - x.z) / s,
                x: (y.x + x.y) / s,
                y: quarter * s,
                z: (z.y + y.z) / s,
            }
        } else {
            let s = (Real::ONE + z.z - x.x - y.y).sqrt() * Real::TWO;
            Self {
                w: (x.y - y.x) / s,
                x: (z.x + x.z) / s,
                y: (z.y + y.z) / s,
                z: quarter * s,
            }
        };
        q.normalized()
    }

    /// The smallest turn that takes the unit vector `from` to the unit vector `to`.
    /// Opposite vectors are turned around an axis across `from`.
    pub fn between(from: Vec3, to: Vec3) -> Self {
        let cos = from.dot(to);
        if cos < Real::scaled(1, -40) - Real::ONE {
            let across = from.cross(Vec3::X);
            let across = if across.length() < Real::HALF {
                from.cross(Vec3::Z)
            } else {
                across
            };
            return Self::around(across.unit(), Angle::HALF);
        }
        let axis = from.cross(to);
        Self {
            w: Real::ONE + cos,
            x: axis.x,
            y: axis.y,
            z: axis.z,
        }
        .normalized()
    }

    fn vector(self) -> Vec3 {
        Vec3::new(self.x, self.y, self.z)
    }

    pub fn conjugate(self) -> Self {
        Self {
            w: self.w,
            x: -self.x,
            y: -self.y,
            z: -self.z,
        }
    }

    /// Panics if it is zero.
    #[track_caller]
    pub fn normalized(self) -> Self {
        let size = (self.w.squared() + self.vector().dot(self.vector())).sqrt();
        let inverse = Real::ONE / size;
        Self {
            w: self.w * inverse,
            x: self.x * inverse,
            y: self.y * inverse,
            z: self.z * inverse,
        }
    }

    /// Turns a vector.
    pub fn rotate(self, v: Vec3) -> Vec3 {
        // v + 2w (u × v) + 2u × (u × v)
        let u = self.vector();
        let t = u.cross(v) * Real::TWO;
        v + t * self.w + u.cross(t)
    }

    /// After turning at `spin` radians per tick, around axes fixed in space, for one
    /// tick. Stays a unit quaternion.
    pub fn spun(self, spin: Vec3) -> Self {
        let half = spin * Real::HALF;
        let turn = Self {
            w: Real::ZERO,
            x: half.x,
            y: half.y,
            z: half.z,
        } * self;
        Self {
            w: self.w + turn.w,
            x: self.x + turn.x,
            y: self.y + turn.y,
            z: self.z + turn.z,
        }
        .normalized()
    }

    /// As integers in units of 2^-62, for keeping in a state.
    pub fn to_units(self) -> [i64; 4] {
        [self.w, self.x, self.y, self.z].map(|c| c.to_scaled(UNIT_BITS) as i64)
    }

    pub fn from_units(units: [i64; 4]) -> Self {
        let [w, x, y, z] = units.map(|c| Real::scaled(c.into(), -UNIT_BITS));
        Self { w, x, y, z }
    }
}

impl Mul for Quat {
    type Output = Self;

    /// Turns by `rhs`, then by `self`.
    fn mul(self, rhs: Self) -> Self {
        let (a, b) = (self.vector(), rhs.vector());
        let v = b * self.w + a * rhs.w + a.cross(b);
        Self {
            w: self.w * rhs.w - a.dot(b),
            x: v.x,
            y: v.y,
            z: v.z,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: Vec3, b: Vec3) -> bool {
        (a - b).length() < Real::scaled(1, -50)
    }

    #[test]
    fn turns_as_vectors_do() {
        // As `Vec3::turned`: anticlockwise around y, seen from above.
        for degrees in [0, 30, 90, 200, -45] {
            let angle = Angle::from_degrees(degrees);
            let q = Quat::around(Vec3::Y, angle);
            let v = Vec3::new(Real::ONE, Real::TWO, -Real::HALF);
            assert!(close(q.rotate(v), v.turned(angle)), "{degrees}");
        }
        let q = Quat::between(Vec3::Y, Vec3::X);
        assert!(close(q.rotate(Vec3::Y), Vec3::X));
        let flip = Quat::between(Vec3::Y, -Vec3::Y);
        assert!(close(flip.rotate(Vec3::Y), -Vec3::Y));
        let both = q * flip;
        assert!(close(both.rotate(Vec3::Y), q.rotate(-Vec3::Y)));
        assert!(close(
            both.conjugate().rotate(both.rotate(Vec3::Z)),
            Vec3::Z
        ));
    }

    #[test]
    fn spinning_adds_up_to_a_turn() {
        // A quarter turn around z in 1000 ticks.
        let rate = Real::PI / Real::TWO / Real::from_int(1000);
        let mut q = Quat::IDENTITY;
        for _ in 0..1000 {
            q = q.spun(Vec3::Z * rate);
        }
        let turned = q.rotate(Vec3::X);
        assert!(
            (turned - Vec3::Y).length() < Real::scaled(1, -15),
            "{turned:?}"
        );
        let back = Quat::from_units(q.to_units());
        assert!(close(back.rotate(Vec3::X), turned));
    }

    #[test]
    fn turns_rebuilt_from_their_axes() {
        for (axis, degrees) in [
            (Vec3::Y, 30),
            (Vec3::X, 170),
            (Vec3::Z, -100),
            (Vec3::Y, 180),
        ] {
            let q = Quat::around(axis, Angle::from_degrees(degrees));
            let [x, y, z] = [Vec3::X, Vec3::Y, Vec3::Z].map(|v| q.rotate(v));
            let back = Quat::from_axes(x, y, z);
            for v in [Vec3::X, Vec3::Y, Vec3::Z] {
                let miss = (back.rotate(v) - q.rotate(v)).length();
                assert!(miss < Real::scaled(1, -50), "{axis:?} {degrees}");
            }
        }
    }
}
