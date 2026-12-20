//! Docking through the physics bubble. A ship that reaches the point above its pad is
//! taken off rails and moved by physics, in the frame of the pad, for a fixed time: its
//! thrusters hold it level and bring it down onto the pad, which it stands on by contact.
//! Then it is put back on rails, standing exactly on the pad, if it got there.
//!
//! The time is fixed so that docking ends at a tick known in advance, which is when the
//! world links the hold to the pad.

use super::design::ShipData;
use super::flight::Report;
use super::{Motion, Ship};
use crate::maths_types::real::{Real, Vec3};
use crate::maths_types::rotation::Quat;
use crate::maths_types::time::{TICKS_PER_SECOND, Tick};
use crate::objects::EntityId;
use crate::orbits::bodies::{Bodies, Place};
use crate::orbits::orbit::State;
use crate::physics::bubble::ground_motion;
use crate::physics::{self, Cuboid, Mover, ONE, Rigid, Shape, Solid, micro_per_second};
use crate::world::layout::Pad;

/// How long docking takes.
pub const DOCKING: Tick = 90 * TICKS_PER_SECOND;

/// mm. Close enough to the middle of the pad to stand on it.
const ON_PAD: i64 = 1500;
/// mm. How far above the pad it may be, still touching it.
const ABOVE: i64 = 300;
/// Slow enough to have stopped: 30 mm/s, as 30 mm per this many ticks.
const STOPPED_TICKS: i64 = 60;

/// Horizontal control: a spring and damper with a period of about 12 s, critically
/// damped, in units of ticks: ω² and 2ω for ω = 0.5 rad/s.
fn horizontal(at: Vec3, vel: Vec3) -> Vec3 {
    let k = Real::from_ratio(1, 14_400);
    let c = Real::from_ratio(1, 60);
    Vec3::new(-(at.x * k + vel.x * c), Real::ZERO, -(at.z * k + vel.z * c))
}

/// Vertical control: sinks at a fifth of its height each second, between 0.3 and 3 m/s,
/// reaching that speed within half a second.
fn vertical(height: Real, speed: Real) -> Real {
    let wanted = (height / Real::from_int(300))
        .min(Real::from_int(50))
        .max(Real::from_int(5));
    (-wanted - speed) / Real::from_int(30)
}

/// Where the ship is relative to the body, given where it is relative to the pad.
pub(super) fn state(
    bodies: &Bodies,
    place: Place,
    axes: [i64; 4],
    rigid: &Rigid,
    tick: Tick,
) -> State {
    let pad = bodies.place_state(place, tick, place.body);
    let axes = Quat::from_units(axes);
    let facing = bodies.facing(place.body, tick);
    let offset = axes.rotate(rigid.pos()).turned(facing);
    let vel = axes.rotate(rigid.velocity()).turned(facing);
    let rate = bodies.spin_rate(place.body);
    let turning = Vec3::new(offset.z * rate, Real::ZERO, -offset.x * rate);
    State {
        pos: pad.pos + offset,
        vel: pad.vel + vel + turning,
    }
}

impl Ship {
    /// Goes from flying to docking at a pad.
    pub(crate) fn start_docking(
        &mut self,
        now: Tick,
        bodies: &Bodies,
        pad_id: EntityId,
        pad: &Pad,
        axes: [i64; 4],
    ) {
        let (frame, state) = self.state(bodies, now);
        let place = pad.place;
        let still = |body, state: State| {
            let centre = bodies.state(body, now);
            (centre.pos + state.pos, centre.vel + state.vel)
        };
        let (at, vel) = still(frame, state);
        let (pad_at, pad_vel) = still(place.body, bodies.place_state(place, now, place.body));
        let offset = at - pad_at;
        let rate = bodies.spin_rate(place.body);
        let turning = Vec3::new(offset.z * rate, Real::ZERO, -offset.x * rate);
        let back = -bodies.facing(place.body, now);
        let into = Quat::from_units(axes).conjugate();
        let local = into.rotate(offset.turned(back));
        let local_vel = into.rotate((vel - pad_vel - turning).turned(back));
        let mut rigid = Rigid::at_rest(micro_per_second(local, 1000));
        rigid.set_velocity(local_vel);
        self.motion = Motion::Docking {
            pad: pad_id,
            place,
            axes,
            rigid,
        };
    }

    /// From docking back to flying, at the same place and speed.
    pub(crate) fn leave_physics(&mut self, now: Tick, bodies: &Bodies) {
        let Motion::Docking { place, axes, .. } = self.motion else {
            return;
        };
        let (frame, state) = self.state(bodies, now);
        let facing = Quat::around(Vec3::Y, bodies.facing(place.body, now));
        let turn = facing * Quat::from_units(axes);
        let spin = Vec3::Y * bodies.spin_rate(place.body);
        let attitude = super::Attitude::new(turn, spin);
        self.motion = super::flight::flying(frame, state, attitude);
    }

    /// Standing on the pad, back on rails, if it is close enough to it and has stopped.
    pub(crate) fn settle_docking(&self) -> Option<Motion> {
        let Motion::Docking {
            pad,
            place,
            axes,
            rigid,
        } = self.motion
        else {
            return None;
        };
        let at = rigid.pos();
        let across = Vec3::new(at.x, Real::ZERO, at.z).length();
        let is_on = across <= Real::from_int(ON_PAD)
            && at.y.abs() <= Real::from_int(ABOVE)
            && rigid.velocity().length() <= Real::from_ratio(30, STOPPED_TICKS);
        is_on.then_some(Motion::Landed {
            place,
            turn: axes,
            pad: Some(pad),
        })
    }

    /// Wherever docking left it: on the ground beside the pad, or in the air above it.
    pub(crate) fn settle_docking_anyway(&mut self) {
        let Motion::Docking {
            place, axes, rigid, ..
        } = self.motion
        else {
            return;
        };
        let at = rigid.pos();
        let beside = Quat::from_units(axes).rotate(Vec3::new(at.x, Real::ZERO, at.z));
        self.motion = Motion::Landed {
            place: Place {
                body: place.body,
                at: place.at + beside.to_pos(),
            },
            turn: axes,
            pad: None,
        };
    }

    /// One tick of docking.
    /// The frame of a pad turns steadily with its body, so this is the same at any tick.
    pub(super) fn dock_step(&mut self, bodies: &Bodies, data: &ShipData) -> Report {
        let Motion::Docking {
            place, axes, rigid, ..
        } = &mut self.motion
        else {
            return Report::default();
        };
        let turn = Quat::from_units(*axes);
        let frame_axes = [Vec3::X, Vec3::Y, Vec3::Z].map(|v| turn.rotate(v));
        let motion = ground_motion(bodies, place.body, Vec3::from(place.at), frame_axes);
        let (at, vel) = (rigid.pos(), rigid.velocity());
        let felt = motion.felt(at, vel);

        let mass = self.specs.mass(self.propellant, self.cargo, data);
        let drive = self.specs.drive(self.mode, data);
        let most = drive.thrust / mass;
        let wanted = horizontal(at, vel) + Vec3::Y * vertical(at.y, vel.y);
        // Down on the pad, the drive is off and it stands.
        let touching = at.y <= Real::from_int(20);
        let mut push = match touching {
            true => Vec3::default(),
            false => wanted - felt,
        };
        if push.length() > most {
            push = push * (most / push.length());
        }
        // Propellant for the thrust: mass flow is force over exhaust speed.
        let used = (push.length() * mass / drive.exhaust * Real::from_int(1_000_000)).to_int();
        let used = used.max(0) as u64;
        if used > self.propellant {
            push = Vec3::default();
        }
        let used = if push.length().is_zero() { 0 } else { used };
        self.propellant -= used;

        let side = data.block_mm * 1000;
        let half = side / 2;
        let boxes = self.design.blocks.iter().map(|block| {
            let [x, y, z] = block.at.map(i64::from);
            Cuboid {
                centre: [x * side, y * side + half, z * side],
                half: [half; 3],
            }
        });
        let mover = Mover {
            rigid: *rigid,
            shape: Shape::Boxes(boxes.collect()),
            mass_g: (mass * Real::from_int(1000)).to_int(),
            upright: true,
            slippery: false,
            accel: micro_per_second(felt + push, 3_600_000),
            felt: micro_per_second(felt, 3_600_000),
        };
        // The top of the pad, and the ground around it, are at y = 0.
        let floor = Solid {
            centre: [0, -1_000_000, 0],
            half: [50_000_000, 1_000_000, 50_000_000],
            turn: [ONE, 0, 0, 0],
        };
        let moved = physics::step(&[floor], &[], &[mover]);
        *rigid = moved[0].rigid;
        Report {
            thrust: push.length(),
            used,
            ..Report::default()
        }
    }
}
