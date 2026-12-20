//! One tick of rigid-body physics with rapier, the only part of the simulation with
//! floats in it. Nothing float is kept: a rapier world is built from the integer state,
//! with bodies and colliders added in a fixed order, stepped once, and read back rounded
//! to integers. rapier's `enhanced-determinism` makes the step itself the same on every
//! platform, and starting over every tick makes saves, loads and lazy runs exact, as no
//! hidden state (warm starts, sleeping, contact caches) carries over.
//!
//! The one thing kept between ticks is the compound shapes of ships, as building one
//! (with its tree of parts) is a good part of a tick's cost. A shape never changes once
//! built and is made from nothing but its boxes, so a kept one is the same as a new one.
//!
//! Integers become floats only by exact conversions (each below 2^53) and plain
//! arithmetic, never by functions that differ between platforms.

#![allow(clippy::float_arithmetic, clippy::disallowed_types)]

use super::{Cuboid, Field, Moved, Mover, Rigid, Shape, Solid};
use crate::maths_types::time::TICKS_PER_SECOND;
use rapier3d_f64::glamx::{DQuat, DVec3};
use rapier3d_f64::math::Pose;
use rapier3d_f64::prelude::*;
use std::cell::RefCell;

/// Compound shapes kept, per thread, the latest used first.
const SHAPES_KEPT: usize = 16;

thread_local! {
    static SHAPES: RefCell<Vec<(Vec<Cuboid>, SharedShape)>> = const { RefCell::new(Vec::new()) };
}

/// The compound shape of some boxes, kept from before if it was made lately.
fn compound(boxes: &[Cuboid]) -> SharedShape {
    SHAPES.with_borrow_mut(|kept| {
        if let Some(i) = kept.iter().position(|(b, _)| b == boxes) {
            let found = kept.remove(i);
            let shape = found.1.clone();
            kept.insert(0, found);
            return shape;
        }
        let parts = boxes
            .iter()
            .map(|b| {
                let half = metres(b.half);
                let pose = Pose::from_parts(metres(b.centre), DQuat::IDENTITY);
                (pose, SharedShape::cuboid(half.x, half.y, half.z))
            })
            .collect();
        let shape = SharedShape::compound(parts);
        kept.insert(0, (boxes.to_vec(), shape.clone()));
        kept.truncate(SHAPES_KEPT);
        shape
    })
}

const MICRO: f64 = 1e-6;
/// 2^-62, exactly.
const UNIT: f64 = 1.0 / 4_611_686_018_427_387_904.0;

fn metres(v: [i64; 3]) -> DVec3 {
    DVec3::new(v[0] as f64, v[1] as f64, v[2] as f64) * MICRO
}

fn quat(q: [i64; 4]) -> DQuat {
    let [w, x, y, z] = q.map(|c| c as f64 * UNIT);
    DQuat::from_xyzw(x, y, z, w).normalize()
}

fn micro(v: DVec3) -> [i64; 3] {
    [v.x, v.y, v.z].map(|c| (c / MICRO).round() as i64)
}

fn units(q: DQuat) -> [i64; 4] {
    // One sign for each rotation, so that the same one is stored the same way.
    let q = if q.w < 0.0 { -q } else { q };
    [q.w, q.x, q.y, q.z].map(|c| (c / UNIT).round() as i64)
}

fn collider(shape: &Shape) -> ColliderBuilder {
    match shape {
        Shape::Ball { radius } => ColliderBuilder::ball(*radius as f64 * MICRO),
        Shape::Boxes(boxes) => ColliderBuilder::new(compound(boxes)),
    }
}

/// Moves every mover on by one tick, among the solids, which don't move.
pub(super) fn step(solids: &[Solid], fields: &[Field], movers: &[Mover]) -> Vec<Moved> {
    let mut world = PhysicsWorld::new();
    world.gravity = DVec3::ZERO;
    let parameters = &mut world.integration_parameters;
    parameters.dt = 1.0 / TICKS_PER_SECOND as f64;
    // Each tick starts without the impulses of the last, so resting contacts need more
    // passes to hold things up without sinking in.
    parameters.num_solver_iterations = 8;
    parameters.num_internal_stabilization_iterations = 4;
    parameters.normalized_allowed_linear_error = 0.001;
    let ground = world.insert_body(RigidBodyBuilder::fixed());
    for solid in solids {
        let half = metres(solid.half);
        let pose = Pose::from_parts(metres(solid.centre), quat(solid.turn));
        let shape = ColliderBuilder::cuboid(half.x, half.y, half.z)
            .position(pose)
            .friction(0.8)
            // So that what slides on it takes its own.
            .friction_combine_rule(CoefficientCombineRule::Min);
        world.insert_collider(shape, Some(ground));
    }
    for field in fields {
        let [nx, nz] = field.cells.map(|n| n + 1);
        // Column-major, with rows along z and columns along x.
        let mut heights = Vec::with_capacity(nx * nz);
        for x in 0..nx {
            for z in 0..nz {
                heights.push(field.heights[z * nx + x] as f64 * MICRO);
            }
        }
        let [sx, sz] = field.cells.map(|n| (n as i64 * field.cell) as f64 * MICRO);
        // Without fixing the edges between triangles, a ball resting where they meet
        // is pushed sideways.
        let shape = ColliderBuilder::heightfield_with_flags(
            rapier3d_f64::parry::utils::Array2::new(nz, nx, heights),
            DVec3::new(sx, 1.0, sz),
            HeightFieldFlags::FIX_INTERNAL_EDGES,
        )
        .position(Pose::from_parts(metres(field.centre), DQuat::IDENTITY))
        .friction(0.8)
        .friction_combine_rule(CoefficientCombineRule::Min);
        world.insert_collider(shape, Some(ground));
    }
    let mut handles = Vec::with_capacity(movers.len());
    for mover in movers {
        let rigid = &mover.rigid;
        let pose = Pose::from_parts(metres(rigid.at), quat(rigid.turn));
        let mut body = RigidBodyBuilder::dynamic()
            .pose(pose)
            .linvel(metres(rigid.vel))
            .angvel(metres(rigid.spin))
            .can_sleep(false);
        if mover.upright {
            body = body.lock_rotations();
        }
        let mass = mover.mass_g as f64 * 1e-3;
        let friction = if mover.slippery { 0.0 } else { 0.8 };
        let shape = collider(&mover.shape).mass(mass).friction(friction);
        let (body, collider) = world.insert(body, shape);
        // As a force, so that contacts and friction see it within the step.
        world.bodies[body].add_force(metres(mover.accel) * mass, true);
        handles.push((body, collider));
    }
    world.step();
    movers
        .iter()
        .zip(handles)
        .map(|(mover, (body, collider))| {
            let moved = &world.bodies[body];
            let rigid = Rigid {
                at: micro(moved.translation()),
                vel: micro(moved.linvel()),
                turn: match mover.upright {
                    true => mover.rigid.turn,
                    false => units(*moved.rotation()),
                },
                spin: match mover.upright {
                    true => [0; 3],
                    false => micro(moved.angvel()),
                },
            };
            let up = -metres(mover.felt);
            let grounded = up.length() > 0.0
                && world.narrow_phase.contact_pairs_with(collider).any(|pair| {
                    let PairContacts::Rigid(contacts) = &pair.contacts else {
                        return false;
                    };
                    // The normal points from the first collider to the second.
                    let sign = if pair.collider1 == collider {
                        -1.0
                    } else {
                        1.0
                    };
                    contacts.manifolds.iter().any(|m| {
                        !m.points.is_empty() && (m.data.normal * sign).dot(up.normalize()) > 0.5
                    })
                });
            Moved { rigid, grounded }
        })
        .collect()
}
