//! Bubbles: how each kind of frame moves, what solid things are in it, one tick of what
//! is loose in it, and the commands about crates and robots.

use super::felt::FrameMotion;
use super::ground::{self, Ground};
use super::{Bubble, Kind, Mover, Rigid, Solid, Thing, ThingId, Walk, micro_per_second, step};
use crate::data::GameData;
use crate::maths_types::real::{Angle, Pos, Real, Vec3};
use crate::maths_types::rotation::Quat;
use crate::maths_types::time::Tick;
use crate::objects::EntityId;
use crate::orbits::bodies::{Bodies, BodyId};
use crate::orbits::orbit::gravity;
use crate::ships::design::ShipData;
use crate::ships::spin::radians;
use crate::ships::{Motion, Ship, flight::PUSH_BITS};
use crate::world::WorldState;
use crate::world::command::{Command, Rejection};
use crate::world::layout::Frame;

/// A robot's fastest walk: 4 m/s, in mm per tick.
fn walk_speed() -> Real {
    Real::from_ratio(4000, 60)
}
/// How hard it can push off the floor to walk: 10 m/s², in mm per tick².
fn walk_push() -> Real {
    Real::from_ratio(10_000, 3600)
}
/// How hard a walking robot holds itself to the floor: 8 m/s², in mm per tick². Without
/// it, walking at full speed in low gravity threw it off every crest and bump.
fn grip() -> Real {
    Real::from_ratio(8_000, 3600)
}
/// Ticks for a robot to reach the speed it wants.
const WALK_TICKS: i64 = 6;
/// What it jumps up with: 3 m/s, in mm per tick.
fn jump_speed() -> Real {
    Real::from_int(50)
}
/// Below these, in µm/s and µrad/s, something standing on the floor comes to rest where
/// it is. Rapier starts afresh every tick, so a resting contact never quite settles by
/// itself; this is a rule of the game, the same however time passes.
const REST_SPEED: i64 = 1000;
const REST_SPIN: i64 = 10_000;
/// What resting things may still creep by in a tick, in µm and units of a quaternion
/// (about 10^-5 radians), and be held where they were. More than this, contacts are
/// still pushing them out of what they sank into.
const CREEP: i64 = 50;
const CREEP_TURN: i64 = 1 << 46;
/// µm. Solids further than this from anything loose are left out.
const SOLIDS_NEAR: i64 = 40_000_000;
/// µm. How far from its origin something can be put in a bubble.
const BUBBLE_SIZE: i64 = 10_000_000_000;
/// Pieces around a ring.
const RING_PIECES: u64 = 48;
/// The floor, walls and ceiling of a ring, in mm: thickness and height inside.
const RING_THICK: i64 = 1000;
const RING_HEIGHT: i64 = 5000;

/// The frame on the ground of a turning body: its origin `origin` (mm, in the fixed frame
/// of the body), with these axes in that frame.
pub(crate) fn ground_motion(
    bodies: &Bodies,
    body: BodyId,
    origin: Vec3,
    axes: [Vec3; 3],
) -> FrameMotion {
    let mu = bodies.get(body).map_or(Real::ZERO, |b| b.mu);
    let w = Vec3::Y * bodies.spin_rate(body);
    // Gravity is the same in the fixed frame and the still one, as it points at the
    // middle; the origin goes round with the body.
    let motion = FrameMotion {
        uniform: gravity(mu, origin) - w.cross(w.cross(origin)),
        spin: w,
        spin_change: Vec3::default(),
    };
    motion.along(axes)
}

fn axes_of(frame: &Frame) -> [Vec3; 3] {
    [frame.x, frame.y, frame.z]
}

/// The frame of a ground bubble, in the fixed frame of its body.
pub fn ground_frame(bodies: &Bodies, body: BodyId, origin: Pos, heading: Angle) -> Option<Frame> {
    Frame::on_surface(bodies.get(body)?, origin, heading)
}

/// Where the middle of a ring is from the ship's origin, in mm along its axis.
impl Ship {
    /// The origin and axes of a ring's bubble, for the ship at `at`, turned by `turn`.
    pub fn ring_place(
        &self,
        ring: usize,
        at: Vec3,
        turn: Quat,
        now: Tick,
        data: &ShipData,
    ) -> Option<(Vec3, Quat)> {
        let height = ring_height(self, ring, data)?;
        let (angle, _) = self.spins.get(ring)?.at(now);
        let origin = at + turn.rotate(Vec3::Y * height);
        Some((origin, turn * Quat::around(Vec3::Y, angle)))
    }
}

fn ring_height(ship: &Ship, ring: usize, data: &ShipData) -> Option<Real> {
    let ring = ship.design.rings.get(ring)?;
    let side = Real::from_int(data.block_mm);
    Some((Real::from_int(ring.at_y.into()) + Real::HALF) * side)
}

/// How the inside of a ring moves, along its own axes. The ship must be at `now`.
pub(crate) fn ring_motion(
    ship: &Ship,
    ring: usize,
    now: Tick,
    bodies: &Bodies,
) -> Option<FrameMotion> {
    let spin = ship.spins.get(ring)?;
    let (angle, rate) = spin.at(now);
    let (frame, state) = ship.state(bodies, now);
    let (_, turn) = ship.locate(bodies, now);
    let axis = turn.rotate(Vec3::Y);
    let body_spin = |body| Vec3::Y * bodies.spin_rate(body);
    let mu = bodies.get(frame).map_or(Real::ZERO, |b| b.mu);
    let (hull, uniform) = match &ship.motion {
        Motion::Flying { attitude, push, .. } => {
            let [x, y, z] = push.map(|c| Real::scaled(c.into(), -PUSH_BITS));
            (attitude.spin(), -Vec3::new(x, y, z))
        }
        Motion::Coasting { .. } => (Vec3::default(), Vec3::default()),
        // Held on the ground, so it goes round with the body.
        Motion::Landed { .. } | Motion::Docking { .. } => {
            let w = body_spin(frame);
            (w, gravity(mu, state.pos) - w.cross(w.cross(state.pos)))
        }
    };
    let ring_turn = turn * Quat::around(Vec3::Y, angle);
    let motion = FrameMotion {
        uniform,
        spin: hull + axis * radians(rate),
        spin_change: axis * radians(spin.change_during(now)),
    };
    Some(motion.along([Vec3::X, Vec3::Y, Vec3::Z].map(|v| ring_turn.rotate(v))))
}

fn micro(v: Vec3) -> [i64; 3] {
    micro_per_second(v, 1000)
}

/// A box in a frame, from its middle and half-sizes in mm and how it is turned.
fn solid(centre: Vec3, half: Vec3, turn: Quat) -> Solid {
    Solid {
        centre: micro(centre),
        half: micro(half),
        turn: turn.to_units(),
    }
}

/// The floor, walls and ceiling of a ring, as pieces around its axis.
fn ring_solids(ship: &Ship, ring: usize, data: &ShipData) -> Vec<Solid> {
    let Some(ring) = ship.design.rings.get(ring) else {
        return vec![];
    };
    let side = Real::from_int(data.block_mm);
    let radius = Real::from_int(ring.radius.into()) * side;
    let width = Real::from_int(ring.width.into()) * side;
    let thick = Real::from_int(RING_THICK);
    let height = Real::from_int(RING_HEIGHT).min(radius - thick);
    // A little more than half of the chord of a piece, so that pieces overlap.
    let along = radius * Real::from_ratio(7, 100);
    let half = Real::HALF;
    let mut solids = Vec::new();
    for i in 0..RING_PIECES {
        let angle = Angle(((u128::from(i) << 64) / u128::from(RING_PIECES)) as u64);
        let turn = Quat::around(Vec3::Y, angle);
        let piece = |out: Real, y: Real, size: Vec3| {
            solid(turn.rotate(Vec3::new(out, y, Real::ZERO)), size, turn)
        };
        let floor = Vec3::new(thick * half, width * half, along);
        solids.push(piece(radius + thick * half, Real::ZERO, floor));
        solids.push(piece(radius - height - thick * half, Real::ZERO, floor));
        let wall = Vec3::new(height * half, thick * half, along);
        for y in [width * half + thick * half, -(width * half + thick * half)] {
            solids.push(piece(radius - height * half, y, wall));
        }
    }
    solids
}

impl WorldState {
    /// How a bubble moves, along its own axes, if it is still there. Ships must be at
    /// `now`.
    pub(crate) fn bubble_motion(
        &self,
        bubble: Bubble,
        now: Tick,
        data: &GameData,
    ) -> Option<FrameMotion> {
        let bodies = data.bodies();
        match bubble {
            Bubble::Ground {
                body,
                origin,
                heading,
            } => {
                let frame = ground_frame(bodies, body, origin, heading)?;
                let origin = Vec3::from(frame.origin);
                Some(ground_motion(bodies, body, origin, axes_of(&frame)))
            }
            Bubble::Ring { ship, ring } => {
                ring_motion(self.ships.get(ship)?, usize::from(ring), now, bodies)
            }
        }
    }

    /// The origin of a bubble and its axes, in the still frame. Ships must be at `now`.
    pub fn bubble_place(&self, bubble: Bubble, now: Tick, data: &GameData) -> Option<(Vec3, Quat)> {
        let bodies = data.bodies();
        match bubble {
            Bubble::Ground {
                body,
                origin,
                heading,
            } => {
                let frame = ground_frame(bodies, body, origin, heading)?;
                let facing = bodies.facing(body, now);
                let centre = bodies.state(body, now).pos;
                let origin = centre + Vec3::from(frame.origin).turned(facing);
                let axes =
                    Quat::around(Vec3::Y, facing) * Quat::from_axes(frame.x, frame.y, frame.z);
                Some((origin, axes))
            }
            Bubble::Ring { ship, ring } => {
                let ship = self.ships.get(ship)?;
                let (at, turn) = ship.locate(bodies, now);
                ship.ring_place(usize::from(ring), at, turn, now, data.ships()?)
            }
        }
    }

    /// What a thing feels, along the axes of its bubble, in mm per tick².
    pub fn felt(&self, id: ThingId, now: Tick, data: &GameData) -> Option<Vec3> {
        let thing = self.things.get(id)?;
        let motion = self.bubble_motion(thing.bubble, now, data)?;
        Some(motion.felt(thing.rigid.pos(), thing.rigid.velocity()))
    }

    /// Everything solid in a bubble near what is loose in it.
    fn solids(&self, bubble: Bubble, near: &[Rigid], data: &GameData) -> Vec<Solid> {
        let mut solids = Vec::new();
        match bubble {
            Bubble::Ground {
                body,
                origin,
                heading,
            } => {
                let Some(frame) = ground_frame(data.bodies(), body, origin, heading) else {
                    return solids;
                };
                // The ground itself is a heightfield: see `ground`.
                let back = Quat::from_axes(frame.x, frame.y, frame.z).conjugate();
                let close = |centre: Vec3| {
                    let at = micro(centre);
                    near.iter()
                        .any(|rigid| (0..3).all(|i| (rigid.at[i] - at[i]).abs() < SOLIDS_NEAR))
                };
                for (id, grid) in self.layout.grids().filter(|(_, grid)| grid.body == body) {
                    let corner = Vec3::from(frame.local(grid.frame.origin));
                    if corner.length() > Real::from_int(2_000_000) {
                        continue;
                    }
                    let turn = back * Quat::from_axes(grid.frame.x, grid.frame.y, grid.frame.z);
                    let mut add = |lo: Pos, hi: Pos| {
                        let middle = Pos::new(
                            (lo.x.0 + hi.x.0) / 2,
                            (lo.y.0 + hi.y.0) / 2,
                            (lo.z.0 + hi.z.0) / 2,
                        );
                        let centre = Vec3::from(frame.local(grid.frame.place(middle)));
                        if close(centre) {
                            let half = Vec3::from(hi - lo) * Real::HALF;
                            solids.push(solid(centre, half, turn));
                        }
                    };
                    for cell in &grid.foundations {
                        let lo = Pos::new(
                            i64::from(cell.x) * 1000,
                            i64::from(cell.y) * 1000,
                            i64::from(cell.z) * 1000,
                        );
                        add(lo, lo + Pos::new(1000, 1000, 1000));
                    }
                    let placements = self.layout.buildings().map(|(_, p)| p);
                    for placement in placements.filter(|p| p.grid == id) {
                        let [lo, hi] = placement.corners();
                        add(lo, hi);
                    }
                }
            }
            Bubble::Ring { ship, ring } => {
                if let (Some(ship), Some(parts)) = (self.ships.get(ship), data.ships()) {
                    solids = ring_solids(ship, usize::from(ring), parts);
                }
            }
        }
        solids
    }

    /// One tick of everything loose in a bubble. Ships must be at `now`.
    pub(crate) fn step_bubble(
        &mut self,
        bubble: Bubble,
        ids: &[ThingId],
        now: Tick,
        data: &GameData,
    ) {
        let things: Option<Vec<Thing>> =
            ids.iter().map(|id| self.things.get(*id).cloned()).collect();
        let Some(mut things) = things else {
            return;
        };
        let wants = |thing: &Thing| thing.walk != Walk::default();
        if matches!(bubble, Bubble::Ground { .. }) && things.iter().all(|t| t.still && !wants(t)) {
            // The same again: nothing would change.
            return;
        }
        let Some(motion) = self.bubble_motion(bubble, now, data) else {
            return;
        };
        let rigids: Vec<Rigid> = things.iter().map(|t| t.rigid).collect();
        let solids = self.solids(bubble, &rigids, data);
        let ground = match bubble {
            Bubble::Ground {
                body,
                origin,
                heading,
            } => ground_frame(data.bodies(), body, origin, heading)
                .zip(data.terrain(body))
                .map(|(frame, terrain)| Ground::near(terrain, &frame, bubble, &rigids)),
            Bubble::Ring { .. } => None,
        };
        let fields = ground.as_ref().map_or(vec![], Ground::fields);
        let mut movers = Vec::with_capacity(things.len());
        let mut balanced = Vec::with_capacity(things.len());
        for thing in &mut things {
            let (at, vel) = (thing.rigid.pos(), thing.rigid.velocity());
            // At the middle of the tick, as far as can be told before it: what depends on
            // speed, such as Coriolis, is then right to the second order.
            let start = motion.felt(at, vel);
            let felt = motion.felt(at + vel * Real::HALF, vel + start * Real::HALF);
            let liquid = ground.as_ref().and_then(|g| g.liquid(thing.rigid.at));
            let (under, floating) = liquid.map_or((Real::ZERO, Vec3::default()), |liquid| {
                ground::float(thing.kind, &thing.rigid, felt, liquid)
            });
            // Floating still: held up as much as it is pulled down.
            let net = felt + floating + thing.rigid.velocity() * (under * Real::from_ratio(1, 30));
            balanced.push(!under.is_zero() && net.length() * Real::from_int(20) < felt.length());
            let mut push = floating;
            // Swimming only when told to: otherwise it floats.
            let swims = under > Real::from_ratio(1, 4);
            let idle = thing.walk == Walk::default();
            if thing.kind == Kind::Robot && swims && !felt.length().is_zero() {
                if !idle {
                    let up = -felt.unit();
                    push = push + ground::swim(thing.walk.dir, thing.walk.jump, up, vel);
                }
            } else if thing.kind == Kind::Robot && !felt.length().is_zero() {
                let up = -felt.unit();
                let [x, y, z] = thing.walk.dir.map(|c| Real::from_ratio(c.into(), 1000));
                let dir = Vec3::new(x, y, z);
                let dir = dir - up * dir.dot(up);
                let dir = match dir.length() > Real::ONE {
                    true => dir.unit(),
                    false => dir,
                };
                let across = vel - up * vel.dot(up);
                let wanted = (dir * walk_speed() - across) * Real::from_ratio(1, WALK_TICKS);
                let most = match thing.grounded {
                    true => walk_push(),
                    false => walk_push() / Real::from_int(10),
                };
                push = push
                    + match wanted.length() > most {
                        true => wanted * (most / wanted.length()),
                        false => wanted,
                    };
                if thing.walk.jump && thing.grounded {
                    thing.rigid.set_velocity(vel + up * jump_speed());
                } else if thing.grounded && !idle {
                    push = push - up * grip();
                }
                thing.walk.jump = false;
            }
            movers.push(Mover {
                rigid: thing.rigid,
                shape: thing.kind.shape(),
                mass_g: thing.kind.grams(),
                upright: thing.kind == Kind::Robot,
                slippery: thing.kind == Kind::Robot,
                accel: micro_per_second(felt + push, 3_600_000),
                felt: micro_per_second(felt, 3_600_000),
            });
        }
        let moved = step(&solids, &fields, &movers);
        for (((id, thing), moved), balanced) in ids.iter().zip(things).zip(moved).zip(balanced) {
            let rigid = moved.rigid;
            let slow = rigid.vel.iter().all(|v| v.abs() <= REST_SPEED)
                && rigid.spin.iter().all(|w| w.abs() <= REST_SPIN);
            let rests = (moved.grounded || balanced) && slow && thing.walk == Walk::default();
            let creeps = (0..3).all(|i| (rigid.at[i] - thing.rigid.at[i]).abs() <= CREEP)
                && (0..4).all(|i| (rigid.turn[i] - thing.rigid.turn[i]).abs() <= CREEP_TURN);
            let rigid = match (rests, creeps) {
                (true, true) => Rigid {
                    vel: [0; 3],
                    spin: [0; 3],
                    ..thing.rigid
                },
                (true, false) => Rigid {
                    vel: [0; 3],
                    spin: [0; 3],
                    ..rigid
                },
                (false, _) => rigid,
            };
            let still = rigid == thing.rigid && moved.grounded == thing.grounded;
            let stored = self.things.get_mut(*id).expect("listed");
            *stored = Thing {
                rigid,
                grounded: moved.grounded,
                still,
                ..thing
            };
        }
    }

    /// Applies a command about crates and robots, or rejects it and changes nothing.
    pub(crate) fn apply_thing(
        &mut self,
        cmd: Command,
        data: &GameData,
    ) -> Result<Option<EntityId>, Rejection> {
        match cmd {
            Command::Drop { bubble, at, kind } => {
                let is_there = match bubble {
                    Bubble::Ground {
                        body,
                        origin,
                        heading,
                    } => {
                        let has_ground = data.terrain(body).is_some_and(|t| t.has_ground());
                        if !has_ground && data.bodies().get(body).is_some() {
                            return Err(Rejection::NoGround);
                        }
                        ground_frame(data.bodies(), body, origin, heading).is_some()
                    }
                    Bubble::Ring { ship, ring } => self
                        .ships
                        .get(ship)
                        .is_some_and(|s| usize::from(ring) < s.spins.len()),
                };
                if !is_there {
                    return Err(Rejection::BadPlace);
                }
                if at.iter().any(|c| c.abs() > BUBBLE_SIZE) {
                    return Err(Rejection::BadSize);
                }
                self.things.insert(Thing {
                    kind,
                    bubble,
                    rigid: Rigid::at_rest(at),
                    walk: Walk::default(),
                    grounded: false,
                    still: false,
                });
            }
            Command::Walk { thing, dir, jump } => {
                let thing = self.things.get_mut(thing).ok_or(Rejection::NoSuchThing)?;
                if thing.kind != Kind::Robot {
                    return Err(Rejection::NotARobot);
                }
                if dir.iter().any(|c| c.unsigned_abs() > 1000) {
                    return Err(Rejection::BadSize);
                }
                thing.walk = Walk { dir, jump };
            }
            Command::RemoveThing { thing } => {
                self.things.remove(thing).ok_or(Rejection::NoSuchThing)?;
            }
            _ => unreachable!("not about a thing"),
        }
        Ok(None)
    }
}
