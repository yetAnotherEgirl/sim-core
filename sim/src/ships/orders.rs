//! What commands about ships do, and what happens at the ticks a ship on a route docks
//! and leaves. Both may link or unlink a hold, so the world treats them alike: the
//! islands of the entities in [`WorldState::ship_targets`] are brought along first.

use super::design::{DriveMode, Specs};
use super::dock::DOCKING;
use super::flight::{flying, per_tick_squared};
use super::route::{self, CAPTURE_DISTANCE, CAPTURE_SPEED, Start};
use super::spin::{Spin, accel_from, from_rpm};
use super::{Attitude, Cargo, Manual, Motion, Phase, Route, Ship, ShipId, Stop};
use crate::data::{BuildingKind, GameData};
use crate::maths_types::real::{Real, Vec3};
use crate::maths_types::rotation::Quat;
use crate::maths_types::time::Tick;
use crate::objects::{Entity, EntityId, InPort, OutPort};
use crate::physics::Bubble;
use crate::world::WorldState;
use crate::world::command::{Command, Rejection};
use crate::world::notice::{About, Notice};
use std::ops::RangeInclusive;
use std::sync::Arc;

/// The most stops in a route.
pub const MAX_STOPS: usize = 16;
/// Cruise accelerations that routes may ask for, in mm/s².
pub const CRUISE: RangeInclusive<u32> = 100..=100_000;

/// The attitude of a ship standing upright where `up` is up.
fn upright(up: Vec3) -> [i64; 4] {
    Quat::between(Vec3::Y, up).to_units()
}

/// The ports that docking at a stop links.
fn ports(stop: &Stop, hold: EntityId) -> (OutPort, InPort) {
    let pad = stop.pad;
    match stop.cargo {
        Cargo::Load => (
            OutPort {
                entity: pad,
                port: 0,
            },
            InPort {
                entity: hold,
                port: 0,
            },
        ),
        Cargo::Unload => (
            OutPort {
                entity: hold,
                port: 0,
            },
            InPort {
                entity: pad,
                port: 0,
            },
        ),
    }
}

impl WorldState {
    /// The existing entities that a command or event about a ship may change: its hold,
    /// and the pads it stands on or stops at.
    pub(crate) fn ship_targets(&self, id: ShipId) -> Vec<EntityId> {
        let Some(ship) = self.ships.get(id) else {
            return vec![];
        };
        let stops = ship
            .route
            .iter()
            .flat_map(|route| route.stops.iter().map(|s| s.pad));
        let landed = ship.landed_at().and_then(|(_, pad)| pad);
        ship.hold.into_iter().chain(stops).chain(landed).collect()
    }

    /// Applies a command about a ship, or rejects it and changes nothing.
    pub(crate) fn apply_ship(
        &mut self,
        cmd: Command,
        data: &GameData,
        touched: &mut Vec<EntityId>,
    ) -> Result<Option<EntityId>, Rejection> {
        let now = self.tick;
        match cmd {
            Command::BuildShip { pad, design } => {
                let parts = data.ships().ok_or(Rejection::NoShipParts)?;
                let spot = self.layout.pad(pad).ok_or(Rejection::NotAPad)?;
                if self.ships.on_pad(pad).is_some() {
                    return Err(Rejection::PadTaken);
                }
                design.check().map_err(|_| Rejection::BadDesign)?;
                if !design.rings.is_empty() && parts.ring.is_none() {
                    return Err(Rejection::BadDesign);
                }
                let specs = Specs::new(&design, parts);
                let spins = vec![Spin::default(); design.rings.len()];
                let hold = specs
                    .has_hold
                    .then(|| self.entities.insert(Entity::new(BuildingKind::Storage)));
                touched.extend(hold);
                let least = parts.fusion_torch.least_exhaust_kms;
                self.ships.insert(Ship {
                    design: Arc::new(design),
                    propellant: specs.tank_mg,
                    specs,
                    hold,
                    cargo: 0,
                    mode: DriveMode::Afterburner {
                        exhaust_kms: least as u32,
                    },
                    motion: Motion::Landed {
                        place: spot.place,
                        turn: upright(spot.up),
                        pad: Some(pad),
                    },
                    route: None,
                    manual: None,
                    spins,
                });
                return Ok(hold);
            }
            Command::RemoveShip { ship } => {
                let gone = self.ships.remove(ship).ok_or(Rejection::NoSuchShip)?;
                if let Some(hold) = gone.hold {
                    self.remove_entity(hold, data, touched)?;
                }
                // What was aboard is gone with it.
                let aboard =
                    |bubble: &Bubble| matches!(*bubble, Bubble::Ring { ship: s, .. } if s == ship);
                self.things.retain(|_, thing| !aboard(&thing.bubble));
            }
            Command::SetRoute {
                ship,
                stops,
                cruise,
            } => {
                self.ships.get(ship).ok_or(Rejection::NoSuchShip)?;
                let is_pad = |stop: &Stop| self.layout.pad(stop.pad).is_some();
                if stops.is_empty()
                    || stops.len() > MAX_STOPS
                    || !CRUISE.contains(&cruise)
                    || !stops.iter().all(is_pad)
                {
                    return Err(Rejection::BadRoute);
                }
                self.undock(ship, touched);
                let is_manual = {
                    let ship = self.ships.get_mut(ship).expect("checked");
                    ship.route = Some(Route {
                        stops,
                        cruise,
                        at: 0,
                        phase: Phase::Docked { leave: now },
                    });
                    ship.manual.is_some()
                };
                if !is_manual {
                    self.resume(ship, data, touched);
                }
            }
            Command::SetDriveMode { ship, mode } => {
                self.ships.get_mut(ship).ok_or(Rejection::NoSuchShip)?.mode = mode;
            }
            Command::TakeControl { ship } => {
                let manual = &self.ships.get(ship).ok_or(Rejection::NoSuchShip)?.manual;
                if manual.is_none() {
                    self.undock(ship, touched);
                    let ship = self.ships.get_mut(ship).expect("checked");
                    ship.leave_physics(now, data.bodies());
                    ship.manual = Some(Manual::default());
                }
            }
            Command::ReleaseControl { ship } => {
                let manual = &mut self
                    .ships
                    .get_mut(ship)
                    .ok_or(Rejection::NoSuchShip)?
                    .manual;
                if manual.take().is_some() {
                    self.resume(ship, data, touched);
                }
            }
            Command::Steer {
                ship,
                throttle,
                turn,
            } => {
                let ship = self.ships.get_mut(ship).ok_or(Rejection::NoSuchShip)?;
                let manual = ship.manual.as_mut().ok_or(Rejection::NotSteered)?;
                if throttle > 1000 || turn.iter().any(|t| t.unsigned_abs() > 1000) {
                    return Err(Rejection::BadSize);
                }
                *manual = Manual { throttle, turn };
            }
            Command::SetSpin { ship, ring, rpm } => {
                let rings = data.ships().and_then(|parts| parts.ring);
                let ship = self.ships.get_mut(ship).ok_or(Rejection::NoSuchShip)?;
                let spin = ship.spins.get_mut(usize::from(ring));
                let (Some(spin), Some(rings)) = (spin, rings) else {
                    return Err(Rejection::NoRing);
                };
                if i64::from(rpm).abs() > rings.max_rpm {
                    return Err(Rejection::BadSize);
                }
                spin.set(
                    now,
                    from_rpm(rpm.into()),
                    accel_from(rings.spin_up_rpm_per_minute),
                );
            }
            _ => unreachable!("not about a ship"),
        }
        Ok(None)
    }

    /// Docks or leaves, if a ship on a route is due to at `now`.
    pub(crate) fn ship_event(
        &mut self,
        id: ShipId,
        data: &GameData,
        notices: &mut Vec<Notice>,
        touched: &mut Vec<EntityId>,
    ) {
        let now = self.tick;
        let Some(ship) = self.ships.get(id) else {
            return;
        };
        if ship.due() != Some(now) {
            return;
        }
        match ship.route.as_ref().map(|route| &route.phase) {
            Some(Phase::Docked { .. }) => self.leave(id, data, notices, touched),
            Some(Phase::Flying { .. }) => self.arrive(id, data, notices),
            Some(Phase::Docking { .. }) => self.finish_docking(id, data, notices, touched),
            None => {}
        }
    }

    /// Leaves for the next stop if the way is clear, or else waits for when it will be.
    fn leave(
        &mut self,
        id: ShipId,
        data: &GameData,
        notices: &mut Vec<Notice>,
        touched: &mut Vec<EntityId>,
    ) {
        let now = self.tick;
        let bodies = data.bodies();
        let ship = self.ships.get(id).expect("due");
        let route = ship.route.as_ref().expect("due");
        let Some((place, standing_on)) = ship.landed_at() else {
            return self.give_up(id, now, notices);
        };
        let at = usize::from(route.at);
        let here = standing_on == Some(route.stops[at].pad);
        let next = if here {
            (at + 1) % route.stops.len()
        } else {
            at
        };
        let Some(pad) = self.layout.pad(route.stops[next].pad) else {
            return self.give_up(id, now, notices);
        };
        let cruise = per_tick_squared(route.cruise.into());
        let start = Start::At(place);
        let planned = route::legs(bodies, start, now, &pad, cruise);
        if !route::is_clear(bodies, start, &planned) {
            let leave = route::departure(bodies, place, now + 1, &pad, cruise);
            let ship = self.ships.get_mut(id).expect("due");
            ship.route.as_mut().expect("due").phase = Phase::Docked { leave };
            return;
        }
        if here {
            self.undock(id, touched);
        }
        let ship = self.ships.get(id).expect("due");
        let cargo = ship
            .hold
            .and_then(|hold| self.entities.get(hold))
            .map_or(0, |hold| {
                hold.contents(data).iter().map(|(_, count)| count).sum()
            });
        let ship = self.ships.get_mut(id).expect("due");
        ship.cargo = cargo;
        ship.lift_off(now, bodies);
        let route = ship.route.as_mut().expect("due");
        route.at = next as u16;
        route.phase = Phase::Flying {
            legs: planned.iter().map(|p| p.leg).collect(),
            leg: 0,
            aim: None,
        };
    }

    /// Starts docking at the pad its flight ends at, if it is close enough.
    fn arrive(&mut self, id: ShipId, data: &GameData, notices: &mut Vec<Notice>) {
        let now = self.tick;
        let bodies = data.bodies();
        let ship = self.ships.get(id).expect("due");
        let route = ship.route.as_ref().expect("due");
        let stop = route.stops[usize::from(route.at)];
        let pad = self.layout.pad(stop.pad);
        let is_free = self.ships.on_pad(stop.pad).is_none();
        let is_close = pad.is_some_and(|pad| {
            let (frame, state) = ship.state(bodies, now);
            let target = bodies.place_state(route::approach(&pad), now, frame);
            let is_flying = matches!(ship.motion, Motion::Flying { .. });
            is_flying
                && (state.pos - target.pos).length() <= Real::from_int(CAPTURE_DISTANCE)
                && (state.vel - target.vel).length() <= Real::from_int(CAPTURE_SPEED)
        });
        let Some(pad) = pad.filter(|_| is_free && is_close) else {
            return self.give_up(id, now, notices);
        };
        let ship = self.ships.get_mut(id).expect("due");
        ship.start_docking(now, bodies, stop.pad, &pad, upright(pad.up));
        ship.route.as_mut().expect("due").phase = Phase::Docking {
            until: now + DOCKING,
        };
    }

    /// Docks, if physics brought it to stand on the pad.
    fn finish_docking(
        &mut self,
        id: ShipId,
        data: &GameData,
        notices: &mut Vec<Notice>,
        touched: &mut Vec<EntityId>,
    ) {
        let now = self.tick;
        let bodies = data.bodies();
        let ship = self.ships.get_mut(id).expect("due");
        let route = ship.route.as_ref().expect("due");
        let stop = route.stops[usize::from(route.at)];
        let (Some(pad), Some(landed)) = (self.layout.pad(stop.pad), ship.settle_docking()) else {
            ship.settle_docking_anyway();
            return self.give_up(id, now, notices);
        };
        let next = route.stops[(usize::from(route.at) + 1) % route.stops.len()];
        let cruise = per_tick_squared(route.cruise.into());
        let leave = match self.layout.pad(next.pad) {
            Some(next) => route::departure(bodies, pad.place, now + stop.dwell, &next, cruise),
            None => now + stop.dwell,
        };
        ship.motion = landed;
        // Until there is a supply chain for it.
        ship.propellant = ship.specs.tank_mg;
        ship.cargo = 0;
        ship.route.as_mut().expect("due").phase = Phase::Docked { leave };
        if let Some(hold) = ship.hold {
            self.link(&stop, hold, touched);
        }
        notices.push(Notice {
            tick: now,
            about: About::ShipDocked(id),
        });
    }

    fn give_up(&mut self, id: ShipId, now: Tick, notices: &mut Vec<Notice>) {
        if let Some(ship) = self.ships.get_mut(id) {
            ship.route = None;
        }
        notices.push(Notice {
            tick: now,
            about: About::ShipMissed(id),
        });
    }

    /// Takes up its route from wherever it is: docks if it stands on a pad of the route,
    /// or else plans a flight to the stop it was going to.
    fn resume(&mut self, id: ShipId, data: &GameData, touched: &mut Vec<EntityId>) {
        let now = self.tick;
        let bodies = data.bodies();
        let Some(ship) = self.ships.get_mut(id) else {
            return;
        };
        ship.leave_physics(now, bodies);
        let ship = &self.ships.get(id).expect("there");
        let Some(route) = &ship.route else {
            return;
        };
        let cruise = per_tick_squared(route.cruise.into());
        let at = usize::from(route.at) % route.stops.len();
        let (at, phase) = match ship.motion {
            Motion::Landed { place, pad, .. } => {
                let docked = pad.and_then(|pad| route.stops.iter().position(|s| s.pad == pad));
                let at = docked.unwrap_or(at);
                let next = docked.map_or(at, |at| (at + 1) % route.stops.len());
                let earliest = docked.map_or(now, |at| now + route.stops[at].dwell);
                let leave = match self.layout.pad(route.stops[next].pad) {
                    Some(pad) => route::departure(bodies, place, earliest, &pad, cruise),
                    None => earliest,
                };
                if docked.is_some()
                    && let Some(hold) = ship.hold
                {
                    let stop = route.stops[at];
                    self.link(&stop, hold, touched);
                }
                (at, Phase::Docked { leave })
            }
            Motion::Flying { .. } | Motion::Coasting { .. } | Motion::Docking { .. } => {
                let Some(pad) = self.layout.pad(route.stops[at].pad) else {
                    return;
                };
                let (frame, state) = ship.state(bodies, now);
                let start = Start::Moving { frame, state };
                let legs = route::legs(bodies, start, now, &pad, cruise);
                let legs = legs.iter().map(|p| p.leg).collect();
                (
                    at,
                    Phase::Flying {
                        legs,
                        leg: 0,
                        aim: None,
                    },
                )
            }
        };
        let ship = self.ships.get_mut(id).expect("there");
        if let Motion::Coasting {
            frame, conic, turn, ..
        } = ship.motion
        {
            let attitude = Attitude { turn, spin: [0; 3] };
            ship.motion = flying(frame, conic.at(now), attitude);
        }
        let route = ship.route.as_mut().expect("there");
        route.at = at as u16;
        route.phase = phase;
    }

    /// Unlinks a ship from the pad of the stop it is docked at.
    fn undock(&mut self, id: ShipId, touched: &mut Vec<EntityId>) {
        let Some(ship) = self.ships.get(id) else {
            return;
        };
        let (Some(hold), Some(route), Some((_, Some(pad)))) =
            (ship.hold, &ship.route, ship.landed_at())
        else {
            return;
        };
        let stop = route.stops[usize::from(route.at) % route.stops.len()];
        if stop.pad == pad {
            let (from, to) = ports(&stop, hold);
            if self.links.get(from) == Some(to) {
                self.links.disconnect(from);
                touched.extend([from.entity, to.entity]);
            }
        }
    }

    /// Links a hold to the pad of a stop, if both ports are free.
    fn link(&mut self, stop: &Stop, hold: EntityId, touched: &mut Vec<EntityId>) {
        let (from, to) = ports(stop, hold);
        let exists = [from.entity, to.entity]
            .iter()
            .all(|&id| self.entities.get(id).is_some());
        if exists && self.links.get(from).is_none() && self.links.source(to).is_none() {
            self.links.connect(from, to);
            touched.extend([from.entity, to.entity]);
        }
    }
}
