//! What commands about ships do, and what happens at the ticks a ship on a route docks
//! and leaves. Both may link or unlink a hold, so the world treats them alike: the
//! islands of the entities in [`WorldState::ship_targets`] are brought along first.

use super::design::{DriveMode, Specs};
use super::dock::DOCKING;
use super::flight::{flying, per_tick_squared};
use super::insertion::{self, BurnInfo, Flight, OrbitTarget};
use super::route::{self, CAPTURE_DISTANCE, CAPTURE_SPEED, Start};
use super::spin::{Spin, accel_from, from_rpm};
use super::{Attitude, Cargo, Manual, Motion, Phase, Route, Ship, ShipId, Stop};
use crate::data::{BuildingKind, GameData};
use crate::maths_types::fx::Mm;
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
            Command::SetOrbit {
                ship: id,
                target,
                cruise,
            } => {
                data.ships().ok_or(Rejection::NoShipParts)?;
                if !CRUISE.contains(&cruise) {
                    return Err(Rejection::BadRoute);
                }
                self.ships.get(id).ok_or(Rejection::NoSuchShip)?;
                let planned = self.plan_orbit(id, target, cruise, data)?;
                // Nothing is rejected from here on.
                self.undock(id, touched);
                self.start_orbit(id, target, cruise, planned.flight, data);
            }
            _ => unreachable!("not about a ship"),
        }
        Ok(None)
    }

    /// Docks or leaves, if a ship on a route is due to at `now`.
    /// `departures` are answers found in advance, if any: see [`route::Departures`].
    pub(crate) fn ship_event(
        &mut self,
        id: ShipId,
        data: &GameData,
        departures: &route::Departures,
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
            Some(Phase::Docking { .. }) => {
                self.finish_docking(id, data, departures, notices, touched);
            }
            Some(Phase::Orbit { .. }) => self.reach_orbit(id, data, notices),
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
            return self.leave_from_space(id, data);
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

    /// What [`finish_docking`](Self::finish_docking) will ask [`route::departure`], if a
    /// ship docking now goes on as it is: to be looked for in advance.
    pub(crate) fn departure_after_docking(&self, id: ShipId) -> Option<route::Departure> {
        let route = self.ships.get(id)?.route.as_ref()?;
        let Phase::Docking { until } = route.phase else {
            return None;
        };
        let at = usize::from(route.at);
        let stop = route.stops[at];
        let next = route.stops[(at + 1) % route.stops.len()];
        Some(route::Departure {
            place: self.layout.pad(stop.pad)?.place,
            earliest: until + stop.dwell,
            to: self.layout.pad(next.pad)?,
            cruise: per_tick_squared(route.cruise.into()),
        })
    }

    /// Docks, if physics brought it to stand on the pad.
    fn finish_docking(
        &mut self,
        id: ShipId,
        data: &GameData,
        departures: &route::Departures,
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
            Some(next) => {
                let question = route::Departure {
                    place: pad.place,
                    earliest: now + stop.dwell,
                    to: next,
                    cruise,
                };
                departures
                    .find(&question)
                    .unwrap_or_else(|| question.find(bodies))
            }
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
        if let Phase::Orbit { target, .. } = route.phase {
            let cruise = route.cruise;
            match self.plan_orbit(id, target, cruise, data) {
                Ok(planned) => self.start_orbit(id, target, cruise, planned.flight, data),
                Err(_) => self.ships.get_mut(id).expect("there").route = None,
            }
            return;
        }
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
                let mu = bodies.get(frame).expect("its frame").mu;
                // Through a body is no way to go: it waits on rails until the way
                // is clear, if it is on rails.
                if !route::is_clear(bodies, start, &legs)
                    && let Some(conic) = insertion::safe_orbit(bodies, frame, mu, state, now)
                {
                    let leave =
                        route::departure_moving(bodies, frame, &conic, now + 1, &pad, cruise);
                    let ship = self.ships.get_mut(id).expect("there");
                    let turn = Quat::from_units(ship.attitude_turn());
                    ship.coast(frame, state, turn, now, bodies);
                    let route = ship.route.as_mut().expect("there");
                    route.at = at as u16;
                    route.phase = Phase::Docked { leave };
                    return;
                }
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
        // A flight into orbit has no stops.
        let Some(&stop) = route
            .stops
            .get(usize::from(route.at) % route.stops.len().max(1))
        else {
            return;
        };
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

/// A flight into orbit as planned for a ship, and what it is expected to take.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PlannedOrbit {
    pub flight: Flight,
    pub burns: Vec<BurnInfo>,
    /// mg.
    pub propellant: Real,
    /// What the ship has aboard as it starts, in mg.
    pub aboard: u64,
}

impl WorldState {
    /// What a ship's hold has in it now, which counts for its mass once it leaves.
    fn cargo_now(&self, id: ShipId, data: &GameData) -> u64 {
        let Some(ship) = self.ships.get(id) else {
            return 0;
        };
        if ship.landed_at().is_none() {
            return ship.cargo;
        }
        ship.hold
            .and_then(|hold| self.entities.get(hold))
            .map_or(0, |hold| {
                hold.contents(data).iter().map(|(_, count)| count).sum()
            })
    }

    /// Plans a flight into orbit for a ship as it is now, and checks that it can fly it.
    /// Changes nothing.
    pub(crate) fn plan_orbit(
        &self,
        id: ShipId,
        target: OrbitTarget,
        cruise: u32,
        data: &GameData,
    ) -> Result<PlannedOrbit, Rejection> {
        let now = self.tick;
        let bodies = data.bodies();
        let parts = data.ships().ok_or(Rejection::NoShipParts)?;
        let ship = self.ships.get(id).ok_or(Rejection::NoSuchShip)?;
        let start = match ship.landed_at() {
            Some((place, _)) => Start::At(place),
            None => {
                let (frame, state) = ship.state(bodies, now);
                Start::Moving { frame, state }
            }
        };
        let relief = data.terrain(target.body).map_or(Mm(0), |t| t.relief());
        let flight = insertion::plan(
            bodies,
            start,
            now,
            target,
            relief,
            insertion::cruise_of(cruise),
        )?;
        let burns = insertion::burns_info(bodies, &flight);
        let cargo = self.cargo_now(id, data);
        let propellant = insertion::check(
            &burns,
            &ship.specs,
            ship.mode,
            ship.propellant,
            cargo,
            parts,
        )?;
        Ok(PlannedOrbit {
            flight,
            burns,
            propellant,
            aboard: ship.propellant,
        })
    }

    /// Sets a ship on a flight into orbit, planned from now. It must not be docked.
    fn start_orbit(
        &mut self,
        id: ShipId,
        target: OrbitTarget,
        cruise: u32,
        flight: Flight,
        data: &GameData,
    ) {
        let now = self.tick;
        let bodies = data.bodies();
        let cargo = self.cargo_now(id, data);
        let ship = self.ships.get_mut(id).expect("checked");
        ship.leave_physics(now, bodies);
        ship.route = Some(Route {
            stops: vec![],
            cruise,
            at: 0,
            phase: Phase::Orbit {
                target,
                burns: flight.burns,
                burn: 0,
                aim: None,
            },
        });
        // Flown by hand, it waits until let go, and is planned again then.
        if ship.manual.is_some() {
            return;
        }
        match ship.motion {
            Motion::Landed { .. } => {
                ship.cargo = cargo;
                ship.lift_off(now, bodies);
            }
            Motion::Coasting {
                frame, conic, turn, ..
            } => {
                let state = conic.at(now);
                if ship.burn_due(now) {
                    let attitude = Attitude { turn, spin: [0; 3] };
                    ship.motion = flying(frame, state, attitude);
                } else {
                    // Looked at again when the first burn starts.
                    ship.coast(frame, state, Quat::from_units(turn), now, bodies);
                }
            }
            Motion::Flying { .. } | Motion::Docking { .. } => {}
        }
    }

    /// Leaves for the stop it is going to from away from the ground, if the way is
    /// clear, or else waits on rails for when it will be.
    fn leave_from_space(&mut self, id: ShipId, data: &GameData) {
        let now = self.tick;
        let bodies = data.bodies();
        let ship = self.ships.get(id).expect("due");
        let route = ship.route.as_ref().expect("due");
        let Some(pad) = route
            .stops
            .get(usize::from(route.at))
            .and_then(|stop| self.layout.pad(stop.pad))
        else {
            return;
        };
        let cruise = per_tick_squared(route.cruise.into());
        let (frame, state) = ship.state(bodies, now);
        let start = Start::Moving { frame, state };
        let planned = route::legs(bodies, start, now, &pad, cruise);
        let mu = bodies.get(frame).expect("its frame").mu;
        let ship = self.ships.get_mut(id).expect("due");
        if !route::is_clear(bodies, start, &planned)
            && let Some(conic) = insertion::safe_orbit(bodies, frame, mu, state, now)
        {
            let leave = route::departure_moving(bodies, frame, &conic, now + 1, &pad, cruise);
            ship.route.as_mut().expect("due").phase = Phase::Docked { leave };
            return;
        }
        if let Motion::Coasting { turn, .. } = ship.motion {
            let attitude = Attitude { turn, spin: [0; 3] };
            ship.motion = flying(frame, state, attitude);
        }
        ship.route.as_mut().expect("due").phase = Phase::Flying {
            legs: planned.iter().map(|p| p.leg).collect(),
            leg: 0,
            aim: None,
        };
    }

    /// The last burn into orbit has ended: it leaves its route and coasts on, on rails.
    fn reach_orbit(&mut self, id: ShipId, data: &GameData, notices: &mut Vec<Notice>) {
        let now = self.tick;
        let bodies = data.bodies();
        let ship = self.ships.get_mut(id).expect("due");
        let Some(last) = ship.burns().last().copied() else {
            return;
        };
        let (frame, state) = ship.state(bodies, now);
        let aim = last.to.state(bodies, now, frame);
        let part = Real::from_ratio(1, 100);
        let is_close = (state.pos - aim.pos).length() <= aim.pos.length() * part
            && (state.vel - aim.vel).length() <= aim.vel.length() * part;
        ship.route = None;
        if let Motion::Flying { attitude, .. } = ship.motion {
            ship.coast(frame, state, attitude.quat(), now, bodies);
        }
        let about = match is_close {
            true => About::ShipInOrbit(id),
            false => About::ShipMissed(id),
        };
        notices.push(Notice { tick: now, about });
    }
}
