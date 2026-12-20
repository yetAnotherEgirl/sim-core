//! Ships: milestone 6. A hauler carries ore from a pad on the planet to one on its moon,
//! and its flight plans, rebuilt at any tick, match running every tick.

mod common;

use sim::ships::Motion;
use sim::{
    About, Angle, BeltTierId, BodyId, BuildingKind, Cargo, Command, Design, EntityId, GameData,
    InPort, OutPort, PlayerId, Pos, RecipeId, ShipId, Stamped, Stop, TICKS_PER_SECOND, Tick, World,
};
use std::sync::Arc;

const MINUTE: Tick = 60 * TICKS_PER_SECOND;
const HOUR: Tick = 60 * MINUTE;

const SOLUM: BodyId = BodyId(1);
const PULVARIS: BodyId = BodyId(2);
// IDs from the log.
const LOAD_PAD: EntityId = EntityId(0);
const UNLOAD_PAD: EntityId = EntityId(2);
const DELIVERED: EntityId = EntityId(3);
const SHIP: ShipId = ShipId(0);

/// A drill on the planet feeds a pad, and a pad on the near side of the moon feeds a
/// storage. A hauler goes between them, waiting ten minutes at each.
fn cargo_route() -> Vec<Stamped> {
    let ground = |body, x: i64, z: i64, kind| Command::BuildOnGround {
        kind,
        body,
        at: Pos::new(x, 0, z),
        heading: Angle::ZERO,
    };
    let solum = 640_000_000;
    let pulvaris = -174_000_000;
    let belt = |from, to, tier| Command::LayBelt {
        from: OutPort {
            entity: EntityId(from),
            port: 0,
        },
        to: InPort {
            entity: EntityId(to),
            port: 0,
        },
        tier: BeltTierId(tier),
    };
    let stop = |pad, cargo| Stop {
        pad,
        cargo,
        dwell: 10 * MINUTE,
    };
    let commands = [
        (0, ground(SOLUM, solum, 0, BuildingKind::DockingPad)),
        (0, ground(SOLUM, solum, 15_000, BuildingKind::MiningDrill)),
        (0, ground(PULVARIS, pulvaris, 0, BuildingKind::DockingPad)),
        (0, ground(PULVARIS, pulvaris, 12_000, BuildingKind::Storage)),
        (
            0,
            Command::SetRecipe {
                machine: EntityId(1),
                recipe: RecipeId(0),
            },
        ),
        (1, belt(1, 0, 0)),
        (1, belt(2, 3, 1)),
        (
            1,
            Command::BuildShip {
                pad: LOAD_PAD,
                design: Design::hauler(),
            },
        ),
        (
            2,
            Command::SetRoute {
                ship: SHIP,
                stops: vec![stop(LOAD_PAD, Cargo::Load), stop(UNLOAD_PAD, Cargo::Unload)],
                cruise: 3270,
            },
        ),
    ];
    let mut seq = 0;
    let mut last = 0;
    commands
        .into_iter()
        .map(|(tick, cmd)| {
            seq = if tick == last { seq + 1 } else { 0 };
            last = tick;
            Stamped {
                tick,
                player: PlayerId(0),
                seq,
                cmd,
            }
        })
        .collect()
}

fn world() -> World {
    let mut world = World::with_data(Arc::new(GameData::built_in()));
    for stamped in cargo_route() {
        world.queue(stamped).unwrap();
    }
    world
}

/// Items in an entity, of any kind.
fn held(world: &mut World, id: EntityId) -> u64 {
    let entity = world.observe(id).unwrap().into_owned();
    entity.contents(world.data()).iter().map(|(_, n)| n).sum()
}

/// The exit test of milestone 6: over 10 game hours of cargo runs, the ship rebuilt from
/// its flight plan matches running every tick at every sampled tick, and so do the
/// deliveries.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn flight_plans_match_every_tick() {
    const END: Tick = 10 * HOUR;
    // Not a divisor of anything, so samples fall everywhere in flights.
    const SAMPLE: Tick = 25_013;
    let mut stepped = world();
    let mut lazy = world();
    let mut notices = (Vec::new(), Vec::new());
    let mut flights = 0;
    let mut rebuilt = 0;
    while stepped.tick() < END {
        let next = (stepped.tick() + SAMPLE).min(END);
        while stepped.tick() < next {
            stepped.step();
        }
        lazy.pass_to(next);
        notices.0.append(&mut stepped.take_notices());
        notices.1.append(&mut lazy.take_notices());
        let expected = stepped.ship(SHIP).unwrap().clone();
        if let Some(plan) = lazy.flight_plan(SHIP)
            && let Some(from_plan) =
                plan.at(next, lazy.data().bodies(), lazy.data().ships().unwrap())
        {
            assert_eq!(from_plan, expected, "rebuilt from the plan at {next}");
            rebuilt += 1;
        }
        let observed = lazy.ship(SHIP).unwrap().clone();
        assert_eq!(observed, expected, "observed at {next}");
        if matches!(expected.motion, Motion::Flying { .. }) {
            flights += 1;
        }
    }
    for outcome in stepped.take_outcomes() {
        assert!(outcome.result.is_ok(), "{outcome:?}");
    }
    assert!(rebuilt > 30 && flights > 30, "{rebuilt} {flights}");
    assert_eq!(notices.0, notices.1);
    let docked = notices
        .0
        .iter()
        .filter(|n| matches!(n.about, About::ShipDocked(_)));
    assert!(docked.count() >= 6, "{:?}", notices.0);
    assert!(
        !notices
            .0
            .iter()
            .any(|n| matches!(n.about, About::ShipMissed(_)))
    );

    // Ore was delivered to the moon, the same amount either way.
    let delivered = [&mut stepped, &mut lazy].map(|world| held(world, DELIVERED));
    assert_eq!(delivered[0], delivered[1]);
    assert!(delivered[0] > 1000, "{delivered:?}");
    lazy.settle();
    assert_eq!(lazy.state_hash(), stepped.state_hash());
    // Most of the time, the ship cost nothing.
    assert!(lazy.work_done() < END, "{}", lazy.work_done());
}

/// A typical ship reaches about 1/3 g, besides holding itself up against gravity, and
/// never more than its drive can give.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn a_typical_ship_cruises_at_a_third_of_g() {
    let mut world = world();
    let mut seen = 0;
    while world.tick() < 6 * HOUR {
        let next = world
            .ship_ids()
            .filter_map(|_| world.ships_unsettled().next_due())
            .min();
        world.pass_to(next.unwrap_or(world.tick() + MINUTE).max(world.tick() + 1));
        let route = world.ship(SHIP).unwrap().route.clone();
        let is_flight = route.is_some_and(|r| matches!(r.phase, sim::ships::Phase::Flying { .. }));
        let Some(plan) = world.flight_plan(SHIP).filter(|_| is_flight) else {
            continue;
        };
        // In thousandths of g: from mm/tick² to mm/s², over 9810 mm/s².
        let milli_g = |a: sim::Real| (a * sim::Real::from_int(3_600_000)).to_int() / 9_810;
        let summary = plan.summary();
        let (cruise, peak) = (milli_g(summary.cruise), milli_g(summary.peak));
        println!("cruise {cruise} mg, peak push {peak} mg, {:?}", summary);
        // Leg times are chosen so that guidance never asks for more than the cruise.
        assert!((270..=334).contains(&cruise), "{cruise}");
        assert!(peak < 1800 && summary.flip.is_some());
        seen += 1;
        world.pass_to(plan.end);
    }
    assert!(seen >= 3);
}

/// Warping at any speed, and looking at the ship or not, changes nothing.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn warp_and_looking_change_nothing() {
    const END: Tick = 4 * HOUR;
    let mut stepped = world();
    while stepped.tick() < END {
        stepped.step();
    }
    for (speed, looks) in [(1000, true), (30_000, false), (100, true), (7_777, true)] {
        let mut warped = world();
        while warped.tick() < END {
            warped.pass_to((warped.tick() + speed).min(END));
            if looks {
                warped.ship(SHIP);
                warped.catch_up([DELIVERED, LOAD_PAD], 1000);
            }
        }
        warped.settle();
        assert_eq!(warped.state_hash(), stepped.state_hash(), "{speed}");
    }
}

/// A saved state continues as if nothing had happened, from the middle of a flight.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn saving_in_flight_changes_nothing() {
    let mut world = world();
    world.jump_to(30 * MINUTE);
    assert!(matches!(
        world.ship(SHIP).unwrap().motion,
        Motion::Flying { .. }
    ));
    let saved = postcard::to_stdvec(world.state()).unwrap();
    let state = postcard::from_bytes(&saved).unwrap();
    let mut loaded = World::from_state(Arc::new(GameData::built_in()), state).unwrap();
    for world in [&mut world, &mut loaded] {
        world.jump_to(3 * HOUR);
    }
    assert_eq!(world.state_hash(), loaded.state_hash());
}

fn steer(world: &mut World, cmd: Command) {
    let stamped = Stamped {
        tick: world.tick(),
        player: PlayerId(1),
        seq: 0,
        cmd,
    };
    world.queue(stamped).unwrap();
}

/// Flown by hand, a ship is ticked; let go, it coasts on rails; given back to its route,
/// it plans a new flight from wherever it is.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn flying_by_hand_and_letting_go() {
    let script = |world: &mut World, lazy: bool| {
        let go = |world: &mut World, tick: Tick| match lazy {
            true => world.pass_to(tick),
            false => {
                while world.tick() < tick {
                    world.step()
                }
            }
        };
        go(world, 5 * MINUTE);
        steer(world, Command::TakeControl { ship: SHIP });
        go(world, 5 * MINUTE + 1);
        let up = Command::Steer {
            ship: SHIP,
            throttle: 900,
            turn: [0; 3],
        };
        steer(world, up);
        go(world, 8 * MINUTE);
        // Tips over a little, then lets go of everything.
        let tip = Command::Steer {
            ship: SHIP,
            throttle: 900,
            turn: [300, 0, 0],
        };
        steer(world, tip);
        go(world, 8 * MINUTE + 300);
        steer(
            world,
            Command::Steer {
                ship: SHIP,
                throttle: 0,
                turn: [0; 3],
            },
        );
        go(world, 20 * MINUTE);
        let motion = world.ship(SHIP).unwrap().motion.clone();
        let coasting = matches!(motion, Motion::Coasting { .. });
        steer(world, Command::ReleaseControl { ship: SHIP });
        go(world, 3 * HOUR);
        world.settle();
        coasting
    };
    let mut stepped = world();
    let mut lazy = world();
    assert!(script(&mut stepped, false), "coasting after letting go");
    assert!(script(&mut lazy, true));
    for outcome in stepped.take_outcomes() {
        assert!(outcome.result.is_ok(), "{outcome:?}");
    }
    assert_eq!(lazy.state_hash(), stepped.state_hash());
    let notices = stepped.take_notices();
    assert!(
        notices.iter().any(|n| n.about == About::ShipDocked(SHIP)),
        "{notices:?}"
    );
}

/// Without the afterburner the drive is too weak to lift off the planet, so the flight
/// doesn't end at the pad.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn a_weak_drive_misses() {
    let mut world = world();
    let pure = Command::SetDriveMode {
        ship: SHIP,
        mode: sim::DriveMode::Pure,
    };
    world
        .queue(Stamped {
            tick: 3,
            player: PlayerId(1),
            seq: 0,
            cmd: pure,
        })
        .unwrap();
    world.jump_to(2 * HOUR);
    let notices = world.take_notices();
    assert!(
        notices.iter().any(|n| n.about == About::ShipMissed(SHIP)),
        "{notices:?}"
    );
    assert!(world.ship(SHIP).unwrap().route.is_none());
    assert!(matches!(
        world.ship(SHIP).unwrap().motion,
        Motion::Landed { pad: None, .. }
    ));
}

#[test]
fn ships_are_built_on_pads_only() {
    let mut world = world();
    world.jump_to(2);
    let mut send = |cmd| {
        let tick = world.tick();
        world
            .queue(Stamped {
                tick,
                player: PlayerId(1),
                seq: 0,
                cmd,
            })
            .unwrap();
        world.step();
        world.take_outcomes().pop().unwrap().result
    };
    use sim::Rejection::*;
    let hauler = || Design::hauler();
    assert_eq!(
        send(Command::BuildShip {
            pad: LOAD_PAD,
            design: hauler()
        }),
        Err(PadTaken)
    );
    assert_eq!(
        send(Command::BuildShip {
            pad: DELIVERED,
            design: hauler()
        }),
        Err(NotAPad)
    );
    assert_eq!(
        send(Command::BuildShip {
            pad: UNLOAD_PAD,
            design: Design::default()
        }),
        Err(BadDesign)
    );
    let hold = send(Command::BuildShip {
        pad: UNLOAD_PAD,
        design: hauler(),
    })
    .unwrap()
    .unwrap();
    assert_eq!(
        send(Command::RemoveBuilding { id: hold }),
        Err(WrongBuilding)
    );
    let bad = Command::SetRoute {
        ship: ShipId(1),
        stops: vec![],
        cruise: 3270,
    };
    assert_eq!(send(bad), Err(BadRoute));
    let steer = Command::Steer {
        ship: ShipId(1),
        throttle: 10,
        turn: [0; 3],
    };
    assert_eq!(send(steer), Err(NotSteered));
    assert_eq!(send(Command::RemoveShip { ship: ShipId(1) }), Ok(None));
    assert_eq!(
        send(Command::RemoveShip { ship: ShipId(1) }),
        Err(NoSuchShip)
    );
    assert!(!world.contains(hold));
}

/// What a ship in flight costs at a high warp, as `World::take_profile` counts it: the
/// whole flight is run once, as it leaves, and after that bringing the ship along for a
/// frame runs it from the last checkpoint, never more than a checkpoint's worth of ticks
/// however far behind it is. The profile changes nothing.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn a_flight_costs_one_plan_and_then_little() {
    use sim::ships::plan::EVERY;
    let mut world = world();
    let mut stepped = world.clone();
    // Ten minutes docked first, then it leaves.
    world.pass_to(3);
    let leaves = world.ships_unsettled().next_due().unwrap();
    assert!(leaves > 10 * MINUTE);
    world.pass_to(leaves + 1);
    world.ship(SHIP);
    let leaving = world.take_profile();
    assert_eq!(leaving.plans_made, 1, "{leaving:?}");
    assert!(leaving.plan_ticks > 30 * MINUTE, "{leaving:?}");

    // Frames at 1000x, each 1000 ticks on.
    for _ in 0..100 {
        world.pass_to(world.tick() + 1000);
        world.ship(SHIP);
        let frame = world.take_profile();
        assert_eq!(frame.plans_made, 0, "{frame:?}");
        assert!(frame.ship_ticks < EVERY, "{frame:?}");
        assert!(frame.checkpoints_restored <= 1, "{frame:?}");
    }
    while stepped.tick() < world.tick() {
        stepped.step();
    }
    world.settle();
    assert_eq!(world.state_hash(), stepped.state_hash());
}

/// A ship flown by hand is run ahead on the workers too, a stretch at a time, each
/// started before the last is passed: passing time as the game does, it is drawn from
/// its plans and never run on the spot for long, and it ends where stepping puts it.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn a_ship_flown_by_hand_is_planned_ahead() {
    use sim::ships::plan::EVERY;
    let script = |world: &mut World, lazy: bool| {
        let go = |world: &mut World, tick: Tick| match lazy {
            true => world.pass_to(tick),
            false => {
                while world.tick() < tick {
                    world.step()
                }
            }
        };
        go(world, 5 * MINUTE);
        steer(world, Command::TakeControl { ship: SHIP });
        go(world, 5 * MINUTE + 1);
        let up = Command::Steer {
            ship: SHIP,
            throttle: 900,
            turn: [0; 3],
        };
        steer(world, up);
        go(world, 5 * MINUTE + 2);
    };
    let mut stepped = world();
    let mut world = world();
    script(&mut stepped, false);
    script(&mut world, true);
    world.take_profile();
    let end = world.tick() + 30 * MINUTE;
    let (mut frames, mut slow, mut plans) = (0, 0, 0);
    while world.tick() < end {
        let goal = (world.tick() + 1000).min(end);
        while world.tick() < goal {
            let ready = world.plans_ready_until().unwrap_or(goal);
            let next = (world.tick() + 60).min(goal).min(ready);
            if next <= world.tick() {
                break;
            }
            world.pass_to(next);
        }
        world.ship_pose(SHIP).unwrap();
        let frame = world.take_profile();
        assert_eq!(frame.plan_waits, 0, "{frame:?}");
        plans += frame.plans_made;
        if frame.ship_ticks >= EVERY {
            slow += 1;
        }
        frames += 1;
    }
    assert!(frames > 100, "{frames}");
    // Half an hour is several stretches.
    assert!(plans >= 4, "{plans} plans");
    assert!(
        slow <= 1,
        "{slow} of {frames} frames ran the ship on the spot"
    );
    // Straight up, it reaches pulvaris in under ten minutes, and with the throttle
    // still open it keeps lifting off its ground and coming down again.
    let ship = world.ship(SHIP).unwrap();
    assert!(
        matches!(ship.motion, Motion::Flying { .. } | Motion::Landed { .. }),
        "{:?}",
        ship.motion
    );
    while stepped.tick() < world.tick() {
        stepped.step();
    }
    world.settle();
    assert_eq!(world.state_hash(), stepped.state_hash());
}

/// Ships are drawn from the poses that their flight plans keep, without being run: at a
/// pose kept, exactly where the ship is, and in between, near it. Passing time so as not
/// to wait for plans changes nothing either.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn ships_are_drawn_from_their_plans() {
    use sim::ships::plan::{POSE_EVERY, Pose};
    let mut world = world();
    let mut stepped = world.clone();
    world.pass_to(3);
    let leaves = world.ships_unsettled().next_due().unwrap();
    let mut drawn = 0;
    let mut tick = leaves + 1;
    while tick < leaves + 20 * MINUTE {
        // As the game does: never further than the plans have got.
        let ready = world
            .plans_ready_until()
            .unwrap_or(tick)
            .max(world.tick() + 1);
        world.pass_to(tick.min(ready));
        let pose = world.ship_pose(SHIP).unwrap();
        world.take_profile();
        let now = world.tick();
        let ship = world.ship(SHIP).unwrap().clone();
        let exact = Pose::of(&ship, world.data().bodies(), now);
        if (now - leaves).is_multiple_of(POSE_EVERY) {
            assert_eq!(pose, exact, "at {now}");
        } else {
            let off = (pose.at - exact.at).length().to_int();
            // Well under a metre, at hundreds of metres a tick.
            assert!(off < 1000, "{off} mm off at {now}");
        }
        drawn += 1;
        tick = now + 997;
    }
    assert!(drawn > 50);
    while stepped.tick() < world.tick() {
        stepped.step();
    }
    world.settle();
    assert_eq!(world.state_hash(), stepped.state_hash());
}

// ---- Flying into orbits (milestone 7.1)

use sim::orbits::orbit::{Conic, Orbit};
use sim::ships::insertion::{OrbitTarget, Plane};

/// A hauler on a pad on the planet, one on a pad on the moon, and nothing else.
fn two_haulers() -> World {
    let mut world = World::with_data(Arc::new(GameData::built_in()));
    let pad = |body, x: i64| Command::BuildOnGround {
        kind: BuildingKind::DockingPad,
        body,
        at: Pos::new(x, 0, 0),
        heading: Angle::ZERO,
    };
    let hauler = |pad| Command::BuildShip {
        pad: EntityId(pad),
        design: Design::hauler(),
    };
    let commands = [
        (0, pad(SOLUM, 640_000_000)),
        (0, pad(PULVARIS, -174_000_000)),
        (1, hauler(0)),
        (1, hauler(1)),
    ];
    for (seq, (tick, cmd)) in commands.into_iter().enumerate() {
        world
            .queue(Stamped {
                tick,
                player: PlayerId(0),
                seq: seq as u32,
                cmd,
            })
            .unwrap();
    }
    world
}

fn order(world: &mut World, tick: Tick, seq: u32, cmd: Command) {
    let stamped = Stamped {
        tick,
        player: PlayerId(2),
        seq,
        cmd,
    };
    world.queue(stamped).unwrap();
}

fn into_orbit(ship: ShipId, body: BodyId, km: i64, plane: Plane) -> Command {
    Command::SetOrbit {
        ship,
        target: OrbitTarget {
            body,
            altitude: sim::Mm(km * 1_000_000),
            plane,
        },
        cruise: 3270,
    }
}

/// The orbit a ship coasts in, around which body.
fn coasting_orbit(world: &mut World, ship: ShipId) -> Option<(BodyId, Orbit)> {
    match world.ship(ship)?.motion {
        Motion::Coasting {
            frame,
            conic: Conic::Closed(orbit),
            ..
        } => Some((frame, orbit)),
        _ => None,
    }
}

/// Runs a world to `end` stepping every tick, or passing time lazily in uneven
/// stretches, rebuilding the ships from their flight plans on the way.
fn run(world: &mut World, end: Tick, lazy: bool) {
    const SAMPLE: Tick = 25_013;
    while world.tick() < end {
        let next = (world.tick() + SAMPLE).min(end);
        if !lazy {
            while world.tick() < next {
                world.step();
            }
            continue;
        }
        world.pass_to(next);
        for ship in world.ship_ids().collect::<Vec<_>>() {
            let expected = world.ship(ship).unwrap().clone();
            if let Some(plan) = world.flight_plan(ship)
                && let Some(rebuilt) =
                    plan.at(next, world.data().bodies(), world.data().ships().unwrap())
            {
                assert_eq!(rebuilt, expected, "ship {ship:?} rebuilt at {next}");
            }
        }
    }
    world.settle();
}

fn degrees(angle: Angle) -> i64 {
    (angle.to_turns() * sim::Real::from_int(360)).to_int()
}

/// Ordered into equatorial and polar orbits around the planet and its moon, from pads
/// on either, ships end in closed orbits of the height and tilt asked for; their
/// flight plans rebuilt anywhere equal stepping, and so does the end.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn ships_fly_into_orbits() {
    for (ship, body, km, plane) in [
        (ShipId(0), SOLUM, 100, Plane::Equatorial),
        (ShipId(0), SOLUM, 300, Plane::Polar),
        (ShipId(0), PULVARIS, 30, Plane::Polar),
        (ShipId(0), PULVARIS, 60, Plane::Equatorial),
        (ShipId(1), PULVARIS, 30, Plane::Equatorial),
        (ShipId(1), PULVARIS, 40, Plane::Polar),
        (ShipId(1), SOLUM, 200, Plane::Polar),
        (ShipId(1), SOLUM, 150, Plane::Equatorial),
    ] {
        let case = format!("ship {} to {body:?} at {km} km, {plane:?}", ship.0);
        let mut worlds = [two_haulers(), two_haulers()];
        for world in &mut worlds {
            order(world, 10, 0, into_orbit(ship, body, km, plane));
        }
        let [stepped, lazy] = &mut worlds;
        run(stepped, 12 * HOUR, false);
        run(lazy, 12 * HOUR, true);
        assert_eq!(lazy.state_hash(), stepped.state_hash(), "{case}");
        let notices = lazy.take_notices();
        assert_eq!(notices, stepped.take_notices(), "{case}");
        assert!(
            notices.iter().any(|n| n.about == About::ShipInOrbit(ship)),
            "{case}: {notices:?}"
        );
        let (frame, orbit) = coasting_orbit(lazy, ship).expect("coasting");
        assert_eq!(frame, body, "{case}");
        let radius = lazy.data().bodies().get(body).unwrap().radius.0;
        // In metres.
        let altitude = (orbit.radius().to_int() - radius) / 1000;
        let e = orbit.eccentricity();
        let tilt = degrees(orbit.inclination());
        println!("{case}: {altitude} m, e {e:?}, {tilt} degrees");
        let wanted = km * 1000;
        assert!(
            (altitude - wanted).abs() < wanted / 50,
            "{case}: {altitude}"
        );
        assert!(e < sim::Real::from_ratio(1, 100), "{case}: {e:?}");
        let wanted = match plane {
            Plane::Equatorial => 0,
            Plane::Polar => 90,
        };
        assert!((tilt - wanted).abs() <= 1, "{case}: {tilt}");
        assert!(lazy.ship(ship).unwrap().route.is_none());
    }
}

/// What the planner shows is what the order does: the same burns, and one coast on
/// rails between them.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn the_plan_shown_is_the_plan_flown() {
    let mut world = two_haulers();
    world.jump_to(10);
    let target = OrbitTarget {
        body: PULVARIS,
        altitude: sim::Mm(30_000_000),
        plane: Plane::Polar,
    };
    let shown = world.plan_orbit(SHIP, target, 3270).unwrap();
    let kinds: Vec<_> = shown.burns.iter().map(|b| b.kind).collect();
    use sim::ships::insertion::BurnKind::*;
    assert_eq!(kinds, [Ascent, Transfer, Capture, PlaneChange, Circularise]);
    let used = shown.propellant.to_int();
    assert!(used > 0 && (used as u64) < shown.aboard, "{used}");
    let path = sim::ships::insertion::path(world.data().bodies(), &shown.flight);
    assert!(path.iter().any(|p| p.frame == SOLUM) && path.iter().any(|p| p.frame == PULVARIS));
    order(
        &mut world,
        10,
        0,
        into_orbit(SHIP, PULVARIS, 30, Plane::Polar),
    );
    world.step();
    assert_eq!(
        world.ship(SHIP).unwrap().burns(),
        shown.flight.burns.as_slice()
    );
    // Ahead, the way is known from the plan, then from the orbit it ends in.
    let end = shown.flight.burns.last().unwrap().arrive;
    let plan = world.flight_plan(SHIP).unwrap();
    plan.summary();
    let ahead = world.ship_ahead(SHIP, end + HOUR).unwrap();
    assert_eq!(ahead.0, PULVARIS);
    // Close approaches: into the moon's sphere, and down to the height asked for.
    let found = world.intercepts(SHIP, end + HOUR - world.tick());
    let into = found
        .crossings
        .iter()
        .find(|c| c.to == PULVARIS)
        .expect("crosses");
    let coast = shown
        .flight
        .coasts
        .iter()
        .find(|c| c.frame == PULVARIS)
        .unwrap();
    assert!(into.tick.abs_diff(coast.from) < 100, "{into:?} {coast:?}");
    let moon = found
        .approaches
        .iter()
        .find(|a| a.with == sim::ships::track::Near::Body(PULVARIS))
        .unwrap();
    let km = moon.distance.to_int() / 1_000_000;
    assert!((25..=35).contains(&km), "{km} km");
    // The other hauler, on the moon, is passed close by too.
    let other = found
        .approaches
        .iter()
        .find(|a| a.with == sim::ships::track::Near::Ship(ShipId(1)));
    assert!(other.is_some(), "{found:?}");
}

/// In orbit around the moon, the hauler is sent back to its pad on the planet with a
/// route, and docks there. Saved half way to the moon, warped or looked at, nothing
/// changes.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn from_orbit_back_to_a_pad() {
    let script = |world: &mut World| {
        order(
            world,
            10,
            0,
            into_orbit(SHIP, PULVARIS, 50, Plane::Equatorial),
        );
        let back = Command::SetRoute {
            ship: SHIP,
            stops: vec![Stop {
                pad: EntityId(0),
                cargo: Cargo::Unload,
                dwell: MINUTE,
            }],
            cruise: 3270,
        };
        order(world, 8 * HOUR, 1, back);
    };
    let mut stepped = two_haulers();
    script(&mut stepped);
    run(&mut stepped, 14 * HOUR, false);
    let notices = stepped.take_notices();
    let docked = notices
        .iter()
        .position(|n| n.about == About::ShipDocked(SHIP));
    let in_orbit = notices
        .iter()
        .position(|n| n.about == About::ShipInOrbit(SHIP));
    assert!(in_orbit.is_some() && docked > in_orbit, "{notices:?}");

    let mut lazy = two_haulers();
    script(&mut lazy);
    run(&mut lazy, 14 * HOUR, true);
    assert_eq!(lazy.state_hash(), stepped.state_hash());

    // Saved while coasting to the moon.
    let mut saved = two_haulers();
    script(&mut saved);
    saved.jump_to(HOUR + 7);
    let bytes = postcard::to_stdvec(saved.state()).unwrap();
    let state = postcard::from_bytes(&bytes).unwrap();
    let mut loaded = World::from_state(Arc::new(GameData::built_in()), state).unwrap();
    loaded.jump_to(14 * HOUR);
    assert_eq!(loaded.state_hash(), stepped.state_hash());

    for (speed, looks) in [(1000, true), (30_000, false), (7_777, true)] {
        let mut warped = two_haulers();
        script(&mut warped);
        while warped.tick() < 14 * HOUR {
            warped.pass_to((warped.tick() + speed).min(14 * HOUR));
            if looks {
                warped.ship_pose(SHIP);
                warped.intercepts(SHIP, HOUR);
                warped.ship(ShipId(1));
            }
        }
        warped.settle();
        assert_eq!(warped.state_hash(), stepped.state_hash(), "{speed}");
    }
}

/// A ship on its way to the moon, still low over the planet, is ordered into orbit
/// around the planet instead: it climbs on from where it is.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn into_orbit_from_a_flight() {
    let script = |world: &mut World| {
        let route = Command::SetRoute {
            ship: SHIP,
            stops: vec![Stop {
                pad: EntityId(1),
                cargo: Cargo::Unload,
                dwell: MINUTE,
            }],
            cruise: 3270,
        };
        order(world, 10, 0, route);
        order(
            world,
            10 + MINUTE,
            1,
            into_orbit(SHIP, SOLUM, 200, Plane::Polar),
        );
    };
    let mut stepped = two_haulers();
    script(&mut stepped);
    let mut lazy = two_haulers();
    script(&mut lazy);
    run(&mut stepped, 4 * HOUR, false);
    run(&mut lazy, 4 * HOUR, true);
    assert_eq!(lazy.state_hash(), stepped.state_hash());
    let notices = stepped.take_notices();
    assert!(
        notices.iter().any(|n| n.about == About::ShipInOrbit(SHIP)),
        "{notices:?}"
    );
    let (frame, orbit) = coasting_orbit(&mut stepped, SHIP).expect("coasting");
    assert_eq!(frame, SOLUM);
    assert_eq!(degrees(orbit.inclination()), 90);
}

/// Orders that can't be flown are rejected, and change nothing.
#[test]
fn impossible_orbits_are_rejected() {
    use sim::Rejection::*;
    let mut world = two_haulers();
    world.jump_to(2);
    let mut accepted = Vec::new();
    let mut send = |cmd: Command| -> Result<Option<EntityId>, sim::Rejection> {
        let tick = world.tick();
        order(&mut world, tick, 0, cmd.clone());
        world.step();
        let result = world.take_outcomes().pop().unwrap().result;
        if result.is_ok() {
            accepted.push((tick, cmd));
        }
        result
    };
    let fornax = BodyId(0);
    let slow = Command::SetOrbit {
        ship: SHIP,
        target: OrbitTarget {
            body: SOLUM,
            altitude: sim::Mm(100_000_000),
            plane: Plane::Polar,
        },
        cruise: 0,
    };
    let pure = Command::SetDriveMode {
        ship: SHIP,
        mode: sim::DriveMode::Pure,
    };
    let cases = [
        (into_orbit(SHIP, SOLUM, 1, Plane::Equatorial), Err(BadOrbit)),
        (
            into_orbit(SHIP, SOLUM, 4000, Plane::Equatorial),
            Err(BadOrbit),
        ),
        (into_orbit(SHIP, fornax, 1000, Plane::Polar), Err(BadOrbit)),
        (
            into_orbit(SHIP, BodyId(99), 100, Plane::Polar),
            Err(NoSuchBody),
        ),
        (
            into_orbit(ShipId(7), SOLUM, 100, Plane::Polar),
            Err(NoSuchShip),
        ),
        (slow, Err(BadRoute)),
        (pure, Ok(None)),
        // The pure torch is too weak to lift off the planet.
        (into_orbit(SHIP, SOLUM, 100, Plane::Polar), Err(OutOfReach)),
    ];
    for (cmd, result) in cases {
        assert_eq!(send(cmd.clone()), result, "{cmd:?}");
    }
    let mut reference = two_haulers();
    for (tick, cmd) in accepted {
        order(&mut reference, tick, 0, cmd);
    }
    while reference.tick() < world.tick() {
        reference.step();
    }
    assert_eq!(reference.state_hash(), world.state_hash());
}
