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
        let (cruise, peak) = (milli_g(plan.summary.cruise), milli_g(plan.summary.peak));
        println!(
            "cruise {cruise} mg, peak push {peak} mg, {:?}",
            plan.summary
        );
        // Leg times are chosen so that guidance never asks for more than the cruise.
        assert!((270..=334).contains(&cruise), "{cruise}");
        assert!(peak < 1800 && plan.summary.flip.is_some());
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
