//! Physics near the player: milestone 7. Crates and robots in bubbles on the ground and in
//! spinning rings, felt gravity, and ships docking through the bubble.

mod common;

use common::parse_log;
use sim::physics::{CRATE_HALF, Thing};
use sim::ships::Motion;
use sim::ships::spin::{from_rpm, radians};
use sim::{
    Angle, BodyId, Bubble, BuildingKind, Command, Design, EntityId, GameData, Kind, PlayerId, Pos,
    Real, ShipId, Stamped, TICKS_PER_SECOND, ThingId, Tick, Vec3, World,
};
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};

const SOLUM: BodyId = BodyId(1);
const PULVARIS: BodyId = BodyId(2);

fn send(world: &mut World, cmd: Command) {
    static SEQ: AtomicU32 = AtomicU32::new(0);
    let stamped = Stamped {
        tick: world.tick(),
        player: PlayerId(0),
        seq: SEQ.fetch_add(1, Ordering::Relaxed),
        cmd,
    };
    world.queue(stamped).unwrap();
}

fn steps(world: &mut World, ticks: Tick) {
    for _ in 0..ticks {
        world.step();
    }
    for outcome in world.take_outcomes() {
        assert!(outcome.result.is_ok(), "{outcome:?}");
    }
}

fn thing(world: &World, id: u32) -> Thing {
    world.things().get(ThingId(id)).unwrap().clone()
}

/// mm.
fn metres(v: Vec3) -> [i64; 3] {
    [v.x, v.y, v.z].map(|c| c.to_int())
}

const MINUTE: Tick = 60 * TICKS_PER_SECOND;
const SHIP: ShipId = ShipId(0);

/// A liner with both rings at 9 rpm, turning opposite ways, flung up off Pulvaris and
/// coasting: in free fall, so that nothing but the spin of the rings is felt in them.
fn liner_coasting() -> World {
    let mut world = World::with_data(Arc::new(GameData::built_in()));
    let pad = Command::BuildOnGround {
        kind: BuildingKind::DockingPad,
        body: PULVARIS,
        at: Pos::new(-174_000_000, 0, 0),
        heading: Angle::ZERO,
    };
    send(&mut world, pad);
    steps(&mut world, 1);
    let liner = Command::BuildShip {
        pad: EntityId(0),
        design: Design::liner(),
    };
    send(&mut world, liner);
    steps(&mut world, 1);
    for (ring, rpm) in [(0, 9), (1, -9)] {
        send(
            &mut world,
            Command::SetSpin {
                ship: SHIP,
                ring,
                rpm,
            },
        );
    }
    // Three minutes to spin up, at 3 rpm a minute.
    steps(&mut world, 4 * MINUTE);
    send(&mut world, Command::TakeControl { ship: SHIP });
    steps(&mut world, 1);
    let up = Command::Steer {
        ship: SHIP,
        throttle: 400,
        turn: [0; 3],
    };
    send(&mut world, up);
    steps(&mut world, 20 * TICKS_PER_SECOND);
    let off = Command::Steer {
        ship: SHIP,
        throttle: 0,
        turn: [0; 3],
    };
    send(&mut world, off);
    steps(&mut world, 30);
    let motion = &world.ship(SHIP).unwrap().motion;
    assert!(matches!(motion, Motion::Coasting { .. }), "{motion:?}");
    world
}

/// The first exit test of milestone 7: a crate let go of inside a spinning ring falls
/// to the floor, and drifts sideways against the spin as much as Coriolis says. Seen
/// from outside, it moves in a straight line, at the speed the ring had where it was let
/// go, while the floor turns on under it.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn a_crate_drifts_sideways_in_a_spinning_ring() {
    let mut world = liner_coasting();
    let r0 = 9_000;
    let ring = Bubble::Ring {
        ship: SHIP,
        ring: 0,
    };
    let drop = Command::Drop {
        bubble: ring,
        at: [r0 * 1000, 0, 0],
        kind: Kind::Crate,
    };
    send(&mut world, drop);
    // Down is outwards: about 1 g on the floor, 12 m out at 9 rpm.
    steps(&mut world, 1);
    let felt = world.felt(ThingId(0)).unwrap() * Real::from_int(3600);
    assert!(
        felt.x > Real::from_int(7000) && felt.x < Real::from_int(8500),
        "{felt:?}"
    );
    let floor = 12_000 - CRATE_HALF / 1000;
    let mut ticks = 1;
    let mut at = Vec3::default();
    // Until just before it reaches the floor, while it falls freely.
    loop {
        let next = thing(&world, 0).rigid.pos();
        if (next.x.squared() + next.z.squared()).sqrt() > Real::from_int(floor - 150) {
            break;
        }
        at = next;
        ticks += 1;
        steps(&mut world, 1);
    }
    let ticks = ticks - 1;
    let omega = radians(from_rpm(9));
    let t = Real::from_int(ticks);
    let r0 = Real::from_int(r0);
    let outside = Vec3::new(r0, Real::ZERO, -(omega * r0 * t));
    let expected = outside.turned(Angle::from_radians(-(omega * t)));
    let miss = (at - expected).length();
    println!(
        "after {ticks} ticks at {:?}, expected {:?}",
        metres(at),
        metres(expected)
    );
    assert!(miss < Real::from_int(20), "missed by {miss:?} mm");
    // Against the spin, by well over a metre: without Coriolis it would fall straight.
    assert!(expected.z > Real::from_int(1000) && at.z > Real::from_int(1000));
    // It lands, and stays on the floor.
    steps(&mut world, 3 * TICKS_PER_SECOND);
    let crate_ = thing(&world, 0);
    let out = (crate_.rigid.pos().x.squared() + crate_.rigid.pos().z.squared()).sqrt();
    assert!(
        crate_.grounded && out > Real::from_int(floor - 100),
        "{crate_:?}"
    );
}

/// Spinning one ring down turns the ship, so it has to fly, ticked, while its gyroscopes
/// hold it; spinning down two that turn opposite ways doesn't, so it goes on coasting.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn counter_rotating_rings_cancel_out() {
    for both in [false, true] {
        let mut world = liner_coasting();
        send(
            &mut world,
            Command::SetSpin {
                ship: SHIP,
                ring: 0,
                rpm: 0,
            },
        );
        if both {
            send(
                &mut world,
                Command::SetSpin {
                    ship: SHIP,
                    ring: 1,
                    rpm: 0,
                },
            );
        }
        steps(&mut world, MINUTE);
        let motion = &world.ship(SHIP).unwrap().motion;
        let coasting = matches!(motion, Motion::Coasting { .. });
        assert_eq!(coasting, both, "{motion:?}");
    }
}

fn solum_ground() -> Bubble {
    Bubble::Ground {
        body: SOLUM,
        origin: Pos::new(640_000_000, 0, -40_000),
        heading: Angle::ZERO,
    }
}

/// How high a robot jumps on a body, in mm.
fn jump_on(body: BodyId, surface: i64) -> i64 {
    let mut world = World::with_data(Arc::new(GameData::built_in()));
    let bubble = Bubble::Ground {
        body,
        origin: Pos::new(surface, 0, 0),
        heading: Angle::ZERO,
    };
    send(
        &mut world,
        Command::Drop {
            bubble,
            at: [0, 1_000_000, 0],
            kind: Kind::Robot,
        },
    );
    steps(&mut world, 2 * TICKS_PER_SECOND);
    let standing = thing(&world, 0);
    assert!(standing.grounded && standing.still, "{standing:?}");
    let jump = Command::Walk {
        thing: ThingId(0),
        dir: [0; 3],
        jump: true,
    };
    send(&mut world, jump);
    let mut highest = 0;
    for _ in 0..6 * TICKS_PER_SECOND {
        steps(&mut world, 1);
        highest = highest.max(thing(&world, 0).rigid.at[1] - standing.rigid.at[1]);
    }
    assert!(thing(&world, 0).grounded, "lands again");
    highest / 1000
}

/// Robots stand, walk and jump, with down where gravity is felt.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn robots_walk_and_jump() {
    let mut world = World::with_data(Arc::new(GameData::built_in()));
    send(
        &mut world,
        Command::Drop {
            bubble: solum_ground(),
            at: [0, 1_000_000, 0],
            kind: Kind::Robot,
        },
    );
    steps(&mut world, 2 * TICKS_PER_SECOND);
    let robot = thing(&world, 0);
    assert!(robot.grounded && robot.still, "{robot:?}");
    // Standing on the ground: its middle is its radius above it.
    // (The ground is a heightfield, which a resting ball sinks into by a millimetre.)
    assert!((robot.rigid.at[1] - 400_000).abs() < 2000, "{robot:?}");
    // 9.81 m/s² less what the turning of the planet takes away at the equator.
    let felt = world.felt(ThingId(0)).unwrap() * Real::from_int(3600);
    assert!(
        felt.y < Real::from_int(-9200) && felt.y > Real::from_int(-9850),
        "{felt:?}"
    );
    assert!(felt.x.abs() < Real::from_int(100) && felt.z.abs() < Real::from_int(100));

    let east = Command::Walk {
        thing: ThingId(0),
        dir: [1000, 0, 0],
        jump: false,
    };
    send(&mut world, east);
    steps(&mut world, 3 * TICKS_PER_SECOND);
    let walking = thing(&world, 0);
    assert!(walking.rigid.at[0] > 10_000_000, "{walking:?}");
    assert!(
        (walking.rigid.vel[0] - 4_000_000).abs() < 100_000,
        "{walking:?}"
    );
    let stop = Command::Walk {
        thing: ThingId(0),
        dir: [0; 3],
        jump: false,
    };
    send(&mut world, stop);
    steps(&mut world, 2 * TICKS_PER_SECOND);
    assert!(thing(&world, 0).still);
    assert!(world.things().is_resting());

    // On the moon, with a fifth of the gravity, it jumps five times as high.
    let here = jump_on(SOLUM, 640_000_000);
    let moon = jump_on(PULVARIS, -174_000_000);
    println!("jumps {here} mm on Solum, {moon} mm on Pulvaris");
    assert!((400..520).contains(&here), "{here}");
    assert!(moon > here * 4 && moon < here * 6, "{moon}");
}

fn docking_log() -> World {
    let log = parse_log(include_str!("../../logs/docking.ron"));
    let mut world = World::with_data(Arc::new(GameData::built_in()));
    for stamped in log {
        world.queue(stamped).unwrap();
    }
    world
}

/// Ships dock through the bubble: the hauler of the docking log comes down onto each
/// pad by physics, and only then is linked to it.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn ships_dock_through_the_bubble() {
    let mut world = docking_log();
    let mut docking = None;
    let mut docked = None;
    while world.tick() < 4 * 60 * MINUTE && docked.is_none() {
        world.pass_to(world.tick() + 600);
        let ship = world.ship(SHIP).unwrap();
        if docking.is_none() && matches!(ship.motion, Motion::Docking { .. }) {
            docking = Some(world.tick());
        }
        for notice in world.take_notices() {
            if notice.about == sim::About::ShipDocked(SHIP) {
                docked = Some(notice.tick);
            }
        }
    }
    let (docking, docked) = (docking.unwrap(), docked.unwrap());
    assert!(
        docked >= docking && docked - docking <= sim::ships::dock::DOCKING,
        "{docking} {docked}"
    );
    let Motion::Landed { pad, place, .. } = world.ship(SHIP).unwrap().motion else {
        panic!("not standing");
    };
    assert_eq!((pad, place.body), (Some(EntityId(2)), PULVARIS));
}

/// Physics gives the same at any speed of time, looking or not, and after a save.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn physics_is_the_same_however_time_passes() {
    const END: Tick = 216_000;
    let mut stepped = docking_log();
    while stepped.tick() < END {
        stepped.step();
    }
    for speed in [1000, 7_777, 100_000] {
        let mut warped = docking_log();
        while warped.tick() < END {
            warped.pass_to((warped.tick() + speed).min(END));
            let _ = warped.ship(SHIP);
        }
        warped.settle();
        assert_eq!(warped.state_hash(), stepped.state_hash(), "{speed}");
    }
    // Saved in the middle of docking.
    let mut world = docking_log();
    world.jump_to(203_000);
    assert!(matches!(
        world.ship(SHIP).unwrap().motion,
        Motion::Docking { .. }
    ));
    let saved = postcard::to_stdvec(world.state()).unwrap();
    let state = postcard::from_bytes(&saved).unwrap();
    let mut loaded = World::from_state(Arc::new(GameData::built_in()), state).unwrap();
    loaded.jump_to(END);
    assert_eq!(loaded.state_hash(), stepped.state_hash());
}

/// The same in a ring, where nothing ever rests, with a robot walking in it.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn rings_are_the_same_however_time_passes() {
    let start = |world: &mut World| {
        let ring = Bubble::Ring {
            ship: SHIP,
            ring: 1,
        };
        send(
            world,
            Command::Drop {
                bubble: ring,
                at: [10_000_000, 0, 0],
                kind: Kind::Robot,
            },
        );
        send(
            world,
            Command::Drop {
                bubble: ring,
                at: [8_000_000, 500_000, 0],
                kind: Kind::Crate,
            },
        );
    };
    let walk = |world: &mut World| {
        let walk = Command::Walk {
            thing: ThingId(0),
            dir: [0, 0, 1000],
            jump: true,
        };
        send(world, walk);
    };
    let mut stepped = liner_coasting();
    let mut lazy = liner_coasting();
    start(&mut stepped);
    start(&mut lazy);
    let from = stepped.tick();
    steps(&mut stepped, 120);
    lazy.pass_to(from + 120);
    walk(&mut stepped);
    walk(&mut lazy);
    steps(&mut stepped, 600);
    lazy.pass_to(from + 720);
    lazy.settle();
    assert_eq!(lazy.state_hash(), stepped.state_hash());
    let robot = thing(&stepped, 0);
    assert!(robot.grounded, "{robot:?}");
}

/// A place on a body where the terrain is like `wanted`, as the origin of a bubble.
fn ground_where(
    body: BodyId,
    wanted: impl Fn(&sim::terrain::Sample) -> bool,
) -> (Bubble, sim::terrain::Sample) {
    let data = GameData::built_in();
    let terrain = data.terrain(body).unwrap();
    let r = data.bodies().get(body).unwrap().radius.0;
    for i in 0..20_000i64 {
        let y = r - (2 * i + 1) * r / 20_000;
        let across = (r * r - y * y).isqrt();
        let (s, c) = Angle::from_degrees(i * 137).sin_cos();
        let origin = Pos::new(
            (Real::from_int(across) * c).to_int(),
            y,
            (Real::from_int(across) * s).to_int(),
        );
        let sample = terrain.sample([origin.x.0, origin.y.0, origin.z.0]);
        if wanted(&sample) {
            let heading = Angle::ZERO;
            return (
                Bubble::Ground {
                    body,
                    origin,
                    heading,
                },
                sample,
            );
        }
    }
    panic!("nowhere")
}

/// Deep water on solum: the bubble, and the height of the sea above its floor, in µm.
fn sea() -> (Bubble, i64) {
    let (bubble, sample) = ground_where(SOLUM, |s| {
        s.liquid
            .is_some_and(|(_, level)| level.0 - s.height.0 > 20_000)
    });
    let (_, level) = sample.liquid.unwrap();
    (bubble, (level.0 - sample.height.0) * 1000)
}

/// Robots float in water, swim where they are told, dive and come up again; crates
/// float too. Nothing walks on the sea floor.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn robots_swim() {
    let (bubble, surface) = sea();
    let mut world = World::with_data(Arc::new(GameData::built_in()));
    // Five metres under.
    send(
        &mut world,
        Command::Drop {
            bubble,
            at: [0, surface - 5_000_000, 0],
            kind: Kind::Robot,
        },
    );
    send(
        &mut world,
        Command::Drop {
            bubble,
            at: [3_000_000, surface - 2_000_000, 0],
            kind: Kind::Crate,
        },
    );
    steps(&mut world, 40 * TICKS_PER_SECOND);
    let robot = thing(&world, 0);
    // Up at the surface, mostly under it, and floating still.
    let below = surface - robot.rigid.at[1];
    assert!((0..400_000).contains(&below), "{below} {robot:?}");
    assert!(!robot.grounded && robot.still, "{robot:?}");
    let crate_ = thing(&world, 1);
    let below = surface - crate_.rigid.at[1];
    assert!((-250_000..250_000).contains(&below), "{below} {crate_:?}");

    // Swimming along: slower than walking.
    let swim = |dir| Command::Walk {
        thing: ThingId(0),
        dir,
        jump: false,
    };
    send(&mut world, swim([1000, 0, 0]));
    steps(&mut world, 4 * TICKS_PER_SECOND);
    let along = thing(&world, 0).rigid.at[0] - robot.rigid.at[0];
    assert!((3_000_000..6_500_000).contains(&along), "{along}");
    // Diving.
    send(&mut world, swim([0, -1000, 0]));
    steps(&mut world, 3 * TICKS_PER_SECOND);
    let dived = thing(&world, 0).rigid.at[1];
    assert!(surface - dived > 2_000_000, "{}", surface - dived);
    // Let go, it comes up again.
    send(&mut world, swim([0, 0, 0]));
    steps(&mut world, 30 * TICKS_PER_SECOND);
    let robot = thing(&world, 0);
    assert!(
        (0..400_000).contains(&(surface - robot.rigid.at[1])),
        "{robot:?}"
    );
}

/// On uneven ground and in water, physics gives the same at any speed of time, and
/// after a save.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn terrain_is_the_same_however_time_passes() {
    const END: Tick = 3 * MINUTE;
    // On the steep side of a crater, where things roll and slide.
    let (slope, _) = ground_where(PULVARIS, |s| s.height.0 < -500_000);
    let (water, surface) = sea();
    let start = || {
        let mut world = World::with_data(Arc::new(GameData::built_in()));
        let drops = [
            (slope, [0, 3_000_000, 0], Kind::Crate),
            (slope, [2_000_000, 3_000_000, 1_000_000], Kind::Robot),
            (water, [0, surface - 3_000_000, 0], Kind::Robot),
            (water, [1_000_000, surface + 1_000_000, 0], Kind::Crate),
        ];
        for (bubble, at, kind) in drops {
            send(&mut world, Command::Drop { bubble, at, kind });
        }
        world.step();
        let walk = |thing, dir| Command::Walk {
            thing: ThingId(thing),
            dir,
            jump: false,
        };
        send(&mut world, walk(1, [600, 0, 300]));
        send(&mut world, walk(2, [-500, -200, 700]));
        world
    };
    let mut stepped = start();
    while stepped.tick() < END {
        stepped.step();
    }
    for speed in [7, 600, 10_000] {
        let mut warped = start();
        while warped.tick() < END {
            warped.pass_to((warped.tick() + speed).min(END));
        }
        warped.settle();
        assert_eq!(warped.state_hash(), stepped.state_hash(), "{speed}");
    }
    let mut world = start();
    world.jump_to(END / 2);
    let saved = postcard::to_stdvec(world.state()).unwrap();
    let state = postcard::from_bytes(&saved).unwrap();
    let mut loaded = World::from_state(Arc::new(GameData::built_in()), state).unwrap();
    loaded.jump_to(END);
    assert_eq!(loaded.state_hash(), stepped.state_hash());
    // The crate slid or rolled down from where it was dropped.
    let crate_ = thing(&stepped, 0);
    let moved = crate_.rigid.at[0].abs() + crate_.rigid.at[2].abs();
    assert!(moved > 100_000, "{crate_:?}");
}
