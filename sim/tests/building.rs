//! Building on grids, and passing time there at any speed: milestones 3 and 5.

mod common;

use common::{Site, parse_log, step_to, world_with};
use sim::world::layout::{Dir, MAX_FOUNDATIONS};
use sim::{
    About, Angle, BeltTierId, BodyId, BuildingKind, Cell, Command, Entity, EntityId, GameData,
    GridId, InPort, OutPort, Placement, PlayerId, Pos, Rejection, Rotation, Stamped, Tick, World,
};
use std::sync::Arc;

fn two_grids() -> World {
    let log = parse_log(include_str!("../../logs/two_grids.ron"));
    world_with(Arc::new(GameData::built_in()), &log)
}

fn send(world: &mut World, cmd: Command) -> Result<Option<EntityId>, Rejection> {
    let stamped = Stamped {
        tick: world.tick(),
        player: PlayerId(0),
        seq: 0,
        cmd,
    };
    world.queue(stamped).unwrap();
    world.step();
    world.take_outcomes().pop().unwrap().result
}

#[test]
fn a_belt_joins_two_grids_on_curved_ground() {
    let mut world = two_grids();
    world.jump_to(60_000);
    for outcome in world.take_outcomes() {
        assert!(outcome.result.is_ok(), "{outcome:?}");
    }
    // Each drill on the ground has one of its own.
    assert_eq!(world.layout().grids().count(), 4);
    let Some(Entity::Belt(belt)) = world.entity(EntityId(4)) else {
        panic!("not a belt")
    };
    let curve = world.layout().belt(EntityId(4)).unwrap();
    assert_eq!(belt.length(), curve.length());
    assert!((40_000..90_000).contains(&belt.length().0), "{belt:?}");
    let Some(Entity::Storage(storage)) = world.entity(EntityId(2)) else {
        panic!("not a storage")
    };
    // A plate for every 2 of 10 ore a minute, less those still on the way.
    assert!((70..84).contains(&storage.total()), "{storage:?}");
}

/// The second exit test of milestone 5, with a world of every kind of thing in it.
#[test]
fn warp_changes_nothing_but_speed() {
    const END: Tick = 500_000;
    let mut stepped = two_grids();
    let mut notices = Vec::new();
    step_to(&mut stepped, END);
    let expected = stepped.take_notices();
    let told = |what: fn(&About) -> bool| expected.iter().filter(|n| what(&n.about)).count();
    assert!(
        told(|about| matches!(about, About::Watch { .. })) > 8,
        "{expected:?}"
    );

    // In ticks per frame: none, the three speeds of stasis pods, and a mix.
    for speeds in [&[1][..], &[30], &[100], &[1000], &[1, 1000, 1, 30, 777]] {
        let mut warped = two_grids();
        for speed in speeds.iter().cycle() {
            let next = (warped.tick() + speed).min(END);
            warped.pass_to(next);
            notices.append(&mut warped.take_notices());
            if next == END {
                break;
            }
        }
        warped.settle();
        assert_eq!(warped.state_hash(), stepped.state_hash(), "{speeds:?}");
        assert_eq!(std::mem::take(&mut notices), expected, "{speeds:?}");
    }
}

#[test]
fn positions_are_saved() {
    let mut world = two_grids();
    world.jump_to(60_000);
    let text = ron::to_string(world.state()).unwrap();
    let data = Arc::new(world.data().clone());
    let mut loaded = World::from_state(data, ron::from_str(&text).unwrap()).unwrap();
    for world in [&mut world, &mut loaded] {
        world.jump_to(300_000);
    }
    assert_eq!(loaded.state_hash(), world.state_hash());
    // The space taken isn't saved, but found again.
    let build = |x| {
        Command::Build(Placement {
            kind: BuildingKind::Merger,
            grid: GridId(0),
            cell: Cell::new(x, 1, 5),
            rotation: Rotation(0),
        })
    };
    assert_eq!(send(&mut loaded, build(10)), Err(Rejection::SpaceTaken));
    assert!(send(&mut loaded, build(7)).is_ok());
}

#[test]
fn buildings_can_be_turned_and_removed() {
    let mut world = two_grids();
    world.jump_to(10);
    world.take_outcomes();
    let rotate = |id, turns| Command::Rotate {
        building: EntityId(id),
        rotation: Rotation(turns),
    };
    assert_eq!(send(&mut world, rotate(0, 1)), Err(Rejection::StillLinked));
    let belt = EntityId(3);
    send(&mut world, Command::RemoveBuilding { id: belt }).unwrap();
    assert!(world.layout().belt(belt).is_none());
    assert_eq!(send(&mut world, rotate(0, 4)), Err(Rejection::BadSize));
    assert_eq!(send(&mut world, rotate(9, 1)), Err(Rejection::NotPlaced));
    send(&mut world, rotate(0, 1)).unwrap();

    // It now gives to the back, and a belt can be laid from there.
    let from = OutPort {
        entity: EntityId(0),
        port: 0,
    };
    let to = InPort {
        entity: EntityId(1),
        port: 0,
    };
    let (grid, spot) = (world.layout().grid(GridId(2)), world.layout().output(from));
    let off = (spot.unwrap().facing + grid.unwrap().frame.z).length();
    assert!(off.is_zero(), "faces {spot:?}, not {:?}", Dir::BACK);
    assert_eq!(
        send(&mut world, Command::Connect { from, to }),
        Err(Rejection::PortsDontMeet)
    );
    let tier = BeltTierId(0);
    send(&mut world, Command::LayBelt { from, to, tier }).unwrap();

    send(&mut world, Command::RemoveBuilding { id: EntityId(0) }).unwrap();
    assert!(world.layout().grid(GridId(2)).is_none());
}

#[test]
fn foundations_in_a_row_make_one_grid() {
    let mut world = World::new();
    let size = MAX_FOUNDATIONS;
    for i in 0..4 {
        let foundations = Command::PlaceFoundations {
            body: BodyId(1),
            at: Pos::new(640_000_000, 0, -64_000 * i),
            heading: Angle::ZERO,
            width: size,
            depth: size,
        };
        send(&mut world, foundations).unwrap();
    }
    assert_eq!(world.layout().grids().count(), 1);
    let cells = world.layout().grid(GridId(0)).unwrap().foundations.len();
    assert_eq!(cells, 4 * 64 * 64);
}

/// Everything that can be made so far, with one machine for each step.
#[test]
fn ore_becomes_motors() {
    let mut site = Site::new(Arc::new(GameData::built_in()));
    let motor = site.machine("motor");
    // In the order of the motor's inputs.
    for line in [
        ["mine_iron", "smelt_iron", "gear"],
        ["mine_copper", "smelt_copper", "copper_wire"],
    ] {
        let [drill, furnace, crafter] = line.map(|recipe| site.machine(recipe));
        site.link(drill, furnace);
        site.link(furnace, crafter);
        site.link(crafter, motor);
    }
    let store = site.place(BuildingKind::Storage);
    site.link(motor, store);

    let (mut stepped, mut jumped) = (site.world.clone(), site.world);
    const MINUTE: Tick = 3600;
    step_to(&mut stepped, 20 * MINUTE);
    jumped.jump_to(20 * MINUTE);
    assert_eq!(jumped.state_hash(), stepped.state_hash());
    let item = stepped.data().item("motor").unwrap();
    let Some(Entity::Storage(storage)) = stepped.entity(store) else {
        panic!("not a storage")
    };
    // Iron is what holds it up: 10 ore a minute make 5 plates, and those 2.5 gears.
    let made = storage.items.get(&item).copied().unwrap_or(0);
    assert!((47..=50).contains(&made), "{made} motors");
}
