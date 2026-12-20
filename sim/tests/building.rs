//! Building on grids, and passing time there at any speed: milestones 3 and 5.

mod common;

use common::{Site, parse_log, step_to, world_with};
use sim::objects::Choice;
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

/// A point on solum, `east` and `north` mm from where players start.
fn solum(east: i64, north: i64) -> Pos {
    Pos::new(640_000_000, north, -east)
}

/// Some direction of a body where the terrain is like `wanted`, on a spread of points.
fn find(data: &GameData, body: BodyId, wanted: impl Fn(&sim::terrain::Sample) -> bool) -> Pos {
    let terrain = data.terrain(body).unwrap();
    let r = data.bodies().get(body).unwrap().radius.0;
    for i in 0..20_000i64 {
        // A spiral from pole to pole.
        let y = r - (2 * i + 1) * r / 20_000;
        let across = (r * r - y * y).isqrt();
        let turn = Angle::from_degrees(i * 137);
        let (s, c) = turn.sin_cos();
        let at = Pos::new(
            (sim::Real::from_int(across) * c).to_int(),
            y,
            (sim::Real::from_int(across) * s).to_int(),
        );
        if wanted(&terrain.sample([at.x.0, at.y.0, at.z.0])) {
            return at;
        }
    }
    panic!("nowhere")
}

/// Drills on the ground mine the deposit under them, and nothing where there is none;
/// buildings stand on the terrain, and not in the sea or on a gas giant.
#[test]
fn drills_mine_what_is_under_them() {
    let data = Arc::new(GameData::built_in());
    let mut world = World::with_data(data.clone());
    let solum_id = data.bodies().find("solum").unwrap();
    let drill = |at| Command::BuildOnGround {
        kind: BuildingKind::MiningDrill,
        body: solum_id,
        at,
        heading: Angle::ZERO,
    };
    let recipe = |world: &World, id| match world.entity(id) {
        Some(Entity::Machine(m)) => m.recipe.id(),
        other => panic!("{other:?}"),
    };
    // Iron where players start, copper a little east, without being told.
    let iron = send(&mut world, drill(solum(0, 15_000))).unwrap().unwrap();
    assert_eq!(recipe(&world, iron), data.recipe_id("mine_iron"));
    let copper = send(&mut world, drill(solum(70_000, 0))).unwrap().unwrap();
    assert_eq!(recipe(&world, copper), data.recipe_id("mine_copper"));
    // Only what is under them.
    let to = |machine, name| Command::SetRecipe {
        machine,
        recipe: data.recipe_id(name).unwrap(),
    };
    assert_eq!(
        send(&mut world, to(iron, "mine_copper")),
        Err(Rejection::NoDeposit)
    );
    assert_eq!(send(&mut world, to(iron, "mine_iron")), Ok(None));
    // Drills without a position take any recipe, as before.
    let loose = send(
        &mut world,
        Command::PlaceBuilding {
            kind: BuildingKind::MiningDrill,
        },
    );
    let loose = loose.unwrap().unwrap();
    assert_eq!(recipe(&world, loose), None);
    assert_eq!(send(&mut world, to(loose, "mine_copper")), Ok(None));

    let bare = find(&data, solum_id, |s| {
        s.deposit.is_none() && s.liquid.is_none()
    });
    assert_eq!(send(&mut world, drill(bare)), Err(Rejection::NoDeposit));
    let sea = find(&data, solum_id, |s| s.liquid.is_some());
    assert_eq!(send(&mut world, drill(sea)), Err(Rejection::UnderLiquid));
    let foundations = |body, at| Command::PlaceFoundations {
        body,
        at,
        heading: Angle::ZERO,
        width: 2,
        depth: 2,
    };
    assert_eq!(
        send(&mut world, foundations(solum_id, sea)),
        Err(Rejection::UnderLiquid)
    );
    let indignor = data.bodies().find("indignor").unwrap();
    let cloud_tops = Pos::new(3_500_000_000, 0, 0);
    assert_eq!(
        send(&mut world, foundations(indignor, cloud_tops)),
        Err(Rejection::NoGround)
    );

    // On high ground, foundations stand on it, level at the height under their middle.
    let high = find(&data, solum_id, |s| {
        s.height.0 > 500_000 && s.liquid.is_none()
    });
    let grid = send(&mut world, foundations(solum_id, high));
    assert_eq!(grid, Ok(None));
    let (_, grid) = world.layout().grids().last().unwrap();
    let height = data
        .terrain(solum_id)
        .unwrap()
        .height([high.x.0, high.y.0, high.z.0]);
    let middle = grid.frame.place(Pos::new(1000, 0, 1000));
    let up = sim::Vec3::from(middle).length().to_int() - 640_000_000;
    assert!((up - height.0).abs() < 50, "{up} {height:?}");
}

/// Milestone 7.1's exit test, in part: the chain of `ore_becomes_motors` built
/// as a player now does, with furnaces that pick their own recipe and crafters
/// placed without one, then set, makes motors at the same rate.
#[test]
fn picked_and_chosen_recipes_make_motors_as_before() {
    const MINUTE: Tick = 3600;
    let data = Arc::new(GameData::built_in());
    let mut site = Site::new(data.clone());
    let motor = site.place(BuildingKind::Crafter);
    let mut crafters = vec![(motor, "motor")];
    let mut furnaces = Vec::new();
    for [mine, craft] in [["mine_iron", "gear"], ["mine_copper", "copper_wire"]] {
        let drill = site.machine(mine);
        let furnace = site.place(BuildingKind::Furnace);
        let crafter = site.place(BuildingKind::Crafter);
        site.link(drill, furnace);
        site.link(furnace, crafter);
        site.link(crafter, motor);
        furnaces.push(furnace);
        crafters.push((crafter, craft));
    }
    let store = site.place(BuildingKind::Storage);
    site.link(motor, store);
    // The crafters only take items once they have a recipe.
    site.run(5 * 60);
    for (machine, recipe) in crafters {
        let recipe = data.recipe_id(recipe).unwrap();
        let stamped = Stamped {
            tick: site.world.tick(),
            player: PlayerId(0),
            seq: 0,
            cmd: Command::SetRecipe { machine, recipe },
        };
        site.world.queue(stamped).unwrap();
        site.run(1);
    }

    let (mut stepped, mut jumped) = (site.world.clone(), site.world);
    step_to(&mut stepped, 20 * MINUTE);
    jumped.jump_to(20 * MINUTE);
    assert_eq!(jumped.state_hash(), stepped.state_hash());
    for (furnace, smelt) in furnaces.into_iter().zip(["smelt_iron", "smelt_copper"]) {
        let Some(Entity::Machine(m)) = stepped.entity(furnace) else {
            panic!("not a machine")
        };
        let picked = Choice::Picked(data.recipe_id(smelt).unwrap());
        assert_eq!(m.recipe, picked, "the furnace picked {smelt} by its ore");
    }
    let item = data.item("motor").unwrap();
    let motors = |world: &World| match world.entity(store) {
        Some(Entity::Storage(storage)) => storage.items.get(&item).copied().unwrap_or(0),
        _ => panic!("not a storage"),
    };
    // The same bounds as `ore_becomes_motors`, which sets every recipe at once.
    let made = motors(&stepped);
    assert!((47..=50).contains(&made), "{made} motors");
    // And at the same steady rate: 2.5 a minute, held up by iron.
    let mut later = stepped;
    step_to(&mut later, 30 * MINUTE);
    let in_ten_minutes = motors(&later) - made;
    assert!(
        (24..=26).contains(&in_ten_minutes),
        "{in_ten_minutes} motors in 10 minutes"
    );
}

/// A furnace smelts whatever ore it is given, one kind at a time: iron first,
/// then copper once the iron drill is gone and it has run empty. Jumping over
/// the switch gives the same as stepping.
#[test]
fn a_furnace_smelts_what_it_is_given() {
    let data = Arc::new(GameData::built_in());
    let mut site = Site::new(data.clone());
    let iron = site.machine("mine_iron");
    let copper = site.machine("mine_copper");
    let merger = site.place(BuildingKind::Merger);
    let furnace = site.place(BuildingKind::Furnace);
    let store = site.place(BuildingKind::Storage);
    site.link(iron, merger);
    site.link(merger, furnace);
    site.link(furnace, store);
    let ten_minutes = 36_000;
    let at = site.world.tick();
    let commands = [
        (at + ten_minutes, Command::RemoveBuilding { id: iron }),
        (
            at + ten_minutes + 1,
            Command::Connect {
                from: OutPort {
                    entity: copper,
                    port: 0,
                },
                to: InPort {
                    entity: merger,
                    port: 1,
                },
            },
        ),
    ];
    for (tick, cmd) in commands {
        let stamped = Stamped {
            tick,
            player: PlayerId(0),
            seq: 0,
            cmd,
        };
        site.world.queue(stamped).unwrap();
    }

    let end = at + 2 * ten_minutes;
    let (mut stepped, mut jumped) = (site.world.clone(), site.world);
    step_to(&mut stepped, end);
    jumped.jump_to(end);
    assert_eq!(jumped.state_hash(), stepped.state_hash());
    let Some(Entity::Storage(storage)) = stepped.entity(store) else {
        panic!("not a storage")
    };
    for plate in ["iron_plate", "copper_sheet"] {
        let held = storage.items.get(&data.item(plate).unwrap()).copied();
        assert!(held.unwrap_or(0) > 10, "{plate}: {held:?}");
    }
}
