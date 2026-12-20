//! Jumping to a tick gives exactly the state that stepping to it would.

mod common;

use common::{Site, islands, step_to, world_with};
use proptest::prelude::*;
use proptest::sample::Index;
use proptest::strategy::ValueTree;
use proptest::test_runner::{FileFailurePersistence, TestRunner};
use sim::objects::{Choice, Side, Storage};
use sim::{
    BuildingKind, Command, Entity, EntityId, GameData, ItemId, RecipeId, Stamped, Tick, Tier,
    World, WorldState,
};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;
use std::time::{Duration, Instant};

/// Compares everything, and says what differs first. Takes the outcomes.
#[track_caller]
fn assert_same(jumped: &mut World, stepped: &mut World, context: &str) {
    let tick = stepped.tick();
    assert_eq!(jumped.tick(), tick, "{context}");
    for ((id, a), (_, b)) in jumped.entities().zip(stepped.entities()) {
        assert_eq!(a, b, "{id:?} at tick {tick}, jumped left; {context}");
    }
    for item in (0..6).map(ItemId) {
        let [a, b] = [&jumped, &stepped].map(|world| world.totals(item));
        assert_eq!(a, b, "{item:?} at tick {tick}, jumped left; {context}");
    }
    assert_eq!(jumped.state_hash(), stepped.state_hash(), "{context}");
    let [a, b] = [jumped, stepped].map(World::take_outcomes);
    assert_eq!(a, b, "outcomes up to tick {tick}; {context}");
}

/// Compares everything players have been told. Takes it.
#[track_caller]
fn assert_same_notices(jumped: &mut World, stepped: &mut World, context: &str) {
    let tick = stepped.tick();
    let [a, b] = [jumped, stepped].map(World::take_notices);
    assert_eq!(a, b, "notices up to tick {tick}, jumped left; {context}");
}

/// A layout from either generator, and the data it runs with.
type Layout = (Arc<GameData>, Vec<Stamped>);

fn layout() -> impl Strategy<Value = Layout> {
    prop_oneof![
        1 => common::scenario().prop_map(|log| (common::data(), log)),
        3 => islands::scenario().prop_map(|log| (islands::data(), log)),
    ]
}

/// Edits of either generator end before this.
const SETTLED: Tick = 2 * islands::EDITS_END;

/// Mostly while there are edits, some soon after another, some much later.
fn stops() -> impl Strategy<Value = Vec<Tick>> {
    let gap = prop_oneof![3 => 1..20u64, 3 => 1..1000u64, 2 => 1000..SETTLED];
    prop::collection::vec(gap, 1..12).prop_map(|gaps| {
        let mut now = 0;
        gaps.iter()
            .map(|gap| {
                now += gap;
                now
            })
            .collect()
    })
}

/// Something to do to a world that mustn't change its future.
#[derive(Clone, Debug)]
enum Move {
    Step(u32),
    Jump(Tick),
    /// Many jumps of one tick.
    Crawl(u32),
    SaveAndLoad,
    SetTicked(Index, bool),
}

fn moves() -> impl Strategy<Value = Vec<Move>> {
    let one = prop_oneof![
        2 => (1..40u32).prop_map(Move::Step),
        5 => (1..1500u64).prop_map(Move::Jump),
        2 => (1..200u32).prop_map(Move::Crawl),
        1 => Just(Move::SaveAndLoad),
        1 => (any::<Index>(), any::<bool>()).prop_map(|(id, on)| Move::SetTicked(id, on)),
    ];
    prop::collection::vec(one, 1..30)
}

fn perform(world: &mut World, what: &Move) {
    match what {
        Move::Step(times) => (0..*times).for_each(|_| world.step()),
        Move::Jump(ticks) => world.jump_to(world.tick() + ticks),
        Move::Crawl(times) => (0..*times).for_each(|_| world.jump_to(world.tick() + 1)),
        Move::SaveAndLoad => {
            let saved = ron::to_string(world.state()).unwrap();
            let state: WorldState = ron::from_str(&saved).unwrap();
            let data = Arc::new(world.data().clone());
            let outcomes = world.take_outcomes();
            assert!(outcomes.is_empty(), "taken before");
            *world = World::from_state(data, state).expect("same data");
        }
        Move::SetTicked(index, ticked) => {
            let ids: Vec<EntityId> = world.entities().map(|(id, _)| id).collect();
            if !ids.is_empty() {
                world.set_ticked(*index.get(&ids), *ticked);
            }
        }
    }
}

proptest! {
    #![proptest_config(ProptestConfig {
        cases: if cfg!(debug_assertions) { 100 } else { 500 },
        failure_persistence: Some(Box::new(FileFailurePersistence::WithSource("regressions"))),
        ..ProptestConfig::default()
    })]

    #[test]
    fn jumping_equals_stepping((data, log) in layout(), stops in stops()) {
        let mut jumped = world_with(data, &log);
        let mut stepped = jumped.clone();
        for &stop in &stops {
            // Without a schedule, it cuts the world afresh.
            let mut resumed = stepped.clone();
            resumed.jump_to(stop);
            jumped.jump_to(stop);
            step_to(&mut stepped, stop);
            assert_same_notices(&mut resumed, &mut stepped.clone(), "from the last stop");
            assert_same_notices(&mut jumped, &mut stepped, "from the start");
            assert_same(&mut resumed, &mut stepped.clone(), "from the last stop");
            assert_same(&mut jumped, &mut stepped, "from the start");
        }
    }

    /// However a world gets to a tick, and with commands queued up front or
    /// only once their tick has come.
    #[test]
    fn any_mix_of_moves_gives_the_same((data, log) in layout(), moves in moves()) {
        let mut stepped = world_with(data.clone(), &log);
        let mut mixed = stepped.clone();
        let mut late = World::with_data(data);
        let mut log = log.into_iter().peekable();
        for what in &moves {
            perform(&mut mixed, what);
            while let Some(stamped) = log.next_if(|s| s.tick < mixed.tick()) {
                late.jump_to(stamped.tick);
                late.queue(stamped).expect("its tick hasn't run yet");
            }
            late.jump_to(mixed.tick());
            step_to(&mut stepped, mixed.tick());
            let (mut a, mut b) = (stepped.clone(), stepped.clone());
            assert_same(&mut mixed, &mut a, "mixed");
            assert_same(&mut late, &mut b, "queued late");
            stepped.take_outcomes();
        }
    }

    /// Leaving most of the world behind makes no difference, whatever is looked at on
    /// the way. Notices come on time even where nobody looks.
    #[test]
    fn observing_parts_of_a_world_left_behind_equals_stepping(
        (data, log) in layout(),
        ticked in prop::option::weighted(0.2, any::<Index>()),
        stops in prop::collection::vec(
            (
                prop_oneof![2 => 1..20u64, 3 => 1..1000u64, 1 => 1000..SETTLED],
                prop::collection::vec(any::<Index>(), 0..4),
                prop::option::of((any::<Index>(), 0..200u64)),
                prop::bool::weighted(0.1),
            ),
            1..20,
        ),
    ) {
        let mut stepped = world_with(data, &log);
        let mut lazy = stepped.clone();
        if let Some(index) = ticked {
            lazy.set_ticked(EntityId(index.index(log.len()) as u32), true);
        }
        for (ticks, looked_at, catch_up, settle) in stops {
            let stop = stepped.tick() + ticks;
            lazy.pass_to(stop);
            step_to(&mut stepped, stop);
            assert_same_notices(&mut lazy, &mut stepped, "left behind");
            let ids: Vec<EntityId> = stepped.entities().map(|(id, _)| id).collect();
            if ids.is_empty() {
                continue;
            }
            if let Some((index, work)) = catch_up {
                lazy.catch_up([*index.get(&ids)], work);
            }
            for index in looked_at {
                let id = *index.get(&ids);
                let seen = lazy.observe(id).map(|entity| entity.into_owned());
                prop_assert_eq!(seen.as_ref(), stepped.entity(id), "{:?} at {}", id, stop);
            }
            if settle {
                lazy.settle();
                assert_same(&mut lazy, &mut stepped, "settled on the way");
            }
        }
        lazy.settle();
        assert_same(&mut lazy, &mut stepped, "settled at the end");
    }

    /// Running some entities every tick makes no difference, and only their own
    /// islands do so.
    #[test]
    fn ticked_islands_match(
        (data, log) in layout(),
        ticked in prop::collection::vec(any::<Index>(), 0..4),
        stops in stops(),
    ) {
        let mut stepped = world_with(data, &log);
        let mut jumped = stepped.clone();
        let ids = log.len();
        let ticked: BTreeSet<_> = ticked.iter().map(|i| EntityId(i.index(ids) as u32)).collect();
        for &id in &ticked {
            jumped.set_ticked(id, true);
        }
        for &stop in &stops {
            jumped.jump_to(stop);
            for island in jumped.islands() {
                let has_ticked = island.members.iter().any(|(id, _)| ticked.contains(id));
                let tier = if has_ticked { Tier::Ticked } else { Tier::Compiled };
                prop_assert_eq!(island.tier, tier, "{:?}", island.members);
            }
            step_to(&mut stepped, stop);
            assert_same(&mut jumped, &mut stepped, "");
        }
    }
}

/// `count` layouts from each generator, each compared at a few ticks up to
/// `last`.
fn sweep(count: usize, last: Tick) {
    let threads = std::thread::available_parallelism()
        .map_or(4, usize::from)
        .min(8);
    std::thread::scope(|scope| {
        for thread in 0..threads {
            scope.spawn(move || {
                let mut runner = TestRunner::deterministic();
                let layouts = [
                    common::scenario()
                        .prop_map(|log| (common::data(), log))
                        .boxed(),
                    islands::scenario()
                        .prop_map(|log| (islands::data(), log))
                        .boxed(),
                ];
                for case in 0..2 * count {
                    let (data, log) = layouts[case % 2].new_tree(&mut runner).unwrap().current();
                    if case / 2 % threads != thread {
                        continue;
                    }
                    let start = world_with(data, &log);
                    let mut stepped = start.clone();
                    let mut onwards = start.clone();
                    for stop in [last / 1000 + case as Tick, last / 10, last] {
                        step_to(&mut stepped, stop);
                        onwards.jump_to(stop);
                        let mut at_once = start.clone();
                        at_once.jump_to(stop);
                        assert_same_hash(&at_once, &stepped, case);
                        assert_same_notices(&mut onwards, &mut stepped, &format!("layout {case}"));
                        assert_same(&mut onwards, &mut stepped, &format!("layout {case}"));
                    }
                }
            });
        }
    });
}

fn assert_same_hash(jumped: &World, stepped: &World, case: usize) {
    let tick = stepped.tick();
    let same = jumped.state_hash() == stepped.state_hash();
    assert!(same, "layout {case} jumped to {tick} at once");
}

#[test]
fn long_jumps_equal_stepping() {
    sweep(8, 20_000);
}

/// The exit test of milestone 2. Too slow in debug builds.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn jumps_of_over_a_million_ticks_equal_stepping() {
    sweep(150, 1_200_000);
}

fn storage(world: &World, id: EntityId) -> &Storage {
    match world.entity(id) {
        Some(Entity::Storage(storage)) => storage,
        other => panic!("not a storage: {other:?}"),
    }
}

/// The storages that are cut now, with the islands that feed and drain them.
fn cuts(world: &World) -> BTreeMap<EntityId, (usize, usize)> {
    let mut sides = BTreeMap::new();
    for (island, info) in world.islands().iter().enumerate() {
        for &(id, side) in &info.members {
            let found: &mut (usize, usize) = sides.entry(id).or_default();
            match side {
                Side::Both => _ = sides.remove(&id),
                Side::In => found.0 = island,
                Side::Out => found.1 = island,
            }
        }
    }
    sides
}

/// The entities whose state or links a command changes, if they exist already.
fn targets(cmd: &Command) -> Vec<EntityId> {
    match *cmd {
        Command::PlaceBuilding { .. }
        | Command::PlaceFoundations { .. }
        | Command::RemoveFoundation { .. }
        | Command::Build(_)
        | Command::Watch(_)
        | Command::Unwatch(_)
        | Command::BuildOnGround { .. } => vec![],
        Command::PlaceBelt { from, to, .. }
        | Command::LayBelt { from, to, .. }
        | Command::Connect { from, to } => {
            vec![from.entity, to.entity]
        }
        Command::Disconnect { from } => vec![from.entity],
        Command::RemoveBuilding { id } => vec![id],
        Command::SetRecipe { machine, .. } => vec![machine],
        Command::SetFilter { building, .. } | Command::Rotate { building, .. } => vec![building],
        Command::BuildShip { pad, .. } => vec![pad],
        Command::SetRoute { ref stops, .. } => stops.iter().map(|stop| stop.pad).collect(),
        Command::RemoveShip { .. }
        | Command::SetDriveMode { .. }
        | Command::TakeControl { .. }
        | Command::ReleaseControl { .. }
        | Command::Steer { .. }
        | Command::SetSpin { .. }
        | Command::Drop { .. }
        | Command::Walk { .. }
        | Command::RemoveThing { .. }
        | Command::SetOrbit { .. } => vec![],
    }
}

/// The comparisons mean little if the layouts don't get into the situations
/// that jumping has to handle. Counts the layouts that do.
#[test]
fn generated_layouts_cut_and_join_islands() {
    const SAMPLES: u32 = 200;
    let mut runner = TestRunner::deterministic();
    let mut seen = BTreeMap::<&str, u32>::new();
    for _ in 0..SAMPLES {
        let log = islands::scenario().new_tree(&mut runner).unwrap().current();
        let mut found = BTreeSet::new();
        let mut world = world_with(islands::data(), &log);
        // Stop just before every command, too.
        let mut stops: Vec<Tick> = (1..SETTLED / 200).map(|i| i * 200).collect();
        stops.extend(log.iter().map(|s| s.tick).filter(|&tick| tick > 0));
        stops.sort();
        stops.dedup();
        let mut before = BTreeMap::new();
        let mut kinds = BTreeMap::new();
        let mut picked = BTreeMap::<EntityId, BTreeSet<RecipeId>>::new();
        for (i, stop) in stops.into_iter().enumerate() {
            if i % 8 == 0 {
                // Cut afresh, as after a step or loading.
                let state = world.state().clone();
                world = World::from_state(islands::data(), state).expect("same data");
            }
            world.jump_to(stop);
            let now = cuts(&world);
            let infos = world.islands();

            let edited = log.iter().any(|s| s.tick + 200 >= stop && s.tick < stop);
            if before.keys().any(|id| !now.contains_key(id)) && !edited {
                found.insert("joined without an edit");
            }
            for (&id, &(feeds, drains)) in &now {
                found.insert("cut");
                let storage = storage(&world, id);
                if storage.filter.is_some() {
                    found.insert("cut with a filter");
                }
                if storage.items.len() > 1 {
                    found.insert("cut with mixed items");
                }
                if before.contains_key(&id) && kinds[&id] < storage.items.len() {
                    found.insert("new kind in a cut storage");
                }
                if now.values().any(|&other| other == (drains, feeds)) {
                    found.insert("cycle of islands");
                }
                if now.values().any(|other| other.0 == drains) {
                    found.insert("chain of islands");
                }
                if infos[feeds].period.is_some() && infos[feeds].period != infos[drains].period {
                    found.insert("different loops on two sides");
                }
            }
            for (i, _) in infos.iter().enumerate() {
                if now.values().filter(|cut| cut.1 == i).count() > 1 {
                    found.insert("fan-in of islands");
                }
                if now.values().filter(|cut| cut.0 == i).count() > 1 {
                    found.insert("fan-out of islands");
                }
            }
            for (id, entity) in world.entities() {
                if let Entity::Machine(m) = entity
                    && let Choice::Picked(recipe) = m.recipe
                {
                    found.insert("furnace picked a recipe");
                    let recipes = picked.entry(id).or_default();
                    recipes.insert(recipe);
                    if recipes.len() > 1 {
                        found.insert("furnace switched recipes");
                    }
                }
                let Entity::Storage(storage) = entity else {
                    continue;
                };
                let had = kinds.insert(id, storage.items.len());
                if before.contains_key(&id) && had < Some(storage.items.len()) {
                    found.insert("new kind right after a cut");
                }
                if storage.total() >= world.data().storage_capacity() {
                    found.insert("full storage");
                }
            }
            for Stamped { cmd, .. } in log.iter().filter(|s| s.tick == stop) {
                let targets = targets(cmd);
                let cut = targets.iter().find(|&id| now.contains_key(id));
                match (cut, cmd) {
                    (Some(id), &Command::SetFilter { item, .. }) => {
                        found.insert("filter set on a cut storage");
                        if item.is_some_and(|i| !storage(&world, *id).items.contains_key(&i)) {
                            found.insert("filter for a kind not held");
                        }
                    }
                    (Some(_), _) => _ = found.insert("links of a cut storage edited"),
                    (None, _) => {
                        let beside = |cut: &(usize, usize)| {
                            let members = infos[cut.0].members.iter().chain(&infos[cut.1].members);
                            members.map(|m| m.0).any(|id| targets.contains(&id))
                        };
                        if now.values().any(beside) {
                            found.insert("edit beside a cut storage");
                        }
                    }
                }
            }
            before = now;
        }
        for what in found {
            *seen.entry(what).or_default() += 1;
        }
    }
    println!("of {SAMPLES}: {seen:#?}");
    for (what, percent) in [
        ("cut", 60),
        ("joined without an edit", 35),
        ("cut with mixed items", 25),
        ("cut with a filter", 10),
        ("new kind in a cut storage", 1),
        ("new kind right after a cut", 3),
        ("chain of islands", 15),
        ("cycle of islands", 6),
        ("fan-in of islands", 12),
        ("fan-out of islands", 12),
        ("different loops on two sides", 45),
        ("full storage", 50),
        ("filter set on a cut storage", 8),
        ("filter for a kind not held", 5),
        ("links of a cut storage edited", 4),
        ("edit beside a cut storage", 45),
        ("furnace picked a recipe", 30),
        ("furnace switched recipes", 3),
    ] {
        let count = seen.get(what).copied().unwrap_or(0);
        assert!(count * 100 >= SAMPLES * percent, "{what}: only {count}");
    }
}

/// Finished crafts of `machine` in the ticks from now up to clock `end`, if it
/// never waits.
fn crafts(world: &World, machine: EntityId, duration: Tick, end: Tick) -> u64 {
    match world.entity(machine) {
        Some(Entity::Machine(m)) => {
            let first = m.craft_done.expect("crafting");
            assert!(first >= world.tick(), "it waits");
            (end - 1 - first) / duration + 1
        }
        other => panic!("not a machine: {other:?}"),
    }
}

/// Jumps, and fails if that takes long.
fn jump_fast(world: &mut World, ticks: Tick) {
    let start = Instant::now();
    world.jump_to(world.tick() + ticks);
    let took = start.elapsed();
    assert!(took < Duration::from_secs(1), "{ticks} ticks took {took:?}");
}

const LONG: Tick = 1_000_000_000_000;

/// Three islands with loops of 33, 27 and 9 ticks, and storages between them
/// that gain and lose an item every 3 ticks.
#[test]
fn balanced_islands_jump_far() {
    let mut site = Site::new(islands::data());
    let drill = site.machine("mine_iron");
    let ore_store = site.place(BuildingKind::Storage);
    let furnace = site.machine("smelt_iron");
    let plate_store = site.place(BuildingKind::Storage);
    let user = site.machine("use_iron_plate");
    site.link(drill, ore_store);
    site.run(1000);
    site.link(ore_store, furnace);
    site.link(furnace, plate_store);
    site.run(600);
    site.link(plate_store, user);
    site.run(100);

    let mut world = site.world;
    let [ore, plate] = ["iron_ore", "iron_plate"].map(|name| world.data().item(name).unwrap());
    let before = world.clone();
    let end = world.tick() + LONG;
    jump_fast(&mut world, LONG);

    let periods: BTreeSet<_> = world.islands().iter().map(|i| i.period).collect();
    assert_eq!(periods, BTreeSet::from([Some(9), Some(27), Some(33)]));
    let gained = |item| world.totals(item).produced - before.totals(item).produced;
    assert_eq!(gained(ore), 11 * crafts(&before, drill, 33, end));
    assert_eq!(gained(plate), 9 * crafts(&before, furnace, 27, end));
    // A craft uses its input when it starts, which is when the last one ends.
    let used = world.totals(plate).consumed - before.totals(plate).consumed;
    assert_eq!(used, 3 * crafts(&before, user, 9, end));
    for (id, item) in [(ore_store, ore), (plate_store, plate)] {
        let [old, new] = [&before, &world].map(|w| storage(w, id).items[&item]);
        assert!(old.abs_diff(new) <= 20, "{id:?} went from {old} to {new}");
    }

    // Each loop found must be a single one, not several in a row, however many
    // small jumps it was found in.
    let mut creeping = before.clone();
    for _ in 0..5000 {
        creeping.jump_to(creeping.tick() + 1);
    }
    let found: BTreeSet<_> = creeping.islands().iter().map(|i| i.period).collect();
    assert_eq!(found, periods);

    // Stopping on the way, mid-loop, makes no difference.
    let mut stopping = before;
    for part in [1, 10, 1000, LONG / 7, LONG / 3] {
        jump_fast(&mut stopping, part);
    }
    stopping.jump_to(end);
    assert_eq!(stopping.state_hash(), world.state_hash());
}

/// A storage gains 11 items per 33 ticks and loses 2 per 21 until it is full.
/// From then on, the drill is held to the rate of the user.
#[test]
fn a_storage_fills_up_at_a_far_off_tick() {
    const CAPACITY: u64 = 10_000_000_000;
    let text = include_str!("logs/data_islands.ron");
    let larger = text.replace(
        "storage_capacity: 1000,",
        &format!("storage_capacity: {CAPACITY},"),
    );
    assert_ne!(text, larger);
    let mut site = Site::new(Arc::new(GameData::from_ron(&larger).unwrap()));
    let drill = site.machine("mine_iron");
    let store = site.place(BuildingKind::Storage);
    let user = site.machine("use_iron_ore_slowly");
    site.link(drill, store);
    site.link(store, user);
    site.run(1000);

    let mut world = site.world;
    let ore = world.data().item("iron_ore").unwrap();
    let held = |world: &World| storage(world, store).total();
    // 11/33 - 2/21 = 5/21 per tick.
    let fills_at = world.tick() + (CAPACITY - held(&world)) * 21 / 5;
    let before = world.clone();
    let slack = 500;

    let ticks = fills_at - slack - world.tick();
    jump_fast(&mut world, ticks);
    let made = world.totals(ore).produced - before.totals(ore).produced;
    assert_eq!(made, 11 * crafts(&before, drill, 33, world.tick()));
    let used = world.totals(ore).consumed - before.totals(ore).consumed;
    assert_eq!(used, 2 * crafts(&before, user, 21, world.tick()));
    let missing = CAPACITY - held(&world);
    assert!((50..250).contains(&missing), "{missing} before it is full");

    jump_fast(&mut world, 2 * slack);
    assert!(CAPACITY - held(&world) <= 1, "{:?}", storage(&world, store));
    let full = world.clone();
    jump_fast(&mut world, LONG * 21);
    let made = world.totals(ore).produced - full.totals(ore).produced;
    assert!(made.abs_diff(2 * LONG) <= 11, "made {made}");

    let mut at_once = before;
    at_once.jump_to(world.tick());
    assert_eq!(at_once.state_hash(), world.state_hash());
}

/// A drill feeds two storages until one of them is full, and then only the
/// other. The steady rate into that one is no guide to what comes after.
#[test]
fn a_rate_ends_when_a_storage_in_the_same_island_is_full() {
    let mut site = Site::new(islands::data());
    let drill = site.machine("mine_iron");
    let splitter = site.place(BuildingKind::Splitter);
    let dead_end = site.place(BuildingKind::Storage);
    let store = site.place(BuildingKind::Storage);
    let user = site.machine("use_iron_ore_slowly");
    site.link(drill, splitter);
    site.link(splitter, dead_end);
    site.link(splitter, store);
    site.run(1000);
    site.link(store, user);

    let mut stepped = site.world;
    let mut jumped = stepped.clone();
    jumped.jump_to(3000);
    assert!(cuts(&jumped).contains_key(&store));
    assert!(storage(&jumped, dead_end).total() < 600);
    jumped.jump_to(20_000);
    step_to(&mut stepped, 20_000);
    assert_same(&mut jumped, &mut stepped, "");
    assert_eq!(storage(&jumped, dead_end).total(), 1000);
}

/// A ticked island doesn't make its neighbours ticked while the storages
/// between them have stock and room.
#[test]
fn a_ticked_island_leaves_its_neighbours_compiled() {
    let mut site = Site::new(islands::data());
    let drill = site.machine("mine_iron");
    let ore_store = site.place(BuildingKind::Storage);
    let furnace = site.machine("smelt_iron");
    let plate_store = site.place(BuildingKind::Storage);
    let user = site.machine("use_iron_plate");
    site.link(drill, ore_store);
    site.run(1000);
    site.link(ore_store, furnace);
    site.link(furnace, plate_store);
    site.run(600);
    site.link(plate_store, user);

    let mut jumped = site.world;
    let mut stepped = jumped.clone();
    jumped.set_ticked(furnace, true);
    for _ in 0..20 {
        let stop = stepped.tick() + 997;
        jumped.jump_to(stop);
        step_to(&mut stepped, stop);
        assert_same(&mut jumped, &mut stepped, "");
        let tiers: Vec<_> = jumped
            .islands()
            .iter()
            .map(|i| (i.members[0].0, i.tier))
            .collect();
        for expected in [
            (drill, Tier::Compiled),
            (ore_store, Tier::Ticked),
            (plate_store, Tier::Compiled),
        ] {
            assert!(tiers.contains(&expected), "{tiers:?} at {stop}");
        }
        assert_eq!(tiers.len(), 3);
    }
}

/// Two islands share two storages, one stocked long before the other. Cutting
/// the first alone can't separate them, but must not stop both being cut later.
#[test]
fn storages_between_the_same_islands_are_cut_together() {
    let mut site = Site::new(islands::data());
    // Loops of 33 and 57 ticks on one side and 21 on the other: together they
    // take thousands of ticks to repeat, so it's only by cutting that the
    // islands get a known loop.
    let drills = ["mine_iron", "mine_iron_slowly"].map(|recipe| site.machine(recipe));
    let gather = site.place(BuildingKind::Merger);
    let splitter = site.place(BuildingKind::Splitter);
    let stores = [0; 2].map(|_| site.place(BuildingKind::Storage));
    let merger = site.place(BuildingKind::Merger);
    let user = site.machine("use_iron_ore_slowly");
    for drill in drills {
        site.link(drill, gather);
    }
    site.link(gather, splitter);
    site.link(merger, user);
    site.link(splitter, stores[0]);
    site.link(stores[0], merger);
    site.run(1500);
    site.link(splitter, stores[1]);
    site.link(stores[1], merger);

    let mut world = site.world;
    let are_cut = |world: &World| stores.iter().all(|id| cuts(world).contains_key(id));
    // Small jumps, so that every chance to cut only the first one is taken. Both
    // are still far from full at the end.
    for _ in 0..15 {
        world.jump_to(world.tick() + 100);
    }
    let held = stores.map(|id| storage(&world, id).total());
    assert!(are_cut(&world), "with {held:?} held: {:?}", world.islands());
}

#[test]
fn time_can_run_to_its_end() {
    let mut site = Site::new(islands::data());
    site.place(BuildingKind::Storage);
    site.world.jump_to(Tick::MAX);
    assert_eq!(site.world.tick(), Tick::MAX);
}
