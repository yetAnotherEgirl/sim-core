//! Time costs nothing where nobody looks and nothing changes: milestone 4.

mod common;

use common::{Site, islands, step_to};
use sim::{
    About, BuildingKind, Command, Entity, EntityId, InPort, Notice, OutPort, PlayerId, Stamped,
    TICKS_PER_SECOND, Tick, World,
};

const HOUR: Tick = 3600 * TICKS_PER_SECOND;

/// A factory with three islands. Returns its drill and its last storage.
fn factory(site: &mut Site) -> (EntityId, EntityId) {
    let drill = site.machine("mine_iron");
    let ore = site.place(BuildingKind::Storage);
    let furnace = site.machine("smelt_iron");
    let plates = site.place(BuildingKind::Storage);
    let user = site.machine("use_iron_plate");
    site.link(drill, ore);
    site.run(1000);
    site.link(ore, furnace);
    site.link(furnace, plates);
    site.run(600);
    site.link(plates, user);
    (drill, plates)
}

/// The exit test: two sites, an hour away from both, in frames of a 60th of a second,
/// while looking at neither.
#[test]
fn an_unobserved_hour_costs_almost_nothing() {
    let mut site = Site::new(islands::data());
    let (_, first) = factory(&mut site);
    let (_, second) = factory(&mut site);
    site.run(100);
    let mut lazy = site.world;
    let mut stepped = lazy.clone();
    let end = lazy.tick() + HOUR;

    // Until the loops of all islands are known.
    lazy.jump_to(lazy.tick() + 20_000);
    let before = lazy.work_done();
    while lazy.tick() < end {
        lazy.pass_to(lazy.tick() + 1);
    }
    let work = lazy.work_done() - before;
    let entities = lazy
        .islands()
        .iter()
        .map(|i| i.members.len())
        .sum::<usize>() as u64;
    println!("{work} updates of {entities} entities in {HOUR} ticks");
    assert!(work < 2000, "{work} updates, of {}", HOUR * entities);

    // Coming back to one site brings only that one along.
    let seen = lazy.observe(first).unwrap().into_owned();
    let behind = lazy.islands().iter().filter(|i| i.clock < end).count();
    assert!(behind >= 3, "{behind} are behind");
    step_to(&mut stepped, end);
    assert_eq!(Some(&seen), stepped.entity(first));
    lazy.settle();
    assert_eq!(lazy.entity(second), stepped.entity(second));
    assert_eq!(lazy.state_hash(), stepped.state_hash());
}

#[test]
#[should_panic(expected = "settle it first")]
fn a_world_left_behind_cannot_be_read() {
    let mut site = Site::new(islands::data());
    factory(&mut site);
    site.world.pass_to(site.world.tick() + 10);
    site.world.state_hash();
}

/// Looked at by nobody, a storage fills up at some far-off tick.
#[test]
fn notices_come_on_the_tick() {
    let mut site = Site::new(islands::data());
    let drill = site.machine("mine_iron");
    let store = site.place(BuildingKind::Storage);
    site.link(drill, store);
    let mut stepped = site.world.clone();
    let full = loop {
        stepped.step();
        if let Some(notice) = stepped.take_notices().pop() {
            break notice;
        }
    };
    let about = About::StorageFull(store);
    assert_eq!(
        full,
        Notice {
            tick: stepped.tick() - 1,
            about
        }
    );

    let start: World = site.world;
    let mut frames = start.clone();
    while frames.tick() < full.tick {
        frames.pass_to(frames.tick() + 1);
        assert_eq!(frames.take_notices(), []);
    }
    frames.pass_to(full.tick + 1);
    assert_eq!(frames.take_notices(), [full]);
    let mut at_once = start;
    at_once.pass_to(HOUR);
    assert_eq!(at_once.take_notices(), [full], "given once");
}

/// Passes time one tick at a time without ever looking, next to stepping.
#[track_caller]
fn same_notices(lazy: &mut World, stepped: &mut World, ticks: Tick) -> Vec<Notice> {
    let mut all = Vec::new();
    for _ in 0..ticks {
        lazy.pass_to(lazy.tick() + 1);
        stepped.step();
        let expected = stepped.take_notices();
        assert_eq!(lazy.take_notices(), expected, "at {}", stepped.tick());
        all.extend(expected);
    }
    all
}

/// One that has filled up gives notice again after it has been empty.
#[test]
fn a_storage_can_fill_up_again() {
    let mut site = Site::new(islands::data());
    let drill = site.machine("mine_iron");
    let store = site.place(BuildingKind::Storage);
    let user = site.machine("use_iron_ore");
    site.link(drill, store);
    let (mut lazy, mut stepped) = (site.world.clone(), site.world);
    let mut seq = 0;
    let mut send = |lazy: &mut World, stepped: &mut World, cmd: Command| {
        seq += 1;
        let (tick, player) = (stepped.tick(), PlayerId(9));
        for world in [lazy, stepped] {
            let cmd = cmd.clone();
            world
                .queue(Stamped {
                    tick,
                    player,
                    seq,
                    cmd,
                })
                .unwrap();
        }
    };
    let from = |entity| OutPort { entity, port: 0 };
    let to = |entity| InPort { entity, port: 0 };
    let is_full = |notices: &[Notice]| {
        let about = About::StorageFull(store);
        notices.len() == 1 && notices[0].about == about
    };
    for round in 0..3 {
        let filling = same_notices(&mut lazy, &mut stepped, 20_000);
        assert!(is_full(&filling), "round {round}: {filling:?}");
        // Drained, without anything coming in.
        let (feed, drain) = ((from(drill), to(store)), (from(store), to(user)));
        let stop = Command::Disconnect { from: feed.0 };
        send(&mut lazy, &mut stepped, stop);
        let (from, to) = drain;
        send(&mut lazy, &mut stepped, Command::Connect { from, to });
        let draining = same_notices(&mut lazy, &mut stepped, 20_000);
        assert!(draining.is_empty(), "round {round}: {draining:?}");
        send(&mut lazy, &mut stepped, Command::Disconnect { from });
        let (from, to) = feed;
        send(&mut lazy, &mut stepped, Command::Connect { from, to });
    }
}

/// Its last item arrives, and what fed it is removed before it is updated.
#[test]
fn a_storage_can_fill_up_as_its_link_goes() {
    let mut site = Site::new(islands::data());
    let drill = site.machine("mine_iron");
    let store = site.place(BuildingKind::Storage);
    site.link(drill, store);
    let start = site.world;
    let mut stepped = start.clone();
    let full = loop {
        stepped.step();
        if let Some(notice) = stepped.take_notices().pop() {
            break notice.tick;
        }
    };
    let from = OutPort {
        entity: drill,
        port: 0,
    };
    for tick in full - 3..=full {
        let mut stepped = start.clone();
        let cmd = Command::Disconnect { from };
        let (player, seq) = (PlayerId(9), 0);
        stepped
            .queue(Stamped {
                tick,
                player,
                seq,
                cmd,
            })
            .unwrap();
        let mut lazy = stepped.clone();
        same_notices(&mut lazy, &mut stepped, full + 100 - start.tick());
    }
}

/// A large catch-up can be spread out, and ends up the same.
#[test]
fn catching_up_stays_within_its_limit() {
    let mut site = Site::new(islands::data());
    let (drill, _) = factory(&mut site);
    let mut at_once = site.world.clone();
    // Something unpredictable, so that there are no loops to skip.
    site.world.set_ticked(drill, true);
    let mut slow = site.world;
    let end = slow.tick() + 3000;
    slow.pass_to(end);
    let mut rounds = 0;
    loop {
        let before = slow.work_done();
        let done = slow.catch_up([drill], 50);
        assert!(slow.work_done() - before < 60);
        if done {
            break;
        }
        rounds += 1;
    }
    assert!(rounds > 3, "{rounds}");
    at_once.jump_to(end);
    assert_eq!(
        slow.observe(drill).unwrap().into_owned(),
        *at_once.entity(drill).unwrap()
    );
    slow.settle();
    assert_eq!(slow.state_hash(), at_once.state_hash());
}

/// What waits in a ticked island isn't run until something it waits for changes.
#[test]
fn a_ticked_island_sleeps_while_nothing_happens() {
    let mut site = Site::new(islands::data());
    let drill = site.machine("mine_iron");
    let furnace = site.machine("smelt_iron");
    site.link(drill, furnace);
    let mut world = site.world;
    world.set_ticked(furnace, true);
    // With nowhere to put the plates, everything comes to a halt.
    world.jump_to(world.tick() + 5000);
    let before = world.work_done();
    world.jump_to(world.tick() + HOUR);
    assert_eq!(world.work_done(), before);
    assert!(matches!(world.entity(furnace), Some(Entity::Machine(_))));
}
