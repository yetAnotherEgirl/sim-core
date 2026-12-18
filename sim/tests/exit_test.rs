//! Milestone 1's exit test: a drill making 10 ore a minute feeds two furnaces
//! that use 4 each, so the belt between them gains 2 a minute until it is full
//! and the drill stalls.

mod common;

use common::{parse_log, slow_smelting, step_to, world_with};
use sim::objects::Belt;
use sim::objects::production::MachineStatus;
use sim::{Entity, EntityId, ItemId, TICKS_PER_SECOND, Tick, World};
use std::sync::Arc;

const MINUTE: Tick = 60 * TICKS_PER_SECOND;
// What the drill makes and each furnace uses in a minute.
const DRILL_RATE: u64 = 10;
const FURNACE_RATE: u64 = 4;
const SURPLUS: u64 = DRILL_RATE - 2 * FURNACE_RATE;

// IDs from the log.
const DRILL: EntityId = EntityId(0);
const SPLITTER: EntityId = EntityId(1);
const FURNACES: [EntityId; 2] = [EntityId(2), EntityId(3)];
const STORAGES: [EntityId; 2] = [EntityId(4), EntityId(5)];
const BELT: EntityId = EntityId(6);

fn belt(world: &World) -> &Belt {
    match world.entity(BELT) {
        Some(Entity::Belt(belt)) => belt,
        other => panic!("not a belt: {other:?}"),
    }
}

fn status(world: &World, id: EntityId) -> MachineStatus {
    match world.entity(id) {
        Some(Entity::Machine(m)) => m.status(world.tick(), world.data()),
        other => panic!("not a machine: {other:?}"),
    }
}

fn held(world: &World, id: EntityId, item: ItemId) -> u64 {
    let contents = world.entity(id).unwrap().contents(world.data());
    let found = contents.iter().find(|&&(i, _)| i == item);
    found.map_or(0, |&(_, count)| count)
}

/// Steps until `done`, for at most `limit` ticks. Returns how many it took.
fn step_until(world: &mut World, limit: Tick, what: &str, done: impl Fn(&World) -> bool) -> Tick {
    let start = world.tick();
    while !done(world) {
        world.step();
        assert!(
            world.tick() - start <= limit,
            "no {what} after {limit} ticks"
        );
    }
    world.tick() - start
}

/// Changes over the next minute: ore mined, plates from each furnace, belt.
fn next_minute(world: &mut World) -> (u64, [u64; 2], u64) {
    let plate = world.data().item("iron_plate").unwrap();
    let ore = world.data().item("iron_ore").unwrap();
    let read = |w: &World| {
        let plates = STORAGES.map(|id| held(w, id, plate));
        (w.totals(ore).produced, plates, belt(w).len() as u64)
    };
    let before = read(world);
    let end = world.tick() + MINUTE;
    step_to(world, end);
    let after = read(world);
    let plates = [after.1[0] - before.1[0], after.1[1] - before.1[1]];
    (after.0 - before.0, plates, after.2 - before.2)
}

#[test]
fn belt_fills_then_drill_stalls() {
    let log = parse_log(include_str!("../../logs/two_furnaces.ron"));
    let mut world = world_with(Arc::new(slow_smelting()), &log);
    let ore = world.data().item("iron_ore").unwrap();

    step_to(&mut world, 1); // builds everything

    // Past the belt there is room for 3 ore in the splitter and 2 waiting in
    // each furnace. The surplus fills those 7 places in 3.5 minutes, once the
    // first ore has been mined and carried; allow a minute for that and for
    // the furnaces to get going.
    step_until(&mut world, 9 * MINUTE / 2, "full buffers", |w| {
        held(w, SPLITTER, ore) == 3 && FURNACES.iter().all(|&s| held(w, s, ore) == 2)
    });

    // From here on nothing waits for ore. Any whole minute holds exactly 10
    // drill crafts and 4 crafts of each furnace, so these are exact: there is
    // no off-by-one, wherever in the cycle the minute starts.
    let filling_from = (world.tick(), belt(&world).len() as u64);
    for minute in 0..6 {
        assert_eq!(
            next_minute(&mut world),
            (DRILL_RATE, [FURNACE_RATE; 2], SURPLUS),
            "minute {minute}"
        );
    }

    // 20 spacings of 0.5 m, with an item at both ends.
    let capacity = 10_000 / 500 + 1;
    assert_eq!(u64::from(belt(&world).capacity()), capacity);
    step_until(&mut world, 10 * MINUTE, "full belt", |w| {
        belt(w).len() as u64 == capacity
    });
    // The surplus is an average: entering and leaving ore are each up to one
    // item ahead of or behind it, so the time can be off by one item's worth.
    let minutes_per_item = MINUTE / SURPLUS;
    let expected = (capacity - filling_from.1) * minutes_per_item;
    let took = world.tick() - filling_from.0;
    assert!(
        took.abs_diff(expected) <= minutes_per_item,
        "filled in {took} ticks, not about {expected}"
    );

    // The surplus now fills the drill's 2 output places, and it stalls when a
    // third craft has nowhere to go.
    step_until(&mut world, 4 * minutes_per_item, "stall", |w| {
        status(w, DRILL) == MachineStatus::OutputFull
    });
    // The queue closes up after every exit, then stands one spacing apart.
    step_until(&mut world, MINUTE, "compressed belt", |w| {
        let belt = belt(w);
        let standing = (0..capacity).rev().map(|i| i * TICKS_PER_SECOND);
        belt.positions(w.tick()).map(|(_, x)| x).eq(standing)
    });

    // Only the furnaces' 8 a minute make room for more ore.
    for minute in 0..10 {
        assert_eq!(
            next_minute(&mut world),
            (2 * FURNACE_RATE, [FURNACE_RATE; 2], 0),
            "stalled, minute {minute}"
        );
    }
}
