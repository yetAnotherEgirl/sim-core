//! Properties that hold for every factory, whatever happens to it.

mod common;

use common::{SCENARIO_TICKS, data, merge, run, scenario, step_to, world_with};
use proptest::prelude::*;
use proptest::strategy::ValueTree;
use proptest::test_runner::{FileFailurePersistence, TestRunner};
use sim::{ItemId, Stamped, Tick, World, WorldState};

const ITEMS: [ItemId; 4] = [ItemId(0), ItemId(1), ItemId(2), ItemId(3)];

fn total_made(world: &World) -> u64 {
    ITEMS.iter().map(|&i| world.totals(i).produced).sum()
}

fn total_used(world: &World) -> u64 {
    ITEMS.iter().map(|&i| world.totals(i).consumed).sum()
}

proptest! {
    #![proptest_config(ProptestConfig {
        cases: 100,
        failure_persistence: Some(Box::new(FileFailurePersistence::WithSource("regressions"))),
        ..ProptestConfig::default()
    })]

    #[test]
    fn items_are_conserved(log in scenario(), every in 1..200u64) {
        let mut world = world_with(data(), &log);
        while world.tick() < SCENARIO_TICKS {
            let tick = world.tick() + every;
            step_to(&mut world, tick);
            let counts = world.count_items();
            for item in ITEMS {
                let t = world.totals(item);
                let expected = t.produced.checked_sub(t.consumed + t.discarded);
                let held = counts.get(&item).copied().unwrap_or(0);
                prop_assert_eq!(expected, Some(held), "{:?} {:?} at {}", item, t, world.tick());
            }
        }
    }

    /// Two runs agree, whether commands are queued in order, shuffled, or just
    /// in time.
    #[test]
    fn same_log_same_hash(
        (log, shuffled) in scenario()
            .prop_flat_map(|log| (Just(log.clone()), Just(log).prop_shuffle())),
    ) {
        let expected = run(&log).state_hash();
        prop_assert_eq!(run(&log).state_hash(), expected, "run twice");
        prop_assert_eq!(run(&shuffled).state_hash(), expected, "queued out of order");

        let mut world = World::with_data(data());
        for stamped in &log {
            step_to(&mut world, stamped.tick);
            world.queue(stamped.clone()).unwrap();
        }
        step_to(&mut world, SCENARIO_TICKS);
        prop_assert_eq!(world.state_hash(), expected, "queued just in time");
    }

    /// The whole log is queued at the start, so commands are often pending
    /// when the state is saved.
    #[test]
    fn saving_and_loading_changes_nothing(log in scenario(), stop in 0..SCENARIO_TICKS) {
        let mut world = world_with(data(), &log);
        step_to(&mut world, stop);
        let saved = ron::to_string(world.state()).unwrap();
        let state: WorldState = ron::from_str(&saved).unwrap();
        let mut loaded = World::from_state(data(), state).expect("same data");
        prop_assert_eq!(loaded.state_hash(), world.state_hash(), "right after loading");
        step_to(&mut loaded, SCENARIO_TICKS);
        step_to(&mut world, SCENARIO_TICKS);
        prop_assert_eq!(loaded.state_hash(), world.state_hash(), "stopped at {}", stop);
    }

    /// Every command reports one outcome, in order, and leaving out the
    /// rejected ones gives the same world.
    #[test]
    fn rejected_commands_change_nothing(log in scenario()) {
        let mut world = run(&log);
        let outcomes = world.take_outcomes();
        let stamp = |s: &Stamped| (s.tick, s.player, s.seq);
        prop_assert!(
            outcomes.iter().map(|o| (o.tick, o.player, o.seq)).eq(log.iter().map(stamp)),
            "{:?}", outcomes
        );
        let accepted = log.iter().zip(&outcomes).filter(|(_, o)| o.result.is_ok());
        let without = run(accepted.map(|(stamped, _)| stamped));
        prop_assert_eq!(without.state_hash(), world.state_hash());
    }

    /// Factories that aren't connected don't affect each other, so islands can
    /// be advanced separately. Entity hashes don't cover IDs, so they can be
    /// compared between worlds.
    #[test]
    fn unconnected_factories_are_independent(a in scenario(), b in scenario(), stop in 1..=SCENARIO_TICKS) {
        let run = |log: &[Stamped]| {
            let mut world = world_with(data(), log);
            step_to(&mut world, stop);
            world
        };
        // All outcomes are needed to know the IDs, even those after `stop`.
        let outcomes = |log: &[Stamped]| common::run(log).take_outcomes();
        let (log, ids) = merge((&a, &outcomes(&a)), (&b, &outcomes(&b)));
        let alone = [run(&a), run(&b)];
        let both = run(&log);

        let count = |world: &World| world.entities().count();
        prop_assert_eq!(count(&both), count(&alone[0]) + count(&alone[1]));
        for (world, ids) in alone.iter().zip(&ids) {
            for &(old, new) in ids {
                prop_assert_eq!(world.entity(old), both.entity(new), "{:?} alone, {:?} merged", old, new);
            }
        }
        for item in ITEMS {
            let [a, b, both] = [&alone[0], &alone[1], &both].map(|w| w.totals(item));
            prop_assert_eq!(a.produced + b.produced, both.produced);
            prop_assert_eq!(a.consumed + b.consumed, both.consumed);
            prop_assert_eq!(a.discarded + b.discarded, both.discarded);
        }
    }
}

/// The other properties mean little if the factories stand still.
#[test]
fn generated_factories_do_something() {
    const SAMPLES: u32 = 200;
    let mut runner = TestRunner::deterministic();
    let (mut crafting, mut lasting, mut edited, mut rejected) = (0, 0, 0, 0);
    for _ in 0..SAMPLES {
        let log = scenario().new_tree(&mut runner).unwrap().current();
        let mut world = world_with(data(), &log);
        step_to(&mut world, SCENARIO_TICKS * 3 / 4);
        let made = total_made(&world);
        step_to(&mut world, SCENARIO_TICKS);
        let last_edit: Tick = log.last().map_or(0, |s| s.tick);

        crafting += u32::from(total_used(&world) > 0);
        lasting += u32::from(total_made(&world) > made);
        edited += u32::from(last_edit > 0);
        rejected += u32::from(world.take_outcomes().iter().any(|o| o.result.is_err()));
    }
    let summary = format!(
        "of {SAMPLES}: {crafting} fed a furnace, {lasting} still ran at the end, \
         {edited} were edited, {rejected} had a command rejected"
    );
    println!("{summary}");
    assert!(crafting > SAMPLES * 6 / 10, "{summary}");
    assert!(lasting > SAMPLES / 2, "{summary}");
    assert!(edited > SAMPLES * 8 / 10, "{summary}");
    assert!(rejected > SAMPLES / 4, "{summary}");
}
