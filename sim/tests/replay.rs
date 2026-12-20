//! Saved command logs reproduce recorded hashes. `test.sh` runs this on Windows and
//! Linux, in debug and release, so passing everywhere means they all agree.
//!
//! Update a recorded hash only after deliberately changing the simulation's
//! rules, the layout of its state or, for two_grids.ron, the recipes it
//! uses, and say so in the commit. Adding items or recipes must not change one. If a
//! refactor or an optimisation changes one, or only one platform disagrees, that is a bug: to find it, compare
//! `World::entity_hashes` before and after.

mod common;

use common::{data, parse_log, slow_smelting, step_to, world_with};
use sim::data::BUILT_IN_FILES;
use sim::{GameData, Tick, World};
use std::sync::Arc;

#[track_caller]
fn check(mut world: World, recorded: &[(Tick, u64)]) -> World {
    for &(tick, recorded) in recorded {
        step_to(&mut world, tick);
        let actual = world.state_hash();
        assert_eq!(
            format!("{actual:016x}"),
            format!("{recorded:016x}"),
            "new hash (left) at tick {tick}"
        );
    }
    world
}

#[test]
fn two_furnaces() {
    let log = parse_log(include_str!("../../logs/two_furnaces.ron"));
    let world = world_with(Arc::new(slow_smelting()), &log);
    check(
        world,
        &[
            (1_000, 0x7fef_176d_2cac_c988),
            (20_000, 0x0b94_05f8_3242_f478),
            (72_000, 0x693a_c580_2079_3a5c),
        ],
    );
}

/// With positions, and notices from orbits.
#[test]
fn two_grids() {
    let log = parse_log(include_str!("../../logs/two_grids.ron"));
    let world = world_with(Arc::new(GameData::built_in()), &log);
    check(
        world,
        &[
            (10, 0xff01_558f_6f81_4752),
            (60_000, 0xef24_ae8d_e994_6b8b),
            (300_000, 0x90c6_ece9_60a0_161d),
        ],
    );
}

/// A hauler between Solum and Pulvaris, docking through the physics bubble, and a robot
/// and a crate on the ground: rapier must step the same everywhere. Only in release, as
/// flights take long in debug; that is how `test.sh` runs it on Windows too.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn docking() {
    let log = parse_log(include_str!("../../logs/docking.ron"));
    let world = world_with(Arc::new(GameData::built_in()), &log);
    let mut world = check(
        world,
        &[
            (1_000, 0x654f_c984_1a98_6b76),
            (20_000, 0x8cf6_ed9c_4a3c_a2f9),
            // Just after the first docking.
            (210_000, 0x96b0_27d4_6c0a_d20c),
        ],
    );
    let outcomes = world.take_outcomes();
    assert!(outcomes.iter().all(|o| o.result.is_ok()), "{outcomes:?}");
    let ship = world.ship(sim::ShipId(0)).unwrap();
    assert!(
        matches!(ship.motion, sim::ships::Motion::Landed { pad: Some(_), .. }),
        "docked: {:?}",
        ship.motion
    );
}

/// Before the edits, after them, and long after everything has settled.
#[test]
fn everything() {
    let log = parse_log(include_str!("logs/everything.ron"));
    let mut world = check(
        world_with(data(), &log),
        &[
            (1_000, 0xb899_e132_306e_2dbf),
            (2_000, 0x1495_e401_e659_b35c),
            (20_000, 0xb4be_e587_4e15_37b0),
        ],
    );
    let outcomes = world.take_outcomes();
    assert_eq!(outcomes.len(), log.len());
    let rejected: Vec<_> = outcomes.iter().filter(|o| o.result.is_err()).collect();
    assert_eq!(rejected.len(), 1, "only one is meant to be: {rejected:?}");
}

#[test]
fn appending_game_data_keeps_hashes() {
    let base = BUILT_IN_FILES;
    // The next free ids: files with gaps or duplicates don't load.
    let ids = |directory| base.iter().filter(|f| f.0.starts_with(directory)).count();
    let item = format!("(id: {})", ids("items/"));
    let recipe = format!(
        r#"(id: {}, seconds: "1", inputs: [("iron_ore", 1)], outputs: [("new", 1)])"#,
        ids("recipes/")
    );
    let mut extended = base.to_vec();
    extended.push(("items/raw/new.ron", &item));
    extended.push(("recipes/furnace/new.ron", &recipe));
    let log = parse_log(include_str!("../../logs/two_furnaces.ron"));
    let [old, new] = [base, &extended].map(|files| {
        let data = Arc::new(GameData::from_files(files.iter().copied()).unwrap());
        let mut world = world_with(data, &log);
        step_to(&mut world, 5_000);
        world.state_hash()
    });
    assert_eq!(old, new);
}
