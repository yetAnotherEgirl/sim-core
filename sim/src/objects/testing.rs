//! Helpers for the tests of single objects.

use super::production::MachineStatus;
use super::{BuildingKind, Entity, Flow, Side, Slot};
use crate::data::{GameData, ItemId};
use crate::maths_types::time::Tick;

pub const A: ItemId = ItemId(0);
pub const B: ItemId = ItemId(1);
pub const C: ItemId = ItemId(2);

/// Short recipes and a tiny storage; a, b, c are items 0, 1, 2.
pub fn data() -> GameData {
    GameData::from_ron(
        r#"(
            items: ["a", "b", "c"],
            recipes: [
                (name: "mine", made_in: MiningDrill, seconds: "1", inputs: [], outputs: [("a", 1)]),
                (name: "press", made_in: Furnace, seconds: "1", inputs: [("a", 3)], outputs: [("b", 2)]),
            ],
            belt_tiers: [],
            belt_item_spacing_mm: 500,
            storage_capacity: 3,
        )"#,
    )
    .unwrap()
}

pub fn machine(kind: BuildingKind, recipe: &str, data: &GameData) -> Entity {
    let mut entity = Entity::new(kind);
    entity.set_recipe(data.recipe_id(recipe).unwrap(), data);
    entity
}

/// Updates with every output linked.
pub fn update(entity: &mut Entity, now: Tick, data: &GameData) -> Flow {
    let mut flow = Flow::default();
    entity.update(now, data, Side::Both, |_| true, &mut flow);
    flow
}

/// One whole tick for a lone entity: update, then transfer. `feed[port]` is
/// on offer to each input; outputs in `drain` take whatever they can.
/// Returns what was accepted and what came out.
pub fn tick(
    entity: &mut Entity,
    now: Tick,
    data: &GameData,
    feed: &[Slot],
    drain: &[u8],
) -> (Vec<bool>, Vec<Slot>) {
    update(entity, now, data);
    let accepted: Vec<bool> = (0..)
        .zip(feed)
        .map(|(port, item)| item.is_some_and(|i| entity.accepts(port, i, now, data)))
        .collect();
    let out = drain.iter().map(|&p| entity.take(p, now, data)).collect();
    for (port, item) in (0..).zip(feed) {
        if accepted[usize::from(port)] {
            entity.put(port, item.unwrap(), now, data);
        }
    }
    (accepted, out)
}

pub fn status(entity: &Entity, now: Tick, data: &GameData) -> MachineStatus {
    match entity {
        Entity::Machine(m) => m.status(now, data),
        _ => panic!("not a machine"),
    }
}
