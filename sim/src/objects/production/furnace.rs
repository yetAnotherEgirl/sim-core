//! The furnace: turns one kind of item into another.

use crate::world::layout::{Dir, Shape};

/// It smelts whatever it is given: see [`BuildingKind::picks_recipe`].
///
/// [`BuildingKind::picks_recipe`]: crate::objects::BuildingKind::picks_recipe
pub(crate) const PICKS_RECIPE: bool = true;

/// Number of (input, output) ports.
pub(crate) const PORTS: (u8, u8) = (1, 1);

pub(crate) const SHAPE: Shape = Shape {
    width: 2,
    depth: 2,
    height: 2,
    inputs: &[(0, 0, Dir::LEFT)],
    outputs: &[(1, 0, Dir::RIGHT)],
};

#[cfg(test)]
mod tests {
    use crate::data::GameData;
    use crate::objects::production::{Choice, MachineStatus};
    use crate::objects::testing::{A, B, C, data, status, update};
    use crate::objects::{BuildingKind, Entity};

    fn choice(entity: &Entity) -> Choice {
        let Entity::Machine(m) = entity else { panic!() };
        m.recipe
    }

    /// Two smelting recipes, and one for c that a crafter makes.
    fn two_smelts() -> GameData {
        GameData::from_ron(
            r#"(
                items: ["a", "b", "c"],
                recipes: [
                    (name: "a_to_b", made_in: Furnace, seconds: "1", inputs: [("a", 1)], outputs: [("b", 1)]),
                    (name: "join", made_in: Crafter, seconds: "1", inputs: [("c", 1)], outputs: [("a", 1)]),
                    (name: "b_to_c", made_in: Furnace, seconds: "0.5", inputs: [("b", 2)], outputs: [("c", 1)]),
                    (name: "a_again", made_in: Furnace, seconds: "1", inputs: [("a", 1)], outputs: [("c", 1)]),
                ],
                belt_tiers: [],
                belt_item_spacing_mm: 500,
                storage_capacity: 3,
            )"#,
        )
        .unwrap()
    }

    #[test]
    fn picks_its_recipe_by_the_first_item() {
        let data = two_smelts();
        let id = |name| data.recipe_id(name).unwrap();
        let mut furnace = Entity::new(BuildingKind::Furnace);
        assert_eq!(status(&furnace, 0, &data), MachineStatus::WaitingForInput);
        // Only what some furnace recipe smelts; the first such recipe wins.
        assert!(furnace.accepts(0, A, 0, &data));
        assert!(furnace.accepts(0, B, 0, &data));
        assert!(!furnace.accepts(0, C, 0, &data), "only a crafter takes c");
        assert!(!furnace.accepts(1, A, 0, &data));

        furnace.put(0, B, 0, &data);
        assert_eq!(choice(&furnace), Choice::Picked(id("b_to_c")));
        assert!(
            !furnace.accepts(0, A, 0, &data),
            "a waits until it is empty"
        );
        furnace.put(0, B, 0, &data);
        assert_eq!(update(&mut furnace, 1, &data).consumed, [(B, 2)]);
        assert!(!furnace.accepts(0, A, 1, &data), "still making c");
        assert_eq!(update(&mut furnace, 31, &data).produced, [(C, 1)]);
        assert!(!furnace.accepts(0, A, 31, &data), "still holding c");
        assert_eq!(furnace.take(0, 31, &data), Some(C));
        assert_eq!(choice(&furnace), Choice::None, "empty, so free to switch");
        assert_eq!(furnace, Entity::new(BuildingKind::Furnace));

        furnace.put(0, A, 32, &data);
        assert_eq!(choice(&furnace), Choice::Picked(id("a_to_b")));
    }

    #[test]
    fn set_recipes_stay() {
        let data = two_smelts();
        let id = |name| data.recipe_id(name).unwrap();
        let mut furnace = Entity::new(BuildingKind::Furnace);
        furnace.put(0, A, 0, &data);
        furnace.put(0, A, 0, &data);
        // Setting the recipe it picked keeps what it holds.
        furnace.set_recipe(id("a_to_b"), &data);
        assert_eq!(choice(&furnace), Choice::Set(id("a_to_b")));
        assert_eq!(furnace.contents(&data), [(A, 2)]);
        update(&mut furnace, 1, &data);
        update(&mut furnace, 61, &data);
        update(&mut furnace, 121, &data);
        assert_eq!(furnace.take(0, 121, &data), Some(B));
        assert_eq!(furnace.take(0, 121, &data), Some(B));
        assert_eq!(
            choice(&furnace),
            Choice::Set(id("a_to_b")),
            "even when empty"
        );
        assert!(!furnace.accepts(0, B, 122, &data));

        // A consumer, which makes nothing, lets go once its last craft is done.
        let mut furnace = Entity::new(BuildingKind::Furnace);
        let data = data_with_consumer();
        furnace.put(0, B, 0, &data);
        update(&mut furnace, 1, &data);
        assert!(!furnace.accepts(0, A, 1, &data));
        assert!(update(&mut furnace, 61, &data).produced.is_empty());
        assert_eq!(furnace, Entity::new(BuildingKind::Furnace));
    }

    fn data_with_consumer() -> GameData {
        GameData::from_ron(
            r#"(
                items: ["a", "b"],
                recipes: [
                    (name: "smelt", made_in: Furnace, seconds: "1", inputs: [("a", 1)], outputs: [("b", 1)]),
                    (name: "use", made_in: Furnace, seconds: "1", inputs: [("b", 1)], outputs: []),
                ],
                belt_tiers: [],
                belt_item_spacing_mm: 500,
                storage_capacity: 3,
            )"#,
        )
        .unwrap()
    }

    #[test]
    fn craft_uses_and_makes_whole_stacks() {
        let data = data();
        let mut press = Entity::new(BuildingKind::Furnace);
        press.set_recipe(data.recipe_id("press").unwrap(), &data);
        assert!(!press.accepts(0, B, 0, &data));
        assert!(!press.accepts(1, A, 0, &data));

        for held in 0..6 {
            let expected = if held < 3 {
                MachineStatus::WaitingForInput
            } else {
                MachineStatus::Crafting
            };
            assert_eq!(status(&press, 0, &data), expected);
            press.put(0, A, 0, &data);
        }
        assert!(!press.accepts(0, A, 0, &data), "holds two crafts' worth");

        assert_eq!(update(&mut press, 1, &data).consumed, [(A, 3)]);
        assert_eq!(press.contents(&data), [(A, 3)]);
        let flow = update(&mut press, 61, &data);
        assert_eq!((flow.produced, flow.consumed), (vec![(B, 2)], vec![(A, 3)]));
        assert_eq!(press.contents(&data), [(B, 2)]);
        assert_eq!(press.offers(0, 61, &data), Some(B));
        assert_eq!(press.offers(1, 61, &data), None);
    }
}
