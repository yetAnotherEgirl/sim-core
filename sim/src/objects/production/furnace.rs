//! The furnace: turns one kind of item into another.

use crate::world::layout::{Dir, Shape};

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
    use crate::objects::production::MachineStatus;
    use crate::objects::testing::{A, B, data, status, update};
    use crate::objects::{BuildingKind, Entity};

    #[test]
    fn craft_uses_and_makes_whole_stacks() {
        let data = data();
        let mut press = Entity::new(BuildingKind::Furnace);
        assert_eq!(status(&press, 0, &data), MachineStatus::NoRecipe);
        assert!(!press.accepts(0, A, 0, &data));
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
