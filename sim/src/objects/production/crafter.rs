//! The crafter: joins two kinds of item, each from its own input.

use crate::world::layout::{Dir, Shape};

/// Number of (input, output) ports.
pub(crate) const PORTS: (u8, u8) = (2, 1);

pub(crate) const SHAPE: Shape = Shape {
    width: 3,
    depth: 3,
    height: 1,
    inputs: &[(0, 0, Dir::LEFT), (0, 2, Dir::LEFT)],
    outputs: &[(2, 1, Dir::RIGHT)],
};

#[cfg(test)]
mod tests {
    use crate::data::GameData;
    use crate::maths_types::time::Tick;
    use crate::objects::production::MachineStatus;
    use crate::objects::testing::{machine, status, tick, update};
    use crate::objects::{BuildingKind, Flow};

    #[test]
    fn two_inputs_each_wait_for_the_other() {
        let data = GameData::built_in();
        let [gear, wire, motor] =
            ["gear", "copper_wire", "motor"].map(|name| data.item(name).unwrap());
        let new = || machine(BuildingKind::Crafter, "motor", &data);

        let mut crafter = new();
        assert!(!crafter.accepts(0, wire, 0, &data));
        assert!(!crafter.accepts(1, gear, 0, &data));
        for (port, item) in [(0, gear), (0, gear), (1, wire), (1, wire)] {
            crafter.put(port, item, 0, &data);
            assert_eq!(update(&mut crafter, 1, &data), Flow::default());
            let waiting = MachineStatus::WaitingForInput;
            assert_eq!(status(&crafter, 1, &data), waiting);
        }
        // A full input doesn't take room from the other.
        assert!(!crafter.accepts(0, gear, 1, &data));
        crafter.put(1, wire, 1, &data);
        let consumed = update(&mut crafter, 2, &data).consumed;
        assert_eq!(consumed, [(gear, 1), (wire, 3)]);
        assert_eq!(crafter.contents(&data), [(gear, 1)]);

        // The third wire arrives on tick 2, so the first craft starts on 3.
        let mut crafter = new();
        let feed = [Some(gear), Some(wire)];
        let made: Vec<Tick> = (0..400)
            .filter(|&now| tick(&mut crafter, now, &data, &feed, &[0]).1 == [Some(motor)])
            .collect();
        assert_eq!(made, [123, 243, 363]);
    }
}
