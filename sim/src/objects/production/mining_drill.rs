//! The mining drill: makes its items out of nothing but time, so it has no input.

use crate::world::layout::{Dir, Shape};

/// Number of (input, output) ports.
pub(crate) const PORTS: (u8, u8) = (0, 1);

pub(crate) const SHAPE: Shape = Shape {
    width: 3,
    depth: 3,
    height: 2,
    inputs: &[],
    outputs: &[(2, 1, Dir::RIGHT)],
};

#[cfg(test)]
mod tests {
    use crate::maths_types::time::Tick;
    use crate::objects::production::MachineStatus;
    use crate::objects::testing::{A, data, machine, status, tick, update};
    use crate::objects::{BuildingKind, Entity, Flow};

    #[test]
    fn crafts_finish_one_duration_apart() {
        let data = data();
        let mut drill = machine(BuildingKind::MiningDrill, "mine", &data);
        let made: Vec<Tick> = (0..=240)
            .filter(|&now| tick(&mut drill, now, &data, &[], &[0]).1[0].is_some())
            .collect();
        assert_eq!(made, [60, 120, 180, 240]);
    }

    #[test]
    fn stalls_when_full_and_resumes() {
        let data = data();
        let mut drill = machine(BuildingKind::MiningDrill, "mine", &data);
        for now in 0..=179 {
            update(&mut drill, now, &data);
        }
        // Two made, the third about to finish with nowhere to go.
        assert_eq!(status(&drill, 179, &data), MachineStatus::Crafting);
        assert_eq!(status(&drill, 180, &data), MachineStatus::OutputFull);
        let stalled = drill.clone();
        for now in 180..500 {
            assert_eq!(update(&mut drill, now, &data), Flow::default());
        }
        assert_eq!(drill, stalled, "waiting must not change state");

        assert_eq!(drill.take(0, 499, &data), Some(A));
        assert_eq!(status(&drill, 500, &data), MachineStatus::Crafting);
        assert_eq!(update(&mut drill, 500, &data).produced, [(A, 1)]);
        assert_eq!(drill.contents(&data), [(A, 2)]);
        let Entity::Machine(m) = &drill else { panic!() };
        assert_eq!(m.craft_done, Some(560));
    }
}
