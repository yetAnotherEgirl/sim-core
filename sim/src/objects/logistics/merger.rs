//! The merger.

use super::round_robin;
use crate::data::GameData;
use crate::jump::cycle::Bound;
use crate::maths_types::time::Tick;
use crate::objects::{Flow, Object, Side, Slot};
use crate::world::layout::{Dir, Shape};
use serde::{Deserialize, Serialize};
use std::slice;

/// Number of (input, output) ports.
pub(crate) const PORTS: (u8, u8) = (3, 1);

pub(crate) const SHAPE: Shape = Shape {
    width: 1,
    depth: 1,
    height: 1,
    inputs: &[(0, 0, Dir::LEFT), (0, 0, Dir::FRONT), (0, 0, Dir::BACK)],
    outputs: &[(0, 0, Dir::RIGHT)],
};

/// Takes items from its occupied inputs in turn.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Merger {
    pub inputs: [Slot; 3],
    pub output: Slot,
    /// The port whose turn it is.
    pub next: u8,
}

impl Object for Merger {
    fn ports(&self) -> (u8, u8) {
        PORTS
    }

    fn slots(&self) -> (&[Slot], &[Slot]) {
        (&self.inputs, slice::from_ref(&self.output))
    }

    fn slots_mut(&mut self) -> (&mut [Slot], &mut [Slot]) {
        (&mut self.inputs, slice::from_mut(&mut self.output))
    }

    fn update(
        &mut self,
        _now: Tick,
        _data: &GameData,
        _side: Side,
        _linked: impl Fn(u8) -> bool,
        _flow: &mut Flow,
    ) -> bool {
        if self.output.is_some() {
            return false;
        }
        let occupied = |port: &u8| self.inputs[usize::from(*port)].is_some();
        let Some(port) = round_robin(self.next).find(occupied) else {
            return false;
        };
        self.output = self.inputs[usize::from(port)].take();
        self.next = (port + 1) % 3;
        true
    }

    fn flow_bound(&self, _port: u8, _is_output: bool, _data: &GameData) -> Bound {
        Bound::PassesOn { holds: 4 }
    }
}

#[cfg(test)]
mod tests {
    use crate::objects::testing::{A, B, C, data, tick};
    use crate::objects::{BuildingKind, Entity, Slot};

    #[test]
    fn merger_takes_turns() {
        let data = data();
        let run = |feed: [Slot; 3]| {
            let mut merger = Entity::new(BuildingKind::Merger);
            let mut out = [0; 3];
            for now in 0..31 {
                if let Some(item) = tick(&mut merger, now, &data, &feed, &[0]).1[0] {
                    out[usize::from(item.0)] += 1;
                }
            }
            out
        };
        assert_eq!(run([Some(A), Some(B), Some(C)]), [10; 3]);
        assert_eq!(run([Some(A), None, Some(C)]), [15, 0, 15]);
        assert_eq!(run([None, Some(B), None]), [0, 30, 0]);
    }
}
