//! The splitter, plain and filtering.

use super::round_robin;
use crate::data::{GameData, ItemId};
use crate::jump::cycle::Bound;
use crate::maths_types::time::Tick;
use crate::objects::{Flow, Object, Side, Slot};
use crate::world::layout::{Dir, Shape};
use serde::{Deserialize, Serialize};
use std::slice;

/// Number of (input, output) ports.
pub(crate) const PORTS: (u8, u8) = (1, 3);

pub(crate) const SHAPE: Shape = Shape {
    width: 1,
    depth: 1,
    height: 1,
    inputs: &[(0, 0, Dir::LEFT)],
    outputs: &[(0, 0, Dir::RIGHT), (0, 0, Dir::FRONT), (0, 0, Dir::BACK)],
};

/// Deals items out to its linked outputs in turn, skipping full ones.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Splitter {
    /// Per-port filters; `None` for a plain splitter, which can't have any.
    pub filter: Option<[Option<ItemId>; 3]>,
    pub input: Slot,
    pub outputs: [Slot; 3],
    /// The port whose turn it is.
    pub next: u8,
}

impl Splitter {
    /// One that has filters, none of them set yet.
    pub(crate) fn filtering() -> Self {
        Self {
            filter: Some([None; 3]),
            ..Self::default()
        }
    }
}

impl Object for Splitter {
    fn ports(&self) -> (u8, u8) {
        PORTS
    }

    fn slots(&self) -> (&[Slot], &[Slot]) {
        (slice::from_ref(&self.input), &self.outputs)
    }

    fn slots_mut(&mut self) -> (&mut [Slot], &mut [Slot]) {
        (slice::from_mut(&mut self.input), &mut self.outputs)
    }

    fn set_filter(&mut self, port: u8, item: Option<ItemId>) -> bool {
        let filter = self.filter.as_mut();
        let Some(filter) = filter.and_then(|f| f.get_mut(usize::from(port))) else {
            return false;
        };
        *filter = item;
        true
    }

    fn update(
        &mut self,
        _now: Tick,
        _data: &GameData,
        _side: Side,
        linked: impl Fn(u8) -> bool,
        _flow: &mut Flow,
    ) -> bool {
        let Some(item) = self.input else {
            return false;
        };
        let filter = self.filter.unwrap_or_default();
        let has_filter =
            |port: u8, wanted: Slot| linked(port) && filter[usize::from(port)] == wanted;
        // A matched item waits for a matching port rather than spill elsewhere.
        let matched = (0..3).any(|port| has_filter(port, Some(item)));
        let wanted = matched.then_some(item);
        let free =
            |port: &u8| has_filter(*port, wanted) && self.outputs[usize::from(*port)].is_none();
        let Some(port) = round_robin(self.next).find(free) else {
            return false;
        };
        self.outputs[usize::from(port)] = self.input.take();
        self.next = (port + 1) % 3;
        true
    }

    fn flow_bound(&self, _port: u8, _is_output: bool, _data: &GameData) -> Bound {
        Bound::PassesOn { holds: 4 }
    }

    /// An item in an output slot leaves there even if the filter has changed.
    fn may_leave(&self, port: u8, item: ItemId, linked: impl Fn(u8) -> bool) -> bool {
        let filter = self.filter.unwrap_or_default();
        let matched = (0..3).any(|p| linked(p) && filter[usize::from(p)] == Some(item));
        let port = usize::from(port);
        filter[port] == matched.then_some(item) || self.outputs[port] == Some(item)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::objects::testing::{A, B, data};
    use crate::objects::{BuildingKind, Entity};

    /// Feeds `item` for `ticks` and counts what leaves each output. Only
    /// `linked` ports are linked and only `drain` ports are emptied.
    fn split(
        splitter: &mut Entity,
        item: ItemId,
        ticks: Tick,
        linked: &[u8],
        drain: &[u8],
    ) -> [u32; 3] {
        let data = data();
        let mut out = [0; 3];
        for now in 0..ticks {
            let linked = |p| linked.contains(&p);
            splitter.update(now, &data, Side::Both, linked, &mut Flow::default());
            let accepts = splitter.accepts(0, item, now, &data);
            for &port in drain {
                out[usize::from(port)] += u32::from(splitter.take(port, now, &data).is_some());
            }
            if accepts {
                splitter.put(0, item, now, &data);
            }
        }
        out
    }

    #[test]
    fn splitter_skips_blocked_and_unlinked_outputs() {
        let new = || Entity::new(BuildingKind::Splitter);
        assert_eq!(split(&mut new(), A, 31, &[0, 1, 2], &[0, 1, 2]), [10; 3]);
        assert_eq!(split(&mut new(), A, 31, &[0, 2], &[0, 2]), [15, 0, 15]);

        // Port 1 takes one item into its slot, then the rest pass it by.
        let mut blocked = new();
        assert_eq!(split(&mut blocked, A, 32, &[0, 1, 2], &[0, 2]), [15, 0, 15]);
        assert_eq!(blocked.contents(&data()), [(A, 2)]);

        let mut unlinked = new();
        assert_eq!(split(&mut unlinked, A, 10, &[], &[0, 1, 2]), [0; 3]);
        assert_eq!(unlinked.contents(&data()), [(A, 1)]);
    }

    #[test]
    fn filter_rules() {
        let all = [0, 1, 2];
        let new = || {
            let mut s = Entity::new(BuildingKind::FilterSplitter);
            assert!(s.set_filter(0, Some(A)));
            s
        };
        assert_eq!(split(&mut new(), A, 21, &all, &all), [20, 0, 0]);
        assert_eq!(split(&mut new(), B, 21, &all, &all), [0, 10, 10]);
        // A matched item waits for its port instead of spilling.
        assert_eq!(split(&mut new(), A, 21, &all, &[1, 2]), [0, 0, 0]);
        // A filter on an unlinked port does not count.
        assert_eq!(split(&mut new(), A, 21, &[1, 2], &all), [0, 10, 10]);
        // Unmatched items never enter a filtered port.
        assert_eq!(split(&mut new(), B, 21, &[0], &all), [0, 0, 0]);

        let mut two = new();
        assert!(two.set_filter(2, Some(A)));
        assert_eq!(split(&mut two, A, 21, &all, &all), [10, 0, 10]);

        assert!(!two.set_filter(3, Some(A)));
        assert!(!Entity::new(BuildingKind::Splitter).set_filter(0, Some(A)));
    }

    #[test]
    fn items_already_in_an_output_may_leave_despite_the_filter() {
        let [iron, copper, plate] = [0, 1, 2].map(ItemId);
        let splitter = Splitter {
            filter: Some([Some(copper), None, None]),
            outputs: [Some(iron), None, None],
            ..Splitter::default()
        };
        let may = |port, item| splitter.may_leave(port, item, |port| port < 2);
        // The iron went in before port 0 was set to copper.
        assert!(may(0, iron) && may(0, copper) && !may(0, plate));
        assert!(may(1, iron) && !may(1, copper) && may(1, plate));
    }
}
