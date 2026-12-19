//! Storage: a buffer, and where the jump engine cuts the world.
//!
//! Its two sides hardly affect each other, so the islands on either side of it
//! can be at different times. What makes that safe, and for how long, follows
//! from the rules in `move_items`, so it is worked out here too, in
//! `max_repeats` and `safe_ticks`. The sums they need are in `jump::cycle`, for
//! other buffers to share.

use crate::data::{GameData, ItemId};
use crate::jump::cycle::{Flow, Moves, Rate, Skip};
use crate::maths_types::time::Tick;
use crate::objects::{self, Object, Side, Slot};
use crate::world::layout::{Dir, Shape};
use serde::{Deserialize, Serialize};
use std::collections::btree_map::Entry;
use std::collections::{BTreeMap, BTreeSet};
use std::ops::Bound;
use std::slice;

/// Number of (input, output) ports.
pub(crate) const PORTS: (u8, u8) = (1, 1);

pub(crate) const SHAPE: Shape = Shape {
    width: 2,
    depth: 2,
    height: 2,
    inputs: &[(0, 0, Dir::LEFT)],
    outputs: &[(1, 0, Dir::RIGHT)],
};

/// A docking pad is a storage that ships land on, in the middle of its top. A docked
/// ship's hold is linked to its output to be loaded, or to its input to be unloaded.
pub(crate) const PAD_SHAPE: Shape = Shape {
    width: 6,
    depth: 6,
    height: 1,
    inputs: &[(0, 2, Dir::LEFT)],
    outputs: &[(5, 2, Dir::RIGHT)],
};

/// A buffer for any mix of items. It gives out the kinds it holds in turn, or
/// only one kind if filtered. An item spends at least one tick in `items`, so
/// its input and output sides never affect each other within a tick.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Storage {
    /// The only item to give out, if set. Any item is still accepted.
    pub filter: Option<ItemId>,
    pub input: Slot,
    /// Holds no zero counts, so equal contents are equal states.
    pub items: BTreeMap<ItemId, u64>,
    pub output: Slot,
    /// The kind given out last. The next one above it has the next turn.
    pub last: Option<ItemId>,
    /// Whether it has filled up since it was last empty.
    pub filled: bool,
}

impl Storage {
    /// Items stored, not counting the port slots.
    pub fn total(&self) -> u64 {
        self.items.values().sum()
    }

    fn next_out(&self) -> Option<ItemId> {
        if let Some(item) = self.filter {
            return self.items.contains_key(&item).then_some(item);
        }
        let after_last = self.last.and_then(|last| {
            let above = (Bound::Excluded(last), Bound::Unbounded);
            self.items.range(above).next()
        });
        let (&item, _) = after_last.or_else(|| self.items.first_key_value())?;
        Some(item)
    }

    /// Moves an item from `items` to the output slot, and one from the input
    /// slot to `items` if there is room.
    ///
    /// One side alone makes only its own move. The two sides may then be at
    /// different times, which puts `items` ahead or behind, so neither can
    /// check it. The caller guarantees instead that, over the ticks run this
    /// way, the storage has room for every item put in, that no kind it holds
    /// runs out, and that no new kind arrives to join the rotation. The result
    /// is then the same as running both sides together.
    fn move_items(&mut self, capacity: u64, side: Side) -> bool {
        // Both moves are decided before either is made.
        let takes_in = match side {
            Side::Both => self.input.is_some() && self.total() < capacity,
            Side::In => true,
            Side::Out => false,
        };
        let mut changed = false;
        if side != Side::In
            && self.output.is_none()
            && let Some(item) = self.next_out()
            && let Entry::Occupied(mut held) = self.items.entry(item)
        {
            *held.get_mut() -= 1;
            if *held.get() == 0 {
                held.remove();
            }
            self.output = Some(item);
            self.last = Some(item);
            changed = true;
        }
        if takes_in && let Some(item) = self.input.take() {
            *self.items.entry(item).or_default() += 1;
            changed = true;
        }
        changed
    }

    /// Whether the next update will change `filled`. Only one that runs both sides
    /// can, as one side doesn't know the true total.
    fn is_fill_due(&self, capacity: u64) -> bool {
        if self.filled {
            self.items.is_empty()
        } else {
            self.total() >= capacity
        }
    }

    /// The fewest updates after which this could give notice that it is full, if it
    /// gets an item every tick. One that has given notice has to become empty first,
    /// which takes a tick for every item. `None` if it never will.
    pub(crate) fn fills_in(&self, capacity: u64, is_fed: bool) -> Option<Tick> {
        let total = self.total();
        let updates = if self.filled {
            (total + capacity).saturating_sub(1)
        } else {
            capacity.saturating_sub(total)
        };
        // The last item may have arrived just before whatever fed it was removed.
        let held = if self.filled { 0 } else { total };
        let is_enough = held + u64::from(self.input.is_some()) >= capacity;
        (is_fed || is_enough).then(|| updates.max(1))
    }

    /// For a storage with both sides in the island that looped: how many more
    /// loops after the one from `old` to this are certain to be the same, as far
    /// as this storage is concerned. May be too low, never too high.
    ///
    /// A kind whose count is the same after the loop has the same count at each
    /// point of every loop. One that changes must be present all the time, in the
    /// observed loop and in each one skipped, and if the total changes there must
    /// be room all the time.
    ///
    /// The worst point of a loop needs no margin for items in the port slots.
    /// Because the slots end as they began, the moves in and out of `items` over
    /// the loop are exactly `per_loop`, so up to any point in it they are at most
    /// that: no count is ever below its start less what is taken, nor the total
    /// above its start plus what is put in.
    pub(crate) fn max_repeats(&self, old: &Self, per_loop: &Moves, capacity: u64) -> u64 {
        let count =
            |of: &BTreeMap<ItemId, u64>, kind| i128::from(of.get(kind).copied().unwrap_or(0));
        let sum = |of: &BTreeMap<ItemId, u64>| of.values().copied().map(i128::from).sum::<i128>();

        // With a spare amount at the worst point of the observed loop, and how much
        // less of it there is in each later one.
        let loops = |spare: i128, used: i128| match (spare, used) {
            (..0, _) => 0,
            (_, ..=0) => u64::MAX,
            _ => u64::try_from(spare / used).unwrap_or(u64::MAX),
        };

        let mut repeats = u64::MAX;
        // While the output stays occupied, nothing looks at which kinds there are.
        let gives_out = old.output.is_none() || sum(&per_loop.taken) > 0;
        for kind in old.items.keys().chain(self.items.keys()) {
            let gain = count(&self.items, kind) - count(&old.items, kind);
            debug_assert_eq!(
                gain,
                count(&per_loop.put, kind) - count(&per_loop.taken, kind)
            );
            if gain != 0 && gives_out && old.filter.is_none_or(|wanted| wanted == *kind) {
                let spare = count(&old.items, kind) - count(&per_loop.taken, kind) - 1;
                repeats = repeats.min(loops(spare, -gain));
            }
        }
        // The room test can also be false all the time while the total changes: a
        // changed filter can leave a storage over capacity, where draining doesn't
        // make room at first. That counts as a failure here, since it will end.
        let takes_in = old.input.is_some() || sum(&per_loop.put) > 0;
        let gain = sum(&self.items) - sum(&old.items);
        if gain != 0 && takes_in {
            let spare = i128::from(capacity) - 1 - sum(&old.items) - sum(&per_loop.put);
            repeats = repeats.min(loops(spare, gain));
        }
        repeats
    }

    /// For a storage whose sides belong to different islands, both at the same
    /// clock: for how many ticks each can be run without looking at the other, in
    /// any order. Any shorter time is safe too. 0 means they have to be run together
    /// for now.
    ///
    /// `put` and `taken` are what will pass through the ports. `arrivals` are all the
    /// kinds that could be put in; it is not used if `put` is steady.
    ///
    /// After each of those ticks, if both sides had been run together, every kind
    /// held now would still be there, there would be room, and there would be no new
    /// kind, which would get a turn. Kinds that a filter holds back don't matter, nor
    /// does room if nothing arrives. So it can't become full or empty either, which
    /// would change `filled`.
    ///
    /// This is about the true counts. A side run ahead of the other sees `items`
    /// without the other's moves, so [`Side::In`] mustn't check for room, and the
    /// caller has to add enough to each count held that [`Side::Out`] never sees one
    /// run out, and take it off again when both sides are done.
    pub(crate) fn safe_ticks(
        &self,
        capacity: u64,
        put: &Flow,
        taken: &Flow,
        arrivals: &BTreeSet<ItemId>,
    ) -> Tick {
        let mut safe = Tick::MAX;
        if self.is_fill_due(capacity) {
            return 0;
        }

        // The item waiting in the input gets in as well as those put in later.
        let waiting = u64::from(self.input.is_some());
        if waiting > 0 || !put.is_none() {
            let Some(spare) = capacity.checked_sub(self.total() + waiting + 1) else {
                return 0;
            };
            safe = put.ticks_covered(spare, &Rate::total, taken.least(&Rate::total));
        }

        // While the output stays occupied, nothing looks at which kinds there are.
        if self.output.is_some() && taken.is_none() {
            return safe;
        }
        let matters = |kind: &ItemId| self.filter.is_none_or(|wanted| wanted == *kind);
        let is_new = |kind: &ItemId| matters(kind) && !self.items.contains_key(kind);
        if self.input.as_ref().is_some_and(is_new) {
            return 0;
        }
        let new_kind = match put.steady() {
            Some(rate) => rate.items.iter().any(|(kind, &n)| n > 0 && is_new(kind)),
            None => arrivals.iter().any(is_new),
        };
        if new_kind {
            // Put in by the first tick, it joins `items` in the second.
            safe = safe.min(1);
        }
        for (kind, &held) in self.items.iter().filter(|(kind, _)| matters(kind)) {
            // One more than is taken may leave `items`, to wait in the output.
            let refill = u64::from(self.output != Some(*kind));
            let count = |rate: &Rate| rate.items.get(kind).copied().unwrap_or(0);
            let Some(spare) = held.checked_sub(1 + refill) else {
                return 0;
            };
            safe = safe.min(taken.ticks_covered(spare, &count, put.least(&count)));
        }
        safe
    }
}

impl Object for Storage {
    fn ports(&self) -> (u8, u8) {
        PORTS
    }

    fn slots(&self) -> (&[Slot], &[Slot]) {
        (slice::from_ref(&self.input), slice::from_ref(&self.output))
    }

    fn slots_mut(&mut self) -> (&mut [Slot], &mut [Slot]) {
        (
            slice::from_mut(&mut self.input),
            slice::from_mut(&mut self.output),
        )
    }

    fn set_filter(&mut self, port: u8, filter: Option<ItemId>) -> bool {
        if port != 0 {
            return false;
        }
        self.filter = filter;
        // Put back a waiting item that the new filter forbids, or it could
        // block the output for good. This may exceed the capacity by one.
        if filter.is_some()
            && let Some(item) = self.output.take_if(|item| Some(*item) != filter)
        {
            *self.items.entry(item).or_default() += 1;
        }
        true
    }

    fn update(
        &mut self,
        _now: Tick,
        data: &GameData,
        side: Side,
        _linked: impl Fn(u8) -> bool,
        flow: &mut objects::Flow,
    ) -> bool {
        let capacity = data.storage_capacity();
        let changed = self.move_items(capacity, side);
        if side != Side::Both || !self.is_fill_due(capacity) {
            return changed;
        }
        self.filled = !self.filled;
        flow.filled = self.filled;
        true
    }

    fn contents(&self, _data: &GameData, mut add: impl FnMut(ItemId, u64)) {
        self.items
            .iter()
            .for_each(|(&item, &count)| add(item, count));
        for item in self.input.into_iter().chain(self.output) {
            add(item, 1);
        }
    }

    /// Leaves out the counts, which may rise or fall steadily.
    fn recurs(&self, _t: Tick, old: &Self, _s: Tick, side: Side) -> bool {
        let same_in = self.input == old.input;
        let same_out = (self.output, self.last) == (old.output, old.last);
        (self.filter, self.filled) == (old.filter, old.filled)
            && match side {
                Side::Both => same_in && same_out,
                Side::In => same_in,
                Side::Out => same_out,
            }
    }

    /// The port slots are as they were when the loop began, so over a loop
    /// `items` gains exactly what was put in and loses exactly what was taken.
    fn repeat(&mut self, _old: &Self, skip: &Skip) {
        if skip.side != Side::Out {
            for (&item, &count) in &skip.moves.put {
                *self.items.entry(item).or_default() += skip.times * count;
            }
        }
        if skip.side != Side::In {
            for (&item, &count) in &skip.moves.taken {
                let held = self.items.entry(item).or_default();
                *held = held
                    .checked_sub(skip.times * count)
                    .expect("no more is taken than is held");
            }
        }
        self.items.retain(|_, count| *count > 0);
    }

    /// With only the In side, not what is stored: that leaves from the other.
    fn kinds(&self, side: Side, _data: &GameData) -> BTreeSet<ItemId> {
        let mut kinds: BTreeSet<ItemId> = self.input.into_iter().collect();
        if side != Side::In {
            kinds.extend(self.items.keys().copied().chain(self.output));
        }
        kinds
    }

    fn may_leave(&self, _port: u8, item: ItemId, _linked: impl Fn(u8) -> bool) -> bool {
        self.filter.is_none_or(|f| f == item) || self.output == Some(item)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::jump::cycle::Limit;
    use crate::objects::testing::{A, B, C, data, tick, update};
    use crate::objects::{BuildingKind, Entity};
    use proptest::prelude::*;
    use proptest::sample::Index;
    use proptest::strategy::ValueTree;
    use proptest::test_runner::TestRunner;
    use std::sync::LazyLock;

    fn storage_of(items: &[(ItemId, u64)]) -> Storage {
        Storage {
            items: items.iter().copied().collect(),
            ..Storage::default()
        }
    }

    fn drain(storage: &mut Storage, count: usize) -> Vec<Slot> {
        let next = |_| {
            storage.move_items(100, Side::Both);
            storage.output.take()
        };
        (0..count).map(next).collect()
    }

    #[test]
    fn storage_gives_out_its_items_in_turn() {
        let mut storage = storage_of(&[(A, 3), (C, 2)]);
        assert_eq!(drain(&mut storage, 2), [Some(A), Some(C)]);
        // A new kind joins the rotation without restarting it.
        storage.items.insert(B, 1);
        assert_eq!(
            drain(&mut storage, 5),
            [Some(A), Some(B), Some(C), Some(A), None]
        );
        assert!(storage.items.is_empty());
    }

    #[test]
    fn filtered_storage_gives_out_one_item_but_accepts_any() {
        let data = data();
        let mut entity = Entity::Storage(storage_of(&[(A, 1), (B, 1)]));
        update(&mut entity, 0, &data);
        assert_eq!(entity.offers(0, 0, &data), Some(A));

        // The waiting A goes back instead of blocking the output.
        assert!(!entity.set_filter(1, Some(B)));
        assert!(entity.set_filter(0, Some(B)));
        assert_eq!(entity.contents(&data), [(A, 1), (B, 1)]);
        assert!(entity.accepts(0, C, 0, &data));
        let Entity::Storage(storage) = &mut entity else {
            panic!()
        };
        assert_eq!(drain(storage, 2), [Some(B), None]);

        assert!(entity.set_filter(0, None));
        update(&mut entity, 1, &data);
        assert_eq!(entity.offers(0, 1, &data), Some(A));
    }

    /// Both sides of a storage that always has room and never runs out of a
    /// kind can be run one after the other, in either order.
    #[test]
    fn storage_sides_can_run_at_different_times() {
        const TICKS: Tick = 50;
        let data = GameData::built_in();
        let start = Entity::Storage(storage_of(&[(A, 60), (B, 60), (C, 60)]));
        let run = |entity: &mut Entity, side: Side| {
            let mut out = Vec::new();
            for now in 0..TICKS {
                entity.update(now, &data, side, |_| true, &mut objects::Flow::default());
                if side != Side::In && now % 3 != 0 {
                    out.push(entity.take(0, now, &data));
                }
                let item = [A, B][now as usize % 2];
                if side != Side::Out && now % 5 != 0 && entity.accepts(0, item, now, &data) {
                    entity.put(0, item, now, &data);
                }
            }
            out
        };
        let mut both = start.clone();
        let out = run(&mut both, Side::Both);
        for order in [[Side::In, Side::Out], [Side::Out, Side::In]] {
            let mut split = start.clone();
            let outs = order.map(|side| run(&mut split, side)).concat();
            assert_eq!((&split, &outs), (&both, &out), "{order:?}");
        }

        // The input side doesn't look at the capacity: that may be out of date.
        let mut full = storage_of(&[(A, 3)]);
        full.input = Some(A);
        assert!(full.move_items(3, Side::In));
        assert_eq!((full.total(), full.input, full.output), (4, None, None));
    }

    #[test]
    fn storage_blocks_when_full() {
        let data = data();
        let mut storage = Entity::new(BuildingKind::Storage);
        let accepted = (0..20)
            .filter(|&now| tick(&mut storage, now, &data, &[Some(A)], &[]).0[0])
            .count();
        // Capacity 3, plus one in each port slot.
        assert_eq!(accepted, 5);
        let Entity::Storage(s) = &storage else {
            panic!()
        };
        assert_eq!(s.total(), 3);

        // Room made by the output reaches the input a tick later.
        assert_eq!(storage.take(0, 20, &data), Some(A));
        update(&mut storage, 21, &data);
        assert!(!storage.accepts(0, A, 21, &data));
        update(&mut storage, 22, &data);
        assert!(storage.accepts(0, A, 22, &data));
    }

    #[test]
    fn storage_holds_an_item_for_a_tick() {
        let data = data();
        let mut storage = Entity::new(BuildingKind::Storage);
        storage.put(0, A, 0, &data);
        update(&mut storage, 1, &data);
        assert_eq!(storage.offers(0, 1, &data), None);
        update(&mut storage, 2, &data);
        assert_eq!(storage.offers(0, 2, &data), Some(A));
    }

    fn item() -> impl Strategy<Value = ItemId> {
        (0..3u16).prop_map(ItemId)
    }

    fn flow(known: Option<&Rate>) -> Flow {
        let unknown = Flow::Unknown(Limit::PORT);
        known.map_or(unknown, |rate| Flow::Steady(rate.clone()))
    }

    fn add(sum: &mut BTreeMap<ItemId, u64>, item: Option<ItemId>) {
        if let Some(item) = item {
            *sum.entry(item).or_default() += 1;
        }
    }

    /// One side of a storage used in a repeating pattern, the other likewise.
    #[derive(Clone, Debug)]
    struct Split {
        storage: Storage,
        capacity: u64,
        put: Vec<Option<ItemId>>,
        take: Vec<bool>,
        put_known: bool,
        take_known: bool,
    }

    fn split() -> impl Strategy<Value = Split> {
        let held = prop_oneof![2 => Just(0u64), 1 => 1..4u64, 3 => 1..40u64, 3 => 40..200u64];
        // Mostly one kind, or a storage is hardly ever split.
        let fed = (item(), 0..4u8, any::<bool>()).prop_flat_map(|(main, chance, mixed)| {
            let item = item().prop_map(move |other| if mixed { other } else { main });
            prop::collection::vec(
                (0..4u8, item).prop_map(move |(roll, item)| (roll < chance).then_some(item)),
                1..30,
            )
        });
        let take = (0..5u8).prop_flat_map(|chance| {
            prop::collection::vec((0..4u8).prop_map(move |roll| roll < chance), 1..30)
        });
        (
            [held.clone(), held.clone(), held],
            (
                prop::option::weighted(0.3, item()),
                prop::option::of(item()),
            ),
            (
                prop::option::weighted(0.3, item()),
                prop::option::of(item()),
            ),
            prop_oneof![1..80u64, 80..1000u64],
            (fed, take),
            any::<(bool, bool)>(),
            prop::option::weighted(0.4, any::<Index>()),
        )
            .prop_map(
                |(
                    held,
                    (filter, input),
                    (output, last),
                    capacity,
                    (put, mut take),
                    known,
                    balance,
                )| {
                    // As much taken as put in, but at other times.
                    if let Some(offset) = balance {
                        take = put.iter().map(Option::is_some).collect();
                        take.rotate_left(offset.index(put.len()));
                    }
                    let output = output.map(|item| filter.unwrap_or(item));
                    let storage = Storage {
                        filter,
                        input,
                        items: [A, B, C]
                            .into_iter()
                            .zip(held)
                            .filter(|&(_, n)| n > 0)
                            .collect(),
                        output,
                        last: output.or(last),
                        filled: false,
                    };
                    let (put_known, take_known) = known;
                    Split {
                        storage,
                        capacity,
                        put,
                        take,
                        put_known,
                        take_known,
                    }
                },
            )
    }

    /// The worst timing for one kind in a storage that has little to spare: all
    /// takes of a period come first and all puts last, or the other way round.
    fn bursts() -> impl Strategy<Value = Split> {
        let pattern = || (1..20usize).prop_flat_map(|period| (0..=period, Just(period)));
        (
            (pattern(), pattern(), any::<bool>()),
            (1..40u64, 0..40u64, any::<bool>()),
            prop::option::of(Just(A)),
            prop::option::of(Just(A)),
        )
            .prop_map(
                |((put, take, balanced), (held, space, put_first), input, output)| {
                    let take = if balanced { put } else { take };
                    let burst = |(count, period), first| {
                        (0..period).map(move |i| {
                            if first {
                                i < count
                            } else {
                                i >= period - count
                            }
                        })
                    };
                    Split {
                        storage: Storage {
                            input,
                            items: counts(&[(A, held)]),
                            output,
                            last: output,
                            ..Storage::default()
                        },
                        capacity: held + space,
                        put: burst(put, put_first).map(|on| on.then_some(A)).collect(),
                        take: burst(take, !put_first).collect(),
                        put_known: true,
                        take_known: true,
                    }
                },
            )
    }

    impl Split {
        fn put_rate(&self) -> Rate {
            let mut items = BTreeMap::new();
            for &item in self.put.iter().flatten() {
                *items.entry(item).or_default() += 1;
            }
            let period = self.put.len() as Tick;
            Rate { period, items }
        }

        /// What is taken while no kind runs out: all kinds in turn. `None` if
        /// the output holds another kind first, which is not a steady flow.
        fn take_rate(&self) -> Option<Rate> {
            let period = self.take.len() as Tick;
            let per_kind = self.take.iter().filter(|&&take| take).count() as u64;
            if per_kind == 0 {
                return Some(Rate {
                    period,
                    items: BTreeMap::new(),
                });
            }
            let storage = &self.storage;
            let kinds = match storage.filter {
                Some(item) => vec![item],
                None => storage.items.keys().copied().collect(),
            };
            let steady = !kinds.is_empty()
                && kinds.iter().all(|kind| storage.items.contains_key(kind))
                && storage.output.is_none_or(|item| kinds.contains(&item));
            steady.then(|| Rate {
                period: period * kinds.len() as Tick,
                items: kinds.into_iter().map(|kind| (kind, per_kind)).collect(),
            })
        }

        fn safe_ticks(&self) -> Tick {
            let put = self.put_rate();
            let arrivals = put.items.keys().copied().collect();
            let taken = self.take_rate().filter(|_| self.take_known);
            let put = self.put_known.then_some(&put);
            self.storage
                .safe_ticks(self.capacity, &flow(put), &flow(taken.as_ref()), &arrivals)
        }

        /// One tick of `side`. Returns whether an item could be put in, and the
        /// one taken. To let the capacity vary, the input of a full storage is
        /// hidden from [`Entity::update`], whose own capacity is never reached.
        fn tick(&self, storage: &mut Storage, now: Tick, side: Side) -> (bool, Option<ItemId>) {
            let has_room = side != Side::Both || storage.total() < self.capacity;
            let blocked = if has_room { None } else { storage.input.take() };
            let mut entity = Entity::Storage(std::mem::take(storage));
            entity.update(now, &ROOMY, side, |_| true, &mut objects::Flow::default());
            let Entity::Storage(updated) = entity else {
                unreachable!()
            };
            *storage = updated;
            storage.input = storage.input.or(blocked);

            let (mut free, mut taken) = (true, None);
            if side != Side::Out
                && let Some(item) = self.put[now as usize % self.put.len()]
            {
                free = storage.input.is_none();
                storage.input = storage.input.or(Some(item));
            }
            if side != Side::In && self.take[now as usize % self.take.len()] {
                taken = storage.output.take();
            }
            (free, taken)
        }

        /// Every state of one side alone, and the (port, item) events.
        fn run(
            &self,
            mut storage: Storage,
            ticks: Tick,
            side: Side,
        ) -> (Vec<Storage>, Vec<(bool, Option<ItemId>)>) {
            let mut states = vec![storage.clone()];
            let events = (0..ticks).map(|now| {
                let event = self.tick(&mut storage, now, side);
                states.push(storage.clone());
                event
            });
            let events = events.collect();
            (states, events)
        }
    }

    static ROOMY: LazyLock<GameData> = LazyLock::new(|| {
        GameData::from_ron(
            r#"(items: ["a", "b", "c"], recipes: [], belt_tiers: [],
                belt_item_spacing_mm: 10, storage_capacity: 1000000)"#,
        )
        .unwrap()
    });

    /// Added to the counts of a storage while its sides run apart.
    const LOAN: u64 = 1 << 40;

    /// Runs both sides for `ticks` in each order and compares with running
    /// them together. Then skips loops of each side alone.
    fn check_split(split: &Split, ticks: Tick) -> Result<(), TestCaseError> {
        let start = || split.storage.clone();
        let (both, events) = split.run(start(), ticks, Side::Both);
        for kind in start().items.keys() {
            let matters = start().filter.is_none_or(|filter| filter == *kind);
            let always = both.iter().all(|storage| storage.items.contains_key(kind));
            prop_assert!(always || !matters, "{:?} ran out", kind);
        }
        for order in [[Side::In, Side::Out], [Side::Out, Side::In]] {
            let mut storage = start();
            storage.items.values_mut().for_each(|count| *count += LOAN);
            for side in order {
                let (states, alone) = split.run(storage, ticks, side);
                for (alone, both) in alone.iter().zip(&events) {
                    match side {
                        Side::In => prop_assert_eq!(alone.0, both.0),
                        _ => prop_assert_eq!(alone.1, both.1),
                    }
                }
                check_side_loops(split, &states, side)?;
                storage = states.into_iter().next_back().unwrap();
            }
            for kind in start().items.keys() {
                *storage.items.get_mut(kind).unwrap() -= LOAN;
            }
            prop_assert_eq!(&storage, both.last().unwrap(), "{:?}", order);
        }
        Ok(())
    }

    fn check_side_loops(
        split: &Split,
        states: &[Storage],
        side: Side,
    ) -> Result<(), TestCaseError> {
        let rate = match side {
            Side::In => Some(split.put_rate()),
            _ => split.take_rate(),
        };
        let Some(Rate { period, items }) = rate else {
            return Ok(());
        };
        let per_loop = Moves {
            put: items.clone(),
            taken: items,
        };
        let at = |clock| states.get(clock as usize).cloned().map(Entity::Storage);
        let (s, t) = (period, 2 * period);
        let (Some(old), Some(new)) = (at(s), at(t)) else {
            return Ok(());
        };
        prop_assert!(new.recurs(t, &old, s, side));
        for times in 0.. {
            let Some(ticked) = at(t + times * period) else {
                break;
            };
            let mut skipped = new.clone();
            let moves = &per_loop;
            skipped.repeat(
                &old,
                &Skip {
                    s,
                    t,
                    times,
                    moves,
                    side,
                },
            );
            prop_assert_eq!(skipped, ticked, "{:?} {} times", side, times);
        }
        Ok(())
    }

    /// Loops of a storage with both sides run together, whose counts the splits
    /// vary much more than whole factories do. Returns how many could be skipped
    /// only so many times, and how many not at all.
    fn check_storage_loops(split: &Split) -> Result<(u32, u32), TestCaseError> {
        const END: Tick = 400;
        let (states, events) = split.run(split.storage.clone(), END, Side::Both);
        let pattern = (split.put.len() * split.take.len()) as Tick;
        let (mut limited, mut refused) = (0, 0);
        for s in (0..END).step_by(7) {
            for t in (s + pattern..=END).step_by(pattern as usize).take(3) {
                let at = |clock: Tick| &states[clock as usize];
                let entity = |clock| Entity::Storage(at(clock).clone());
                if !entity(t).recurs(t, &entity(s), s, Side::Both) {
                    continue;
                }
                let mut per_loop = Moves::default();
                let ticks = (s as usize..).zip(&events[s as usize..t as usize]);
                for (now, &(free, taken)) in ticks {
                    let put = split.put[now % split.put.len()].filter(|_| free);
                    add(&mut per_loop.put, put);
                    add(&mut per_loop.taken, taken);
                }
                let repeats = at(t).max_repeats(at(s), &per_loop, split.capacity);
                let period = t - s;
                let fitting = (END - t) / period;
                limited += u32::from((1..fitting).contains(&repeats));
                refused += u32::from(repeats == 0);
                for times in 0..=repeats.min(fitting) {
                    let mut skipped = entity(t);
                    let (moves, side) = (&per_loop, Side::Both);
                    skipped.repeat(
                        &entity(s),
                        &Skip {
                            s,
                            t,
                            times,
                            moves,
                            side,
                        },
                    );
                    prop_assert_eq!(
                        skipped,
                        entity(t + times * period),
                        "{} to {}, {} times",
                        s,
                        t,
                        times
                    );
                }
            }
        }
        Ok((limited, refused))
    }

    fn counts(items: &[(ItemId, u64)]) -> BTreeMap<ItemId, u64> {
        items.iter().copied().collect()
    }

    const CAPACITY: u64 = 12;

    #[test]
    fn repeats_end_before_a_storage_fills_or_runs_out() {
        let repeats = |storage: &Storage, old, new, put, taken| {
            let holding = |items| Storage {
                items: counts(items),
                ..storage.clone()
            };
            let per_loop = Moves {
                put: counts(put),
                taken: counts(taken),
            };
            holding(new).max_repeats(&holding(old), &per_loop, CAPACITY)
        };
        let empty = Storage::default();
        let blocked = Storage {
            input: Some(A),
            ..empty.clone()
        };
        let sink = Storage {
            output: Some(B),
            ..empty.clone()
        };
        let filtered = Storage {
            filter: Some(B),
            ..empty.clone()
        };

        // Nothing changes, full or empty.
        assert_eq!(
            repeats(&blocked, &[(A, 12)], &[(A, 12)], &[], &[]),
            u64::MAX
        );
        assert_eq!(
            repeats(&empty, &[(A, 1)], &[(A, 1)], &[(A, 5)], &[(A, 5)]),
            u64::MAX
        );
        // Loops starting at 10, 8, 6 and 4 can't run out; one starting at 2 can.
        assert_eq!(repeats(&empty, &[(A, 10)], &[(A, 8)], &[], &[(A, 2)]), 3);
        // Loops starting at 0 to 10 never see a full storage.
        assert_eq!(repeats(&sink, &[], &[(A, 1)], &[(A, 1)], &[]), 10);
        // The first item has only just got in, and will leave.
        assert_eq!(repeats(&empty, &[], &[(A, 1)], &[(A, 1)], &[]), 0);
        // Not if the filter holds it back.
        assert_eq!(repeats(&filtered, &[], &[(A, 1)], &[(A, 1)], &[]), 10);
        // Room has only just been made for the waiting item.
        assert_eq!(repeats(&blocked, &[(A, 12)], &[(A, 11)], &[], &[(A, 1)]), 0);
        // Over capacity, as a changed filter may leave it: no room for a while.
        assert_eq!(repeats(&blocked, &[(A, 20)], &[(A, 19)], &[], &[(A, 1)]), 0);
        // One kind replaces another: the total, and so the room, stays the same.
        let (old, new) = ([(A, 9), (B, 3)], [(A, 8), (B, 4)]);
        assert_eq!(repeats(&empty, &old, &new, &[(B, 2)], &[(A, 1), (B, 1)]), 7);
    }

    #[test]
    fn safe_time_grows_with_stock_and_space() {
        let storage = |count| Storage {
            items: counts(&[(A, count)]),
            output: Some(A),
            last: Some(A),
            // A full one that hasn't given notice yet has to do so first.
            filled: count >= 1000,
            ..Storage::default()
        };
        let rate = |item| Rate {
            period: 360,
            items: counts(&[(item, 2)]),
        };
        let nothing = Rate {
            period: 1,
            items: BTreeMap::new(),
        };
        let kinds = |items: &[ItemId]| items.iter().copied().collect();
        let safe = |count, put: Option<&Rate>, taken: Option<&Rate>| {
            storage(count).safe_ticks(1000, &flow(put), &flow(taken), &kinds(&[A]))
        };
        let a = rate(A);
        assert_eq!(safe(501, None, None), 498);
        // At most 8 at once and then 2 per 60 ticks.
        let limit = Flow::Unknown(Limit {
            burst: 8,
            count: 2,
            period: 60,
        });
        let limited = storage(507).safe_ticks(10_000, &limit, &limit, &kinds(&[A]));
        assert_eq!(limited, 249 * 60);
        // Balanced, so for ever, unless it is so near a limit that the items
        // put in could come too late or those taken leave too late.
        assert_eq!(safe(501, Some(&a), Some(&a)), Tick::MAX);
        assert_eq!(safe(6, Some(&a), Some(&a)), Tick::MAX);
        assert_eq!(safe(5, Some(&a), Some(&a)), 2 * 360);
        assert_eq!(safe(998, Some(&a), Some(&a)), 1);
        assert_eq!(safe(999, Some(&a), Some(&a)), 0);
        assert_eq!(safe(1, Some(&a), Some(&a)), 0);
        // Losing one per 360 ticks, with 101 and a bit to spare.
        let slow = Rate {
            period: 360,
            items: counts(&[(A, 1)]),
        };
        assert_eq!(safe(106, Some(&slow), Some(&a)), 36365);
        // Nothing comes in, then nothing leaves either.
        assert_eq!(safe(1000, Some(&nothing), Some(&a)), 499 * 360 + 1);
        assert_eq!(safe(1, Some(&nothing), Some(&nothing)), Tick::MAX);
        // Too big to multiply.
        let huge = Rate {
            period: 1 << 63,
            items: counts(&[(A, 1 << 62)]),
        };
        assert_eq!(safe(501, Some(&huge), Some(&huge)), 498);

        // Another kind would get a turn, unless the filter or a stuck output
        // prevents it.
        let b = rate(B);
        assert_eq!(safe(501, Some(&b), Some(&a)), 1);
        assert_eq!(safe(501, Some(&b), Some(&nothing)), 249 * 360);
        assert_eq!(
            storage(501).safe_ticks(1000, &flow(None), &flow(None), &kinds(&[B])),
            1
        );
        let filtered = Storage {
            filter: Some(A),
            ..storage(501)
        };
        assert_eq!(
            filtered.safe_ticks(1000, &flow(None), &flow(None), &kinds(&[B])),
            498
        );
        let waiting = Storage {
            input: Some(B),
            ..storage(501)
        };
        assert_eq!(
            waiting.safe_ticks(1000, &flow(None), &flow(None), &kinds(&[A])),
            0
        );
    }

    proptest! {
        #![proptest_config(ProptestConfig::with_cases(3000))]

        #[test]
        fn skipping_storage_loops_matches_ticking(split in split()) {
            check_storage_loops(&split)?;
        }

        #[test]
        fn safe_time_allows_for_bursts(split in bursts()) {
            check_split(&split, split.safe_ticks().min(1000))?;
        }

        #[test]
        fn sides_can_run_apart_for_the_safe_time(split in split(), part in any::<Index>()) {
            let ticks = split.safe_ticks().min(1000);
            check_split(&split, ticks)?;
            check_split(&split, part.index(ticks as usize + 1) as Tick)?;
        }
    }

    /// The properties above mean little if there are hardly any loops to skip
    /// or the safe time is mostly 0.
    #[test]
    fn generated_cases_are_not_trivial() {
        const SAMPLES: u32 = 200;
        let mut runner = TestRunner::deterministic();
        let (mut some, mut long, mut counted) = (0, 0, 0);
        for _ in 0..SAMPLES {
            let split = split().new_tree(&mut runner).unwrap().current();
            counted += u32::from(check_storage_loops(&split).unwrap().0 > 0);
            let safe = split.safe_ticks();
            some += u32::from(safe > 0);
            long += u32::from(safe > 30);
        }
        let summary = format!(
            "of {SAMPLES}: {counted} repeated only so many times, \
             {some} could be split, {long} for long"
        );
        println!("{summary}");
        assert!(
            some > SAMPLES / 4 && long > SAMPLES / 10 && counted > SAMPLES / 20,
            "{summary}"
        );
    }
}
