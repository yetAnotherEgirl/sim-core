//! Belts: queues of items moving at a fixed speed.
//!
//! Distance is measured in ticks of travel. Items are at least `S` apart (the
//! tier's ticks per item) and the belt is `T` long, so an item that meets
//! nothing is at `now - entry` until it stops at `T`. One that catches up with
//! the item ahead stays exactly `S` behind it. When the front item leaves, it
//! carries on at belt speed as far as the queue is concerned, so the queue
//! follows at belt speed instead of jumping forward.
//!
//! Applying "move one tick, but stay `S` behind the item ahead" every tick
//! gives the same result as one formula over the entry ticks and the last exit
//! tick. So those are all a belt stores: it doesn't change while nothing enters
//! or leaves, and its state at any tick can be read without visiting the ticks
//! before it.

use crate::data::{BeltTierId, GameData, ItemId};
use crate::jump::cycle::{Bound, Limit, Skip};
use crate::maths_types::fx::Mm;
use crate::maths_types::time::Tick;
use crate::objects::{Object, Side, Timers};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Belt {
    tier: BeltTierId,
    length: Mm,
    /// `S`: ticks to move one item spacing.
    spacing: Tick,
    /// `T`: ticks to move the whole length. At least `S`.
    travel: Tick,
    capacity: u32,
    /// Items and the ticks they entered, front first.
    items: VecDeque<(ItemId, Tick)>,
    last_exit: Option<Tick>,
}

impl Belt {
    /// `None` if the tier doesn't exist or the length can't hold an item or is absurdly long.
    pub fn new(tier: BeltTierId, length: Mm, data: &GameData) -> Option<Self> {
        let spacing = data.belt_tier(tier)?.ticks_per_item;
        let spacing_mm = data.belt_item_spacing_mm();
        if length.0 < spacing_mm {
            return None;
        }
        // Rounded up, so a belt is never faster than its tier.
        let travel = (i128::from(length.0) * i128::from(spacing))
            .checked_add(i128::from(spacing_mm) - 1)?
            / i128::from(spacing_mm);
        let travel = Tick::try_from(travel).ok()?;
        Some(Self {
            tier,
            length,
            spacing,
            travel,
            capacity: u32::try_from(travel / spacing + 1).ok()?,
            items: VecDeque::new(),
            last_exit: None,
        })
    }

    pub fn tier(&self) -> BeltTierId {
        self.tier
    }

    pub fn length(&self) -> Mm {
        self.length
    }

    pub fn travel_ticks(&self) -> Tick {
        self.travel
    }

    /// Ticks between items on a full belt, and the least between any two.
    pub fn spacing(&self) -> Tick {
        self.spacing
    }

    /// The most items that fit, which is how many a blocked belt holds.
    ///
    /// This is one per whole spacing plus one, because there can be an item at
    /// both ends. A moving belt needs that last place: without it, a belt with
    /// a free end would fill up before its first item arrived, and carry less
    /// than its tier's throughput.
    pub fn capacity(&self) -> u32 {
        self.capacity
    }

    pub fn len(&self) -> usize {
        self.items.len()
    }

    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }

    /// Item ids, front first.
    pub fn items(&self) -> impl Iterator<Item = ItemId> + '_ {
        self.items.iter().map(|&(item, _)| item)
    }

    /// The first tick at which an item may enter if nothing leaves before
    /// then: when the last item is `S` clear of the start. `None` if the belt
    /// is full, so only an exit can make room.
    pub fn next_push(&self) -> Option<Tick> {
        let len = self.items.len() as u64;
        if len >= u64::from(self.capacity) {
            return None;
        }
        // An empty belt's last entry was at least `T` ago, so it can't matter.
        let after_entry = self
            .items
            .back()
            .map_or(0, |&(_, entry)| entry.saturating_add(self.spacing));
        // A compressed queue has to move up before there is room behind it.
        let move_up = ((len + 1) * self.spacing).saturating_sub(self.travel);
        let after_exit = self.last_exit.map_or(0, |t| t.saturating_add(move_up));
        Some(after_entry.max(after_exit))
    }

    /// The first tick at which the current front item may leave.
    pub fn next_ready(&self) -> Option<Tick> {
        let &(_, entry) = self.items.front()?;
        let arrival = entry.saturating_add(self.travel);
        let after_exit = self.last_exit.map_or(0, |t| t.saturating_add(self.spacing));
        Some(arrival.max(after_exit))
    }

    pub fn can_push(&self, now: Tick) -> bool {
        self.next_push().is_some_and(|t| now >= t)
    }

    /// Panics if [`can_push`](Self::can_push) is false: the item would be lost
    /// or overlap another.
    pub fn push(&mut self, item: ItemId, now: Tick) {
        assert!(self.can_push(now), "no room on the belt at tick {now}");
        self.items.push_back((item, now));
    }

    /// The front item, if it has reached the end and may leave at `now`.
    pub fn ready(&self, now: Tick) -> Option<ItemId> {
        let &(item, _) = self.items.front()?;
        self.next_ready().filter(|&t| now >= t).map(|_| item)
    }

    pub fn pop(&mut self, now: Tick) -> Option<ItemId> {
        let item = self.ready(now)?;
        self.items.pop_front();
        self.last_exit = Some(now);
        Some(item)
    }

    /// Each item and how far it has moved, in ticks of travel out of
    /// [`travel_ticks`](Self::travel_ticks), front first. Exact for any `now`
    /// from the last push or pop until the next one.
    pub fn positions(&self, now: Tick) -> impl Iterator<Item = (ItemId, Tick)> + '_ {
        let behind_last_exit = self.last_exit.map_or(self.travel, |t| {
            (self.travel - self.spacing).saturating_add(now.saturating_sub(t))
        });
        let mut limit = self.travel.min(behind_last_exit);
        self.items.iter().map(move |&(item, entry)| {
            let position = now.saturating_sub(entry).min(limit);
            limit = position.saturating_sub(self.spacing);
            (item, position)
        })
    }
}

impl Object for Belt {
    fn ports(&self) -> (u8, u8) {
        (1, 1)
    }

    fn timers(&self) -> Timers {
        [self.next_ready(), self.next_push()]
    }

    fn offers(&self, port: u8, now: Tick, _data: &GameData) -> Option<ItemId> {
        self.ready(now).filter(|_| port == 0)
    }

    fn accepts(&self, port: u8, _item: ItemId, now: Tick, _data: &GameData) -> bool {
        port == 0 && self.can_push(now)
    }

    fn take(&mut self, port: u8, now: Tick, _data: &GameData) -> Option<ItemId> {
        if port == 0 { self.pop(now) } else { None }
    }

    fn put(&mut self, _port: u8, item: ItemId, now: Tick, _data: &GameData) {
        self.push(item, now);
    }

    fn contents(&self, _data: &GameData, mut add: impl FnMut(ItemId, u64)) {
        self.items().for_each(|item| add(item, 1));
    }

    /// Ages are compared only up to where they stop mattering. Every use of an
    /// entry is `now >= entry + S` or `now >= entry + T`, or a position that is
    /// at most `T`, and `S <= T`. Every use of the last exit is
    /// `now >= exit + move_up` with `move_up <= S`, as at most `T / S` items are
    /// on a belt that isn't full, `now >= exit + S`, or a position, which it
    /// stops limiting after `S`. So beyond `T` and `S` all ages, and no exit at
    /// all, are alike, and stay alike as both clocks advance.
    fn recurs(&self, t: Tick, old: &Self, s: Tick, _side: Side) -> bool {
        let exit_age = |belt: &Self, clock: Tick| {
            belt.last_exit.map_or(belt.spacing, |exit| {
                clock.saturating_sub(exit).min(belt.spacing)
            })
        };
        (self.tier, self.length, self.len()) == (old.tier, old.length, old.len())
            && exit_age(self, t) == exit_age(old, s)
            && self.items.iter().zip(&old.items).all(|(new, old)| {
                let age = |entry, clock: Tick| clock.saturating_sub(entry).min(self.travel);
                new.0 == old.0 && age(new.1, t) == age(old.1, s)
            })
    }

    /// As the length is back where it was, as many items left as entered. With
    /// `q` of those still on the belt, each loop puts the last `q` at the back
    /// again, `t - s` later. (If more entered than fit, `q` is the whole belt
    /// and the rest never show.) So count from the back: the nth item entered
    /// `n / q` loops before the last one, or is an old one that moved up.
    fn repeat(&mut self, _old: &Self, skip: &Skip) {
        let &Skip { s, t, times, .. } = skip;
        let period = t - s;
        let entered = self.items.iter().rev().take_while(|&&(_, at)| at >= s);
        let q = entered.count();
        if q > 0 {
            let from_back = |n: usize| self.items[self.items.len() - 1 - n];
            let repeated = (0..self.items.len()).rev().map(|n| {
                let loops_ago = (n / q) as u64;
                if loops_ago < times {
                    let (item, entry) = from_back(n % q);
                    (item, entry + (times - loops_ago) * period)
                } else {
                    from_back(n - times as usize * q) // `times <= n / q`
                }
            });
            self.items = repeated.collect();
        }
        if let Some(exit) = self.last_exit.as_mut().filter(|exit| **exit >= s) {
            *exit += skip.ticks();
        }
    }

    fn flow_bound(&self, _port: u8, _is_output: bool, _data: &GameData) -> Bound {
        Bound::Limit(Limit {
            period: self.spacing,
            ..Limit::PORT
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::jump::cycle::Moves;
    use proptest::prelude::*;

    /// Items are 10 mm apart, and tier N has the Nth of these spacings in ticks.
    const SPACINGS: [Tick; 5] = [1, 2, 3, 5, 60];

    fn data() -> GameData {
        let tiers: String = SPACINGS
            .iter()
            .map(|s| format!("(name: \"{s}\", items_per_minute: {}),", 3600 / s))
            .collect();
        GameData::from_ron(&format!(
            "(items: [], recipes: [], belt_tiers: [{tiers}], \
             belt_item_spacing_mm: 10, storage_capacity: 1)"
        ))
        .unwrap()
    }

    fn belt(spacing: Tick, length: i64) -> Belt {
        let tier = SPACINGS.iter().position(|&s| s == spacing).unwrap();
        Belt::new(BeltTierId(tier as u16), Mm(length), &data()).unwrap()
    }

    fn places(belt: &Belt, now: Tick) -> Vec<Tick> {
        belt.positions(now).map(|(_, x)| x).collect()
    }

    /// One tick as the world does it: both ends are decided, then applied.
    /// Returns whether an item entered and whether one left.
    fn step(belt: &mut Belt, now: Tick, end_free: bool) -> (bool, bool) {
        let push = belt.can_push(now);
        let pop = end_free && belt.ready(now).is_some();
        if pop {
            belt.pop(now).unwrap();
        }
        if push {
            belt.push(ItemId(0), now);
        }
        (push, pop)
    }

    /// One tick in which an item is pushed, and one popped, if wanted and possible.
    fn step_if(
        belt: &mut Belt,
        now: Tick,
        push: Option<ItemId>,
        pop: bool,
    ) -> (bool, Option<ItemId>) {
        let push = push.filter(|_| belt.can_push(now));
        let popped = if pop { belt.pop(now) } else { None };
        if let Some(item) = push {
            belt.push(item, now);
        }
        (push.is_some(), popped)
    }

    #[test]
    fn one_item_takes_the_travel_time() {
        let mut belt = belt(5, 40);
        assert_eq!(belt.next_ready(), None);
        belt.push(ItemId(7), 100);
        assert_eq!(belt.next_ready(), Some(120));
        assert_eq!(places(&belt, 100), [0]);
        assert_eq!(places(&belt, 101), [1]);
        assert_eq!(belt.pop(119), None);
        assert_eq!(places(&belt, 500), [20]);
        assert_eq!(belt.pop(120), Some(ItemId(7)));
        assert!(belt.is_empty());
    }

    #[test]
    fn free_end_gives_exactly_the_tier_throughput() {
        for spacing in SPACINGS {
            // Whole and fractional numbers of spacings.
            for length in [10, 11, 19, 20, 40, 47] {
                let mut belt = belt(spacing, length);
                let travel = belt.travel_ticks();
                for now in 0..travel + 20 * spacing {
                    let (pushed, popped) = step(&mut belt, now, true);
                    let on_beat = now.is_multiple_of(spacing);
                    let arrived = now >= travel && (now - travel).is_multiple_of(spacing);
                    assert_eq!((pushed, popped), (on_beat, arrived), "{length} mm at {now}");
                }
            }
        }
    }

    #[test]
    fn blocked_belt_compresses_then_moves_up_at_belt_speed() {
        let mut belt = belt(5, 42); // T = 21
        for now in 0..100 {
            step(&mut belt, now, false);
        }
        assert_eq!(belt.len(), 5);
        assert_eq!(belt.capacity(), 5);
        assert_eq!(belt.next_push(), None);
        assert_eq!(places(&belt, 100), [21, 16, 11, 6, 1]);

        belt.pop(100).unwrap();
        assert_eq!(places(&belt, 100), [16, 11, 6, 1]);
        assert_eq!(places(&belt, 103), [19, 14, 9, 4]);
        assert_eq!(places(&belt, 200), [21, 16, 11, 6]);
        assert_eq!(belt.next_ready(), Some(105));
        // The last item was 1 past the start, so it only has 4 to go.
        assert_eq!(belt.next_push(), Some(104));
        belt.push(ItemId(0), 104);
        assert_eq!(places(&belt, 104), [20, 15, 10, 5, 0]);
        assert_eq!(belt.pop(104), None);
        assert!(belt.pop(105).is_some());
    }

    #[test]
    fn lengths_round_towards_slower() {
        for (spacing, length, travel, capacity) in [
            (5, 10, 5, 2),
            (5, 11, 6, 2),
            (5, 19, 10, 3),
            (5, 20, 10, 3),
            (3, 25, 8, 3),
        ] {
            let belt = belt(spacing, length);
            assert_eq!(
                (belt.travel_ticks(), belt.capacity()),
                (travel, capacity),
                "{length} mm"
            );
        }
    }

    #[test]
    fn invalid_belts_are_rejected() {
        let data = data();
        for length in [i64::MIN, -10, 0, 9, i64::MAX, 10 * i64::from(u32::MAX)] {
            assert_eq!(
                Belt::new(BeltTierId(0), Mm(length), &data),
                None,
                "{length} mm"
            );
        }
        assert_eq!(Belt::new(BeltTierId(99), Mm(100), &data), None);
        assert!(Belt::new(BeltTierId(0), Mm(10 * i64::from(u32::MAX) - 10), &data).is_some());
    }

    #[test]
    #[should_panic(expected = "no room")]
    fn pushing_without_room_panics() {
        let mut belt = belt(5, 40);
        belt.push(ItemId(0), 0);
        belt.push(ItemId(0), 4);
    }

    /// Moves every item one tick at a time, knowing only that items stay `S`
    /// apart and stop at `T`.
    struct Naive {
        spacing: Tick,
        travel: Tick,
        /// Front first.
        items: VecDeque<(ItemId, Tick)>,
        /// The last item to leave, still moving away past the end.
        departed: Option<Tick>,
    }

    impl Naive {
        fn advance(&mut self) {
            self.departed = self.departed.map(|x| x + 1);
            let mut ahead = self.departed;
            for (_, x) in &mut self.items {
                let room = ahead.map_or(self.travel, |a| (a - self.spacing).min(self.travel));
                *x = (*x + 1).min(room);
                ahead = Some(*x);
            }
        }

        fn can_push(&self) -> bool {
            self.items.back().is_none_or(|&(_, x)| x >= self.spacing)
        }

        fn ready(&self) -> Option<ItemId> {
            self.items
                .front()
                .filter(|&&(_, x)| x == self.travel)
                .map(|&(item, _)| item)
        }

        fn pop(&mut self) {
            self.departed = self.items.pop_front().map(|(_, x)| x);
        }
    }

    proptest! {
        #![proptest_config(ProptestConfig::with_cases(1000))]

        /// Each phase is a run of ticks with a chance in 4 of trying each end,
        /// so belts run free, starve, block and drain.
        #[test]
        fn matches_moving_items_one_tick_at_a_time(
            spacing in prop::sample::select(&SPACINGS[..4]),
            length in 10i64..80,
            start in 0u64..10,
            phases in prop::collection::vec(
                (0u8..=4, 0u8..=4, prop::collection::vec((0u8..4, 0u8..4, any::<bool>()), 1..60)),
                1..8,
            ),
        ) {
            let mut belt = belt(spacing, length);
            let mut naive = Naive {
                spacing,
                travel: belt.travel_ticks(),
                items: VecDeque::new(),
                departed: None,
            };
            let mut now = start;
            let mut next_item = 0;
            for (push_chance, pop_chance, ticks) in phases {
                for (push_roll, pop_roll, push_first) in ticks {
                    prop_assert_eq!(belt.can_push(now), naive.can_push(), "can_push at {}", now);
                    prop_assert_eq!(belt.ready(now), naive.ready(), "ready at {}", now);
                    prop_assert!(belt.positions(now).eq(naive.items.iter().copied()));
                    prop_assert!(belt.len() <= belt.capacity() as usize);

                    let push = push_roll < push_chance && naive.can_push();
                    let pop = pop_roll < pop_chance && naive.ready().is_some();
                    let item = ItemId(next_item);
                    if push && push_first {
                        belt.push(item, now);
                    }
                    if pop {
                        prop_assert_eq!(belt.pop(now), naive.ready());
                        naive.pop();
                    }
                    if push {
                        if !push_first {
                            belt.push(item, now);
                        }
                        naive.items.push_back((item, 0));
                        next_item += 1;
                    }
                    prop_assert!(belt.positions(now).eq(naive.items.iter().copied()));

                    naive.advance();
                    now += 1;
                }
            }
        }

        /// Belts that differ only in ages past the limits, and in what time it
        /// is, can't be told apart by any later use of them.
        #[test]
        fn ages_past_the_limits_do_not_matter(
            spacing in prop::sample::select(&SPACINGS[..4]),
            length in 10i64..80,
            before in prop::collection::vec((0u8..3, 0u8..3), 0..80),
            after in prop::collection::vec(any::<(bool, bool)>(), 1..80),
            (wait, shift) in (0u64..30, 0u64..1000),
            older in prop::collection::vec(0u64..9, 80),
            forget_exit in any::<bool>(),
        ) {
            let mut a = belt(spacing, length);
            let s = 1000 + before.len() as Tick + wait;
            for (now, (push, pop)) in (1000..).zip(before) {
                step_if(&mut a, now, (push > 0).then_some(ItemId(push.into())), pop > 1);
            }
            let mut b = a.clone();
            for ((_, entry), older) in b.items.iter_mut().zip(&older) {
                let past_limit = s - *entry >= a.travel;
                *entry = *entry + shift - if past_limit { *older } else { 0 };
            }
            b.last_exit = match a.last_exit {
                Some(exit) if s - exit >= a.spacing => (!forget_exit).then(|| exit + shift - older[0]),
                exit => exit.map(|exit| exit + shift),
            };
            for (d, (push, pop)) in (0..).zip(after) {
                let (now_a, now_b) = (s + d, s + shift + d);
                prop_assert!(b.recurs(now_b, &a, now_a, Side::Both));
                prop_assert!(a.positions(now_a).eq(b.positions(now_b)));
                let push = push.then_some(ItemId(0));
                let moved = step_if(&mut a, now_a, push, pop);
                prop_assert_eq!(moved, step_if(&mut b, now_b, push, pop));
            }
        }

        /// No pair of clocks is called alike if any later use could tell. It
        /// takes using both ends as soon as possible, after any wait, to find out.
        #[test]
        fn clocks_called_alike_are_alike(
            spacing in prop::sample::select(&SPACINGS[..4]),
            length in 10i64..40,
            uses in prop::collection::vec((0u8..3, 0u8..3), 1..80),
        ) {
            let mut belt = belt(spacing, length);
            let mut history = Vec::new();
            for (now, (push, pop)) in (0..).zip(uses) {
                history.push((now, belt.clone()));
                step_if(&mut belt, now, (push > 0).then_some(ItemId(0)), pop > 1);
            }
            for (i, (t, new)) in history.iter().enumerate() {
                for (s, old) in history[..i].iter().filter(|(s, old)| new.recurs(*t, old, *s, Side::Both)) {
                    for wait in 0..=spacing {
                        let (mut old, mut new) = (old.clone(), new.clone());
                        for d in 0..2 * belt.travel {
                            prop_assert!(old.positions(s + d).eq(new.positions(t + d)), "{} and {}", s, t);
                            let push = (d >= wait).then_some(ItemId(0));
                            let moved = step_if(&mut old, s + d, push, true);
                            prop_assert_eq!(moved, step_if(&mut new, t + d, push, true), "{} and {}", s, t);
                        }
                    }
                }
            }
        }

        /// Both ends are used in a repeating pattern, so every case falls into a
        /// loop, which may take the pattern several times.
        #[test]
        fn repeating_matches_ticking(
            spacing in prop::sample::select(&SPACINGS[..4]),
            length in 10i64..80,
            pattern in prop::collection::vec((0u8..4, 0u8..4), 1..20),
        ) {
            const END: Tick = 1500;
            let mut belt = belt(spacing, length);
            let mut history = Vec::new();
            for (now, &(push, pop)) in (0..=END).zip(pattern.iter().cycle()) {
                history.push(belt.clone());
                step_if(&mut belt, now, (push > 1).then_some(ItemId(push.into())), pop > 1);
            }
            let at = |clock: Tick| &history[clock as usize];
            let mut found = 0;
            for t in [250 as Tick, 400, 700] {
                let starts = (1..).map_while(|n| t.checked_sub(n * pattern.len() as Tick));
                for s in starts.filter(|&s| at(t).recurs(t, at(s), s, Side::Both)).take(3) {
                    found += 1;
                    for times in 0..=(END - t) / (t - s) {
                        let mut skipped = at(t).clone();
                        skipped.repeat(at(s), &Skip { s, t, times, moves: &Moves::default(), side: Side::Both });
                        prop_assert_eq!(&skipped, at(t + times * (t - s)), "{} to {}, {} times", s, t, times);
                    }
                }
            }
            prop_assert!(found > 0, "no loop");
        }
    }
}
