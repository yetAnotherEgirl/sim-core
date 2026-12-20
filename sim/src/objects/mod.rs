//! Everything that can be placed, one file each.
//!
//! An object's file has all that is particular to it: its state, ports and
//! rules, what the jump engine has to know about it, and its tests. The rest of
//! the crate only sees [`Entity`], which holds any of them, and asks it the
//! questions of the `Object` trait.
//!
//! To add an object, write its file with an `impl Object`, then register it here:
//! in [`Entity`] and `with!`, and for a building also in [`BuildingKind`], its
//! [`ports`](BuildingKind::ports), [`shape`](BuildingKind::shape) and [`Entity::new`]. One that only runs recipes
//! is a [`Machine`] and needs no new [`Entity`].
//!
//! Every port has its own slot, so what one port accepts or offers never
//! depends on what another port moved in the same tick. Contention (which input
//! a merger takes, which output a splitter fills) is settled inside
//! [`Entity::update`], in a fixed order.

pub mod logistics;
pub mod production;
#[cfg(test)]
mod testing;

pub use logistics::belt::Belt;
pub use logistics::merger::Merger;
pub use logistics::splitter::Splitter;
pub use logistics::storage::Storage;
pub use production::{Choice, Machine};

use crate::data::{GameData, ItemId, RecipeId};
use crate::jump::cycle::{Bound, Skip};
use crate::maths_types::time::Tick;
use crate::world::layout::Shape;
use logistics::{merger, splitter, storage};
use production::{crafter, furnace, mining_drill};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

/// Everything placed with `PlaceBuilding`. Belts have their own command.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum BuildingKind {
    MiningDrill,
    Furnace,
    Storage,
    Splitter,
    FilterSplitter,
    Merger,
    // Only append: saves and logs store the position.
    Crafter,
    /// A storage that ships land on, and link to while docked.
    DockingPad,
}

impl BuildingKind {
    /// Number of (input, output) ports.
    pub fn ports(self) -> (u8, u8) {
        match self {
            Self::MiningDrill => mining_drill::PORTS,
            Self::Furnace => furnace::PORTS,
            Self::Crafter => crafter::PORTS,
            Self::Storage | Self::DockingPad => storage::PORTS,
            Self::Splitter | Self::FilterSplitter => splitter::PORTS,
            Self::Merger => merger::PORTS,
        }
    }

    /// Its size and where its ports are.
    pub fn shape(self) -> Shape {
        match self {
            Self::MiningDrill => mining_drill::SHAPE,
            Self::Furnace => furnace::SHAPE,
            Self::Crafter => crafter::SHAPE,
            Self::Storage => storage::SHAPE,
            Self::DockingPad => storage::PAD_SHAPE,
            Self::Splitter | Self::FilterSplitter => splitter::SHAPE,
            Self::Merger => merger::SHAPE,
        }
    }

    /// Mining drills have to reach the ground. Everything else can stand on either.
    pub fn fits_on_foundations(self) -> bool {
        self != Self::MiningDrill
    }

    /// Whether, unless a recipe is set, it picks one by the first item it is
    /// given. Of the recipes made in it, those with that as their only input.
    pub fn picks_recipe(self) -> bool {
        match self {
            Self::Furnace => furnace::PICKS_RECIPE,
            _ => false,
        }
    }

    /// Whether the building runs recipes.
    pub fn is_machine(self) -> bool {
        matches!(Entity::new(self), Entity::Machine(_))
    }
}

/// Assigned in creation order and never reused.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct EntityId(pub u32);

impl EntityId {
    /// Its position in tables indexed by entity.
    pub(crate) fn index(self) -> usize {
        self.0 as usize
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct OutPort {
    pub entity: EntityId,
    pub port: u8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct InPort {
    pub entity: EntityId,
    pub port: u8,
}

/// Items a machine created and used up during one update.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Flow {
    pub produced: Vec<(ItemId, u64)>,
    pub consumed: Vec<(ItemId, u64)>,
    /// Whether a storage has just filled up, for the caller to take note of and
    /// reset before it updates another object.
    pub filled: bool,
}

/// Which part of an entity an island runs. Only storage is ever split: while
/// it is neither nearly empty nor nearly full its two sides can't affect each
/// other, so the islands on either side may run it at different times.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Side {
    Both,
    In,
    Out,
}

/// A port slot for a single item. It accepts only while empty.
pub type Slot = Option<ItemId>;

/// Ticks at which an object may act without anything else having changed.
pub(crate) type Timers = [Option<Tick>; 2];

/// What every object does. The defaults suit one whose ports are single-item
/// [slots](Self::slots), that passes on whatever it is given and that does
/// nothing by the clock.
pub(crate) trait Object: PartialEq + Sized {
    /// Number of (input, output) ports.
    fn ports(&self) -> (u8, u8);

    /// The single-item (input, output) slots, if the ports are just that.
    fn slots(&self) -> (&[Slot], &[Slot]) {
        (&[], &[])
    }

    fn slots_mut(&mut self) -> (&mut [Slot], &mut [Slot]) {
        (&mut [], &mut [])
    }

    /// Sets or clears the filter of one output port. Returns false, changing
    /// nothing, if there can be no filter on it.
    fn set_filter(&mut self, _port: u8, _item: Option<ItemId>) -> bool {
        false
    }

    /// See [`Entity::update`]. Must be truthful about whether anything changed.
    fn update(
        &mut self,
        _now: Tick,
        _data: &GameData,
        _side: Side,
        _linked: impl Fn(u8) -> bool,
        _flow: &mut Flow,
    ) -> bool {
        false
    }

    /// The ticks at which time alone makes [`update`](Self::update),
    /// [`offers`](Self::offers) or [`accepts`](Self::accepts) act differently.
    /// [`Entity::next_timer`] says what relies on this.
    fn timers(&self) -> Timers {
        [None, None]
    }

    /// The item an output port could give at `now`.
    fn offers(&self, port: u8, _now: Tick, _data: &GameData) -> Option<ItemId> {
        *self.slots().1.get(usize::from(port))?
    }

    /// Whether an input port could receive `item` at `now`.
    fn accepts(&self, port: u8, _item: ItemId, _now: Tick, _data: &GameData) -> bool {
        self.slots().0.get(usize::from(port)) == Some(&None)
    }

    /// Removes and returns what the port [offers](Self::offers).
    fn take(&mut self, port: u8, _now: Tick, _data: &GameData) -> Option<ItemId> {
        self.slots_mut().1.get_mut(usize::from(port))?.take()
    }

    /// Adds an item to a port that [accepts](Self::accepts) it.
    fn put(&mut self, port: u8, item: ItemId, _now: Tick, _data: &GameData) {
        self.slots_mut().0[usize::from(port)] = Some(item);
    }

    /// Calls `add` with every item held, in any order and number of parts.
    fn contents(&self, _data: &GameData, mut add: impl FnMut(ItemId, u64)) {
        let (inputs, outputs) = self.slots();
        for &item in inputs.iter().chain(outputs).flatten() {
            add(item, 1);
        }
    }

    // What the jump engine asks.

    /// Whether this at clock `t` will behave from then on exactly as `old` did
    /// from clock `s` on, as long as whatever it is linked to does too. An
    /// object that holds any ticks has to compare them relative to the clocks,
    /// or it will hardly ever recur.
    fn recurs(&self, _t: Tick, old: &Self, _s: Tick, _side: Side) -> bool {
        self == old
    }

    /// Goes through a loop some more times, given that this
    /// [recurs](Self::recurs) from `old`, its state at the start of the loop.
    ///
    /// A tick field written during the loop is written in every loop, so it has
    /// to move along.
    fn repeat(&mut self, _old: &Self, _skip: &Skip) {}

    /// Whether this is one of the few things in a factory that act rarely, so
    /// that looking for a loop whenever it does costs little.
    fn acts_rarely(&self) -> bool {
        false
    }

    /// The most that can pass through an output or input port.
    fn flow_bound(&self, _port: u8, _is_output: bool, _data: &GameData) -> Bound {
        Bound::Unknown
    }

    /// The kinds of item that may come out even if nothing is put in. Or, for the
    /// In side of a storage alone, where nothing comes out, those still to be
    /// stored.
    fn kinds(&self, _side: Side, data: &GameData) -> BTreeSet<ItemId> {
        let mut kinds = BTreeSet::new();
        self.contents(data, |item, count| {
            if count > 0 {
                kinds.insert(item);
            }
        });
        kinds
    }

    /// Whether items that are put in may leave again as they are.
    fn passes_items_on(&self) -> bool {
        true
    }

    /// Whether an item that is among the [`kinds`](Self::kinds) or was put in
    /// might leave through `port`. `linked` is as for [`update`](Self::update).
    fn may_leave(&self, _port: u8, _item: ItemId, _linked: impl Fn(u8) -> bool) -> bool {
        true
    }

    /// For one that doesn't [pass items on](Self::passes_items_on): the kinds,
    /// besides its [`kinds`](Self::kinds), that may come out once `item` is
    /// put in.
    fn made_from(&self, _item: ItemId, _data: &GameData) -> Vec<ItemId> {
        Vec::new()
    }
}

/// Any object in the world.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Entity {
    Machine(Machine),
    Storage(Storage),
    Splitter(Splitter),
    Merger(Merger),
    Belt(Belt),
    // Only append: saves and hashes store the position.
}

/// Matches on an entity to run `$do` on the object in it, whatever its type. In
/// the second form, `$Same` is the entity's variant, to match another against.
macro_rules! with {
    ($entity:expr, $object:ident => $do:expr) => {
        with!($entity, Same($object) => $do)
    };
    ($entity:expr, $Same:ident($object:ident) => $do:expr) => {
        match $entity {
            Entity::Machine($object) => with!(@ Machine as $Same, $do),
            Entity::Storage($object) => with!(@ Storage as $Same, $do),
            Entity::Splitter($object) => with!(@ Splitter as $Same, $do),
            Entity::Merger($object) => with!(@ Merger as $Same, $do),
            Entity::Belt($object) => with!(@ Belt as $Same, $do),
        }
    };
    (@ $variant:ident as $Same:ident, $do:expr) => {{
        #[allow(unused_imports)]
        use Entity::$variant as $Same;
        $do
    }};
}

impl Entity {
    pub fn new(kind: BuildingKind) -> Self {
        match kind {
            BuildingKind::MiningDrill | BuildingKind::Furnace | BuildingKind::Crafter => {
                Self::Machine(Machine::new(kind))
            }
            BuildingKind::Storage | BuildingKind::DockingPad => Self::Storage(Storage::default()),
            BuildingKind::Splitter => Self::Splitter(Splitter::default()),
            BuildingKind::FilterSplitter => Self::Splitter(Splitter::filtering()),
            BuildingKind::Merger => Self::Merger(Merger::default()),
        }
    }

    /// The buffer in this entity, if it is one. The jump engine treats those
    /// specially: they are where it cuts the world, so they are the only thing
    /// whose two [`Side`]s may be at different times.
    pub fn as_storage(&self) -> Option<&Storage> {
        match self {
            Self::Storage(storage) => Some(storage),
            _ => None,
        }
    }

    pub fn as_storage_mut(&mut self) -> Option<&mut Storage> {
        match self {
            Self::Storage(storage) => Some(storage),
            _ => None,
        }
    }

    /// Number of (input, output) ports.
    pub fn ports(&self) -> (u8, u8) {
        with!(self, o => o.ports())
    }

    /// Sets a machine's recipe, discarding what it holds if the recipe changes.
    /// One that picked this recipe itself keeps it from then on.
    /// The caller checks that this is a machine and that the recipe is made in it.
    pub fn set_recipe(&mut self, id: RecipeId, data: &GameData) {
        match self {
            Self::Machine(m) => m.set_recipe(id, data),
            _ => debug_assert!(false, "set_recipe on something that is not a machine"),
        }
    }

    /// Sets or clears the filter of one output port. Returns false, changing
    /// nothing, if the building has no filter for such a port.
    pub fn set_filter(&mut self, port: u8, item: Option<ItemId>) -> bool {
        with!(self, o => o.set_filter(port, item))
    }

    /// Stage 2. `linked(port)` says whether an output port has a link. `side`
    /// only matters to [storage](Storage). Returns whether the entity changed
    /// at all.
    pub fn update(
        &mut self,
        now: Tick,
        data: &GameData,
        side: Side,
        linked: impl Fn(u8) -> bool,
        flow: &mut Flow,
    ) -> bool {
        with!(self, o => o.update(now, data, side, linked, flow))
    }

    /// The ticks from `from` on at which time alone makes [`update`],
    /// [`offers`] or [`accepts`] act differently.
    ///
    /// If nothing about an entity changed during tick `t - 1` (no command
    /// touched it, its update returned false, and nothing was put or taken)
    /// and `t` is not one of its timers, then at `t` its update does nothing
    /// and it offers and accepts exactly what it did at `t - 1`. So it can be
    /// left alone until a timer or an outside change. One that did change must
    /// be looked at again on the next tick, whatever its timers say: a merger
    /// with items waiting moves one every tick.
    ///
    /// [`update`]: Self::update
    /// [`offers`]: Self::offers
    /// [`accepts`]: Self::accepts
    pub fn next_timer(&self, from: Tick) -> impl Iterator<Item = Tick> + use<> {
        let timers = with!(self, o => o.timers());
        timers.into_iter().flatten().filter(move |&t| t >= from)
    }

    /// The item an output port could give at `now`.
    pub fn offers(&self, port: u8, now: Tick, data: &GameData) -> Option<ItemId> {
        with!(self, o => o.offers(port, now, data))
    }

    /// Whether an input port could receive `item` at `now`.
    pub fn accepts(&self, port: u8, item: ItemId, now: Tick, data: &GameData) -> bool {
        with!(self, o => o.accepts(port, item, now, data))
    }

    /// Removes and returns what the port [offers](Self::offers).
    pub fn take(&mut self, port: u8, now: Tick, data: &GameData) -> Option<ItemId> {
        with!(self, o => o.take(port, now, data))
    }

    /// Adds an item to a port that [accepts](Self::accepts) it.
    pub fn put(&mut self, port: u8, item: ItemId, now: Tick, data: &GameData) {
        debug_assert!(self.accepts(port, item, now, data));
        with!(self, o => o.put(port, item, now, data));
    }

    /// Every item held, ascending, for discarding and conservation checks.
    /// Inputs of a running craft are gone: they were consumed when it started.
    pub fn contents(&self, data: &GameData) -> Vec<(ItemId, u64)> {
        let mut total = BTreeMap::new();
        let add = |item, count: u64| {
            if count > 0 {
                *total.entry(item).or_default() += count;
            }
        };
        with!(self, o => o.contents(data, add));
        total.into_iter().collect()
    }

    /// See [`Object::recurs`]. For the part of a storage that `side` runs, it
    /// also takes [`Storage::max_repeats`] or [`Storage::safe_ticks`]: its
    /// counts are not compared.
    pub(crate) fn recurs(&self, t: Tick, old: &Self, s: Tick, side: Side) -> bool {
        with!(self, Same(new) => matches!(old, Same(old) if new.recurs(t, old, s, side)))
    }

    /// See [`Object::repeat`].
    pub(crate) fn repeat(&mut self, old: &Self, skip: &Skip) {
        with!(self, Same(new) => {
            if let Same(old) = old {
                new.repeat(old, skip);
            }
        });
    }

    /// See [`Object::acts_rarely`].
    pub(crate) fn acts_rarely(&self) -> bool {
        with!(self, o => o.acts_rarely())
    }

    /// See [`Object::flow_bound`].
    pub(crate) fn flow_bound(&self, port: u8, is_output: bool, data: &GameData) -> Bound {
        with!(self, o => o.flow_bound(port, is_output, data))
    }

    /// See [`Object::kinds`].
    pub(crate) fn kinds(&self, side: Side, data: &GameData) -> BTreeSet<ItemId> {
        with!(self, o => o.kinds(side, data))
    }

    /// See [`Object::passes_items_on`].
    pub(crate) fn passes_items_on(&self) -> bool {
        with!(self, o => o.passes_items_on())
    }

    /// See [`Object::made_from`].
    pub(crate) fn made_from(&self, item: ItemId, data: &GameData) -> Vec<ItemId> {
        with!(self, o => o.made_from(item, data))
    }

    /// See [`Object::may_leave`].
    pub(crate) fn may_leave(&self, port: u8, item: ItemId, linked: impl Fn(u8) -> bool) -> bool {
        with!(self, o => o.may_leave(port, item, linked))
    }
}

#[cfg(test)]
mod tests {
    use super::testing::{A, B, C};
    use super::*;
    use crate::data::{BeltTierId, all_kinds};
    use crate::maths_types::fx::Mm;
    use proptest::prelude::*;

    #[test]
    fn missing_ports_do_nothing() {
        let data = testing::data();
        for kind in all_kinds() {
            let mut entity = Entity::new(kind);
            let (inputs, outputs) = entity.ports();
            assert_eq!((inputs, outputs), kind.ports());
            assert!(!entity.accepts(inputs, A, 0, &data));
            assert_eq!(entity.offers(outputs, 0, &data), None);
            assert_eq!(entity.take(outputs, 0, &data), None);
        }
    }

    /// Any building or belt, with settings that can jam it, let it run or leave
    /// it idle.
    fn any_entity() -> impl Strategy<Value = Entity> {
        let item = || prop::option::of((0..3u16).prop_map(ItemId));
        let kinds: Vec<_> = all_kinds().collect();
        let building = (
            prop::sample::select(kinds),
            0..6u16,
            [item(), item(), item()],
        );
        let building = building.prop_map(|(kind, recipe, filters)| {
            let data = contract_data();
            let mut entity = Entity::new(kind);
            if kind.is_machine() {
                // Recipe 5 doesn't exist, leaving the machine without one, so a
                // furnace picks its own.
                if data.recipe(RecipeId(recipe)).is_some() {
                    entity.set_recipe(RecipeId(recipe), &data);
                }
            } else {
                for (port, filter) in (0..).zip(filters) {
                    entity.set_filter(port, filter);
                }
            }
            entity
        });
        let belt = (0..3u16, 500i64..3000).prop_map(|(tier, length)| {
            let belt = Belt::new(BeltTierId(tier), Mm(length), &contract_data());
            Entity::Belt(belt.unwrap())
        });
        prop_oneof![3 => building, 1 => belt]
    }

    fn contract_data() -> GameData {
        GameData::from_ron(
            r#"(
                items: ["a", "b", "c"],
                recipes: [
                    (name: "mine", made_in: Crafter, seconds: "0.05", inputs: [], outputs: [("a", 1)]),
                    (name: "press", made_in: Crafter, seconds: "0.1", inputs: [("a", 3)], outputs: [("b", 2)]),
                    (name: "join", made_in: Crafter, seconds: "0.2", inputs: [("a", 1), ("b", 2)], outputs: [("c", 1)]),
                    (name: "smelt", made_in: Furnace, seconds: "0.1", inputs: [("a", 2)], outputs: [("b", 1)]),
                    (name: "burn", made_in: Furnace, seconds: "0.05", inputs: [("c", 1)], outputs: []),
                ],
                belt_tiers: [
                    (name: "1", items_per_minute: 3600),
                    (name: "3", items_per_minute: 1200),
                    (name: "5", items_per_minute: 720),
                ],
                belt_item_spacing_mm: 500,
                storage_capacity: 4,
            )"#,
        )
        .unwrap()
    }

    /// What every port, including one too many, offers and accepts.
    fn answers(entity: &Entity, now: Tick, data: &GameData) -> Vec<(Slot, [bool; 3])> {
        let answer = |port| {
            let accepts = [A, B, C].map(|item| entity.accepts(port, item, now, data));
            (entity.offers(port, now, data), accepts)
        };
        (0..4).map(answer).collect()
    }

    proptest! {
        #![proptest_config(ProptestConfig::with_cases(2000))]

        /// `update` reports changes truthfully, and the promise made by
        /// [`Entity::next_timer`] holds. Each phase is a run of ticks with a
        /// chance in 4 of using each port, so entities run, jam and sit idle.
        #[test]
        fn nothing_happens_between_timers(
            entity in any_entity(),
            linked in any::<[bool; 3]>(),
            start in 0..10u64,
            phases in prop::collection::vec(
                (0u8..=4, 0u8..=4, prop::collection::vec(
                    prop::array::uniform3((0u8..4, 0u8..4, (0..3u16).prop_map(ItemId))),
                    1..40,
                )),
                1..6,
            ),
        ) {
            let data = contract_data();
            let mut entity = entity;
            // While nothing changes: the last answers, and the timers then set.
            let mut quiet: Option<(Vec<_>, Vec<Tick>)> = None;
            let ticks = phases.into_iter().flat_map(|(put, take, ticks)| {
                ticks.into_iter().map(move |rolls| (put, take, rolls))
            });
            for (now, (put_chance, take_chance, rolls)) in (start..).zip(ticks) {
                let before = entity.clone();
                let linked = |port: u8| linked[usize::from(port)];
                let mut flow = Flow::default();
                let changed = entity.update(now, &data, Side::Both, linked, &mut flow);
                prop_assert_eq!(changed, entity != before, "at {}", now);
                prop_assert!(changed || flow == Flow::default());

                let answers = answers(&entity, now, &data);
                if let Some((old, timers)) = quiet.take()
                    && !timers.contains(&now)
                {
                    prop_assert!(!changed, "unexpected update at {}", now);
                    prop_assert_eq!(&answers, &old, "unexpected answer at {}", now);
                }

                // Both directions are decided first, as in a world.
                let moves: Vec<(u8, bool, Slot)> = (0..)
                    .zip(rolls)
                    .map(|(port, (put, take, item))| {
                        let (offer, _) = answers[usize::from(port)];
                        let puts = put < put_chance && entity.accepts(port, item, now, &data);
                        (port, take < take_chance && offer.is_some(), puts.then_some(item))
                    })
                    .collect();
                for &(port, takes, put) in &moves {
                    if takes {
                        prop_assert!(entity.take(port, now, &data).is_some());
                    }
                    if let Some(item) = put {
                        entity.put(port, item, now, &data);
                    }
                }
                if !changed && moves.iter().all(|&(_, takes, put)| !takes && put.is_none()) {
                    // Asked anew every tick, so `from` gets every value.
                    quiet = Some((answers, entity.next_timer(now + 1).collect()));
                }
            }
        }
    }
}
