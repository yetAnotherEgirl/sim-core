//! The world, and its ways of moving through time. [`World::step`] is the per-tick
//! reference. [`World::pass_to`] only does what can't wait, and leaves the rest of the
//! world behind until it is needed. [`World::jump_to`] then brings all of it along.

pub mod command;
pub mod entities;
pub mod hash;
pub mod layout;
pub mod links;
pub mod notice;

use crate::data::{BeltTierId, GameData, ItemId, RecipeId};
use crate::jump::{Ctx, Schedule};
use crate::maths_types::fx::Mm;
use crate::maths_types::time::Tick;
use crate::objects::{Belt, Entity, EntityId, Flow, InPort, OutPort, Side};
use crate::orbits::watch::{Watch, WatchId, Watched};
use crate::world::command::{Command, Outcome, PlayerId, Rejection, Stamped};
use crate::world::entities::Entities;
use crate::world::hash::stable_hash;
use crate::world::layout::{Layout, Placement};
use crate::world::links::Links;
use crate::world::notice::{About, Notice};
use serde::{Deserialize, Serialize};
use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

/// Running totals for one item. `produced - consumed - discarded` is always
/// the number of items in the world.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ItemTotals {
    pub produced: u64,
    pub consumed: u64,
    /// Destroyed by removing a building or changing a recipe.
    pub discarded: u64,
}

/// Everything a save needs, and everything that can affect later ticks.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct WorldState {
    pub(crate) tick: Tick,
    /// Ties the state to its game data: see [`World::from_state`].
    pub(crate) data_hash: u64,
    pub(crate) entities: Entities,
    pub(crate) links: Links,
    pub(crate) totals: BTreeMap<ItemId, ItemTotals>,
    pub(crate) layout: Layout,
    pub(crate) watches: BTreeMap<WatchId, Watched>,
    pub(crate) next_watch: u32,
    /// Commands for ticks that haven't run yet.
    pub(crate) queue: BTreeMap<(Tick, PlayerId, u32), Command>,
}

/// Borrows the schedule, links and the rest of a [`World`] apart.
macro_rules! parts {
    ($world:expr) => {{
        let WorldState {
            entities,
            links,
            totals,
            ..
        } = &mut $world.state;
        let ctx = Ctx {
            entities,
            totals,
            data: &$world.data,
            notices: &mut $world.notices,
            work: &mut $world.work,
        };
        (&mut $world.schedule, &*links, ctx)
    }};
}

#[derive(Clone, Debug)]
pub struct World {
    data: Arc<GameData>,
    state: WorldState,
    outcomes: Vec<Outcome>,
    notices: Vec<Notice>,
    /// Whether some of the world may not have been run up to the current tick.
    behind: bool,
    work: u64,
    /// How to jump from the current tick. Made when first needed.
    schedule: Option<Schedule>,
    ticked: BTreeSet<EntityId>,
}

/// How an island is simulated. Never affects the result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tier {
    /// Runs only when something happens, and skips loops.
    Compiled,
    /// Contains something unpredictable, so it can't skip loops, but whatever waits
    /// for a change sleeps until it comes.
    Ticked,
}

/// A group of entities simulated together, for debugging and display.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct IslandInfo {
    /// In ID order. A storage may belong to one island on each of its sides.
    pub members: Vec<(EntityId, Side)>,
    pub tier: Tier,
    /// The tick up to which it has been run.
    pub clock: Tick,
    /// Length of the loop it is in, if one has been found.
    pub period: Option<Tick>,
    /// When that loop ends.
    pub steady_until: Option<Tick>,
    /// Storages shared with another island, and until when neither can affect the
    /// other through them.
    pub contracts: Vec<(EntityId, Tick)>,
}

impl Default for World {
    fn default() -> Self {
        Self::new()
    }
}

impl World {
    /// An empty world using the built-in game data.
    pub fn new() -> Self {
        Self::with_data(Arc::new(GameData::built_in()))
    }

    pub fn with_data(data: Arc<GameData>) -> Self {
        let state = WorldState {
            tick: 0,
            data_hash: stable_hash(&*data),
            entities: Entities::default(),
            links: Links::default(),
            totals: BTreeMap::new(),
            layout: Layout::default(),
            watches: BTreeMap::new(),
            next_watch: 0,
            queue: BTreeMap::new(),
        };
        Self::continue_from(data, state)
    }

    fn continue_from(data: Arc<GameData>, state: WorldState) -> Self {
        Self {
            data,
            state,
            outcomes: Vec::new(),
            notices: Vec::new(),
            behind: false,
            work: 0,
            schedule: None,
            ticked: BTreeSet::new(),
        }
    }

    /// Continues from a saved state. `None` if it was made with other game data.
    pub fn from_state(data: Arc<GameData>, state: WorldState) -> Option<Self> {
        (state.data_hash == stable_hash(&*data)).then(|| Self::continue_from(data, state))
    }

    /// Like everything that reads the state of entities, panics after
    /// [`pass_to`](Self::pass_to) until [`settle`](Self::settle) is called. To look at
    /// a few entities, use [`observe`](Self::observe).
    #[track_caller]
    pub fn state(&self) -> &WorldState {
        assert!(!self.behind, "part of the world is behind: settle it first");
        &self.state
    }

    pub fn layout(&self) -> &Layout {
        &self.state.layout
    }

    pub fn watches(&self) -> impl Iterator<Item = (WatchId, &Watched)> {
        self.state
            .watches
            .iter()
            .map(|(&id, watched)| (id, watched))
    }

    pub fn data(&self) -> &GameData {
        &self.data
    }

    /// Number of steps run, which is also the `now` of the next step.
    pub fn tick(&self) -> Tick {
        self.state.tick
    }

    #[track_caller]
    pub fn entity(&self, id: EntityId) -> Option<&Entity> {
        self.state().entities.get(id)
    }

    /// All entities in creation order.
    #[track_caller]
    pub fn entities(&self) -> impl Iterator<Item = (EntityId, &Entity)> {
        self.state().entities.iter()
    }

    /// What a machine is set to make, however far behind it is: only commands change it.
    pub fn recipe(&self, id: EntityId) -> Option<RecipeId> {
        match self.state.entities.get(id)? {
            Entity::Machine(machine) => machine.recipe,
            _ => None,
        }
    }

    /// The tier of a belt, which never changes.
    pub fn belt_tier(&self, id: EntityId) -> Option<BeltTierId> {
        match self.state.entities.get(id)? {
            Entity::Belt(belt) => Some(belt.tier()),
            _ => None,
        }
    }

    /// Whether there is such an entity, however far behind it is.
    pub fn contains(&self, id: EntityId) -> bool {
        self.state.entities.get(id).is_some()
    }

    pub fn links(&self) -> impl Iterator<Item = (OutPort, InPort)> {
        self.state.links.iter()
    }

    #[track_caller]
    pub fn totals(&self, item: ItemId) -> ItemTotals {
        self.state().totals.get(&item).copied().unwrap_or_default()
    }

    /// Counts every item held by an entity. Slow; for checks and tools.
    #[track_caller]
    pub fn count_items(&self) -> BTreeMap<ItemId, u64> {
        let mut counts = BTreeMap::new();
        for (_, entity) in self.entities() {
            for (item, count) in entity.contents(&self.data) {
                *counts.entry(item).or_default() += count;
            }
        }
        counts
    }

    /// Hash of the simulated state. Queued commands are left out, so it doesn't
    /// matter how early one was sent, and so is the game data, so adding an
    /// item or recipe doesn't change the hash of worlds that don't use it.
    #[track_caller]
    pub fn state_hash(&self) -> u64 {
        // Naming every field makes a new one a compile error here.
        let WorldState {
            tick,
            data_hash: _,
            entities,
            links,
            totals,
            layout,
            watches,
            next_watch,
            queue: _,
        } = self.state();
        stable_hash(&(tick, entities, links, totals, layout, watches, next_watch))
    }

    /// One hash per entity, to find where two runs first differ.
    #[track_caller]
    pub fn entity_hashes(&self) -> impl Iterator<Item = (EntityId, u64)> {
        self.entities()
            .map(|(id, entity)| (id, stable_hash(entity)))
    }

    /// Queues a command for its tick. Whether it was valid is only known when
    /// that tick runs; see [`World::take_outcomes`].
    pub fn queue(&mut self, stamped: Stamped) -> Result<(), Rejection> {
        let Stamped {
            tick,
            player,
            seq,
            cmd,
        } = stamped;
        if tick < self.state.tick {
            return Err(Rejection::TooLate);
        }
        let key = (tick, player, seq);
        if self.state.queue.contains_key(&key) {
            return Err(Rejection::DuplicateStamp);
        }
        self.state.queue.insert(key, cmd);
        Ok(())
    }

    /// Results of the commands applied since the last call.
    pub fn take_outcomes(&mut self) -> Vec<Outcome> {
        std::mem::take(&mut self.outcomes)
    }

    /// Everything players had to be told since the last call, in order. Those of
    /// every tick that has passed are there, even where the world is behind.
    pub fn take_notices(&mut self) -> Vec<Notice> {
        self.notices.sort();
        std::mem::take(&mut self.notices)
    }

    /// Runs one tick by visiting every entity: the reference for what the
    /// right result is.
    pub fn step(&mut self) {
        self.settle();
        let now = self.state.tick;
        self.schedule = None;
        self.apply_commands(now);
        self.pass_watches(now);
        self.update_entities(now);
        self.transfer_items(now);
        self.state.tick += 1;
    }

    /// Does exactly what calling [`step`](Self::step) until `tick` would, but
    /// takes time for what happens rather than for how long it takes. Does
    /// nothing if `tick` is in the past.
    pub fn jump_to(&mut self, tick: Tick) {
        self.pass_to(tick);
        self.settle();
    }

    /// Like [`jump_to`](Self::jump_to), but only does what can't wait: commands,
    /// notices, and keeping islands from affecting each other unnoticed. The rest of
    /// the world stays behind until it is observed, changed or settled. When or how
    /// often that is makes no difference to the result.
    pub fn pass_to(&mut self, tick: Tick) {
        while self.state.tick < tick {
            let now = self.state.tick;
            let touched = self.apply_commands(now);
            self.pass_watches(now);
            let next_command = self.state.queue.keys().next().map(|key| key.0);
            let next_watch = self.state.watches.values().filter_map(|w| w.next).min();
            let stop = [next_command, next_watch].into_iter().flatten().min();
            let stop = stop.map_or(tick, |stop| stop.min(tick));

            let ticked = &self.ticked;
            let (schedule, links, mut ctx) = parts!(self);
            match schedule {
                Some(schedule) if touched.is_empty() => schedule,
                Some(schedule) => {
                    schedule.touch(now, &touched, links, &mut ctx);
                    schedule
                }
                none => none.insert(Schedule::new(now, links, &mut ctx, ticked.clone())),
            }
            .pass(stop, links, &mut ctx);
            self.state.tick = stop;
            self.behind = true;
        }
    }

    /// Brings the whole world to the current tick.
    pub fn settle(&mut self) {
        if std::mem::take(&mut self.behind) {
            let now = self.state.tick;
            let (schedule, _, mut ctx) = parts!(self);
            let schedule = schedule.as_mut().expect("made by pass_to");
            schedule.settle(now, &mut ctx);
        }
    }

    /// The state of an entity at the current tick. Brings along only the islands that
    /// it is in.
    pub fn observe(&mut self, id: EntityId) -> Option<Cow<'_, Entity>> {
        self.state.entities.get(id)?;
        if !self.behind {
            return self.state.entities.get(id).map(Cow::Borrowed);
        }
        let now = self.state.tick;
        let (schedule, _, ctx) = parts!(self);
        let schedule = schedule.as_mut().expect("made by pass_to");
        Some(schedule.observe(id, now, ctx))
    }

    /// Does some of what [`observe`](Self::observe) would have to do for these
    /// entities, so that it won't take long later. Stops after about `work` updates
    /// of entities. Returns whether all of it is done.
    pub fn catch_up(&mut self, ids: impl IntoIterator<Item = EntityId>, work: u64) -> bool {
        if !self.behind {
            return true;
        }
        let now = self.state.tick;
        let (schedule, _, mut ctx) = parts!(self);
        let schedule = schedule.as_mut().expect("made by pass_to");
        schedule.catch_up(ids, now, work, &mut ctx) > 0
    }

    /// How many times an entity was updated so far, other than by
    /// [`step`](Self::step): a measure of cost that doesn't depend on the computer.
    pub fn work_done(&self) -> u64 {
        self.work
    }

    /// Makes jumping treat an entity as something that can't be predicted. A
    /// debugging aid: it makes no difference to the result.
    pub fn set_ticked(&mut self, id: EntityId, ticked: bool) {
        self.settle();
        let changed = if ticked {
            self.ticked.insert(id)
        } else {
            self.ticked.remove(&id)
        };
        if changed {
            self.schedule = None;
        }
    }

    /// The islands as of the last jump or pass. Empty until there is one, and again after
    /// a [`step`](Self::step), loading, or changing what is ticked.
    pub fn islands(&self) -> Vec<IslandInfo> {
        let islands = self.schedule.iter().flat_map(Schedule::islands);
        islands
            .map(|info| IslandInfo {
                members: info.island.members().collect(),
                tier: match info.island.is_ticked() {
                    true => Tier::Ticked,
                    false => Tier::Compiled,
                },
                clock: info.island.clock(),
                period: info.island.period(),
                steady_until: info.island.steady_until(),
                contracts: info.contracts,
            })
            .collect()
    }

    /// Returns every entity that may have changed.
    fn apply_commands(&mut self, now: Tick) -> Vec<EntityId> {
        let mut touched = Vec::new();
        while let Some(entry) = self.state.queue.first_entry() {
            let (tick, player, seq) = *entry.key();
            if tick > now {
                break;
            }
            let cmd = entry.remove();
            let mut targets = self.state.targets(&cmd);
            if let (Some(schedule), _, mut ctx) = parts!(self) {
                schedule.prepare(now, &targets, &mut ctx);
            }
            let next = self.state.entities.next_id();
            let mut changed = Vec::new();
            let result = self.state.apply(cmd, &self.data, &mut changed);
            debug_assert!(
                changed.iter().all(|id| *id >= next || targets.contains(id)),
                "changed {changed:?}, not only {targets:?}"
            );
            touched.append(&mut targets);
            touched.append(&mut changed);
            self.outcomes.push(Outcome {
                tick,
                player,
                seq,
                result,
            });
        }
        touched
    }

    fn pass_watches(&mut self, now: Tick) {
        for (&id, watched) in &mut self.state.watches {
            let is_due = watched.next.is_some_and(|next| next <= now);
            if is_due && watched.pass(self.data.bodies()) {
                let begins = watched.holds;
                let about = About::Watch { id, begins };
                self.notices.push(Notice { tick: now, about });
            }
        }
    }

    fn update_entities(&mut self, now: Tick) {
        let WorldState {
            entities,
            links,
            totals,
            ..
        } = &mut self.state;
        let mut flow = Flow::default();
        for (id, entity) in entities.iter_mut() {
            let outs = links.outs(id);
            let linked = |port| outs[usize::from(port)].is_some();
            entity.update(now, &self.data, Side::Both, linked, &mut flow);
            if std::mem::take(&mut flow.filled) {
                let about = About::StorageFull(id);
                self.notices.push(Notice { tick: now, about });
            }
        }
        for (item, count) in flow.produced {
            totals.entry(item).or_default().produced += count;
        }
        for (item, count) in flow.consumed {
            totals.entry(item).or_default().consumed += count;
        }
    }

    fn transfer_items(&mut self, now: Tick) {
        let WorldState {
            entities, links, ..
        } = &mut self.state;
        let data = &*self.data;
        // Decide every move before making any, so that a slot emptied now is
        // only seen as empty on the next tick, whatever the link order.
        let moves: Vec<(OutPort, InPort)> = links
            .iter()
            .filter(|(from, to)| {
                entities[from.entity]
                    .offers(from.port, now, data)
                    .is_some_and(|item| entities[to.entity].accepts(to.port, item, now, data))
            })
            .collect();
        for (from, to) in moves {
            let item = entities[from.entity]
                .take(from.port, now, data)
                .expect("the item was offered");
            entities[to.entity].put(to.port, item, now, data);
        }
    }
}

impl WorldState {
    /// The existing entities that a command may change, and perhaps others.
    fn targets(&self, cmd: &Command) -> Vec<EntityId> {
        match *cmd {
            Command::PlaceBuilding { .. }
            | Command::PlaceFoundations { .. }
            | Command::RemoveFoundation { .. }
            | Command::Build(_)
            | Command::Rotate { .. }
            | Command::Watch(_)
            | Command::Unwatch(_)
            | Command::BuildOnGround { .. } => vec![],
            Command::PlaceBelt { from, to, .. }
            | Command::LayBelt { from, to, .. }
            | Command::Connect { from, to } => vec![from.entity, to.entity],
            Command::Disconnect { from } => {
                let to = self.links.get(from).map(|to| to.entity);
                [from.entity].into_iter().chain(to).collect()
            }
            Command::RemoveBuilding { id } => {
                let ins = self.links.ins(id).into_iter().flatten().map(|p| p.entity);
                let outs = self.links.outs(id).into_iter().flatten().map(|p| p.entity);
                [id].into_iter().chain(ins).chain(outs).collect()
            }
            Command::SetRecipe { machine: id, .. } | Command::SetFilter { building: id, .. } => {
                vec![id]
            }
        }
    }

    /// Applies a command in full, or rejects it and changes nothing.
    ///
    /// Adds to `touched` every entity that was created or removed, or whose own
    /// state or links changed, in no particular order and perhaps repeatedly.
    pub(crate) fn apply(
        &mut self,
        cmd: Command,
        data: &GameData,
        touched: &mut Vec<EntityId>,
    ) -> Result<Option<EntityId>, Rejection> {
        match cmd {
            Command::PlaceBuilding { kind } => {
                let id = self.entities.insert(Entity::new(kind));
                touched.push(id);
                return Ok(Some(id));
            }
            Command::PlaceBelt {
                from,
                to,
                tier,
                length,
            } => {
                self.check_free(from, to)?;
                self.layout.check_abstract(from, to)?;
                let id = self.add_belt(from, to, tier, length, data, touched)?;
                return Ok(Some(id));
            }
            Command::LayBelt { from, to, tier } => {
                self.check_free(from, to)?;
                let curve = self.layout.plan_belt(from, to)?;
                let id = self.add_belt(from, to, tier, curve.length(), data, touched)?;
                self.layout.add_belt(id, curve);
                return Ok(Some(id));
            }
            Command::PlaceFoundations {
                body,
                at,
                heading,
                width,
                depth,
            } => {
                let size = (width, depth);
                let plan = self
                    .layout
                    .plan_foundations(body, at, heading, size, data)?;
                self.layout.add_foundations(plan);
            }
            Command::RemoveFoundation { grid, cell } => {
                self.layout.remove_foundation(grid, cell)?;
            }
            Command::Build(placement) => {
                self.layout.check_building(&placement, None)?;
                let id = self.entities.insert(Entity::new(placement.kind));
                self.layout.add_building(id, placement);
                touched.push(id);
                return Ok(Some(id));
            }
            Command::BuildOnGround {
                kind,
                body,
                at,
                heading,
            } => {
                let (grid, placement) =
                    self.layout.plan_on_ground(kind, body, at, heading, data)?;
                let id = self.entities.insert(Entity::new(kind));
                self.layout.add_on_ground(id, grid, placement);
                touched.push(id);
                return Ok(Some(id));
            }
            Command::Rotate { building, rotation } => {
                let old = *self.layout.building(building).ok_or(Rejection::NotPlaced)?;
                let is_linked = self.links.ins(building).iter().any(Option::is_some)
                    || self.links.outs(building).iter().any(Option::is_some);
                if is_linked {
                    return Err(Rejection::StillLinked);
                }
                let turned = Placement { rotation, ..old };
                self.layout.check_building(&turned, Some(building))?;
                self.layout.add_building(building, turned);
            }
            Command::Watch(watch) => {
                if !watch.is_valid(data.bodies()) {
                    return Err(Rejection::NoSuchBody);
                }
                let id = WatchId(self.next_watch);
                self.next_watch += 1;
                let watched = Watch::start(watch, data.bodies(), self.tick);
                self.watches.insert(id, watched);
            }
            Command::Unwatch(id) => {
                let gone = self.watches.remove(&id);
                gone.ok_or(Rejection::NoSuchWatch)?;
            }
            Command::RemoveBuilding { id } => {
                let entity = self.entities.remove(id).ok_or(Rejection::NoSuchEntity)?;
                touched.push(id);
                let (ins, outs) = (self.links.ins(id), self.links.outs(id));
                touched.extend(ins.iter().flatten().map(|from| from.entity));
                touched.extend(outs.iter().flatten().map(|to| to.entity));
                self.links.remove_entity(id);
                self.layout.remove(id);
                self.discard(entity.contents(data));
            }
            Command::SetRecipe { machine, recipe } => {
                let entity = self
                    .entities
                    .get_mut(machine)
                    .ok_or(Rejection::NoSuchEntity)?;
                let Entity::Machine(m) = entity else {
                    return Err(Rejection::WrongBuilding);
                };
                let made_in = data.recipe(recipe).ok_or(Rejection::NoSuchRecipe)?.made_in;
                if m.kind != made_in {
                    return Err(Rejection::WrongBuilding);
                }
                if m.recipe != Some(recipe) {
                    let lost = entity.contents(data);
                    entity.set_recipe(recipe, data);
                    self.discard(lost);
                    touched.push(machine);
                }
            }
            Command::SetFilter {
                building,
                port,
                item,
            } => {
                let entity = self
                    .entities
                    .get_mut(building)
                    .ok_or(Rejection::NoSuchEntity)?;
                if item.is_some_and(|item| data.item_name(item).is_none()) {
                    return Err(Rejection::NoSuchItem);
                }
                if port >= entity.ports().1 {
                    return Err(Rejection::NoSuchPort);
                }
                if !entity.set_filter(port, item) {
                    return Err(Rejection::WrongBuilding);
                }
                touched.push(building);
            }
            Command::Connect { from, to } => {
                self.check_free(from, to)?;
                self.layout.check_direct(from, to)?;
                self.links.connect(from, to);
                touched.extend([from.entity, to.entity]);
            }
            Command::Disconnect { from } => {
                let to = self.links.disconnect(from);
                let to = to.ok_or(Rejection::NotConnected)?;
                touched.extend([from.entity, to.entity]);
            }
        }
        Ok(None)
    }

    fn add_belt(
        &mut self,
        from: OutPort,
        to: InPort,
        tier: BeltTierId,
        length: Mm,
        data: &GameData,
        touched: &mut Vec<EntityId>,
    ) -> Result<EntityId, Rejection> {
        data.belt_tier(tier).ok_or(Rejection::NoSuchBeltTier)?;
        let belt = Belt::new(tier, length, data).ok_or(Rejection::BadBeltLength)?;
        let entity = self.entities.insert(Entity::Belt(belt));
        self.links.connect(from, InPort { entity, port: 0 });
        self.links.connect(OutPort { entity, port: 0 }, to);
        touched.extend([from.entity, entity, to.entity]);
        Ok(entity)
    }

    /// Checks that both ports exist and neither is linked.
    fn check_free(&self, from: OutPort, to: InPort) -> Result<(), Rejection> {
        let source = self
            .entities
            .get(from.entity)
            .ok_or(Rejection::NoSuchEntity)?;
        let target = self
            .entities
            .get(to.entity)
            .ok_or(Rejection::NoSuchEntity)?;
        if from.port >= source.ports().1 || to.port >= target.ports().0 {
            return Err(Rejection::NoSuchPort);
        }
        if self.links.get(from).is_some() || self.links.source(to).is_some() {
            return Err(Rejection::PortInUse);
        }
        Ok(())
    }

    fn discard(&mut self, items: Vec<(ItemId, u64)>) {
        for (item, count) in items {
            self.totals.entry(item).or_default().discarded += count;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::data::BuildingKind;
    use std::collections::BTreeSet;

    /// Applies a command and checks that whatever it changed was touched.
    fn apply(world: &mut World, cmd: Command) -> (Result<Option<EntityId>, Rejection>, Vec<u32>) {
        let before = world.state.clone();
        let mut touched = Vec::new();
        let result = world.state.apply(cmd.clone(), &world.data, &mut touched);
        let touched: BTreeSet<EntityId> = touched.into_iter().collect();
        let after = &world.state;
        for id in (0..after.entities.next_id().0).map(EntityId) {
            let of = |s: &WorldState| {
                (
                    s.entities.get(id).cloned(),
                    s.links.ins(id),
                    s.links.outs(id),
                )
            };
            assert!(
                of(&before) == of(after) || touched.contains(&id),
                "{cmd:?} changed {id:?} but touched {touched:?}"
            );
        }
        if result.is_err() {
            assert_eq!(ron::to_string(&before), ron::to_string(after), "{cmd:?}");
            assert!(touched.is_empty(), "rejected {cmd:?} touched {touched:?}");
        }
        (result, touched.into_iter().map(|id| id.0).collect())
    }

    fn out(entity: u32, port: u8) -> OutPort {
        let entity = EntityId(entity);
        OutPort { entity, port }
    }

    fn inp(entity: u32, port: u8) -> InPort {
        let entity = EntityId(entity);
        InPort { entity, port }
    }

    #[test]
    fn commands_report_what_they_touch() {
        let mut world = World::new();
        let place = |kind| Command::PlaceBuilding { kind };
        let belt = |from, to| Command::PlaceBelt {
            from,
            to,
            tier: BeltTierId(0),
            length: Mm(1000),
        };
        let connect = |from, to| Command::Connect { from, to };
        let set_recipe = |id, recipe| Command::SetRecipe {
            machine: EntityId(id),
            recipe: RecipeId(recipe),
        };
        let remove = |id| Command::RemoveBuilding { id: EntityId(id) };
        let set_filter = |id| Command::SetFilter {
            building: EntityId(id),
            port: 0,
            item: Some(ItemId(0)),
        };
        let disconnect = |from| Command::Disconnect { from };
        let cases: Vec<(Command, &[u32])> = vec![
            (place(BuildingKind::MiningDrill), &[0]),
            (place(BuildingKind::FilterSplitter), &[1]),
            (place(BuildingKind::Merger), &[2]),
            (place(BuildingKind::Storage), &[3]),
            (set_recipe(0, 0), &[0]),
            (set_recipe(0, 0), &[]), // no change
            (set_filter(1), &[1]),
            (belt(out(0, 0), inp(1, 0)), &[0, 1, 4]),
            (connect(out(1, 0), inp(2, 0)), &[1, 2]),
            (connect(out(1, 1), inp(2, 1)), &[1, 2]),
            (connect(out(2, 0), inp(2, 2)), &[2]), // to itself
            (belt(out(1, 2), inp(3, 0)), &[1, 3, 5]),
            (connect(out(3, 0), inp(2, 2)), &[]), // in use
            (belt(out(1, 0), inp(3, 0)), &[]),    // in use
            (disconnect(out(1, 1)), &[1, 2]),
            (disconnect(out(1, 1)), &[]),
            (remove(4), &[0, 1, 4]),
            (remove(4), &[]),
            (remove(1), &[1, 2, 5]),
            (remove(2), &[2]),
            (remove(5), &[3, 5]),
        ];
        for (cmd, expected) in cases {
            let (result, touched) = apply(&mut world, cmd.clone());
            assert_eq!(touched, expected, "{cmd:?}: {result:?}");
        }
        assert_eq!(world.links().count(), 0);
    }

    /// The same check on a running factory.
    #[test]
    fn changes_to_a_running_factory_are_reported() {
        let data = GameData::from_ron(include_str!("../../tests/logs/data.ron")).unwrap();
        let log = include_str!("../../tests/logs/everything.ron");
        let mut log: Vec<Stamped> = ron::from_str(log).unwrap();
        log.sort_by_key(|s| (s.tick, s.player, s.seq));
        let mut world = World::with_data(Arc::new(data));
        for Stamped { tick, cmd, .. } in log {
            while world.tick() < tick {
                world.step();
            }
            let _ = apply(&mut world, cmd);
        }
    }
}
