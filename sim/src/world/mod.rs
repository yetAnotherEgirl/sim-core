//! The world, and its ways of moving through time. [`World::step`] is the per-tick
//! reference. [`World::pass_to`] only does what can't wait, and leaves the rest of the
//! world behind until it is needed. [`World::jump_to`] then brings all of it along.

pub mod command;
pub mod entities;
pub mod hash;
pub mod layout;
pub mod links;
pub mod notice;
pub mod profile;

use crate::data::{BeltTierId, BuildingKind, GameData, ItemId, RecipeId};
use crate::jump::{Ctx, Schedule};
use crate::maths_types::fx::Mm;
use crate::maths_types::real::Vec3;
use crate::maths_types::rotation::Quat;
use crate::maths_types::time::Tick;
use crate::objects::{Belt, Choice, Entity, EntityId, Flow, InPort, OutPort, Side};
use crate::orbits::bodies::BodyId;
use crate::orbits::watch::{Watch, WatchId, Watched};
use crate::physics::{Bubble, ThingId, Things};
use crate::ships::insertion::{self, OrbitTarget, PathPoint, Target};
use crate::ships::orders::PlannedOrbit;
use crate::ships::plan::{EVERY, FlightPlan, Pose};
use crate::ships::route::Departures;
use crate::ships::track::{self, Intercepts};
use crate::ships::{Motion, Phase, Ship, ShipId, Ships};
use crate::world::command::{Command, Outcome, PlayerId, Rejection, Stamped};
use crate::world::entities::Entities;
use crate::world::hash::stable_hash;
use crate::world::layout::{Layout, Placement};
use crate::world::links::Links;
use crate::world::notice::{About, Notice};
use crate::world::profile::{Profile, Span, Timer};
use serde::{Deserialize, Serialize};
use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

/// How far ahead the flight of a ship flown by hand (or turned by its rings) is run on
/// the workers, in ticks, at a time.
const AHEAD: Tick = 64 * EVERY;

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
    #[serde(default)]
    pub(crate) ships: Ships,
    #[serde(default)]
    pub(crate) things: Things,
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
    /// The tick that each ship has been run up to, if not the current one.
    ship_clocks: BTreeMap<ShipId, Tick>,
    /// Flights run in advance, to rebuild any tick of from. Never affect a result.
    plans: BTreeMap<ShipId, Arc<FlightPlan>>,
    /// The plans that will follow those in `plans` that end at a horizon, started
    /// before they are needed. A cache, like `plans`.
    ahead: BTreeMap<ShipId, Arc<FlightPlan>>,
    /// Departures being looked for in advance. Never affect a result.
    departures: Departures,
    /// What the work went on since it was last taken. Never affects a result.
    profile: Profile,
    /// `work` when the profile was last taken.
    work_taken: u64,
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
            ships: Ships::default(),
            things: Things::default(),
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
            ship_clocks: BTreeMap::new(),
            plans: BTreeMap::new(),
            ahead: BTreeMap::new(),
            departures: Departures::default(),
            profile: Profile::default(),
            work_taken: 0,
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

    /// What a machine was set to make by `SetRecipe`, however far behind it is:
    /// only commands change it. A recipe a machine picked itself is not given
    /// here, as it changes with time: [`observe`](Self::observe) the machine.
    pub fn recipe(&self, id: EntityId) -> Option<RecipeId> {
        match self.state.entities.get(id)? {
            Entity::Machine(machine) => match machine.recipe {
                Choice::Set(id) => Some(id),
                Choice::None | Choice::Picked(_) => None,
            },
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
            ships,
            things,
        } = self.state();
        let all = (tick, entities, links, totals, layout, watches, next_watch);
        // So that worlds that never had ships or things keep the hashes they had before
        // there were any.
        match (ships.is_empty(), things.is_empty()) {
            (true, true) => stable_hash(&all),
            (_, true) => stable_hash(&(all, ships)),
            _ => stable_hash(&(all, ships, things)),
        }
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
        let timer = Timer::start();
        self.settle();
        let now = self.state.tick;
        self.schedule = None;
        self.apply_commands(now);
        self.pass_watches(now);
        self.ship_stage_events(now);
        self.move_things(now);
        self.move_ships(now);
        self.update_entities(now);
        self.transfer_items(now);
        self.state.tick += 1;
        self.profile.add(Span::Step, timer);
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
        let whole = Timer::start();
        while self.state.tick < tick {
            let now = self.state.tick;
            let mut touched = self.apply_commands(now);
            self.pass_watches(now);
            let timer = Timer::start();
            touched.extend(self.ship_events(now));
            self.profile.add(Span::ShipEvents, timer);
            let next_command = self.state.queue.keys().next().map(|key| key.0);
            let next_watch = self.state.watches.values().filter_map(|w| w.next).min();
            let next_ship = self.state.ships.next_due().filter(|&due| due > now);
            let stop = [next_command, next_watch, next_ship]
                .into_iter()
                .flatten()
                .min();
            let stop = stop.map_or(tick, |stop| stop.min(tick));
            if stop < tick {
                let profile = &mut self.profile;
                for (next, count) in [
                    (next_command, &mut profile.stops_command),
                    (next_watch, &mut profile.stops_watch),
                    (next_ship, &mut profile.stops_ship),
                ] {
                    if next == Some(stop) {
                        *count += 1;
                    }
                }
            }
            // Physics near the player runs every tick, until it rests.
            let timer = Timer::start();
            for t in now..stop {
                if self.state.things.is_resting() {
                    break;
                }
                self.move_things_lazily(t);
            }
            self.profile.add(Span::Physics, timer);

            let timer = Timer::start();
            if self.schedule.is_none() {
                self.profile.schedules_made += 1;
            }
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
            self.profile.add(Span::Islands, timer);
            for id in self.state.ships.ids() {
                self.ship_clocks.entry(id).or_insert(now);
            }
            self.state.tick = stop;
            self.behind = true;
        }
        self.profile.add(Span::PassTo, whole);
    }

    /// Brings the whole world to the current tick.
    pub fn settle(&mut self) {
        if std::mem::take(&mut self.behind) {
            let timer = Timer::start();
            let now = self.state.tick;
            let behind: Vec<ShipId> = self.ship_clocks.keys().copied().collect();
            for id in behind {
                self.bring_ship(id, now);
            }
            let (schedule, _, mut ctx) = parts!(self);
            let schedule = schedule.as_mut().expect("made by pass_to");
            schedule.settle(now, &mut ctx);
            self.profile.add(Span::Settle, timer);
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
        let timer = Timer::start();
        let (schedule, _, ctx) = parts!(self);
        let schedule = schedule.as_mut().expect("made by pass_to");
        let entity = schedule.observe(id, now, ctx);
        self.profile.add(Span::Observe, timer);
        Some(entity)
    }

    /// Does some of what [`observe`](Self::observe) would have to do for these
    /// entities, so that it won't take long later. Stops after about `work` updates
    /// of entities. Returns whether all of it is done.
    pub fn catch_up(&mut self, ids: impl IntoIterator<Item = EntityId>, work: u64) -> bool {
        if !self.behind {
            return true;
        }
        let now = self.state.tick;
        let timer = Timer::start();
        let (schedule, _, mut ctx) = parts!(self);
        let schedule = schedule.as_mut().expect("made by pass_to");
        let is_done = schedule.catch_up(ids, now, work, &mut ctx) > 0;
        self.profile.add(Span::CatchUp, timer);
        is_done
    }

    /// What the work went on since this was last called. Never affects a result.
    pub fn take_profile(&mut self) -> Profile {
        let mut profile = std::mem::take(&mut self.profile);
        profile.entity_updates = self.work - self.work_taken;
        self.work_taken = self.work;
        profile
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

    /// Every ship, by ID, however far behind.
    pub fn ship_ids(&self) -> impl Iterator<Item = ShipId> + '_ {
        self.state.ships.ids()
    }

    /// A ship at the current tick. Brings along only that ship.
    pub fn ship(&mut self, id: ShipId) -> Option<&Ship> {
        self.bring_ship(id, self.state.tick);
        self.state.ships.get(id)
    }

    /// The ships' table, as it is: some may be behind. For what only commands and
    /// events change, such as routes and holds.
    pub fn ships_unsettled(&self) -> &Ships {
        &self.state.ships
    }

    /// Where a ship is at the current tick, to draw it. A ship on a flight is taken from
    /// its plan, which costs next to nothing but may be only near where it is (see
    /// [`FlightPlan::pose`]); others are brought along. Never use it for a result.
    pub fn ship_pose(&mut self, id: ShipId) -> Option<Pose> {
        let now = self.state.tick;
        if self.ship_clocks.contains_key(&id)
            && let Some(pose) = self.plans.get(&id).and_then(|plan| plan.pose(now))
        {
            self.profile.poses += 1;
            return Some(pose);
        }
        self.bring_ship(id, now);
        let ship = self.state.ships.get(id)?;
        Some(Pose::of(ship, self.data.bodies(), now))
    }

    /// The origin and axes of a ring's bubble, to draw it: as
    /// [`bubble_place`](Self::bubble_place), from [`ship_pose`](Self::ship_pose).
    pub fn ring_pose(&mut self, ship: ShipId, ring: u8) -> Option<(Vec3, Quat)> {
        let pose = self.ship_pose(ship)?;
        let now = self.state.tick;
        let data = Arc::clone(&self.data);
        let ship = self.state.ships.get(ship)?;
        // Spins only change by commands, so a ship that is behind has them right.
        ship.ring_place(usize::from(ring), pose.at, pose.turn, now, data.ships()?)
    }

    /// How far time can be passed without waiting for flight plans being run: the least
    /// tick that one of them has got to. `None` if none is being run.
    ///
    /// A plan that ends only as it has to end somewhere, as for a ship flown by hand, is
    /// followed by the next one as soon as it is done, so time can go on past it.
    pub fn plans_ready_until(&mut self) -> Option<Tick> {
        self.plan_ahead();
        // One that failed is no reason to wait: the ship is run here instead.
        let ready = |plan: &FlightPlan| match plan.is_done() || plan.has_failed() {
            true => (plan.horizon && !plan.has_failed()).then_some(plan.end),
            false => Some(plan.reached()),
        };
        let plans = self
            .plans
            .iter()
            .map(|(id, plan)| match self.ahead.get(id) {
                Some(next) if plan.is_done() => ready(next),
                _ => ready(plan),
            });
        plans.flatten().min()
    }

    /// Plans a flight into orbit for a ship from where it is now, as
    /// [`Command::SetOrbit`] would, and what it is expected to take: for players to see
    /// before they order it. Changes nothing but brings the ship along.
    pub fn plan_orbit(
        &mut self,
        id: ShipId,
        target: OrbitTarget,
        cruise: u32,
    ) -> Result<PlannedOrbit, Rejection> {
        self.bring_ship(id, self.state.tick);
        self.state.plan_orbit(id, target, cruise, &self.data)
    }

    /// Where a ship is expected to be at `tick`, from now on, relative to the body whose
    /// pull counts there: from its flight plan as far as that has been run, then from the
    /// orbits it coasts in or burns into, or where it stands. `None` where that isn't
    /// known yet. Costs little and brings nothing along; only for showing. To look at
    /// many ticks, [`ship_legs`](Self::ship_legs) once and `ship_ahead_on` is cheaper.
    pub fn ship_ahead(&self, id: ShipId, tick: Tick) -> Option<(BodyId, Vec3)> {
        self.ship_ahead_on(id, tick, &self.ship_legs(id, tick))
    }

    /// The same, with the ship's legs worked out before.
    pub fn ship_ahead_on(
        &self,
        id: ShipId,
        tick: Tick,
        legs: &[track::Leg],
    ) -> Option<(BodyId, Vec3)> {
        let bodies = self.data.bodies();
        for plan in [self.plans.get(&id), self.ahead.get(&id)]
            .into_iter()
            .flatten()
        {
            if let Some(pose) = plan.pose(tick) {
                return Some((pose.frame, pose.at - bodies.state(pose.frame, tick).pos));
            }
        }
        if let Some(seen) = track::on_legs(legs, tick) {
            return Some(seen);
        }
        let ship = self.state.ships.get(id)?;
        let clock = self.ship_clock(id);
        match ship.motion {
            Motion::Landed { place, .. } => {
                let at = bodies.locate(place, tick) - bodies.state(place.body, tick).pos;
                Some((place.body, at))
            }
            _ if tick == clock => Some(ship.state(bodies, tick)).map(|(f, s)| (f, s.pos)),
            _ => None,
        }
    }

    fn ship_clock(&self, id: ShipId) -> Tick {
        self.ship_clocks
            .get(&id)
            .copied()
            .unwrap_or(self.state.tick)
    }

    /// The coasting legs of a ship's way up to `until`: on from the conic it coasts on,
    /// and from each burn into orbit still to come, through spheres of influence. While
    /// a burn lasts, it is shown on the orbit it burns into.
    pub fn ship_legs(&self, id: ShipId, until: Tick) -> Vec<track::Leg> {
        let bodies = self.data.bodies();
        let mut legs = Vec::new();
        let Some(ship) = self.state.ships.get(id) else {
            return legs;
        };
        let clock = self.ship_clock(id);
        let burns = ship.burns();
        let next_burn = |after: Tick| {
            burns
                .iter()
                .map(|b| b.start)
                .find(|&s| s > after)
                .unwrap_or(until)
                .min(until)
        };
        if let Motion::Coasting { frame, conic, .. } = ship.motion
            && clock < until
        {
            track::coast(bodies, (frame, conic), clock, next_burn(clock), &mut legs);
        }
        for burn in burns {
            let Target::Conic { around, conic } = burn.to else {
                continue;
            };
            if burn.arrive <= clock {
                continue;
            }
            let start = burn.start.max(clock);
            if start >= until {
                break;
            }
            legs.push(track::Leg {
                frame: around,
                conic,
                from: start,
                to: burn.arrive.min(until),
            });
            let next = next_burn(burn.arrive);
            if burn.arrive < next {
                track::coast(bodies, (around, conic), burn.arrive, next, &mut legs);
            }
        }
        legs
    }

    /// `points` + 1 points of a ship's way from `from` to `until`, as far as it is known.
    pub fn ship_track(&self, id: ShipId, from: Tick, until: Tick, points: u64) -> Vec<PathPoint> {
        let span = until.saturating_sub(from);
        let legs = self.ship_legs(id, until);
        (0..=points.max(1))
            .map_while(|k| {
                let tick = from + span * k / points.max(1);
                let (frame, at) = self.ship_ahead_on(id, tick, &legs)?;
                Some(PathPoint { tick, frame, at })
            })
            .collect()
    }

    /// Close approaches of a ship's way, from now for `span` ticks or as far as it is
    /// known, to the bodies of its planet's system and to the ships in it; and where it
    /// crosses into other spheres of influence.
    pub fn intercepts(&self, id: ShipId, span: Tick) -> Intercepts {
        let now = self.state.tick;
        let bodies = self.data.bodies();
        let Some(ship) = self.state.ships.get(id) else {
            return Intercepts::default();
        };
        let home = insertion::system(bodies, ship.frame());
        let near: Vec<BodyId> = bodies
            .iter()
            .map(|(b, _)| b)
            .filter(|&b| home.is_some() && insertion::system(bodies, b) == home)
            .collect();
        let others: Vec<ShipId> = self
            .state
            .ships
            .iter()
            .filter(|(other, s)| *other != id && insertion::system(bodies, s.frame()) == home)
            .map(|(other, _)| other)
            .collect();
        let legs: BTreeMap<ShipId, Vec<track::Leg>> = others
            .iter()
            .chain([&id])
            .map(|&s| (s, self.ship_legs(s, now + span)))
            .collect();
        let ahead = |ship: ShipId, tick: Tick| self.ship_ahead_on(ship, tick, &legs[&ship]);
        track::intercepts(bodies, id, now, now + span, &near, &others, &ahead)
    }

    /// Throws away a ship's flight plans: something changed what it will do.
    fn forget_plans(&mut self, id: ShipId) {
        self.plans.remove(&id);
        self.ahead.remove(&id);
    }

    /// Starts the plans that follow those done that end at a horizon.
    fn plan_ahead(&mut self) {
        for (&id, plan) in &self.plans {
            if !plan.horizon || !plan.is_done() || self.ahead.contains_key(&id) {
                continue;
            }
            let (tick, ship) = plan.checkpoint(plan.end).expect("done");
            if tick == plan.end && ship.runs_every_tick(tick) {
                let next =
                    FlightPlan::start(&ship, tick, tick + AHEAD, true, Arc::clone(&self.data));
                self.ahead.insert(id, next);
                self.profile.plans_made += 1;
                self.profile.plan_ticks += AHEAD;
            }
        }
    }

    /// The flight that a ship on a route is on, started from now if it hasn't been yet.
    /// It may still be being run: its methods say which of them wait for that.
    pub fn flight_plan(&mut self, id: ShipId) -> Option<Arc<FlightPlan>> {
        let now = self.state.tick;
        self.bring_ship(id, now);
        if !self.plans.get(&id).is_some_and(|plan| plan.end > now) {
            self.make_plan(id, now);
        }
        self.plans.get(&id).cloned()
    }

    /// Runs a ship up to `to`, from the latest checkpoint of its flight plan if there is
    /// one that is closer.
    fn bring_ship(&mut self, id: ShipId, to: Tick) {
        let Some(mut clock) = self.ship_clocks.get(&id).copied() else {
            return;
        };
        let timer = Timer::start();
        let data = Arc::clone(&self.data);
        let Some(parts) = data.ships() else {
            return;
        };
        let bodies = data.bodies();
        if !self.state.ships.contains(id) {
            self.ship_clocks.remove(&id);
            return;
        }
        while clock < to {
            if !self.plans.contains_key(&id) {
                self.make_plan(id, clock);
            }
            let Some(plan) = self.plans.get(&id).cloned() else {
                break;
            };
            if plan.has_failed() {
                break;
            }
            let ship = self.state.ships.get_mut(id).expect("there");
            let target = to.min(plan.end);
            if target >= plan.start && plan.checkpoint_tick(target) > clock {
                let waits = Timer::start();
                if plan.reached() < target {
                    self.profile.plan_waits += 1;
                }
                let (tick, saved) = plan.checkpoint(target).expect("covered");
                self.profile.add(Span::WaitPlan, waits);
                *ship = saved;
                clock = tick;
                self.profile.checkpoints_restored += 1;
            }
            if plan.end >= to {
                break;
            }
            // A plan that ends before `to` with nothing due then, as for a ship flown by
            // hand: on to its end, and then from there with a new one.
            let (ran, docking) = ship.run(clock, plan.end, bodies, parts);
            self.profile.ship_ticks += ran;
            self.profile.docking_ticks += docking;
            self.work += plan.end.saturating_sub(clock);
            clock = clock.max(plan.end);
            match self.ahead.remove(&id) {
                Some(next) if next.start == plan.end => self.plans.insert(id, next),
                _ => self.plans.remove(&id),
            };
        }
        let ship = self.state.ships.get_mut(id).expect("there");
        let (ran, docking) = ship.run(clock, to, bodies, parts);
        if ran > 0 {
            self.profile.ships_brought += 1;
        }
        self.profile.ship_ticks += ran;
        self.profile.docking_ticks += docking;
        self.profile.add(Span::BringShip, timer);
        self.work += to.saturating_sub(clock);
        if to >= self.state.tick {
            self.ship_clocks.remove(&id);
        } else {
            self.ship_clocks.insert(id, to);
        }
    }

    /// Runs the flight that a ship is on, from `now` on, if it has to be run tick by
    /// tick: to where it is due on its route, or for a ship flown by hand (or turned by
    /// its rings), for [`AHEAD`] ticks.
    fn make_plan(&mut self, id: ShipId, now: Tick) {
        if self.data.ships().is_none() {
            return;
        }
        let Some(ship) = self.state.ships.get(id) else {
            return;
        };
        let is_flying = ship.route.as_ref().is_some_and(|r| {
            matches!(
                r.phase,
                Phase::Flying { .. } | Phase::Docking { .. } | Phase::Orbit { .. }
            )
        });
        let (end, horizon) = match ship.due() {
            Some(end) if end > now && is_flying => (end, false),
            _ if ship.runs_every_tick(now) => (now + AHEAD, true),
            _ => return,
        };
        let timer = Timer::start();
        let plan = FlightPlan::start(ship, now, end, horizon, Arc::clone(&self.data));
        self.plans.insert(id, plan);
        self.ahead.remove(&id);
        self.profile.plans_made += 1;
        self.profile.plan_ticks += end - now;
        self.profile.add(Span::MakePlan, timer);
    }

    /// Docks and leaves where ships on routes are due to at `now`. Returns every entity
    /// that may have changed.
    fn ship_events(&mut self, now: Tick) -> Vec<EntityId> {
        let due: Vec<ShipId> = self
            .state
            .ships
            .iter()
            .filter(|(_, ship)| ship.due() == Some(now))
            .map(|(id, _)| id)
            .collect();
        let mut touched = Vec::new();
        for id in due {
            self.bring_ship(id, now);
            let mut targets = self.state.ship_targets(id);
            if let (Some(schedule), _, mut ctx) = parts!(self) {
                schedule.prepare(now, &targets, &mut ctx);
            }
            let mut changed = Vec::new();
            let timer = Timer::start();
            self.state.ship_event(
                id,
                &self.data,
                &self.departures,
                &mut self.notices,
                &mut changed,
            );
            self.profile.add(Span::ShipRules, timer);
            // What it will ask when it has docked, looked for now on the workers.
            if let Some(question) = self.state.departure_after_docking(id) {
                self.departures.start(question, now, &self.data);
            }
            debug_assert!(changed.iter().all(|id| targets.contains(id)));
            touched.append(&mut targets);
            touched.append(&mut changed);
            self.forget_plans(id);
            // A flight is run in full as it starts.
            if self.behind || self.schedule.is_some() {
                self.make_plan(id, now);
            }
        }
        self.departures.forget_before(now);
        touched
    }

    /// Stage 1 of a step, for ships: those due to dock or leave do.
    fn ship_stage_events(&mut self, now: Tick) {
        let ids: Vec<ShipId> = self.state.ships.ids().collect();
        for id in ids {
            let mut touched = Vec::new();
            let before = self.state.ships.get(id).and_then(Ship::due);
            // The reference finds every departure itself.
            let none = Departures::default();
            self.state
                .ship_event(id, &self.data, &none, &mut self.notices, &mut touched);
            if before == Some(now) {
                self.forget_plans(id);
            }
        }
    }

    /// Then they move: after what is loose aboard, which feels them as they are at
    /// `now`.
    fn move_ships(&mut self, now: Tick) {
        let Some(parts) = self.data.ships() else {
            return;
        };
        let ids: Vec<ShipId> = self.state.ships.ids().collect();
        for id in ids {
            let ship = self.state.ships.get_mut(id).expect("listed");
            ship.advance(now, self.data.bodies(), parts);
        }
    }

    /// One tick of every bubble. Ships must be at `now`.
    fn move_things(&mut self, now: Tick) {
        let data = Arc::clone(&self.data);
        for (bubble, ids) in self.state.things.bubbles() {
            self.state.step_bubble(bubble, &ids, now, &data);
            self.profile.bubble_steps += 1;
        }
    }

    /// The same, for [`pass_to`](Self::pass_to): first brings along the ships with
    /// rings that something is in, as far as `t`.
    fn move_things_lazily(&mut self, t: Tick) {
        for (bubble, _) in self.state.things.bubbles() {
            if let Bubble::Ring { ship, .. } = bubble {
                self.ship_for_physics(ship, t);
            }
        }
        self.move_things(t);
    }

    /// Runs a ship up to `t`, during [`pass_to`](Self::pass_to), and leaves its clock
    /// there.
    fn ship_for_physics(&mut self, id: ShipId, t: Tick) {
        let clock = self
            .ship_clocks
            .get(&id)
            .copied()
            .unwrap_or(self.state.tick);
        let data = Arc::clone(&self.data);
        let (Some(parts), Some(ship)) = (data.ships(), self.state.ships.get_mut(id)) else {
            return;
        };
        if clock < t {
            let (ran, _) = ship.run(clock, t, data.bodies(), parts);
            self.profile.ship_ticks_for_physics += ran;
            self.work += t - clock;
        }
        self.ship_clocks.insert(id, t);
    }

    /// Every crate and robot. Always at the current tick, as bubbles never fall behind.
    pub fn things(&self) -> &Things {
        &self.state.things
    }

    /// The origin and axes of a bubble in the still frame, at the current tick.
    pub fn bubble_place(&mut self, bubble: Bubble) -> Option<(Vec3, Quat)> {
        let now = self.state.tick;
        if let Bubble::Ring { ship, .. } = bubble {
            self.bring_ship(ship, now);
        }
        self.state.bubble_place(bubble, now, &self.data)
    }

    /// What a thing feels, along the axes of its bubble, in mm per tick².
    pub fn felt(&mut self, id: ThingId) -> Option<Vec3> {
        let now = self.state.tick;
        if let Some(Bubble::Ring { ship, .. }) = self.state.things.get(id).map(|t| t.bubble) {
            self.bring_ship(ship, now);
        }
        self.state.felt(id, now, &self.data)
    }

    /// Returns every entity that may have changed.
    fn apply_commands(&mut self, now: Tick) -> Vec<EntityId> {
        let timer = Timer::start();
        let mut touched = Vec::new();
        while let Some(entry) = self.state.queue.first_entry() {
            let (tick, player, seq) = *entry.key();
            if tick > now {
                break;
            }
            let cmd = entry.remove();
            // A command may change a bubble: what rested may not any longer.
            self.state.things.wake();
            let ship = cmd.ship();
            if let Some(ship) = ship {
                self.bring_ship(ship, now);
                self.forget_plans(ship);
            }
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
            // A ship steered by hand is run ahead from now, as a flight on a route is.
            if let Some(ship) = ship
                && (self.behind || self.schedule.is_some())
            {
                self.make_plan(ship, now);
            }
            self.outcomes.push(Outcome {
                tick,
                player,
                seq,
                result,
            });
        }
        self.profile.add(Span::Commands, timer);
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
            Command::BuildShip { .. } => vec![],
            Command::RemoveShip { ship } => {
                let mut targets = self.ship_targets(ship);
                let hold = self.ships.get(ship).and_then(|ship| ship.hold);
                if let Some(hold) = hold {
                    let ins = self.links.ins(hold).into_iter().flatten().map(|p| p.entity);
                    let outs = self
                        .links
                        .outs(hold)
                        .into_iter()
                        .flatten()
                        .map(|p| p.entity);
                    targets.extend(ins.chain(outs));
                }
                targets
            }
            Command::SetRoute {
                ship, ref stops, ..
            } => {
                let mut targets = self.ship_targets(ship);
                targets.extend(stops.iter().map(|stop| stop.pad));
                targets
            }
            Command::SetDriveMode { ship, .. }
            | Command::TakeControl { ship }
            | Command::ReleaseControl { ship }
            | Command::Steer { ship, .. }
            | Command::SetOrbit { ship, .. } => self.ship_targets(ship),
            Command::SetSpin { .. }
            | Command::Drop { .. }
            | Command::Walk { .. }
            | Command::RemoveThing { .. } => vec![],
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
                let mut entity = Entity::new(kind);
                // A drill mines what is under it.
                if kind == BuildingKind::MiningDrill {
                    let ore = layout::deposit_under(&grid, &placement, data);
                    let recipe = ore.and_then(|ore| data.mining_recipe(ore));
                    entity.set_recipe(recipe.ok_or(Rejection::NoDeposit)?, data);
                }
                let id = self.entities.insert(entity);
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
                if self.ships.with_hold(id).is_some() {
                    return Err(Rejection::WrongBuilding);
                }
                self.remove_entity(id, data, touched)?;
            }
            Command::BuildShip { .. }
            | Command::RemoveShip { .. }
            | Command::SetRoute { .. }
            | Command::SetDriveMode { .. }
            | Command::TakeControl { .. }
            | Command::ReleaseControl { .. }
            | Command::Steer { .. }
            | Command::SetSpin { .. }
            | Command::SetOrbit { .. } => return self.apply_ship(cmd, data, touched),
            Command::Drop { .. } | Command::Walk { .. } | Command::RemoveThing { .. } => {
                return self.apply_thing(cmd, data);
            }
            Command::SetRecipe { machine, recipe } => {
                let entity = self
                    .entities
                    .get_mut(machine)
                    .ok_or(Rejection::NoSuchEntity)?;
                let Entity::Machine(m) = entity else {
                    return Err(Rejection::WrongBuilding);
                };
                let found = data.recipe(recipe).ok_or(Rejection::NoSuchRecipe)?;
                if m.kind != found.made_in {
                    return Err(Rejection::WrongBuilding);
                }
                // A drill on the ground only mines what is under it.
                if m.kind == BuildingKind::MiningDrill
                    && let Some(ore) = self.layout.deposit(machine, data)
                    && found.outputs.iter().any(|stack| Some(stack.item) != ore)
                {
                    return Err(Rejection::NoDeposit);
                }
                if m.recipe != Choice::Set(recipe) {
                    // One that picked this recipe keeps what it has.
                    let kept = m.recipe.id() == Some(recipe);
                    let lost = if kept {
                        Vec::new()
                    } else {
                        entity.contents(data)
                    };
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

    /// Removes any entity, with its links and its contents.
    pub(crate) fn remove_entity(
        &mut self,
        id: EntityId,
        data: &GameData,
        touched: &mut Vec<EntityId>,
    ) -> Result<(), Rejection> {
        let entity = self.entities.remove(id).ok_or(Rejection::NoSuchEntity)?;
        touched.push(id);
        let (ins, outs) = (self.links.ins(id), self.links.outs(id));
        touched.extend(ins.iter().flatten().map(|from| from.entity));
        touched.extend(outs.iter().flatten().map(|to| to.entity));
        self.links.remove_entity(id);
        self.layout.remove(id);
        self.discard(entity.contents(data));
        Ok(())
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
