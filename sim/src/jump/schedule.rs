//! Cuts the world into islands and keeps them in step with each other.
//!
//! An island is everything joined by links, up to the storages at its edges.
//! While a storage is *loose* (neither nearly empty nor nearly full, and not
//! about to receive a new kind of item) the islands on its two sides can't
//! affect each other. Each loose storage has a contract: a tick up to which that
//! is certain. Every island runs on its own clock, as far as its contracts
//! allow. When one ends, only the two islands that share it are brought to that
//! tick, to renew it or, if the storage got close to a limit, to merge them
//! until it has slack again. The storage is then *tied*.
//!
//! Contracts are settled in the order they end, so no island ever runs past
//! the end of one. Both islands can always be brought to the tick they need.
//!
//! [`pass`](Schedule::pass) settles contracts and leaves every other island where it
//! is. One is only run further when something needs it: a command is about to change
//! it, it is looked at, or it may have a notice to give. So time costs nothing where
//! nobody looks and nothing changes. [`settle`](Schedule::settle) brings all of them
//! to the same tick.
//!
//! None of this is part of the world's state. It can be thrown away and rebuilt
//! at any tick, and never affects a result.

use super::cycle::{Flow, Limit};
use super::island::{Ctx, Island};
use crate::data::ItemId;
use crate::maths_types::time::Tick;
use crate::objects::{Entity, EntityId, Side, Storage};
use crate::world::entities::Entities;
use crate::world::links::Links;
use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};

/// A storage is cut when its sides can run apart for at least this many ticks,
/// and tied when they can't for `MIN_LOOSE`. The gap stops it flapping.
const MIN_CUT: Tick = 64;
const MIN_LOOSE: Tick = 16;

/// Added to every kind in a loose storage while its islands' clocks differ. The
/// true counts never go below one, but without this they could seem to when the
/// island that takes items runs first.
const LOAN: u64 = 1 << 40;

/// How long to wait before the first review of a new island, in which its tied
/// storages may be cut. The wait doubles every time.
const FIRST_REVIEW: Tick = 1024;

/// Half of a storage, or the whole of anything else (as `Side::In`).
type Part = (EntityId, Side);

#[derive(Clone, Debug, Default)]
pub(crate) struct Schedule {
    islands: BTreeMap<u32, Island>,
    next_key: u32,
    home: BTreeMap<Part, u32>,
    loose: BTreeSet<EntityId>,
    /// Storages to leave tied for now.
    uncut: BTreeMap<EntityId, Uncut>,
    /// Entities to run every tick.
    ticked: BTreeSet<EntityId>,
    /// When the contract of each loose storage ends.
    contracts: BTreeMap<EntityId, Tick>,
    /// When to review each island that has storages that might be cut, and how
    /// long it has waited for that.
    reviews: BTreeMap<u32, (Tick, Tick)>,
    /// The first tick in which each island might give a notice.
    notices: BTreeMap<u32, Tick>,
    /// The three above, in order.
    events: BTreeSet<(Tick, Event)>,
    /// Whether loose storages have their loan, which they do from `pass` to `settle`.
    lent: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Event {
    ContractEnds(EntityId),
    Review(u32),
    /// Has to be the last for its tick, because it runs that tick: contracts that
    /// end there must have been renewed.
    Notice(u32),
}

/// What is known about an island, for display.
pub(crate) struct Info<'a> {
    pub island: &'a Island,
    /// Its storages shared with another island, and when their contracts end.
    pub contracts: Vec<(EntityId, Tick)>,
}

/// Why a storage that has slack isn't worth cutting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Uncut {
    /// Other kinds may arrive. Worth another try once it holds more kinds than
    /// it did, which was this many.
    NewKind(usize),
    /// Its sides are also joined some other way. Worth another try together
    /// with another storage, which may be that other way.
    Joined,
}

impl Schedule {
    pub fn new(now: Tick, links: &Links, ctx: &mut Ctx, ticked: BTreeSet<EntityId>) -> Self {
        let mut schedule = Self {
            ticked,
            ..Self::default()
        };
        let all: Vec<EntityId> = ctx.entities.iter().map(|(id, _)| id).collect();
        schedule.touch(now, &all, links, ctx);
        schedule
    }

    pub fn islands(&self) -> impl Iterator<Item = Info<'_>> {
        self.islands.values().map(|island| {
            let shared = island.storages().iter();
            let contract = |&(id, _): &Part| Some((id, *self.contracts.get(&id)?));
            Info {
                island,
                contracts: shared.filter_map(contract).collect(),
            }
        })
    }

    /// Brings the islands around some entities to clock `now` and ends all their
    /// contracts, so that a command can change them. They have to be given to
    /// [`touch`](Self::touch) afterwards, whether or not it did.
    pub fn prepare(&mut self, now: Tick, ids: &[EntityId], ctx: &mut Ctx) {
        for key in self.keys_of(ids.iter().flat_map(both_sides)) {
            self.release(key, now, ctx);
        }
    }

    /// Brings whatever an entity is in to clock `now`, and returns its state.
    pub fn observe<'a>(&mut self, id: EntityId, now: Tick, mut ctx: Ctx<'a>) -> Cow<'a, Entity> {
        for key in self.keys_of(both_sides(&id)) {
            self.island(key).run(&mut ctx, now);
        }
        let entities: &'a Entities = ctx.entities;
        let entity = &entities[id];
        if !self.lent || !self.contracts.contains_key(&id) {
            return Cow::Borrowed(entity);
        }
        let mut entity = entity.clone();
        if let Some(storage) = entity.as_storage_mut() {
            change_loan(storage, false);
        }
        Cow::Owned(entity)
    }

    /// Brings the islands of some entities closer to clock `now`, until about `work`
    /// is done. Returns what is left of that.
    pub fn catch_up(
        &mut self,
        ids: impl IntoIterator<Item = EntityId>,
        now: Tick,
        mut work: u64,
        ctx: &mut Ctx,
    ) -> u64 {
        for id in ids {
            for part in both_sides(&id) {
                let Some(&key) = self.home.get(&part) else {
                    continue;
                };
                if work == 0 {
                    return 0;
                }
                work = self.island(key).run_within(ctx, now, work);
            }
        }
        work
    }

    fn keys_of(&self, parts: impl IntoIterator<Item = Part>) -> BTreeSet<u32> {
        let keys = parts.into_iter().map(|part| self.home.get(&part).copied());
        keys.flatten().collect()
    }

    /// Ends all contracts of an island, with it and the islands it shares them with
    /// at clock `now`.
    fn release(&mut self, key: u32, now: Tick, ctx: &mut Ctx) {
        for (id, _) in self.islands[&key].storages().to_vec() {
            if self.contracts.contains_key(&id) {
                self.run_neighbours(id, now, ctx);
                self.end_contract(id, ctx);
            }
        }
        self.island(key).run(ctx, now);
    }

    /// Rebuilds the islands around entities that a command changed. Both ends
    /// of every added or removed link must be among them.
    pub fn touch(&mut self, now: Tick, touched: &[EntityId], links: &Links, ctx: &mut Ctx) {
        for id in touched {
            self.uncut.remove(id);
        }
        self.recut(now, touched, BTreeSet::new(), links, ctx);
    }

    /// Settles whatever is due before clock `until`. After that every island may be
    /// run up to it, but most are still behind.
    pub fn pass(&mut self, until: Tick, links: &Links, ctx: &mut Ctx) {
        self.lend(true, ctx);
        while let Some(&(now, event)) = self.events.first()
            && now < until
        {
            match event {
                Event::ContractEnds(id) => {
                    self.run_neighbours(id, now, ctx);
                    self.end_contract(id, ctx);
                    if !self.make_contract(id, now, ctx) {
                        self.recut(now, &[id], BTreeSet::from([id]), links, ctx);
                    }
                }
                Event::Review(key) => {
                    self.island(key).run(ctx, now);
                    let cuttable = self.review(key, now, links, ctx);
                    if !cuttable.is_empty() {
                        self.recut(now, &cuttable, BTreeSet::new(), links, ctx);
                    }
                }
                Event::Notice(key) => {
                    self.island(key).run(ctx, now + 1);
                    self.expect_notice(key, ctx);
                }
            }
        }
    }

    /// Runs every island up to clock `now`, to which `pass` must have come.
    pub fn settle(&mut self, now: Tick, ctx: &mut Ctx) {
        for island in self.islands.values_mut() {
            island.run(ctx, now);
        }
        self.lend(false, ctx);
    }

    /// Plans when to look whether an island has a notice to give.
    fn expect_notice(&mut self, key: u32, ctx: &Ctx) {
        self.forget_notice(key);
        if let Some(at) = self.islands[&key].next_notice(ctx) {
            self.notices.insert(key, at);
            self.events.insert((at, Event::Notice(key)));
        }
    }

    fn forget_notice(&mut self, key: u32) {
        if let Some(at) = self.notices.remove(&key) {
            self.events.remove(&(at, Event::Notice(key)));
        }
    }

    fn island(&mut self, key: u32) -> &mut Island {
        self.islands.get_mut(&key).expect("a live island")
    }

    /// Brings the islands on both sides of a loose storage to clock `now`.
    fn run_neighbours(&mut self, id: EntityId, now: Tick, ctx: &mut Ctx) {
        for side in [Side::In, Side::Out] {
            let key = self.home[&(id, side)];
            self.island(key).run(ctx, now);
        }
    }

    /// Cuts the islands around `touched` afresh, tying the storages in `tie`,
    /// and makes contracts for the result.
    fn recut(
        &mut self,
        now: Tick,
        touched: &[EntityId],
        mut tie: BTreeSet<EntityId>,
        links: &Links,
        ctx: &mut Ctx,
    ) {
        let mut parts: Vec<Part> = touched.iter().flat_map(both_sides).collect();
        while !parts.is_empty() {
            // What these islands do from now on may change, so all their
            // contracts end, and the islands they share them with must be here.
            for key in self.keys_of(parts.iter().copied()) {
                self.release(key, now, ctx);
                self.forget_notice(key);
                if let Some((at, _)) = self.reviews.remove(&key) {
                    self.events.remove(&(at, Event::Review(key)));
                }
            }

            let new = self.rebuild(now, std::mem::take(&mut parts), &tie, links, ctx);
            for key in new {
                for (id, side) in self.islands[&key].storages().to_vec() {
                    let is_shared = side != Side::Both && self.loose.contains(&id);
                    if is_shared
                        && !self.contracts.contains_key(&id)
                        && !self.make_contract(id, now, ctx)
                        && tie.insert(id)
                    {
                        parts.extend(both_sides(&id));
                    }
                }
                // Cutting was considered just now.
                self.review(key, now, links, ctx);
                self.expect_notice(key, ctx);
            }
        }
    }

    fn end_contract(&mut self, id: EntityId, ctx: &mut Ctx) {
        if let Some(end) = self.contracts.remove(&id) {
            self.events.remove(&(end, Event::ContractEnds(id)));
            if self.lent {
                change_loan_of(id, false, ctx);
            }
        }
    }

    /// Makes the contract of a loose storage whose islands are both at clock
    /// `now`. Returns false if it has to be tied instead.
    fn make_contract(&mut self, id: EntityId, now: Tick, ctx: &mut Ctx) -> bool {
        let Some(storage) = ctx.entities[id].as_storage() else {
            return false;
        };
        let [from, to] = [Side::In, Side::Out].map(|side| &self.islands[&self.home[&(id, side)]]);
        debug_assert_eq!((from.clock(), to.clock()), (now, now));
        let none = BTreeSet::new();
        let arriving = from.arriving(id).unwrap_or(&none);
        let is_new = |kind: &ItemId| !storage.items.contains_key(kind);
        if storage.filter.is_none() && arriving.iter().any(is_new) {
            let held = storage.items.len();
            self.uncut.insert(id, Uncut::NewKind(held));
            return false;
        }
        let capacity = ctx.data.storage_capacity();
        let (put, taken) = (from.flow(id, Side::In), to.flow(id, Side::Out));
        let safe = storage.safe_ticks(capacity, &put, &taken, arriving);
        if safe < MIN_LOOSE {
            return false;
        }
        // The flows may not stay as they are for longer than this.
        let steady = [from, to].map(|island| island.steady_until().unwrap_or(Tick::MAX));
        let end = (now.saturating_add(safe.min(LOAN)))
            .min(steady[0])
            .min(steady[1]);
        self.contracts.insert(id, end);
        self.events.insert((end, Event::ContractEnds(id)));
        if self.lent {
            change_loan_of(id, true, ctx);
        }
        true
    }

    /// Looks for storages to cut in an island at clock `now`, and decides when
    /// to look again.
    fn review(&mut self, key: u32, now: Tick, links: &Links, ctx: &Ctx) -> Vec<EntityId> {
        let waited = match self.reviews.remove(&key) {
            Some((at, waited)) => {
                self.events.remove(&(at, Event::Review(key)));
                waited * 2
            }
            None => FIRST_REVIEW,
        };
        let island = &self.islands[&key];
        let mut candidates = false;
        let mut cuttable = Vec::new();
        for &(id, side) in island.storages() {
            let Some(storage) = ctx.entities[id].as_storage() else {
                continue;
            };
            if side != Side::Both || !is_between(id, links) {
                continue;
            }
            let can_cut = can_cut(storage, ctx);
            match self.uncut.get(&id) {
                Some(&Uncut::NewKind(held)) if held == storage.items.len() => continue,
                // Once it runs low, filling up again is a new chance.
                Some(Uncut::Joined) if can_cut => continue,
                Some(Uncut::Joined) => _ = self.uncut.remove(&id),
                _ => {}
            }
            candidates = true;
            if can_cut {
                cuttable.push(id);
            }
        }
        // A known loop is as cheap as can be, so leave the island alone until
        // it ends.
        let steady_until = island.steady_until();
        if steady_until.is_some() {
            cuttable.clear();
        }
        if candidates {
            let at = steady_until.unwrap_or(now.saturating_add(waited));
            self.reviews.insert(key, (at, waited));
            self.events.insert((at, Event::Review(key)));
        }
        cuttable
    }

    fn lend(&mut self, lent: bool, ctx: &mut Ctx) {
        if std::mem::replace(&mut self.lent, lent) == lent {
            return;
        }
        for &id in self.contracts.keys() {
            change_loan_of(id, lent, ctx);
        }
    }

    /// Dissolves the islands that contain any of `parts` and cuts what they
    /// held afresh. Returns the keys of the new islands.
    fn rebuild(
        &mut self,
        now: Tick,
        parts: Vec<Part>,
        tie: &BTreeSet<EntityId>,
        links: &Links,
        ctx: &Ctx,
    ) -> Vec<u32> {
        let gone = self.keys_of(parts.iter().copied());
        let mut free: BTreeSet<Part> = parts.into_iter().collect();
        for key in &gone {
            for (id, side) in self.islands.remove(key).expect("a live island").members() {
                match side {
                    Side::Both => free.extend([(id, Side::In), (id, Side::Out)]),
                    side => _ = free.insert((id, side)),
                }
            }
        }
        for part in &free {
            self.home.remove(part);
        }
        let storage = |id| ctx.entities.get(id).and_then(Entity::as_storage);
        let is_storage = |id| storage(id).is_some();
        free.retain(|&(id, side)| {
            ctx.entities.get(id).is_some() && (side == Side::In || is_storage(id))
        });

        for &(id, _) in free.iter().filter(|part| part.1 == Side::Out) {
            // With only one half free, the storage stays as it is.
            if !free.contains(&(id, Side::In)) {
                continue;
            }
            let Some(storage) = storage(id) else {
                continue;
            };
            let held_back = self.uncut.get(&id) == Some(&Uncut::NewKind(storage.items.len()));
            let cut =
                is_between(id, links) && !held_back && !tie.contains(&id) && can_cut(storage, ctx);
            if cut {
                self.loose.insert(id);
            } else {
                self.loose.remove(&id);
            }
        }
        self.loose.retain(|&id| is_storage(id));

        let mut new = Vec::new();
        while let Some(first) = free.pop_first() {
            let mut found = vec![first];
            let mut next = 0;
            while let Some(&(id, side)) = found.get(next) {
                next += 1;
                let storage = is_storage(id);
                let mut reach = |part: Part| {
                    if free.remove(&part) {
                        found.push(part);
                    }
                };
                if side == Side::In {
                    for from in links.ins(id).into_iter().flatten() {
                        let side = if is_storage(from.entity) {
                            Side::Out
                        } else {
                            Side::In
                        };
                        reach((from.entity, side));
                    }
                }
                if side == Side::Out || !storage {
                    for to in links.outs(id).into_iter().flatten() {
                        reach((to.entity, Side::In));
                    }
                }
                if storage && !self.loose.contains(&id) {
                    reach((
                        id,
                        if side == Side::In {
                            Side::Out
                        } else {
                            Side::In
                        },
                    ));
                }
            }
            new.push(self.add_island(now, found, links, ctx));
        }
        new
    }

    fn add_island(&mut self, now: Tick, mut parts: Vec<Part>, links: &Links, ctx: &Ctx) -> u32 {
        let key = self.next_key;
        self.next_key += 1;
        parts.sort();
        self.home.extend(parts.iter().map(|&part| (part, key)));
        let mut members: Vec<(EntityId, Side)> = Vec::with_capacity(parts.len());
        for (id, side) in parts {
            if ctx.entities[id].as_storage().is_none() {
                members.push((id, Side::Both));
            } else if let Some(last) = members.last_mut().filter(|last| last.0 == id) {
                last.1 = Side::Both;
                // Its sides are also joined some other way.
                if self.loose.remove(&id) {
                    self.uncut.insert(id, Uncut::Joined);
                }
            } else {
                members.push((id, side));
            }
        }
        let is_ticked = |id| self.ticked.contains(&id);
        let island = Island::new(now, &members, links, is_ticked, ctx);
        self.islands.insert(key, island);
        key
    }
}

fn both_sides(id: &EntityId) -> [Part; 2] {
    [(*id, Side::In), (*id, Side::Out)]
}

/// Whether both sides of a storage are linked to something.
fn is_between(id: EntityId, links: &Links) -> bool {
    links.ins(id)[0].is_some() && links.outs(id)[0].is_some()
}

fn can_cut(storage: &Storage, ctx: &Ctx) -> bool {
    let gives = |item| storage.items.contains_key(&item);
    // Neither flows nor arriving kinds are known until there are islands again.
    let (any, kinds) = (Flow::Unknown(Limit::PORT), BTreeSet::new());
    let safe = storage.safe_ticks(ctx.data.storage_capacity(), &any, &any, &kinds);
    !storage.items.is_empty() && storage.filter.is_none_or(gives) && safe >= MIN_CUT
}

fn change_loan_of(id: EntityId, lend: bool, ctx: &mut Ctx) {
    if let Some(storage) = ctx.entities[id].as_storage_mut() {
        change_loan(storage, lend);
    }
}

fn change_loan(storage: &mut Storage, lend: bool) {
    for count in storage.items.values_mut() {
        if lend {
            *count += LOAN;
        } else if *count >= LOAN {
            // A kind held back by a filter may have arrived since the loan.
            *count -= LOAN;
        }
    }
}
