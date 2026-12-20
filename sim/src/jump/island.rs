//! Runs one island event by event.
//!
//! An island uses the same [`Entity`] rules as the per-tick reference, but
//! only looks at an entity on ticks where something about it can change:
//! straight after it changed, and at its own [timers](Entity::next_timer).
//! Between those ticks nothing happens, so the clock can leap over them.
//!
//! It also watches for the island coming back to a situation it was in before,
//! and then skips whole repeats of that loop: see [`cycle`].

use super::cycle::{self, Bound, Limit, Moves, Rate, Skip};
use crate::data::{GameData, ItemId};
use crate::maths_types::time::Tick;
use crate::objects::{Entity, EntityId, Flow, Side, Timers};
use crate::world::ItemTotals;
use crate::world::entities::Entities;
use crate::world::links::{Links, MAX_PORTS};
use crate::world::notice::{About, Notice};
use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

/// The parts of the world an island works on.
pub(crate) struct Ctx<'a> {
    pub entities: &'a mut Entities,
    pub totals: &'a mut BTreeMap<ItemId, ItemTotals>,
    pub data: &'a GameData,
    pub notices: &'a mut Vec<Notice>,
    /// Counts updates of entities, as a measure of what all this costs.
    pub work: &'a mut u64,
}

/// A port of another node in the same island.
type Peer = Option<(u32, u8)>;

#[derive(Clone, Debug)]
struct Node {
    id: EntityId,
    side: Side,
    outs: [Peer; MAX_PORTS],
    ins: [Peer; MAX_PORTS],
    /// The latest tick this node is, or was, due to run at.
    awake_at: Option<Tick>,
    ran_at: Option<Tick>,
    /// Timers already in the queue, so that they aren't queued again.
    timers: Timers,
}

/// An earlier situation that the island may come back to.
#[derive(Clone, Debug)]
struct Checkpoint {
    at: Tick,
    /// A node that had just changed. Only when it has just changed again can
    /// this be the same point of a loop.
    anchor: usize,
    entities: Vec<Entity>,
}

/// What an island has done since its checkpoint.
#[derive(Clone, Debug, Default)]
struct Tally {
    produced: BTreeMap<ItemId, u64>,
    consumed: BTreeMap<ItemId, u64>,
    /// By node, for storages.
    moves: BTreeMap<usize, Moves>,
    /// Whether it gave a notice. Skipping would lose those of later loops.
    gave_notice: bool,
}

/// A loop the island is certain to stay in until `until`, as long as no
/// storage it shares with another island runs empty or full.
#[derive(Clone, Debug)]
struct Steady {
    period: Tick,
    until: Tick,
    moves: BTreeMap<EntityId, Moves>,
}

#[derive(Clone, Debug)]
pub(crate) struct Island {
    clock: Tick,
    nodes: Vec<Node>,
    /// Whether it has something that can't be predicted. Then no loop is ever certain
    /// to go on. Everything in it still sleeps until something it waits for changes.
    ticked: bool,
    /// Nodes due at `clock`.
    awake: Vec<u32>,
    due: BinaryHeap<Reverse<(Tick, u32)>>,
    /// The storages among the nodes.
    storages: Vec<(EntityId, Side)>,
    /// Kinds of item that can ever reach each storage whose In side is here.
    arriving: BTreeMap<EntityId, BTreeSet<ItemId>>,
    /// The fastest each storage that is shared with another island can be
    /// filled or emptied from here.
    limits: BTreeMap<EntityId, Limit>,
    /// Kept between ticks only to reuse its memory.
    running: Vec<u32>,

    checkpoint: Option<Checkpoint>,
    tally: Tally,
    /// Node runs since the checkpoint, and how many to allow before giving up
    /// on it. Doubling the limit finds any loop in time proportional to its
    /// length plus that of the run-up to it.
    work: u64,
    patience: u64,
    steady: Option<Steady>,
}

impl Island {
    /// `members` must be closed under links, except across the sides of a
    /// storage, and in ID order.
    pub fn new(
        clock: Tick,
        members: &[(EntityId, Side)],
        links: &Links,
        is_ticked: impl Fn(EntityId) -> bool,
        ctx: &Ctx,
    ) -> Self {
        let index = |id: EntityId| members.binary_search_by_key(&id, |m| m.0).ok();
        let peer = |id, port| index(id).map(|i| (i as u32, port));
        let nodes: Vec<Node> = members
            .iter()
            .map(|&(id, side)| {
                let outs = links
                    .outs(id)
                    .map(|to| to.and_then(|p| peer(p.entity, p.port)));
                let ins = links
                    .ins(id)
                    .map(|from| from.and_then(|p| peer(p.entity, p.port)));
                Node {
                    id,
                    side,
                    // The other side's links belong to the other island.
                    outs: if side == Side::In {
                        Default::default()
                    } else {
                        outs
                    },
                    ins: if side == Side::Out {
                        Default::default()
                    } else {
                        ins
                    },
                    awake_at: None,
                    ran_at: None,
                    timers: [None; 2],
                }
            })
            .collect();
        let ticked = nodes.iter().any(|node| is_ticked(node.id));
        let mut island = Self {
            clock,
            storages: (nodes.iter())
                .filter(|node| ctx.entities[node.id].as_storage().is_some())
                .map(|node| (node.id, node.side))
                .collect(),
            arriving: arriving_kinds(&nodes, ctx),
            limits: limits(&nodes, ctx),
            running: Vec::new(),
            patience: first_patience(nodes.len()),
            nodes,
            ticked,
            awake: Vec::new(),
            due: BinaryHeap::new(),
            checkpoint: None,
            tally: Tally::default(),
            work: 0,
            steady: None,
        };
        island.wake_all();
        island
    }

    pub fn clock(&self) -> Tick {
        self.clock
    }

    pub fn members(&self) -> impl Iterator<Item = (EntityId, Side)> + '_ {
        self.nodes.iter().map(|node| (node.id, node.side))
    }

    pub fn storages(&self) -> &[(EntityId, Side)] {
        &self.storages
    }

    pub fn is_ticked(&self) -> bool {
        self.ticked
    }

    /// Length of the loop the island is in, if one is known.
    pub fn period(&self) -> Option<Tick> {
        self.steady().map(|steady| steady.period)
    }

    /// The last tick up to which a steady [`flow`](Self::flow) holds.
    pub fn steady_until(&self) -> Option<Tick> {
        if self.is_quiet() {
            return Some(Tick::MAX);
        }
        self.steady().map(|steady| steady.until)
    }

    pub fn arriving(&self, storage: EntityId) -> Option<&BTreeSet<ItemId>> {
        self.arriving.get(&storage)
    }

    /// What the island puts into (`Side::In`) or takes out of a storage.
    pub fn flow(&self, storage: EntityId, side: Side) -> cycle::Flow {
        if self.is_quiet() {
            return cycle::Flow::Steady(Rate {
                period: 1,
                items: BTreeMap::new(),
            });
        }
        let Some(steady) = self.steady() else {
            let limit = self.limits.get(&storage).copied();
            return cycle::Flow::Unknown(limit.unwrap_or(Limit::PORT));
        };
        let moves = steady.moves.get(&storage).cloned().unwrap_or_default();
        cycle::Flow::Steady(Rate {
            period: steady.period,
            items: match side {
                Side::In => moves.put,
                _ => moves.taken,
            },
        })
    }

    fn steady(&self) -> Option<&Steady> {
        self.steady.as_ref().filter(|s| s.until > self.clock)
    }

    /// Nothing will ever happen here without a command.
    fn is_quiet(&self) -> bool {
        self.awake.is_empty() && self.due.is_empty() && !self.ticked
    }

    /// The next tick at which anything can happen, if nothing outside changes.
    fn next_activity(&self) -> Option<Tick> {
        if self.awake.is_empty() {
            self.due.peek().map(|due| due.0.0.max(self.clock))
        } else {
            Some(self.clock)
        }
    }

    /// A tick before which the island won't give any notice. `None` if it never will.
    /// Remains true when the island is run further.
    pub fn next_notice(&self, ctx: &Ctx) -> Option<Tick> {
        let next = self.next_activity()?;
        let capacity = ctx.data.storage_capacity();
        let fills_in = (self.nodes.iter())
            .filter(|node| node.side == Side::Both)
            .filter_map(|node| {
                let is_fed = node.ins.iter().any(Option::is_some);
                let storage = ctx.entities[node.id].as_storage()?;
                storage.fills_in(capacity, is_fed)
            })
            .min()?;
        let earliest = next.saturating_add(fills_in - 1);
        let steady = self.steady().map_or(0, |steady| steady.until);
        Some(earliest.max(steady)).filter(|&tick| tick < Tick::MAX)
    }

    /// Advances to clock `until`: every tick before it has then been run.
    pub fn run(&mut self, ctx: &mut Ctx, until: Tick) {
        self.run_within(ctx, until, u64::MAX);
    }

    /// Like [`run`](Self::run), but stops early after updating about `work` entities.
    /// Returns how many it had left.
    pub fn run_within(&mut self, ctx: &mut Ctx, until: Tick, work: u64) -> u64 {
        let limit = ctx.work.saturating_add(work);
        while self.clock < until && *ctx.work < limit {
            self.clock = self.next_activity().map_or(until, |next| next.min(until));
            if self.clock == until {
                break;
            }
            self.tick(ctx);
            if !self.ticked {
                self.look_for_loop(ctx, until);
            }
        }
        limit.saturating_sub(*ctx.work)
    }

    fn wake(&mut self, node: u32, at: Tick) {
        let awake_at = &mut self.nodes[node as usize].awake_at;
        if *awake_at != Some(at) {
            *awake_at = Some(at);
            self.awake.push(node);
        }
    }

    /// Waking a node needlessly is harmless: running it changes nothing.
    fn wake_all(&mut self) {
        self.due.clear();
        self.awake.clear();
        for node in &mut self.nodes {
            node.awake_at = None;
            node.timers = [None; 2];
        }
        for node in 0..self.nodes.len() as u32 {
            self.wake(node, self.clock);
        }
    }

    /// The same three stages as [`World::step`](crate::World::step), for the
    /// nodes that are awake and the links that touch them.
    fn tick(&mut self, ctx: &mut Ctx) {
        let now = self.clock;
        while let Some(&Reverse((at, node))) = self.due.peek()
            && at <= now
        {
            self.due.pop();
            self.wake(node, now);
        }
        // From here on, `self.awake` collects the nodes for the next tick.
        let mut running = std::mem::take(&mut self.running);
        std::mem::swap(&mut running, &mut self.awake);
        self.work += running.len() as u64;
        *ctx.work += running.len() as u64;
        self.clock = now + 1;

        let mut flow = Flow::default();
        for &n in &running {
            let node = &mut self.nodes[n as usize];
            node.ran_at = Some(now);
            let linked = |port: u8| node.outs[usize::from(port)].is_some();
            if ctx.entities[node.id].update(now, ctx.data, node.side, linked, &mut flow) {
                self.wake(n, now + 1);
            }
            if std::mem::take(&mut flow.filled) {
                let about = About::StorageFull(self.nodes[n as usize].id);
                ctx.notices.push(Notice { tick: now, about });
                self.tally.gave_notice = true;
            }
        }
        for (item, count) in flow.produced {
            ctx.totals.entry(item).or_default().produced += count;
            *self.tally.produced.entry(item).or_default() += count;
        }
        for (item, count) in flow.consumed {
            ctx.totals.entry(item).or_default().consumed += count;
            *self.tally.consumed.entry(item).or_default() += count;
        }

        let mut moves = Vec::new();
        let data = ctx.data;
        let mut consider = |from: (u32, u8), to: (u32, u8)| {
            let source = &ctx.entities[self.nodes[from.0 as usize].id];
            let target = &ctx.entities[self.nodes[to.0 as usize].id];
            if let Some(item) = source.offers(from.1, now, ctx.data)
                && target.accepts(to.1, item, now, ctx.data)
            {
                moves.push((from, to));
            }
        };
        for &n in &running {
            let node = &self.nodes[n as usize];
            for (port, to) in (0..).zip(node.outs) {
                if let Some(to) = to {
                    consider((n, port), to);
                }
            }
            for (port, from) in (0..).zip(node.ins) {
                // If the source ran too, the link was considered from there.
                if let Some(from) = from
                    && self.nodes[from.0 as usize].ran_at != Some(now)
                {
                    consider(from, (n, port));
                }
            }
        }
        for (from, to) in moves {
            let item = self.entity(ctx, from.0).take(from.1, now, data);
            let item = item.expect("the item was offered");
            if self.entity(ctx, from.0).as_storage().is_some() {
                let moves = self.tally.moves.entry(from.0 as usize).or_default();
                *moves.taken.entry(item).or_default() += 1;
            }
            self.entity(ctx, to.0).put(to.1, item, now, data);
            if self.entity(ctx, to.0).as_storage().is_some() {
                let moves = self.tally.moves.entry(to.0 as usize).or_default();
                *moves.put.entry(item).or_default() += 1;
            }
            self.wake(from.0, now + 1);
            self.wake(to.0, now + 1);
        }

        for &n in &running {
            let node = &mut self.nodes[n as usize];
            for at in ctx.entities[node.id].next_timer(now + 1) {
                if !node.timers.contains(&Some(at)) {
                    node.timers = [Some(at), node.timers[0]];
                    self.due.push(Reverse((at, n)));
                }
            }
        }
        running.clear();
        self.running = running;
    }

    fn entity<'a>(&self, ctx: &'a mut Ctx, node: u32) -> &'a mut Entity {
        &mut ctx.entities[self.nodes[node as usize].id]
    }

    /// Called right after a tick, when `self.awake` is what just changed.
    fn look_for_loop(&mut self, ctx: &mut Ctx, until: Tick) {
        if let Some(checkpoint) = &self.checkpoint
            && self.nodes[checkpoint.anchor].awake_at == Some(self.clock)
            && self.is_back_at(checkpoint, ctx)
        {
            self.skip_loops(ctx, until);
        } else if (self.checkpoint.is_none() || self.work > self.patience) && !self.awake.is_empty()
        {
            if self.checkpoint.is_some() {
                self.patience *= 2;
            }
            self.choose_checkpoint(ctx);
        }
    }

    fn choose_checkpoint(&mut self, ctx: &Ctx) {
        let acts_rarely = |n: &&u32| ctx.entities[self.nodes[**n as usize].id].acts_rarely();
        let anchor = self.awake.iter().find(acts_rarely);
        let anchor = anchor.or(self.awake.first());
        if let Some(&anchor) = anchor {
            self.set_checkpoint(anchor as usize, ctx);
        }
    }

    fn set_checkpoint(&mut self, anchor: usize, ctx: &Ctx) {
        self.checkpoint = Some(Checkpoint {
            at: self.clock,
            anchor,
            entities: self
                .nodes
                .iter()
                .map(|n| ctx.entities[n.id].clone())
                .collect(),
        });
        self.tally = Tally::default();
        self.work = 0;
    }

    fn is_back_at(&self, checkpoint: &Checkpoint, ctx: &Ctx) -> bool {
        let same = |i: usize| {
            let node = &self.nodes[i];
            let (old, new) = (&checkpoint.entities[i], &ctx.entities[node.id]);
            new.recurs(self.clock, old, checkpoint.at, node.side)
        };
        same(checkpoint.anchor) && (0..self.nodes.len()).all(same)
    }

    /// Jumps over as many repeats of the loop since the checkpoint as fit.
    fn skip_loops(&mut self, ctx: &mut Ctx, until: Tick) {
        let Some(checkpoint) = &self.checkpoint else {
            return;
        };
        let start = checkpoint.at;
        let anchor = checkpoint.anchor;
        if self.tally.gave_notice {
            self.set_checkpoint(anchor, ctx);
            return;
        }
        let period = self.clock - start;
        let no_moves = Moves::default();
        let certain = (self.nodes.iter().enumerate())
            .filter(|(_, node)| node.side == Side::Both)
            .filter_map(|(i, node)| {
                let old = checkpoint.entities[i].as_storage()?;
                let new = ctx.entities[node.id].as_storage()?;
                let moves = self.tally.moves.get(&i).unwrap_or(&no_moves);
                Some(new.max_repeats(old, moves, ctx.data.storage_capacity()))
            })
            .min()
            .unwrap_or(u64::MAX);
        self.steady = Some(Steady {
            period,
            until: self.clock.saturating_add(certain.saturating_mul(period)),
            moves: (self.tally.moves.iter())
                .map(|(&i, moves)| (self.nodes[i].id, moves.clone()))
                .collect(),
        });

        let times = certain.min((until - self.clock) / period);
        if times > 0 {
            for (i, (node, old)) in self.nodes.iter().zip(&checkpoint.entities).enumerate() {
                let skip = Skip {
                    s: start,
                    t: self.clock,
                    times,
                    moves: self.tally.moves.get(&i).unwrap_or(&no_moves),
                    side: node.side,
                };
                ctx.entities[node.id].repeat(old, &skip);
            }
            for (&item, count) in &self.tally.produced {
                ctx.totals.entry(item).or_default().produced += times * count;
            }
            for (&item, count) in &self.tally.consumed {
                ctx.totals.entry(item).or_default().consumed += times * count;
            }
            self.clock += times * period;
            self.wake_all();
        }
        // Measure the next loop from here. Keeping the old checkpoint would find
        // two loops next time, then three.
        self.patience = first_patience(self.nodes.len());
        self.set_checkpoint(anchor, ctx);
    }
}

fn first_patience(nodes: usize) -> u64 {
    64 + 8 * nodes as u64
}

/// Works out `Island::limits` from what is next to a storage.
fn limits(nodes: &[Node], ctx: &Ctx) -> BTreeMap<EntityId, Limit> {
    (nodes.iter().filter(|node| node.side != Side::Both))
        .filter_map(|node| {
            let limit = flow_limit(nodes, node, node.side, ctx, 4);
            limit.map(|limit| (node.id, limit))
        })
        .collect()
}

/// The most that can come into (`Side::In`) or go out of a node. Looks past at
/// most `depth` others that only pass items on.
fn flow_limit(nodes: &[Node], node: &Node, side: Side, ctx: &Ctx, depth: u32) -> Option<Limit> {
    let incoming = side == Side::In;
    let peers = if incoming { &node.ins } else { &node.outs };
    let limits: Option<Vec<Limit>> = (peers.iter().flatten())
        .map(|&(peer, port)| {
            let node = &nodes[peer as usize];
            match ctx.entities[node.id].flow_bound(port, incoming, ctx.data) {
                Bound::Limit(limit) => Some(limit),
                Bound::PassesOn { holds } if depth > 0 => {
                    let mut limit = flow_limit(nodes, node, side, ctx, depth - 1)?;
                    limit.burst += holds;
                    Some(limit)
                }
                _ => None,
            }
        })
        .collect();
    Some(Limit::sum(limits?.into_iter()))
}

/// Follows items along the links to find every kind that can ever arrive at
/// each storage whose In side is in the island, including what machines that
/// pick their recipe may make of them.
fn arriving_kinds(nodes: &[Node], ctx: &Ctx) -> BTreeMap<EntityId, BTreeSet<ItemId>> {
    let entity = |node: usize| &ctx.entities[nodes[node].id];
    let mut passing: Vec<BTreeSet<ItemId>> = (nodes.iter())
        .map(|node| ctx.entities[node.id].kinds(node.side, ctx.data))
        .collect();
    let mut work: Vec<usize> = (0..nodes.len()).collect();
    while let Some(i) = work.pop() {
        let outs = &nodes[i].outs;
        let linked = |port: u8| outs[usize::from(port)].is_some();
        for (port, to) in (0..).zip(outs) {
            let Some((to, _)) = *to else { continue };
            let to = to as usize;
            let leaving = (passing[i].iter().copied())
                .filter(|&item| entity(i).may_leave(port, item, linked));
            let leaving: Vec<ItemId> = if entity(to).passes_items_on() {
                leaving.collect()
            } else {
                // A machine may make something else of them.
                leaving
                    .flat_map(|item| entity(to).made_from(item, ctx.data))
                    .collect()
            };
            let before = passing[to].len();
            passing[to].extend(leaving);
            if passing[to].len() > before {
                work.push(to);
            }
        }
    }
    (nodes.iter().zip(passing))
        .filter(|(node, _)| node.side == Side::In)
        .map(|(node, kinds)| (node.id, kinds))
        .collect()
}
