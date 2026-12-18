//! Loops, and the flows through storages.
//!
//! "Clock `t`" is the moment when ticks before `t` have run and `t` is next. If
//! every entity of an island at clock `t` [recurs](Entity::recurs) from clock
//! `s`, all the island did in `[s, t)` will happen again every `t - s` ticks,
//! and [repeat](Entity::repeat) gives the state after any number of those loops.
//! Everything is compared but the counts in storages, which may rise or fall
//! steadily. They only matter through which kinds are present and whether there
//! is room: [`Storage::max_repeats`] says for how many loops neither changes,
//! and [`Storage::safe_ticks`] for how many ticks neither can, when the two
//! sides of a storage belong to different islands.
//!
//! This module has what those are told and how they count. Each object says for
//! itself how it recurs and repeats.
//!
//! [`Storage::max_repeats`]: crate::objects::Storage::max_repeats
//! [`Storage::safe_ticks`]: crate::objects::Storage::safe_ticks

use crate::data::ItemId;
use crate::maths_types::time::Tick;
#[cfg(doc)]
use crate::objects::Entity;
use crate::objects::Side;
use std::collections::BTreeMap;

/// Items that passed through a storage's ports.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Moves {
    pub put: BTreeMap<ItemId, u64>,
    pub taken: BTreeMap<ItemId, u64>,
}

/// More rounds of the loop that an entity went through from clock `s` to `t`,
/// for it to skip.
pub struct Skip<'a> {
    pub s: Tick,
    pub t: Tick,
    pub times: u64,
    /// What passed through its ports each time, if it is a storage.
    pub moves: &'a Moves,
    /// The part of it that was run.
    pub side: Side,
}

impl Skip<'_> {
    /// How long those rounds take.
    pub fn ticks(&self) -> Tick {
        self.times * (self.t - self.s)
    }
}

/// A steady flow through one side of a storage: these items in any `period`
/// consecutive ticks.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Rate {
    pub period: Tick,
    pub items: BTreeMap<ItemId, u64>,
}

impl Rate {
    pub fn total(&self) -> u64 {
        self.items.values().sum()
    }
}

/// The most that can pass through one side of a storage, whatever happens:
/// `burst` items, and `count` more for each `period` ticks begun.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limit {
    pub burst: u64,
    pub count: u64,
    pub period: Tick,
}

impl Limit {
    /// What any port can do: one item per tick.
    pub const PORT: Self = Self {
        burst: 0,
        count: 1,
        period: 1,
    };

    /// The limit of several flows together.
    pub fn sum(limits: impl Iterator<Item = Self> + Clone) -> Self {
        let period = limits.clone().map(|l| l.period).max().unwrap_or(1);
        let count = limits.clone().map(|l| l.count * period.div_ceil(l.period));
        Self {
            burst: limits.map(|l| l.burst).sum(),
            count: count.sum::<u64>().min(period),
            period,
        }
    }
}

/// What an object can say about the flow through one of its ports.
pub enum Bound {
    Limit(Limit),
    /// It only passes items on, so what flows through its ports on the other
    /// end is the limit, and as many more as it holds.
    PassesOn {
        holds: u64,
    },
    Unknown,
}

/// What is known about the flow through one side of a storage.
#[derive(Clone, Debug)]
pub enum Flow {
    Steady(Rate),
    /// Any items, at any time, within the limit.
    Unknown(Limit),
}

impl Flow {
    pub fn steady(&self) -> Option<&Rate> {
        match self {
            Self::Steady(rate) => Some(rate),
            Self::Unknown(_) => None,
        }
    }

    /// For how many ticks `spare` is sure to cover the items `count` picks out
    /// of this flow, when `adds` (items, period) makes up for some.
    pub fn ticks_covered(
        &self,
        spare: u64,
        count: &dyn Fn(&Rate) -> u64,
        adds: (u64, Tick),
    ) -> Tick {
        match self {
            Self::Steady(rate) => ticks_to_use_up(spare, (count(rate), rate.period), adds),
            Self::Unknown(limit) => {
                // Never worse than knowing nothing at all. Cutting relies on
                // this: it decides on that basis, before the limit is known.
                let port = ticks_to_use_up(spare, (1, 1), adds);
                let limited = spare.checked_sub(limit.burst).map_or(0, |spare| {
                    ticks_to_use_up(spare, (limit.count, limit.period), adds)
                });
                port.max(limited)
            }
        }
    }

    pub fn is_none(&self) -> bool {
        self.steady().is_some_and(|rate| rate.total() == 0)
    }

    /// What surely will pass, as (items, period).
    pub fn least(&self, count: &dyn Fn(&Rate) -> u64) -> (u64, Tick) {
        self.steady()
            .map_or((0, 1), |rate| (count(rate), rate.period))
    }
}

/// For how many ticks `spare` is sure to cover the items that `uses` moves, with
/// those that `adds` moves making up for some. Both are (items, period).
fn ticks_to_use_up(spare: u64, uses: (u64, Tick), adds: (u64, Tick)) -> Tick {
    debug_assert!(uses.0 <= uses.1 && adds.0 <= adds.1, "one item per tick");
    let (count, period) = uses;
    if count == 0 {
        return Tick::MAX;
    }
    // Without help: up to `count` move for each whole period, and in the rest up
    // to `count` again, but at most one per tick.
    let alone = (spare / count)
        .saturating_mul(period)
        .saturating_add(spare % count);
    // If the numbers are too big for this, the first answer will do.
    let helped = match adds.0 {
        0 => None,
        _ => ticks_with_help(spare, uses, adds),
    };
    alone.max(helped.unwrap_or(0))
}

/// How [`ticks_to_use_up`] counts on `adds`, or `None` on overflow.
///
/// With `n` items per `p` ticks, `w` ticks see `n * w / p` on average. The most
/// above that is when the first `n` ticks of a period have all its items: then it
/// is `n - n * n / p` ahead. The most behind is the same the other way round. And
/// one item of `adds` may not count, because of the port slots: the last one put
/// in is still in the input, or the first one taken was already in the output.
fn ticks_with_help(spare: u64, uses: (u64, Tick), adds: (u64, Tick)) -> Option<Tick> {
    let [n, p, m, q] = [uses.0, uses.1, adds.0, adds.1].map(i128::from);
    // All multiplied by `p * q` to stay whole.
    let mul = |a: i128, b: i128, c: i128| a.checked_mul(b)?.checked_mul(c);
    let spare = mul(i128::from(spare) - 1, p, q)?
        .checked_sub(mul(n, p - n, q)?)?
        .checked_sub(mul(m, q - m, p)?)?;
    let used = mul(n, q, 1)?.checked_sub(mul(m, p, 1)?)?;
    Some(match (spare, used) {
        (..0, _) => 0,
        (_, ..=0) => Tick::MAX,
        _ => Tick::try_from(spare / used).unwrap_or(Tick::MAX),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        BeltTierId, BuildingKind, Command, Entity, EntityId, GameData, InPort, Mm, OutPort,
        PlayerId, RecipeId, Stamped, World, objects,
    };
    use proptest::prelude::*;
    use proptest::sample::Index;
    use proptest::strategy::ValueTree;
    use proptest::test_runner::TestRunner;
    use std::collections::BTreeSet;
    use std::sync::{Arc, LazyLock};

    const CAPACITY: u64 = 12;
    const DRILLS: u16 = 3;
    /// The recipes after the drills', by their input.
    const USES: [&[u16]; 3] = [&[3, 4, 6], &[5, 7, 8], &[9]];

    /// Short crafts with different factors, and a storage that fills up soon.
    static DATA: LazyLock<Arc<GameData>> = LazyLock::new(|| {
        let data = GameData::from_ron(
            r#"(
                items: ["a", "b", "c"],
                recipes: [
                    (name: "mine_a", made_in: MiningDrill, seconds: "0.1", inputs: [], outputs: [("a", 1)]),
                    (name: "mine_b", made_in: MiningDrill, seconds: "0.15", inputs: [], outputs: [("b", 2)]),
                    (name: "mine_a_slowly", made_in: MiningDrill, seconds: "0.35", inputs: [], outputs: [("a", 1)]),
                    (name: "press_a", made_in: Furnace, seconds: "0.2", inputs: [("a", 2)], outputs: [("b", 1)]),
                    (name: "cut_a", made_in: Furnace, seconds: "0.1", inputs: [("a", 1)], outputs: [("c", 3)]),
                    (name: "press_b", made_in: Furnace, seconds: "0.05", inputs: [("b", 1)], outputs: [("c", 1)]),
                    (name: "use_a", made_in: Furnace, seconds: "0.05", inputs: [("a", 1)], outputs: []),
                    (name: "use_b", made_in: Furnace, seconds: "0.1", inputs: [("b", 1)], outputs: []),
                    (name: "use_b_slowly", made_in: Furnace, seconds: "0.45", inputs: [("b", 2)], outputs: []),
                    (name: "use_c", made_in: Furnace, seconds: "0.05", inputs: [("c", 2)], outputs: []),
                ],
                belt_tiers: [
                    (name: "1", items_per_minute: 3600),
                    (name: "3", items_per_minute: 1200),
                    (name: "5", items_per_minute: 720),
                ],
                belt_item_spacing_mm: 10,
                storage_capacity: 12,
            )"#,
        );
        Arc::new(data.unwrap())
    });

    fn item() -> impl Strategy<Value = ItemId> {
        (0..3u16).prop_map(ItemId)
    }

    /// Tier and length.
    type PlannedBelt = (u16, i64);

    /// Plain numbers to build a small factory from.
    #[derive(Clone, Debug)]
    struct Plan {
        buildings: Vec<(BuildingKind, Index)>,
        /// Output and input to join, and the belt between them.
        links: Vec<(Index, Index, Option<PlannedBelt>)>,
        /// Filter changes before [`SETTLED`].
        filters: Vec<(Tick, Index, u8, Option<ItemId>)>,
    }

    /// No commands from here on.
    const SETTLED: Tick = 200;
    const END: Tick = 2600;

    fn plan() -> impl Strategy<Value = Plan> {
        let drill = Just(BuildingKind::MiningDrill);
        let other = prop_oneof![
            4 => Just(BuildingKind::Furnace),
            3 => Just(BuildingKind::Storage),
            1 => Just(BuildingKind::Splitter),
            1 => Just(BuildingKind::FilterSplitter),
            1 => Just(BuildingKind::Merger),
        ];
        let belt = prop::option::of((0..3u16, 10i64..200));
        (
            prop::collection::vec((drill, any::<Index>()), 1..3),
            prop::collection::vec((other, any::<Index>()), 1..7),
            prop::collection::vec((any::<Index>(), any::<Index>(), belt), 3..12),
            prop::collection::vec(
                (1..SETTLED, any::<Index>(), 0..3u8, prop::option::of(item())),
                0..6,
            ),
        )
            .prop_map(|(drills, others, links, filters)| Plan {
                buildings: [drills, others].concat(),
                links,
                filters,
            })
    }

    impl Plan {
        fn world(&self) -> World {
            let mut world = World::with_data(DATA.clone());
            let mut seq = 0;
            let mut send = |tick, cmd| {
                let player = PlayerId(0);
                seq += 1;
                let stamped = Stamped {
                    tick,
                    player,
                    seq,
                    cmd,
                };
                world.queue(stamped).unwrap();
            };
            // Links start where items can be, and furnaces get a recipe for
            // what reaches them first, or most factories would stand still.
            let (mut outs, mut ins) = (Vec::new(), Vec::new());
            let outputs = |entity, kind: BuildingKind, item| {
                (0..kind.ports().1).map(move |port| (OutPort { entity, port }, item))
            };
            for (machine, &(kind, pick)) in (0..).map(EntityId).zip(&self.buildings) {
                send(0, Command::PlaceBuilding { kind });
                if kind == BuildingKind::MiningDrill {
                    let recipe = RecipeId(pick.index(DRILLS.into()) as u16);
                    send(0, Command::SetRecipe { machine, recipe });
                    let item = DATA.recipe(recipe).unwrap().outputs[0].item;
                    outs.extend(outputs(machine, kind, item));
                }
                ins.extend((0..kind.ports().0).map(|port| InPort {
                    entity: machine,
                    port,
                }));
            }
            let mut reached = BTreeSet::new();
            for (from, to, belt) in &self.links {
                if outs.is_empty() || ins.is_empty() {
                    break;
                }
                let (from, item) = outs.swap_remove(from.index(outs.len()));
                let to = ins.swap_remove(to.index(ins.len()));
                let cmd = match *belt {
                    Some((tier, length)) => Command::PlaceBelt {
                        from,
                        to,
                        tier: BeltTierId(tier),
                        length: Mm(length),
                    },
                    None => Command::Connect { from, to },
                };
                send(0, cmd);
                if !reached.insert(to.entity) {
                    continue;
                }
                let (kind, pick) = self.buildings[to.entity.0 as usize];
                let mut made = Some(item);
                if kind == BuildingKind::Furnace {
                    let recipe = RecipeId(*pick.get(USES[usize::from(item.0)]));
                    let machine = to.entity;
                    send(0, Command::SetRecipe { machine, recipe });
                    made = DATA.recipe(recipe).unwrap().outputs.first().map(|s| s.item);
                }
                if let Some(item) = made {
                    outs.extend(outputs(to.entity, kind, item));
                }
            }
            for &(tick, building, port, item) in &self.filters {
                let building = EntityId(building.index(self.buildings.len()) as u32);
                send(
                    tick,
                    Command::SetFilter {
                        building,
                        port,
                        item,
                    },
                );
            }
            world
        }
    }

    /// The state at every clock, and what passed through each storage at every tick.
    #[derive(Default)]
    struct History {
        states: Vec<Vec<Entity>>,
        moves: Vec<Vec<Moves>>,
    }

    fn update(entity: &mut Entity, now: Tick) {
        entity.update(
            now,
            &DATA,
            Side::Both,
            |_| true,
            &mut objects::Flow::default(),
        );
    }

    /// What passed through a storage's ports in the tick `now`.
    fn moves(before: &Entity, after: &Entity, now: Tick) -> Moves {
        let mut moves = Moves::default();
        let mut updated = before.clone();
        update(&mut updated, now);
        if let (Entity::Storage(updated), Entity::Storage(after)) = (updated, after) {
            let put = after.input.filter(|_| updated.input.is_none());
            let taken = updated.output.filter(|_| after.output.is_none());
            moves.put.extend(put.map(|item| (item, 1)));
            moves.taken.extend(taken.map(|item| (item, 1)));
        }
        moves
    }

    fn add(sum: &mut BTreeMap<ItemId, u64>, more: &BTreeMap<ItemId, u64>) {
        for (&item, &count) in more {
            *sum.entry(item).or_default() += count;
        }
    }

    impl History {
        fn record(mut world: World) -> Self {
            let mut history = Self::default();
            let state =
                |world: &World| world.entities().map(|(_, e)| e.clone()).collect::<Vec<_>>();
            world.step();
            // Clock 0 has no entities yet. It isn't used.
            history.states.push(state(&world));
            history.moves.push(Vec::new());
            history.states.push(state(&world));
            for now in 1..END {
                world.step();
                let after = state(&world);
                let before = &history.states[now as usize];
                let moved = before.iter().zip(&after).map(|(b, a)| moves(b, a, now));
                history.moves.push(moved.collect());
                history.states.push(after);
            }
            history
        }

        fn at(&self, clock: Tick) -> &[Entity] {
            &self.states[clock as usize]
        }

        fn per_loop(&self, s: Tick, t: Tick) -> Vec<Moves> {
            let mut sum = vec![Moves::default(); self.at(s).len()];
            for tick in &self.moves[s as usize..t as usize] {
                for (sum, moves) in sum.iter_mut().zip(tick) {
                    add(&mut sum.put, &moves.put);
                    add(&mut sum.taken, &moves.taken);
                }
            }
            sum
        }

        fn recurs(&self, s: Tick, t: Tick) -> bool {
            let mut pairs = self.at(s).iter().zip(self.at(t));
            pairs.all(|(old, new)| new.recurs(t, old, s, Side::Both))
        }
    }

    /// Loops found in a factory.
    #[derive(Debug, Default)]
    struct Found {
        /// In which something moved, and which can be skipped at least once.
        active: u32,
        /// Of those, with a storage filling up or running out later.
        limited: u32,
        /// Not certain to happen even once more.
        refused: u32,
        /// Of those, where it indeed didn't.
        rightly: u32,
    }

    /// Looks for loops and checks that skipping any number of them, up to the
    /// most allowed, matches ticking.
    fn check_loops(plan: &Plan) -> Result<Found, TestCaseError> {
        let history = History::record(plan.world());
        let mut found = Found::default();
        for t in [230, 300, 450, 700, 1000] {
            let starts = (SETTLED..t).rev().filter(|&s| history.recurs(s, t));
            for s in starts.take(4) {
                let period = t - s;
                let (old, new) = (history.at(s), history.at(t));
                let per_loop = history.per_loop(s, t);
                let repeats = old
                    .iter()
                    .zip(new)
                    .zip(&per_loop)
                    .map(|((old, new), moves)| match (old, new) {
                        (Entity::Storage(old), Entity::Storage(new)) => {
                            new.max_repeats(old, moves, CAPACITY)
                        }
                        _ => u64::MAX,
                    });
                let repeats = repeats.min().unwrap();
                let fitting = (END - t) / period;
                if old != new {
                    found.active += u32::from(repeats > 0);
                    found.limited += u32::from(repeats > 0 && repeats < fitting);
                    found.refused += u32::from(repeats == 0);
                    found.rightly += u32::from(repeats == 0 && !history.recurs(t, t + period));
                }
                let most = repeats.min(fitting);
                for times in (0..=most.min(6)).chain([most / 2, most]) {
                    for (i, (old, new)) in old.iter().zip(new).enumerate() {
                        let mut skipped = new.clone();
                        let (moves, side) = (&per_loop[i], Side::Both);
                        skipped.repeat(
                            old,
                            &Skip {
                                s,
                                t,
                                times,
                                moves,
                                side,
                            },
                        );
                        let ticked = &history.at(t + times * period)[i];
                        prop_assert_eq!(&skipped, ticked, "{} to {}, {} times", s, t, times);
                    }
                }
                // Not only the ends of the loops match, but all in between.
                for d in 0..(most * period).min(300) {
                    prop_assert!(history.recurs(s + d, t + d), "{} to {}, then {}", s, t, d);
                }
            }
        }
        Ok(found)
    }

    proptest! {
        #![proptest_config(ProptestConfig::with_cases(300))]

        #[test]
        fn skipping_loops_matches_ticking(plan in plan()) {
            check_loops(&plan)?;
        }
    }

    /// The property above means little if there are hardly any loops to skip.
    #[test]
    fn generated_factories_have_loops() {
        const SAMPLES: u32 = 200;
        let mut runner = TestRunner::deterministic();
        let (mut active, mut limited, mut refused, mut rightly) = (0, 0, 0, 0);
        for _ in 0..SAMPLES {
            let found = check_loops(&plan().new_tree(&mut runner).unwrap().current()).unwrap();
            active += u32::from(found.active > 0);
            limited += u32::from(found.limited > 0);
            refused += found.refused;
            rightly += found.rightly;
        }
        let summary = format!(
            "of {SAMPLES}: {active} had loops to skip, {limited} of them only so many; \
             {refused} loops were refused, {rightly} of them rightly"
        );
        println!("{summary}");
        assert!(active > SAMPLES / 2 && limited > SAMPLES / 20, "{summary}");
    }
}
