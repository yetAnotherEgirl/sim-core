//! A second generator, of factories made of production lines joined by
//! storages, so that the world falls apart into islands.
//!
//! A line starts at a drill or a storage, has a few machines, and ends in a
//! storage or a consumer. Lines that share storages make chains, fans and
//! cycles of islands. Half of the factories also have hubs, which only mix and
//! deal out items: every storage then joins two of those. It runs with [`data`]; edits end at [`EDITS_END`] and
//! mostly hit a storage or what is next to one.

use super::{Builder, pick};
use proptest::prelude::*;
use proptest::sample::Index;
use sim::data::Recipe;
use sim::{
    BeltTierId, BuildingKind, Command, Entity, EntityId, GameData, InPort, ItemId, Mm, OutPort,
    PlayerId, RecipeId, Stamped, Tick,
};
use std::collections::BTreeSet;
use std::sync::{Arc, LazyLock};

pub const EDITS_END: Tick = 4000;

/// Game data that suits islands; see the file.
pub fn data() -> Arc<GameData> {
    static DATA: LazyLock<Arc<GameData>> = LazyLock::new(|| {
        let text = include_str!("../logs/data_islands.ron");
        Arc::new(GameData::from_ron(text).expect("valid test data"))
    });
    DATA.clone()
}

fn recipes(kind: BuildingKind) -> Vec<(RecipeId, Recipe)> {
    let all = (0..).map(RecipeId);
    let all = all.map_while(|id| Some((id, data().recipe(id)?.clone())));
    all.filter(|(_, recipe)| recipe.made_in == kind).collect()
}

/// A belt, or nothing for a direct link.
type Pipe = Option<(BeltTierId, Mm)>;

#[derive(Clone, Debug)]
struct Store {
    /// Whether many lines can enter, and leave.
    fans: (bool, bool),
    filter: Option<ItemId>,
    /// What to fill it with, and until when.
    stock: Vec<(ItemId, Tick)>,
    /// The hubs it joins, if there are any, and how.
    hubs: (Index, Index, Pipe, Pipe),
}

#[derive(Clone, Debug)]
struct Line {
    from: Source,
    steps: Vec<Step>,
    /// A storage, or a consumer for one kind.
    to: Option<Index>,
    /// Used in turn.
    pipes: Vec<Pipe>,
}

#[derive(Clone, Debug)]
enum Source {
    MiningDrill(Index),
    Storage(Index),
}

#[derive(Clone, Debug)]
enum Step {
    /// A furnace for something the line carries, perhaps behind a filter
    /// splitter that sends the rest to a storage.
    Craft(Index, Option<Index>),
    /// A furnace that picks its recipe by whatever comes, with another source
    /// joined to the line through a merger, so that kinds mix.
    Smelt(Source),
    /// A crafter, if something else can bring the other input.
    Assemble(Index, Source),
    /// Adds another source through a merger.
    Join(Source),
}

#[derive(Clone, Debug)]
enum Edit {
    Filter(Index, Option<ItemId>),
    /// Another recipe for a machine, which may bring a new kind of item.
    Retune(BuildingKind, Index, Index),
    /// Removes what is just before (or after) a storage.
    RemoveNext(Index, bool),
    /// Cuts the link into (or out of) a storage.
    Unlink(Index, bool),
    Remove(Index),
    Extend(Line),
    StopStocking(EntityId),
}

fn kind() -> impl Strategy<Value = ItemId> {
    (0..6u16).prop_map(ItemId)
}

fn pipe() -> impl Strategy<Value = Pipe> {
    let belt = (0..4u16, 500i64..4000).prop_map(|(tier, length)| (BeltTierId(tier), Mm(length)));
    prop::option::of(belt)
}

fn store() -> impl Strategy<Value = Store> {
    (
        any::<(bool, bool)>(),
        prop::bool::weighted(0.4),
        prop::collection::vec((kind(), 100..1000u64), 0..3),
        (any::<Index>(), any::<Index>(), pipe(), pipe()),
    )
        .prop_map(|(fans, filtered, stock, hubs)| Store {
            fans,
            filter: stock.first().map(|s| s.0).filter(|_| filtered),
            stock,
            hubs,
        })
}

fn source() -> impl Strategy<Value = Source> {
    prop_oneof![
        1 => any::<Index>().prop_map(Source::MiningDrill),
        2 => any::<Index>().prop_map(Source::Storage),
    ]
}

fn line(from: impl Strategy<Value = Source>, max_steps: usize) -> impl Strategy<Value = Line> {
    let index = any::<Index>;
    let step = prop_oneof![
        4 => (index(), prop::option::of(index())).prop_map(|(r, rest)| Step::Craft(r, rest)),
        2 => source().prop_map(Step::Smelt),
        2 => (index(), source()).prop_map(|(r, other)| Step::Assemble(r, other)),
        1 => source().prop_map(Step::Join),
    ];
    (
        from,
        prop::collection::vec(step, 0..=max_steps),
        prop::option::weighted(0.8, index()),
        prop::collection::vec(pipe(), 1..4),
    )
        .prop_map(|(from, steps, to, pipes)| Line {
            from,
            steps,
            to,
            pipes,
        })
}

fn edit() -> impl Strategy<Value = Edit> {
    let index = any::<Index>;
    let kind_of_machine = prop_oneof![
        3 => Just(BuildingKind::MiningDrill),
        1 => Just(BuildingKind::Furnace),
        1 => Just(BuildingKind::Crafter),
    ];
    prop_oneof![
        4 => (index(), prop::option::weighted(0.7, kind())).prop_map(|(s, kind)| Edit::Filter(s, kind)),
        6 => (kind_of_machine, index(), index()).prop_map(|(kind, m, recipe)| Edit::Retune(kind, m, recipe)),
        1 => (index(), any::<bool>()).prop_map(|(s, after)| Edit::RemoveNext(s, after)),
        2 => (index(), any::<bool>()).prop_map(|(s, after)| Edit::Unlink(s, after)),
        1 => index().prop_map(Edit::Remove),
        3 => line(source(), 2).prop_map(Edit::Extend),
    ]
}

/// A random command log, sorted by stamp.
pub fn scenario() -> impl Strategy<Value = Vec<Stamped>> {
    let drill = any::<Index>().prop_map(Source::MiningDrill);
    (
        prop_oneof![Just(vec![]), prop::collection::vec(pipe(), 2..5)],
        prop::collection::vec(store(), 2..6),
        prop::collection::vec(line(drill, 1), 2..5),
        prop::collection::vec(line(source(), 2), 2..8),
        prop::collection::vec((1..EDITS_END, edit()), 0..10),
    )
        .prop_map(|(hubs, storages, drills, lines, mut edits)| {
            let mut layout = Layout {
                builder: Builder::new(data()),
                fronts: Vec::new(),
                backs: Vec::new(),
                storages: Vec::new(),
            };
            let hubs: Vec<_> = hubs.iter().map(|&pipe| layout.place_hub(pipe)).collect();
            let (mut storages, mut lines) = (storages, [drills, lines].concat());
            if !hubs.is_empty() {
                // One uncut storage is enough to join all hubs, so give every
                // one a stock of the same kind, and leave the hubs alone more.
                for store in &mut storages {
                    store.stock = vec![(ItemId(0), 300 + store.stock.len() as Tick * 100)];
                    store.filter = None;
                }
                lines.truncate(edits.len() % 3);
            }
            for store in &storages {
                for (drill, tick) in layout.place_storage(store) {
                    edits.push((tick, Edit::StopStocking(drill)));
                }
                if !hubs.is_empty() {
                    layout.join_hubs(&hubs, store);
                }
            }
            for line in &lines {
                layout.line(line);
            }
            edits.sort_by_key(|&(tick, _)| tick);
            for (tick, edit) in edits {
                layout.builder.at = (tick, PlayerId(0));
                layout.edit(edit);
            }
            layout.builder.log
        })
}

struct Layout {
    builder: Builder,
    storages: Vec<EntityId>,
    /// What lines enter and leave storages by: themselves, or a merger before
    /// and a splitter after them.
    fronts: Vec<EntityId>,
    backs: Vec<EntityId>,
}

impl Layout {
    fn place(&mut self, kind: BuildingKind) -> EntityId {
        let id = self.builder.send(Command::PlaceBuilding { kind });
        id.expect("always valid")
    }

    fn connect(&mut self, from: OutPort, entity: EntityId, port: u8, pipe: Pipe) {
        let to = InPort { entity, port };
        self.builder.send(match pipe {
            Some((tier, length)) => Command::PlaceBelt {
                from,
                to,
                tier,
                length,
            },
            None => Command::Connect { from, to },
        });
    }

    /// A merger and a splitter, with `pipe` between them.
    fn place_hub(&mut self, pipe: Pipe) -> (EntityId, EntityId) {
        let front = self.place(BuildingKind::Merger);
        let back = self.place(BuildingKind::Splitter);
        self.connect(out(front, 0), back, 0, pipe);
        self.fronts.push(front);
        self.backs.push(back);
        (front, back)
    }

    /// Puts the last placed storage between two hubs, as far as ports go.
    fn join_hubs(&mut self, hubs: &[(EntityId, EntityId)], store: &Store) {
        let (from, to, pipe_in, pipe_out) = &store.hubs;
        let (front, back) = (
            self.fronts[self.fronts.len() - 1],
            self.backs[self.backs.len() - 1],
        );
        let links = [
            (from.get(hubs).1, front, *pipe_in),
            (back, to.get(hubs).0, *pipe_out),
        ];
        for (a, b, pipe) in links {
            let from = self.free_out(&[a], from);
            let to = self.free_in(&[b], to);
            if let (Some(from), Some(to)) = (from, to) {
                self.connect(from, to.entity, to.port, pipe);
            }
        }
    }

    /// Returns the drills that stock it, and when to remove them.
    fn place_storage(&mut self, store: &Store) -> Vec<(EntityId, Tick)> {
        let storage = self.place(BuildingKind::Storage);
        self.builder.send(Command::SetFilter {
            building: storage,
            port: 0,
            item: store.filter,
        });
        let (mut front, mut back) = (storage, storage);
        let mut drills = Vec::new();
        if !store.stock.is_empty() {
            front = self.place(BuildingKind::Merger);
            self.connect(out(front, 0), storage, 0, None);
        }
        for (port, &(item, until)) in (1..).zip(&store.stock) {
            let name = format!("stock_{}", data().item_name(item).expect("a known item"));
            let drill = self.machine(data().recipe_id(&name).expect("a recipe for each item"));
            self.connect(out(drill, 0), front, port, None);
            drills.push((drill, until));
        }
        if store.fans.0 {
            let first = self.place(BuildingKind::Merger);
            self.connect(out(first, 0), front, 0, None);
            front = first;
        }
        if store.fans.1 {
            back = self.place(BuildingKind::Splitter);
            self.connect(out(storage, 0), back, 0, None);
        }
        self.storages.push(storage);
        self.fronts.push(front);
        self.backs.push(back);
        drills
    }

    /// A free output among `of`.
    fn free_out(&self, of: &[EntityId], index: &Index) -> Option<OutPort> {
        let world = &self.builder.scratch;
        let used: BTreeSet<OutPort> = world.links().map(|link| link.0).collect();
        let ports = of
            .iter()
            .filter_map(|&id| Some((id, world.entity(id)?.ports().1)));
        let ports = ports.flat_map(|(id, count)| (0..count).map(move |port| out(id, port)));
        pick(*index, ports.filter(|port| !used.contains(port)).collect())
    }

    fn free_in(&self, of: &[EntityId], index: &Index) -> Option<InPort> {
        let world = &self.builder.scratch;
        let used: BTreeSet<InPort> = world.links().map(|link| link.1).collect();
        let ports = of
            .iter()
            .filter_map(|&id| Some((id, world.entity(id)?.ports().0)));
        let ports =
            ports.flat_map(|(entity, count)| (0..count).map(move |port| InPort { entity, port }));
        pick(*index, ports.filter(|port| !used.contains(port)).collect())
    }

    fn carried(&self, from: OutPort) -> BTreeSet<ItemId> {
        let mut kinds = self.builder.carried_items()[&from.entity].clone();
        // Filters only matter here behind the sorting step.
        if let Some(Entity::Splitter(s)) = self.builder.scratch.entity(from.entity)
            && let Some(filters) = s.filter
        {
            match filters[usize::from(from.port)] {
                Some(only) => kinds.retain(|&kind| kind == only),
                None => kinds.retain(|&kind| !filters.contains(&Some(kind))),
            }
        }
        kinds
    }

    fn machine(&mut self, recipe: RecipeId) -> EntityId {
        let made_in = data().recipe(recipe).expect("a known recipe").made_in;
        let machine = self.place(made_in);
        self.builder.send(Command::SetRecipe { machine, recipe });
        machine
    }

    fn source(&mut self, source: &Source) -> OutPort {
        let index = match source {
            Source::MiningDrill(index) => index,
            Source::Storage(index) => match self.free_out(&self.backs, index) {
                Some(from) => return from,
                None => index,
            },
        };
        out(
            self.machine(index.get(&recipes(BuildingKind::MiningDrill)).0),
            0,
        )
    }

    fn line(&mut self, line: &Line) {
        let mut pipes = line.pipes.iter().cycle().copied();
        let mut pipe = || pipes.next().expect("never ends");
        let mut from = self.source(&line.from);
        for step in &line.steps {
            match step {
                Step::Smelt(other) => {
                    let other = self.source(other);
                    let merger = self.place(BuildingKind::Merger);
                    self.connect(from, merger, 0, pipe());
                    self.connect(other, merger, 1, pipe());
                    let machine = self.place(BuildingKind::Furnace);
                    self.connect(out(merger, 0), machine, 0, pipe());
                    from = out(machine, 0);
                }
                Step::Craft(index, rest) => {
                    let kinds = self.carried(from);
                    let takes = |r: &Recipe| kinds.contains(&r.inputs[0].item);
                    let fitting = recipes(BuildingKind::Furnace).into_iter();
                    let fitting = fitting.filter(|(_, r)| takes(r) && !r.outputs.is_empty());
                    let Some((id, recipe)) = pick(*index, fitting.collect()) else {
                        continue;
                    };
                    if let Some(rest) = rest
                        && kinds.len() > 1
                        && let Some(to) = self.free_in(&self.fronts, rest)
                    {
                        let sorter = self.place(BuildingKind::FilterSplitter);
                        self.builder.send(Command::SetFilter {
                            building: sorter,
                            port: 0,
                            item: Some(recipe.inputs[0].item),
                        });
                        self.connect(from, sorter, 0, pipe());
                        self.connect(out(sorter, 1), to.entity, to.port, pipe());
                        from = out(sorter, 0);
                    }
                    let machine = self.machine(id);
                    self.connect(from, machine, 0, pipe());
                    from = out(machine, 0);
                }
                Step::Assemble(index, other) => {
                    let other = self.source(other);
                    let (a, b) = (self.carried(from), self.carried(other));
                    let has = |kinds: &BTreeSet<ItemId>, r: &Recipe, port: usize| {
                        kinds.contains(&r.inputs[port].item)
                    };
                    let mut fitting = recipes(BuildingKind::Crafter);
                    fitting.retain(|(_, r)| {
                        (has(&a, r, 0) && has(&b, r, 1)) || (has(&a, r, 1) && has(&b, r, 0))
                    });
                    let Some((id, recipe)) = pick(*index, fitting) else {
                        continue;
                    };
                    let port = u8::from(!(has(&a, &recipe, 0) && has(&b, &recipe, 1)));
                    let machine = self.machine(id);
                    self.connect(from, machine, port, pipe());
                    self.connect(other, machine, 1 - port, pipe());
                    from = out(machine, 0);
                }
                Step::Join(other) => {
                    let other = self.source(other);
                    let merger = self.place(BuildingKind::Merger);
                    // Both may have found the same free port.
                    self.connect(from, merger, 0, pipe());
                    self.connect(other, merger, 1, pipe());
                    from = out(merger, 0);
                }
            }
        }
        let to = line.to.and_then(|index| self.free_in(&self.fronts, &index));
        if let Some(to) = to {
            self.connect(from, to.entity, to.port, pipe());
            return;
        }
        // One consumer for each kind, as far as ports go.
        let kinds = self.carried(from);
        if kinds.len() > 1 {
            let sorter = self.place(BuildingKind::FilterSplitter);
            self.connect(from, sorter, 0, pipe());
            for (port, &kind) in (0..3).zip(&kinds) {
                self.builder.send(Command::SetFilter {
                    building: sorter,
                    port,
                    item: Some(kind),
                });
                self.consumer(out(sorter, port), kind, &line.pipes);
            }
        } else if let Some(&kind) = kinds.first() {
            self.consumer(from, kind, &line.pipes);
        }
    }

    fn consumer(&mut self, from: OutPort, kind: ItemId, pipes: &[Pipe]) {
        let mut uses = recipes(BuildingKind::Furnace);
        uses.retain(|(_, r)| r.outputs.is_empty() && r.inputs[0].item == kind);
        let machine = self.machine(uses[pipes.len() % uses.len()].0);
        self.connect(from, machine, 0, pipes[0]);
    }

    fn edit(&mut self, edit: Edit) {
        let world = &self.builder.scratch;
        let storage = |index: Index| index.get(&self.storages);
        match edit {
            Edit::Filter(index, item) => {
                let building = *storage(index);
                self.builder.send(Command::SetFilter {
                    building,
                    port: 0,
                    item,
                });
            }
            Edit::Retune(kind, index, recipe) => {
                let is_machine = |e: &Entity| matches!(e, Entity::Machine(m) if m.kind == kind);
                let Some(machine) = self.builder.pick_entity(index, is_machine) else {
                    return;
                };
                let recipe = recipe.get(&recipes(kind)).0;
                self.builder.send(Command::SetRecipe { machine, recipe });
            }
            Edit::RemoveNext(index, after) => {
                let id = *storage(index);
                let next = world.links().find_map(|(from, to)| match after {
                    true => (from.entity == id).then_some(to.entity),
                    false => (to.entity == id).then_some(from.entity),
                });
                if let Some(id) = next {
                    self.builder.send(Command::RemoveBuilding { id });
                }
            }
            Edit::Unlink(index, after) => {
                let id = *storage(index);
                let is_it = |(from, to): &(OutPort, InPort)| match after {
                    true => from.entity == id,
                    false => to.entity == id,
                };
                let link = world.links().find(is_it);
                if let Some((from, _)) = link {
                    self.builder.send(Command::Disconnect { from });
                }
            }
            Edit::Remove(index) => {
                let id = *storage(index);
                self.builder.send(Command::RemoveBuilding { id });
            }
            Edit::Extend(line) => self.line(&line),
            Edit::StopStocking(id) => {
                self.builder.send(Command::RemoveBuilding { id });
            }
        }
    }
}

fn out(entity: EntityId, port: u8) -> OutPort {
    OutPort { entity, port }
}
