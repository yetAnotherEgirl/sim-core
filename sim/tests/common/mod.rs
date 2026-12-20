//! Shared helpers, and a generator of random factories.
//!
//! A [`scenario`] is an ordinary command log, so anything that runs logs can be
//! tested with it. It runs with [`data`], within [`SCENARIO_TICKS`] ticks.

// Each test file uses only some of this.
#![allow(dead_code)]

pub mod islands;

use proptest::prelude::*;
use proptest::sample::Index;
use sim::data::Recipe;
use sim::objects::{Choice, Machine};
use sim::{
    BeltTierId, BuildingKind, Command, Entity, EntityId, GameData, InPort, ItemId, Mm, OutPort,
    Outcome, PlayerId, RecipeId, Stamped, Tick, World,
};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::{Arc, LazyLock};

/// Edits come in the first three quarters, then the factory is left alone.
pub const SCENARIO_TICKS: Tick = 2000;

/// Game data with short recipes and small storages; see the file.
pub fn data() -> Arc<GameData> {
    static DATA: LazyLock<Arc<GameData>> = LazyLock::new(|| {
        Arc::new(GameData::from_ron(include_str!("../logs/data.ron")).expect("valid test data"))
    });
    DATA.clone()
}

pub fn parse_log(text: &str) -> Vec<Stamped> {
    ron::from_str(text).expect("a valid command log")
}

/// A new world with the whole log queued.
pub fn world_with<'a>(data: Arc<GameData>, log: impl IntoIterator<Item = &'a Stamped>) -> World {
    let mut world = World::with_data(data);
    for stamped in log {
        world.queue(stamped.clone()).expect("a fresh stamp");
    }
    world
}

pub fn step_to(world: &mut World, tick: Tick) {
    assert!(world.tick() <= tick, "already at {}", world.tick());
    while world.tick() < tick {
        world.step();
    }
}

/// Runs a scenario from start to end.
pub fn run<'a>(log: impl IntoIterator<Item = &'a Stamped>) -> World {
    let mut world = world_with(data(), log);
    step_to(&mut world, SCENARIO_TICKS);
    world
}

/// A factory built by hand, one command per tick.
pub struct Site {
    pub world: World,
}

impl Site {
    pub fn new(data: Arc<GameData>) -> Self {
        Self {
            world: World::with_data(data),
        }
    }

    fn send(&mut self, cmd: Command) -> Option<EntityId> {
        let stamped = Stamped {
            tick: self.world.tick(),
            player: PlayerId(0),
            seq: 0,
            cmd,
        };
        self.world.queue(stamped).expect("the first this tick");
        self.world.step();
        let outcome = self.world.take_outcomes().remove(0);
        outcome.result.expect("a valid command")
    }

    pub fn place(&mut self, kind: BuildingKind) -> EntityId {
        self.send(Command::PlaceBuilding { kind }).expect("an ID")
    }

    /// Places whatever runs the recipe.
    pub fn machine(&mut self, recipe: &str) -> EntityId {
        let data = self.world.data();
        let recipe = data.recipe_id(recipe).expect("a known recipe");
        let kind = data.recipe(recipe).expect("just found").made_in;
        let machine = self.place(kind);
        self.send(Command::SetRecipe { machine, recipe });
        machine
    }

    /// Joins the first free output of one building to the first free input of
    /// another.
    pub fn link(&mut self, from: EntityId, to: EntityId) {
        let links: Vec<_> = self.world.links().collect();
        let from = (0..)
            .map(|port| OutPort { entity: from, port })
            .find(|port| links.iter().all(|link| link.0 != *port));
        let to = (0..)
            .map(|port| InPort { entity: to, port })
            .find(|port| links.iter().all(|link| link.1 != *port));
        let (from, to) = from.zip(to).expect("endless");
        self.send(Command::Connect { from, to });
    }

    pub fn run(&mut self, ticks: Tick) {
        let end = self.world.tick() + ticks;
        step_to(&mut self.world, end);
    }
}

// The generator first picks plain numbers, then `Builder` turns them into
// commands by looking at which entities, ports and links exist at that point.

/// A random command log, sorted by stamp.
pub fn scenario() -> impl Strategy<Value = Vec<Stamped>> {
    // Two in three factories handle only iron, since mixed items often jam.
    prop::bool::weighted(0.33)
        .prop_flat_map(|copper| {
            (
                prop::collection::vec(
                    building(Just(BuildingKind::MiningDrill).boxed(), copper),
                    1..4,
                ),
                prop::collection::vec(building(any_kind().boxed(), copper), 2..10),
                prop::collection::vec(link(), 8..24),
                prop::collection::vec((0..SCENARIO_TICKS * 3 / 4, 0..2u16, edit(copper)), 0..10),
            )
        })
        .prop_map(|(drills, others, links, mut edits)| {
            let mut builder = Builder::new(data());
            for building in drills.into_iter().chain(others) {
                builder.place(building);
            }
            for link in links {
                builder.link(link);
            }
            edits.sort_by_key(|&(tick, player, _)| (tick, player));
            for (tick, player, edit) in edits {
                builder.at = (tick, PlayerId(player));
                builder.edit(edit);
            }
            builder.log
        })
}

#[derive(Clone, Debug)]
struct Building {
    kind: BuildingKind,
    /// None leaves a furnace to pick its own.
    recipe: Option<RecipeId>,
    filters: [Option<ItemId>; 3],
}

/// How to join a free output to a free input: with a belt or directly.
#[derive(Clone, Debug)]
struct Link {
    from: Index,
    to: Index,
    belt: Option<(BeltTierId, Mm)>,
}

#[derive(Clone, Debug)]
enum Edit {
    Place(Building, Link),
    Remove(Index),
    Disconnect(Index),
    /// Unlinks an output, then links a free one, which may be the same.
    Reconnect(Index, Link),
    SetRecipe(Index, RecipeId),
    SetFilter(Index, u8, Option<ItemId>),
    /// A command that is usually, but not always, rejected.
    Stray(Command),
}

fn any_kind() -> impl Strategy<Value = BuildingKind> {
    prop_oneof![
        5 => Just(BuildingKind::Furnace),
        2 => Just(BuildingKind::Storage),
        1 => Just(BuildingKind::Splitter),
        1 => Just(BuildingKind::FilterSplitter),
        1 => Just(BuildingKind::Merger),
    ]
}

fn item(copper: bool) -> BoxedStrategy<ItemId> {
    let names: &[&str] = if copper {
        &["iron_ore", "copper_ore", "iron_plate", "copper_plate"]
    } else {
        &["iron_ore", "iron_plate"]
    };
    let items: Vec<ItemId> = names.iter().filter_map(|n| data().item(n)).collect();
    prop::sample::select(items).boxed()
}

fn recipe(kind: BuildingKind, copper: bool) -> BoxedStrategy<RecipeId> {
    let data = data();
    let is_copper = |name: &str| name.contains("copper");
    let recipes: Vec<RecipeId> = (0..)
        .map(RecipeId)
        .map_while(|id| data.recipe(id).map(|recipe| (id, recipe)))
        .filter(|(_, r)| r.made_in == kind && (copper || !is_copper(&r.name)))
        .map(|(id, _)| id)
        .collect();
    if recipes.is_empty() {
        return Just(RecipeId(0)).boxed(); // not a machine, so never used
    }
    prop::sample::select(recipes).boxed()
}

fn building(kind: BoxedStrategy<BuildingKind>, copper: bool) -> impl Strategy<Value = Building> {
    kind.prop_flat_map(move |kind| {
        let filter = || prop::option::weighted(0.4, item(copper));
        let recipe = match kind.picks_recipe() {
            true => prop::option::weighted(0.6, recipe(kind, copper)).boxed(),
            false => recipe(kind, copper).prop_map(Some).boxed(),
        };
        (recipe, [filter(), filter(), filter()]).prop_map(move |(recipe, filters)| Building {
            kind,
            recipe,
            filters,
        })
    })
}

fn link() -> impl Strategy<Value = Link> {
    let length = prop_oneof![
        Just(500),       // the shortest
        500i64..6000,    // any fraction of a spacing
        6000i64..20_000, // long
    ];
    let belt = ((0..4u16).prop_map(BeltTierId), length.prop_map(Mm));
    (any::<Index>(), any::<Index>(), prop::option::of(belt)).prop_map(|(from, to, belt)| Link {
        from,
        to,
        belt,
    })
}

fn edit(copper: bool) -> impl Strategy<Value = Edit> {
    let recipe = prop_oneof![
        4 => recipe(BuildingKind::Furnace, copper),
        1 => recipe(BuildingKind::MiningDrill, copper),
    ];
    let filter = prop::option::of(item(copper));
    let new = building(any_kind().boxed(), copper);
    prop_oneof![
        2 => (new, link()).prop_map(|(building, link)| Edit::Place(building, link)),
        2 => any::<Index>().prop_map(Edit::Remove),
        1 => any::<Index>().prop_map(Edit::Disconnect),
        3 => (any::<Index>(), link()).prop_map(|(out, link)| Edit::Reconnect(out, link)),
        2 => (any::<Index>(), recipe).prop_map(|(machine, r)| Edit::SetRecipe(machine, r)),
        2 => (any::<Index>(), 0..3u8, filter).prop_map(|(s, port, item)| Edit::SetFilter(s, port, item)),
        3 => stray().prop_map(Edit::Stray),
    ]
}

/// IDs, ports and lengths are drawn from slightly more than the valid range.
fn stray() -> impl Strategy<Value = Command> {
    let id = || (0..40u32).prop_map(EntityId);
    let from = move || (id(), 0..4u8).prop_map(|(entity, port)| OutPort { entity, port });
    let to = move || (id(), 0..4u8).prop_map(|(entity, port)| InPort { entity, port });
    prop_oneof![
        id().prop_map(|id| Command::RemoveBuilding { id }),
        from().prop_map(|from| Command::Disconnect { from }),
        (from(), to()).prop_map(|(from, to)| Command::Connect { from, to }),
        (from(), to(), 0..6u16, -500i64..2000).prop_map(|(from, to, tier, length)| {
            Command::PlaceBelt {
                from,
                to,
                tier: BeltTierId(tier),
                length: Mm(length),
            }
        }),
        (id(), 0..9u16).prop_map(|(machine, recipe)| Command::SetRecipe {
            machine,
            recipe: RecipeId(recipe),
        }),
        (id(), 0..4u8, prop::option::of((0..6u16).prop_map(ItemId))).prop_map(
            |(building, port, item)| Command::SetFilter {
                building,
                port,
                item,
            }
        ),
    ]
}

/// Writes a log, applying each command to a scratch world as it goes to know
/// what exists. Which commands are valid never depends on the items moving, so
/// the scratch world's clock doesn't have to match the log's.
struct Builder {
    scratch: World,
    log: Vec<Stamped>,
    at: (Tick, PlayerId),
}

impl Builder {
    fn new(data: Arc<GameData>) -> Self {
        Self {
            scratch: World::with_data(data),
            log: Vec::new(),
            at: (0, PlayerId(0)),
        }
    }

    fn send(&mut self, cmd: Command) -> Option<EntityId> {
        let (tick, player) = self.at;
        let seq = self.log.len() as u32;
        let stamped = Stamped {
            tick,
            player,
            seq,
            cmd,
        };
        let now = self.scratch.tick();
        let scratch_stamped = Stamped {
            tick: now,
            ..stamped.clone()
        };
        self.scratch
            .queue(scratch_stamped)
            .expect("one command per tick");
        self.scratch.step();
        self.log.push(stamped);
        let outcome = self.scratch.take_outcomes().remove(0);
        outcome.result.ok().flatten()
    }

    fn place(&mut self, building: Building) {
        let Building {
            kind,
            recipe,
            filters,
        } = building;
        let id = self
            .send(Command::PlaceBuilding { kind })
            .expect("always valid");
        if kind.is_machine()
            && let Some(recipe) = recipe
        {
            self.send(Command::SetRecipe {
                machine: id,
                recipe,
            });
        }
        let filtered = [BuildingKind::FilterSplitter, BuildingKind::Storage];
        if filtered.contains(&kind) {
            for (port, item) in (0..kind.ports().1)
                .zip(filters)
                .filter(|(_, item)| item.is_some())
            {
                self.send(Command::SetFilter {
                    building: id,
                    port,
                    item,
                });
            }
        }
    }

    /// Links a free output to a free input, if there are any. To get items
    /// moving it starts from outputs that items can reach, and avoids machines
    /// that don't take them.
    fn link(&mut self, link: Link) {
        let carried = self.carried_items();
        let (mut outs, mut ins) = (Vec::new(), Vec::new());
        for (entity, e) in self.scratch.entities() {
            let (inputs, outputs) = e.ports();
            outs.extend((0..outputs).map(|port| OutPort { entity, port }));
            ins.extend((0..inputs).map(|port| InPort { entity, port }));
        }
        for (from, to) in self.scratch.links() {
            outs.retain(|&port| port != from);
            ins.retain(|&port| port != to);
        }
        prefer(&mut outs, |out| !carried[&out.entity].is_empty());
        let Some(from) = pick(link.from, outs) else {
            return;
        };
        prefer(&mut ins, |to| match self.scratch.entity(to.entity) {
            Some(Entity::Machine(m)) if picks(m) => {
                let data = self.scratch.data();
                let mut items = carried[&from.entity].iter();
                items.any(|&item| data.recipe_for_input(m.kind, item).is_some())
            }
            Some(Entity::Machine(m)) => self.recipe_of(m).is_some_and(|recipe| {
                let mut inputs = recipe.inputs.iter();
                inputs.any(|stack| carried[&from.entity].contains(&stack.item))
            }),
            _ => true,
        });
        let Some(to) = pick(link.to, ins) else {
            return;
        };
        self.send(match link.belt {
            Some((tier, length)) => Command::PlaceBelt {
                from,
                to,
                tier,
                length,
            },
            None => Command::Connect { from, to },
        });
    }

    fn recipe_of(&self, machine: &Machine) -> Option<Recipe> {
        self.scratch.data().recipe(machine.recipe.id()?).cloned()
    }

    /// The items that could come out of each entity.
    fn carried_items(&self) -> BTreeMap<EntityId, BTreeSet<ItemId>> {
        let mut carried = BTreeMap::new();
        for (id, entity) in self.scratch.entities() {
            let made = match entity {
                Entity::Machine(m) => self.recipe_of(m).map(|recipe| recipe.outputs),
                _ => None,
            };
            let items = made.into_iter().flatten().map(|stack| stack.item);
            carried.insert(id, items.collect::<BTreeSet<_>>());
        }
        // Follow the links until nothing spreads any further.
        loop {
            let before = carried.clone();
            let data = self.scratch.data();
            for (from, to) in self.scratch.links() {
                let items = carried[&from.entity].clone();
                let items: BTreeSet<ItemId> = match self.scratch.entity(to.entity) {
                    // What it makes of them, if it picks its recipe by them.
                    Some(Entity::Machine(m)) if picks(m) => (items.into_iter())
                        .filter_map(|item| data.recipe_for_input(m.kind, item))
                        .flat_map(|id| data.recipe(id).expect("found").outputs.clone())
                        .map(|stack| stack.item)
                        .collect(),
                    Some(Entity::Machine(_)) => continue,
                    _ => items,
                };
                carried.entry(to.entity).or_default().extend(items);
            }
            if carried == before {
                return carried;
            }
        }
    }

    fn disconnect(&mut self, out: Index) {
        let outs = self.scratch.links().map(|(from, _)| from).collect();
        if let Some(from) = pick(out, outs) {
            self.send(Command::Disconnect { from });
        }
    }

    fn pick_entity(&self, index: Index, matches: impl Fn(&Entity) -> bool) -> Option<EntityId> {
        let entities = self.scratch.entities();
        let matching = entities.filter(|(_, e)| matches(e)).map(|(id, _)| id);
        pick(index, matching.collect())
    }

    fn edit(&mut self, edit: Edit) {
        match edit {
            Edit::Place(building, link) => {
                self.place(building);
                self.link(link);
            }
            Edit::Remove(index) => {
                if let Some(id) = self.pick_entity(index, |_| true) {
                    self.send(Command::RemoveBuilding { id });
                }
            }
            Edit::Disconnect(out) => self.disconnect(out),
            Edit::Reconnect(out, link) => {
                self.disconnect(out);
                self.link(link);
            }
            Edit::SetRecipe(index, recipe) => {
                let made_in = data().recipe(recipe).map(|r| r.made_in);
                let runs_it =
                    |e: &Entity| matches!(e, Entity::Machine(m) if Some(m.kind) == made_in);
                if let Some(machine) = self.pick_entity(index, runs_it) {
                    self.send(Command::SetRecipe { machine, recipe });
                }
            }
            Edit::SetFilter(index, port, item) => {
                let has_filter = |e: &Entity| match e {
                    Entity::Splitter(s) => s.filter.is_some(),
                    Entity::Storage(_) => true,
                    _ => false,
                };
                if let Some(building) = self.pick_entity(index, has_filter) {
                    let outputs = self.scratch.entity(building).unwrap().ports().1;
                    self.send(Command::SetFilter {
                        building,
                        port: port % outputs,
                        item,
                    });
                }
            }
            Edit::Stray(cmd) => {
                self.send(cmd);
            }
        }
    }
}

/// Whether a machine picks its recipe by what it is given, now and later.
pub fn picks(machine: &Machine) -> bool {
    machine.kind.picks_recipe() && !matches!(machine.recipe, Choice::Set(_))
}

/// Keeps only what `wanted` matches, unless that is nothing.
fn prefer<T>(from: &mut Vec<T>, wanted: impl Fn(&T) -> bool) {
    if from.iter().any(&wanted) {
        from.retain(wanted);
    }
}

fn pick<T>(index: Index, mut from: Vec<T>) -> Option<T> {
    (!from.is_empty()).then(|| from.swap_remove(index.index(from.len())))
}

/// Puts two logs into one world. `b`'s players are renumbered to keep stamps
/// unique, and entity IDs to what they become in the merged world.
/// `outcomes_*` are the outcomes of running each log alone, in order. Returns
/// the merged log and, for each log, pairs of (ID alone, ID merged).
pub fn merge(
    a: (&[Stamped], &[Outcome]),
    b: (&[Stamped], &[Outcome]),
) -> (Vec<Stamped>, [Vec<(EntityId, EntityId)>; 2]) {
    let b_player = |player: PlayerId| PlayerId(player.0 + 100);
    let side_of = |player: PlayerId| usize::from(player.0 >= 100);

    let mut created: Vec<(Tick, PlayerId, u32, EntityId)> = Vec::new();
    for (outcomes, is_b) in [(a.1, false), (b.1, true)] {
        created.extend(outcomes.iter().filter_map(|o| {
            let player = if is_b { b_player(o.player) } else { o.player };
            Some((o.tick, player, o.seq, o.result.ok()??))
        }));
    }
    created.sort();
    let mut ids = [Vec::new(), Vec::new()];
    for (new, (_, player, _, old)) in (0..).map(EntityId).zip(created) {
        ids[side_of(player)].push((old, new));
    }

    let mut merged = a.0.to_vec();
    merged.extend(b.0.iter().map(|stamped| Stamped {
        player: b_player(stamped.player),
        ..stamped.clone()
    }));
    for stamped in &mut merged {
        let ids = &ids[side_of(stamped.player)];
        rename_entities(&mut stamped.cmd, |old| {
            let found = ids.iter().find(|(alone, _)| *alone == old);
            // Never created, so it mustn't become an entity of the other log.
            found.map_or(EntityId(u32::MAX), |&(_, new)| new)
        });
    }
    (merged, ids)
}

fn rename_entities(cmd: &mut Command, rename: impl Fn(EntityId) -> EntityId) {
    match cmd {
        Command::PlaceBuilding { .. }
        | Command::PlaceFoundations { .. }
        | Command::RemoveFoundation { .. }
        | Command::Build(_)
        | Command::Watch(_)
        | Command::Unwatch(_)
        | Command::BuildOnGround { .. } => {}
        Command::PlaceBelt { from, to, .. }
        | Command::LayBelt { from, to, .. }
        | Command::Connect { from, to } => {
            from.entity = rename(from.entity);
            to.entity = rename(to.entity);
        }
        Command::Disconnect { from } => from.entity = rename(from.entity),
        Command::RemoveBuilding { id }
        | Command::SetRecipe { machine: id, .. }
        | Command::SetFilter { building: id, .. }
        | Command::Rotate { building: id, .. }
        | Command::BuildShip { pad: id, .. } => *id = rename(*id),
        Command::SetRoute { stops, .. } => {
            for stop in stops {
                stop.pad = rename(stop.pad);
            }
        }
        Command::RemoveShip { .. }
        | Command::SetDriveMode { .. }
        | Command::TakeControl { .. }
        | Command::ReleaseControl { .. }
        | Command::Steer { .. }
        | Command::SetSpin { .. }
        | Command::Drop { .. }
        | Command::Walk { .. }
        | Command::RemoveThing { .. }
        | Command::SetOrbit { .. } => {}
    }
}

/// The built-in data, but furnaces use 4 iron ore a minute, as milestone 1 is about. The
/// recipes of the game are free to change.
#[allow(dead_code, reason = "not every test file uses it")]
pub fn slow_smelting() -> GameData {
    const SMELT: &str = "recipes/furnace/smelt_iron.ron";
    let slow = r#"(id: 2, seconds: "15", inputs: [("iron_ore", 1)], outputs: [("iron_plate", 1)])"#;
    let files = sim::data::BUILT_IN_FILES.iter().copied();
    let files = files.map(|(path, text)| (path, if path == SMELT { slow } else { text }));
    GameData::from_files(files).expect("valid")
}
