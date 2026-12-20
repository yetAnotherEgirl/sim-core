//! Game data: items, recipes and belt tiers, loaded from RON.
//!
//! The built-in data is the `.ron` files in `sim/data`, which `build.rs` embeds:
//!
//! - `items/<category>/<item>.ron` is an item, such as `(id: 0)`. The category is
//!   only for people.
//! - `recipes/<building>/<recipe>.ron` is a recipe, made in that building:
//!   `(id: 2, seconds: "3", inputs: [("iron_ore", 2)], outputs: [("iron_plate", 1)])`.
//!   `seconds` is a decimal string and must be a whole number of ticks. Input port N
//!   takes the Nth input; output port N gives the Nth output.
//! - `bodies/<body>.ron` is the star, a planet or a moon. The star has id 0, and a body
//!   has a higher id than what it goes around. `scale.ron` multiplies their figures.
//! - `ships.ron` has the figures of the parts that ships are built from.
//! - `logistics.ron` has everything else.
//!
//! Files are named after what they define, in snake_case. Command logs and saves refer
//! to items and recipes by `id`, so never change one: a new file takes the next free
//! id. Saved states are stricter, and for now only load with exactly the data they were
//! made with.

use crate::maths_types::time::{TICKS_PER_SECOND, Tick, seconds_to_ticks};
pub use crate::objects::BuildingKind;
use crate::orbits::bodies::{self, Bodies, BodyId, RawBody, RawScale};
use crate::ships::design::ShipData;
use crate::terrain::Terrain;
use serde::de::{DeserializeOwned, IntoDeserializer, value};
use serde::{Deserialize, Serialize};

const TICKS_PER_MINUTE: u64 = TICKS_PER_SECOND * 60;

/// The path, relative to `sim/data` and with forward slashes, and the text of every
/// built-in data file, sorted by path.
pub static BUILT_IN_FILES: &[(&str, &str)] = include!(concat!(env!("OUT_DIR"), "/data_files.rs"));

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct ItemId(pub u16);

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct RecipeId(pub u16);

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct BeltTierId(pub u16);

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Stack {
    pub item: ItemId,
    pub count: u32,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Recipe {
    pub name: String,
    pub made_in: BuildingKind,
    pub duration: Tick,
    /// Input port N takes `inputs[N]`.
    pub inputs: Vec<Stack>,
    /// Output port N gives `outputs[N]`.
    pub outputs: Vec<Stack>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct BeltTier {
    pub name: String,
    /// Ticks for an item to move one item spacing: the reciprocal of throughput.
    pub ticks_per_item: Tick,
}

/// Validated game data. Build it with [`GameData::from_files`] or
/// [`GameData::from_ron`].
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct GameData {
    items: Vec<String>,
    recipes: Vec<Recipe>,
    belt_tiers: Vec<BeltTier>,
    belt_item_spacing_mm: i64,
    storage_capacity: u64,
    bodies: Bodies,
    /// Without it, no ships can be built.
    ships: Option<ShipData>,
}

impl GameData {
    /// The data files compiled into the crate.
    pub fn built_in() -> Self {
        Self::from_files(BUILT_IN_FILES.iter().copied()).expect("built-in data is valid")
    }

    /// Loads one file per item and recipe, given as (path, text) in any order. See the
    /// [module](self) for the layout; any other path is an error.
    pub fn from_files<'a>(
        files: impl IntoIterator<Item = (&'a str, &'a str)>,
    ) -> Result<Self, String> {
        let mut items = Vec::new();
        let mut recipes = Vec::new();
        let mut bodies = Vec::new();
        let mut logistics = None;
        let mut scale = None;
        let mut ships = None;
        for (path, text) in files {
            match read_file(path, text).map_err(|e| format!("{path}: {e}"))? {
                DataFile::Item(id, item) => items.push((id, path, item)),
                DataFile::Recipe(id, recipe) => recipes.push((id, path, recipe)),
                DataFile::Body(body) => bodies.push((body.id, path, body)),
                DataFile::Logistics(file) => {
                    if logistics.replace(file).is_some() {
                        return Err(format!("{path}: given twice"));
                    }
                }
                DataFile::Scale(file) => {
                    if scale.replace(file).is_some() {
                        return Err(format!("{path}: given twice"));
                    }
                }
                DataFile::Ships(file) => {
                    if ships.replace(file).is_some() {
                        return Err(format!("{path}: given twice"));
                    }
                }
            }
        }
        let (item_paths, items) = in_id_order(items)?;
        let (recipe_paths, recipes) = in_id_order(recipes)?;
        let (body_paths, bodies) = in_id_order(bodies)?;
        let logistics = logistics.ok_or(format!("{LOGISTICS}: missing"))?;

        let raw = RawData {
            items,
            recipes,
            belt_tiers: logistics.belt_tiers,
            belt_item_spacing_mm: logistics.belt_item_spacing_mm,
            storage_capacity: logistics.storage_capacity,
            bodies,
            scale: scale.ok_or(format!("{SCALE}: missing"))?,
            ships,
        };
        raw.validate().map_err(|(part, e)| {
            let path = match part {
                Part::Item(id) => item_paths[id],
                Part::Recipe(id) => recipe_paths[id],
                Part::Body(id) => body_paths[id],
                Part::Logistics => LOGISTICS,
                Part::Scale => SCALE,
                Part::Ships => SHIPS,
            };
            format!("{path}: {e}")
        })
    }

    /// Loads a single document with lists of items and recipes, whose positions are
    /// their ids. Meant for small sets of test data.
    pub fn from_ron(text: &str) -> Result<Self, String> {
        let raw: RawData = parse(text)?;
        raw.validate().map_err(|(_, e)| e)
    }

    /// The same data with the terrain of every body made from other seeds (`salt` mixed
    /// into each), for trying other worlds. Salt 0 gives the data unchanged; any other
    /// changes its [`stable_hash`](crate::world::hash::stable_hash), so saves made with
    /// one don't load with the other.
    pub fn with_terrain_seed(&self, salt: u64) -> Self {
        let mut data = self.clone();
        for (id, body) in self.bodies.iter() {
            let terrain = body.terrain.reseeded(&body.name, salt, &self.items);
            let terrain = terrain.expect("seeds can't make valid terrain invalid");
            data.bodies.set_terrain(id, terrain);
        }
        data
    }

    pub fn item(&self, name: &str) -> Option<ItemId> {
        index_of(self.items.iter(), name).map(ItemId)
    }

    pub fn recipe_id(&self, name: &str) -> Option<RecipeId> {
        index_of(self.recipes.iter().map(|r| &r.name), name).map(RecipeId)
    }

    pub fn belt_tier_id(&self, name: &str) -> Option<BeltTierId> {
        index_of(self.belt_tiers.iter().map(|t| &t.name), name).map(BeltTierId)
    }

    pub fn item_name(&self, id: ItemId) -> Option<&str> {
        self.items.get(usize::from(id.0)).map(String::as_str)
    }

    pub fn recipe(&self, id: RecipeId) -> Option<&Recipe> {
        self.recipes.get(usize::from(id.0))
    }

    /// Every recipe made in a kind of building, by id.
    pub fn recipes_in(&self, kind: BuildingKind) -> impl Iterator<Item = (RecipeId, &Recipe)> {
        let all = (0..).map(RecipeId).zip(&self.recipes);
        all.filter(move |(_, recipe)| recipe.made_in == kind)
    }

    /// The recipe a building picks for itself when given `item`: the first made
    /// in it whose only input is that item. Lowest id first, so appending recipes
    /// never changes what an existing one picks.
    pub fn recipe_for_input(&self, kind: BuildingKind, item: ItemId) -> Option<RecipeId> {
        let mut found = self.recipes_in(kind);
        let takes =
            |recipe: &Recipe| matches!(recipe.inputs[..], [Stack { item: i, .. }] if i == item);
        found.find(|(_, recipe)| takes(recipe)).map(|(id, _)| id)
    }

    pub fn belt_tier(&self, id: BeltTierId) -> Option<&BeltTier> {
        self.belt_tiers.get(usize::from(id.0))
    }

    /// The recipe a mining drill on a deposit of this item runs: the first that makes
    /// only it.
    pub fn mining_recipe(&self, item: ItemId) -> Option<RecipeId> {
        let found = self.recipes.iter().position(|r| {
            r.made_in == BuildingKind::MiningDrill
                && r.outputs.len() == 1
                && r.outputs[0].item == item
        });
        found.map(|i| RecipeId(i as u16))
    }

    pub fn belt_item_spacing_mm(&self) -> i64 {
        self.belt_item_spacing_mm
    }

    pub fn storage_capacity(&self) -> u64 {
        self.storage_capacity
    }

    pub fn bodies(&self) -> &Bodies {
        &self.bodies
    }

    /// The surface of a body, if it exists.
    pub fn terrain(&self, body: BodyId) -> Option<&Terrain> {
        self.bodies.get(body).map(|b| &b.terrain)
    }

    pub fn ships(&self) -> Option<&ShipData> {
        self.ships.as_ref()
    }
}

fn index_of<'a>(mut names: impl Iterator<Item = &'a String>, name: &str) -> Option<u16> {
    names
        .position(|n| n == name)
        .and_then(|i| u16::try_from(i).ok())
}

const LOGISTICS: &str = "logistics.ron";
const SCALE: &str = "scale.ron";
const SHIPS: &str = "ships.ron";

enum DataFile {
    Item(u16, String),
    Recipe(u16, RawRecipe),
    Body(RawBody),
    Logistics(LogisticsFile),
    Scale(RawScale),
    Ships(ShipData),
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ItemFile {
    id: u16,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RecipeFile {
    id: u16,
    seconds: String,
    inputs: Vec<(String, u32)>,
    outputs: Vec<(String, u32)>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct LogisticsFile {
    belt_tiers: Vec<RawBeltTier>,
    belt_item_spacing_mm: i64,
    storage_capacity: u64,
}

fn parse<T: DeserializeOwned>(text: &str) -> Result<T, String> {
    ron::from_str(text).map_err(|e| e.to_string())
}

/// The path says what a file is, and the name and building of what it defines.
fn read_file(path: &str, text: &str) -> Result<DataFile, String> {
    if path == LOGISTICS {
        return parse(text).map(DataFile::Logistics);
    }
    if path == SCALE {
        return parse(text).map(DataFile::Scale);
    }
    if path == SHIPS {
        return parse(text).map(DataFile::Ships);
    }
    let parts: Vec<_> = path
        .strip_suffix(".ron")
        .map_or(vec![], |path| path.split('/').collect());
    match parts[..] {
        ["items", _, name] => {
            check_snake_case(name)?;
            let file: ItemFile = parse(text)?;
            Ok(DataFile::Item(file.id, name.into()))
        }
        ["recipes", building, name] => {
            check_snake_case(name)?;
            let made_in = building_kind(building)?;
            let file: RecipeFile = parse(text)?;
            let recipe = RawRecipe {
                name: name.into(),
                made_in,
                seconds: file.seconds,
                inputs: file.inputs,
                outputs: file.outputs,
            };
            Ok(DataFile::Recipe(file.id, recipe))
        }
        ["bodies", name] => {
            check_snake_case(name)?;
            let mut body: RawBody = parse(text)?;
            body.name = name.into();
            Ok(DataFile::Body(body))
        }
        _ => Err(format!(
            "not items/<category>/<item>.ron, recipes/<building>/<recipe>.ron, \
             bodies/<body>.ron, {LOGISTICS}, {SCALE} or {SHIPS}"
        )),
    }
}

/// Finds `MiningDrill` for `mining_drill`, through serde so that there is no second
/// list of kinds.
fn building_kind(directory: &str) -> Result<BuildingKind, String> {
    check_snake_case(directory)?;
    let pascal_case: String = directory
        .split('_')
        .flat_map(|word| [word[..1].to_ascii_uppercase(), word[1..].into()])
        .collect();
    BuildingKind::deserialize(pascal_case.into_deserializer())
        .map_err(|e: value::Error| e.to_string())
}

/// Also keeps out names that differ only in case, which Windows can't tell apart.
fn check_snake_case(name: &str) -> Result<(), String> {
    let is_word = |word: &str| {
        let mut bytes = word.bytes();
        !word.is_empty() && bytes.all(|b| b.is_ascii_lowercase() || b.is_ascii_digit())
    };
    if !name.split('_').all(is_word) {
        return Err(format!("{name:?} is not snake_case"));
    }
    Ok(())
}

/// Splits (id, path, value) into paths and values whose positions are their ids.
fn in_id_order<T>(mut files: Vec<(u16, &str, T)>) -> Result<(Vec<&str>, Vec<T>), String> {
    files.sort_by_key(|&(id, path, _)| (id, path));
    // First, as a duplicate usually leaves a gap too.
    if let Some([a, b]) = files.array_windows().find(|[a, b]| a.0 == b.0) {
        return Err(format!("{}: has the same id, {}, as {}", b.1, b.0, a.1));
    }
    if let Some((free, (id, path, _))) = (0..).zip(&files).find(|(i, file)| *i != file.0) {
        return Err(format!("{path}: has id {id}, but nothing has id {free}"));
    }
    Ok(files
        .into_iter()
        .map(|(_, path, value)| (path, value))
        .unzip())
}

/// All data as written, before names are resolved and units converted.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawData {
    items: Vec<String>,
    recipes: Vec<RawRecipe>,
    belt_tiers: Vec<RawBeltTier>,
    belt_item_spacing_mm: i64,
    storage_capacity: u64,
    #[serde(default)]
    bodies: Vec<RawBody>,
    #[serde(default)]
    scale: RawScale,
    #[serde(default)]
    ships: Option<ShipData>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawRecipe {
    name: String,
    made_in: BuildingKind,
    seconds: String,
    inputs: Vec<(String, u32)>,
    outputs: Vec<(String, u32)>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawBeltTier {
    name: String,
    items_per_minute: u64,
}

/// Where an error is, by position, for [`GameData::from_files`] to name the file.
enum Part {
    Item(usize),
    Recipe(usize),
    Body(usize),
    Logistics,
    Scale,
    Ships,
}

impl RawData {
    fn validate(self) -> Result<GameData, (Part, String)> {
        let logistics_error = |e: String| (Part::Logistics, e);
        check_names("item", self.items.iter()).map_err(|(i, e)| (Part::Item(i), e))?;
        check_names("recipe", self.recipes.iter().map(|r| &r.name))
            .map_err(|(i, e)| (Part::Recipe(i), e))?;
        check_names("belt tier", self.belt_tiers.iter().map(|t| &t.name))
            .map_err(|(_, e)| logistics_error(e))?;
        if self.belt_item_spacing_mm <= 0 {
            return Err(logistics_error(
                "belt_item_spacing_mm must be positive".into(),
            ));
        }
        if self.storage_capacity == 0 {
            return Err(logistics_error("storage_capacity must be positive".into()));
        }

        check_names("body", self.bodies.iter().map(|b| &b.name))
            .map_err(|(i, e)| (Part::Body(i), e))?;
        self.scale.check().map_err(|e| (Part::Scale, e))?;
        let (mut bodies, terrains) =
            bodies::resolve(self.bodies, &self.scale).map_err(|(i, e)| (Part::Body(i), e))?;

        if let Some(ships) = &self.ships {
            ships.check().map_err(|e| (Part::Ships, e))?;
        }

        let items = self.items;
        let recipes = self
            .recipes
            .into_iter()
            .enumerate()
            .map(|(i, r)| {
                let name = r.name.clone();
                r.resolve(&items)
                    .map_err(|e| (Part::Recipe(i), format!("recipe {name}: {e}")))
            })
            .collect::<Result<_, _>>()?;
        let belt_tiers = self
            .belt_tiers
            .into_iter()
            .map(|t| {
                if t.items_per_minute == 0 || !TICKS_PER_MINUTE.is_multiple_of(t.items_per_minute) {
                    return Err(logistics_error(format!(
                        "belt tier {}: items_per_minute must divide {TICKS_PER_MINUTE}",
                        t.name
                    )));
                }
                Ok(BeltTier {
                    name: t.name,
                    ticks_per_item: TICKS_PER_MINUTE / t.items_per_minute,
                })
            })
            .collect::<Result<_, _>>()?;

        for (i, spec) in terrains.into_iter().enumerate() {
            let Some(spec) = spec else { continue };
            let id = BodyId(i as u16);
            let body = bodies.get(id).expect("one spec per body");
            let terrain = Terrain::new(id, &body.name.clone(), body.radius, spec, &items)
                .map_err(|e| (Part::Body(i), format!("terrain: {e}")))?;
            bodies.set_terrain(id, terrain);
        }
        Ok(GameData {
            items,
            recipes,
            belt_tiers,
            belt_item_spacing_mm: self.belt_item_spacing_mm,
            storage_capacity: self.storage_capacity,
            bodies,
            ships: self.ships,
        })
    }
}

impl RawRecipe {
    fn resolve(self, items: &[String]) -> Result<Recipe, String> {
        if !self.made_in.is_machine() {
            return Err(format!("{:?} does not run recipes", self.made_in));
        }
        let duration = seconds_to_ticks(&self.seconds)?;
        if duration == 0 {
            return Err("must take at least one tick".into());
        }
        let (max_inputs, max_outputs) = self.made_in.ports();
        Ok(Recipe {
            name: self.name,
            made_in: self.made_in,
            duration,
            inputs: resolve_stacks(self.inputs, items, max_inputs)?,
            outputs: resolve_stacks(self.outputs, items, max_outputs)?,
        })
    }
}

fn resolve_stacks(
    raw: Vec<(String, u32)>,
    items: &[String],
    ports: u8,
) -> Result<Vec<Stack>, String> {
    if raw.len() > usize::from(ports) {
        return Err(format!("{} items for {ports} ports", raw.len()));
    }
    raw.into_iter()
        .map(|(name, count)| {
            let item = index_of(items.iter(), &name).ok_or(format!("unknown item {name}"))?;
            // Machines hold two crafts' worth, which must fit in a u32.
            if count == 0 || count > u32::MAX / 2 {
                return Err(format!("bad count {count} for {name}"));
            }
            Ok(Stack {
                item: ItemId(item),
                count,
            })
        })
        .collect()
}

/// An error comes with the position of the name it is about.
fn check_names<'a>(
    what: &str,
    names: impl Iterator<Item = &'a String>,
) -> Result<(), (usize, String)> {
    let mut seen = std::collections::BTreeSet::new();
    for (i, name) in names.enumerate() {
        if !seen.insert(name) {
            return Err((i, format!("duplicate {what} {name}")));
        }
        if seen.len() > usize::from(u16::MAX) {
            return Err((i, format!("too many {what}s")));
        }
    }
    Ok(())
}

/// Every kind, found by decoding each position so that none can be forgotten.
#[cfg(test)]
pub(crate) fn all_kinds() -> impl Iterator<Item = BuildingKind> {
    (0..128u8).map_while(|position| postcard::from_bytes(&[position]).ok())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::orbits::bodies::BodyId;

    #[test]
    fn built_in_data_loads() {
        let data = GameData::built_in();
        let mine = data.recipe(data.recipe_id("mine_iron").unwrap()).unwrap();
        assert_eq!(mine.duration, 360);
        let basic = data.belt_tier(data.belt_tier_id("basic").unwrap()).unwrap();
        assert_eq!(basic.ticks_per_item, 60);

        let motor = data.recipe(data.recipe_id("motor").unwrap()).unwrap();
        let stack = |name, count| Stack {
            item: data.item(name).unwrap(),
            count,
        };
        assert_eq!(motor.made_in, BuildingKind::Crafter);
        assert_eq!(motor.duration, 120);
        assert_eq!(motor.inputs, [stack("gear", 1), stack("copper_wire", 3)]);
        assert_eq!(motor.outputs, [stack("motor", 1)]);
    }

    /// Saves and command logs depend on these: extend the lists, never change them.
    #[test]
    fn built_in_ids_are_stable() {
        let data = GameData::built_in();
        for (id, name) in (0..).zip([
            "iron_ore",
            "copper_ore",
            "iron_plate",
            "copper_sheet",
            "motor",
            "gear",
            "copper_wire",
        ]) {
            assert_eq!(data.item(name), Some(ItemId(id)), "{name}");
        }
        for (id, name) in (0..).zip([
            "mine_iron",
            "mine_copper",
            "smelt_iron",
            "smelt_copper",
            "motor",
            "gear",
            "copper_wire",
        ]) {
            assert_eq!(data.recipe_id(name), Some(RecipeId(id)), "{name}");
        }
        for (id, name) in (0..).zip(["fornax", "solum", "pulvaris"]) {
            assert_eq!(data.bodies().find(name), Some(BodyId(id)), "{name}");
        }
        for (id, name) in (0..).zip(["basic", "fast"]) {
            assert_eq!(data.belt_tier_id(name), Some(BeltTierId(id)), "{name}");
        }
    }

    #[test]
    fn both_formats_are_equivalent() {
        let document = r#"(
            items: ["ore", "plate"],
            recipes: [
                (name: "mine", made_in: MiningDrill, seconds: "1", inputs: [], outputs: [("ore", 1)]),
                (name: "smelt", made_in: Furnace, seconds: "2", inputs: [("ore", 1)], outputs: [("plate", 1)]),
            ],
            belt_tiers: [(name: "basic", items_per_minute: 60)],
            belt_item_spacing_mm: 500,
            storage_capacity: 10,
        )"#;
        let files = [
            (
                "recipes/furnace/smelt.ron",
                r#"(id: 1, seconds: "2", inputs: [("ore", 1)], outputs: [("plate", 1)])"#,
            ),
            ("items/a/plate.ron", "(id: 1)"),
            (
                "logistics.ron",
                r#"(belt_tiers: [(name: "basic", items_per_minute: 60)], belt_item_spacing_mm: 500, storage_capacity: 10)"#,
            ),
            ("items/b/ore.ron", "(id: 0)"),
            (
                SCALE,
                BUILT_IN_FILES.iter().find(|f| f.0 == SCALE).unwrap().1,
            ),
            (
                "recipes/mining_drill/mine.ron",
                r#"(id: 0, seconds: "1", inputs: [], outputs: [("ore", 1)])"#,
            ),
        ];
        assert_eq!(GameData::from_files(files), GameData::from_ron(document));
        assert!(GameData::from_ron(document).is_ok());
    }

    #[test]
    fn all_kinds_are_listed() {
        let kinds: Vec<_> = all_kinds().collect();
        assert_eq!(kinds.first(), Some(&BuildingKind::MiningDrill));
        assert_eq!(kinds.last(), Some(&BuildingKind::DockingPad));
        assert_eq!(kinds.len(), 8);
    }

    #[track_caller]
    fn assert_error_names(path: &str, data: Result<GameData, String>) {
        let error = data.expect_err("accepted");
        assert!(error.starts_with(&format!("{path}: ")), "{path}: {error}");
    }

    #[test]
    fn invalid_files_are_rejected() {
        const IRON: &str = "items/raw/iron_ore.ron";
        const MINE: &str = "recipes/mining_drill/mine_iron.ron";
        const MOON: &str = "bodies/pulvaris.ron";
        for (path, from, to) in [
            (IRON, "id: 0", "id: 0, name: \"iron_ore\""), // unknown field
            (MINE, "\"6\"", "\"0.001\""),                 // not a whole tick
            (MINE, "\"6\"", "\"0\""),                     // instant
            (MINE, "(\"iron_ore\", 1)", "(\"gold\", 1)"), // unknown item
            (MINE, "(\"iron_ore\", 1)", "(\"iron_ore\", 0)"), // nothing made
            (MINE, "inputs: []", "inputs: [(\"iron_ore\", 1)]"), // no such port
            (MINE, "id: 0", "id: 1"),                     // taken by mine_copper
            (LOGISTICS, "items_per_minute: 60", "items_per_minute: 7"),
            (LOGISTICS, "\"fast\"", "\"basic\""), // duplicate
            (LOGISTICS, "500", "0"),
            (LOGISTICS, "1000", "0"),
            (SCALE, "planet_sizes: 100", "planet_sizes: 0"),
            (MOON, "\"solum\"", "\"pulvaris\""), // around itself
            (SHIPS, "waste_permille: 50", "waste_permille: 1000"),
            (SHIPS, "block_mm: 2000", "block_mm: 0"),
            (SHIPS, "least_exhaust_kms: 30", "least_exhaust_kms: 3000"),
        ] {
            let edited = BUILT_IN_FILES.iter().find(|file| file.0 == path).unwrap();
            assert!(edited.1.contains(from), "{path}: no {from}");
            let edited = edited.1.replacen(from, to, 1);
            let files = BUILT_IN_FILES.iter().copied();
            let files = files.map(|file| {
                if file.0 == path {
                    (path, &*edited)
                } else {
                    file
                }
            });
            assert_error_names(path, GameData::from_files(files));
        }
    }

    #[test]
    fn invalid_extra_files_are_rejected() {
        let recipe = r#"(id: 7, seconds: "1", inputs: [], outputs: [])"#;
        for (path, text) in [
            ("items/raw/zinc_ore.ron", "(id: 4)"), // taken
            ("items/raw/zinc_ore.ron", "(id: 8)"), // leaves a gap
            ("items/raw/zinc_ore.ron", "(id: -1)"),
            ("items/raw/zinc_ore.ron", ""),
            ("items/raw/iron_plate.ron", "(id: 7)"), // in another category already
            ("items/raw/Zinc.ron", "(id: 7)"),
            ("items/raw/zinc_ore.txt", "(id: 7)"),
            ("items/zinc_ore.ron", "(id: 7)"),
            ("fluids/water.ron", "(id: 0)"),
            ("recipes/furnace/mine_iron.ron", recipe), // in another building already
            ("recipes/storage/new.ron", recipe),       // not a machine
            ("recipes/oven/new.ron", recipe),          // no such building
            ("recipes/Furnace/new.ron", recipe),
            ("recipes/new.ron", recipe),
            (
                LOGISTICS,
                BUILT_IN_FILES.iter().find(|f| f.0 == LOGISTICS).unwrap().1,
            ),
        ] {
            let files = BUILT_IN_FILES.iter().copied().chain([(path, text)]);
            assert_error_names(path, GameData::from_files(files));
        }
        let files = BUILT_IN_FILES.iter().copied();
        assert_error_names(
            LOGISTICS,
            GameData::from_files(files.filter(|f| f.0 != LOGISTICS)),
        );
    }
}
