//! Deterministic, engine-independent simulation core.
//!
//! One [`World::step`] has three stages, all seeing the same `now`:
//!
//! 1. **Commands** stamped for this tick are applied in `(player, seq)` order.
//! 2. **Update**: every entity advances using only its own state.
//! 3. **Transfer**: every link moves at most one item. All links are decided
//!    from the same state before any of them is applied.
//!
//! So nothing depends on the order entities are visited in, and no effect
//! crosses an entity boundary in less than one tick. Splitting the world into
//! independently advanced islands relies on both properties.
//!
//! State holds absolute ticks ("finishes at"), never countdowns: an entity
//! that is merely waiting does not change.
//!
//! # Where things live
//!
//! - [`objects`]: everything that can be placed, one file each, and [`Entity`],
//!   which holds any of them. `production` has the buildings that run recipes,
//!   `logistics` belts, splitters, mergers and storage.
//! - [`world`]: the state, the per-tick rules, and what goes in and out. `command` is
//!   what players can do and `notice` what they have to be told. `entities` and
//!   `links` are its tables, `layout` is where things stand, `hash` sums it all up.
//! - `jump`: the shortcut behind [`World::pass_to`] and [`World::jump_to`], split into
//!   `schedule` (cutting the world into islands), `island` (running one) and `cycle`
//!   (loops and flows).
//! - [`orbits`]: planets and moons in `bodies`, and how anything moves in space in
//!   `orbit` and `patched` (spheres of influence). `watch` and `solve` tell in advance
//!   when something about that changes.
//! - [`ships`]: ships built from blocks, how they fly, and their routes between docking
//!   pads, with flight plans run in advance; their rings, and docking.
//! - [`physics`]: crates and robots in bubbles, felt gravity, and rapier, the only place
//!   with floats.
//! - `pool`: worker threads for work that is only a cache (flight plans), shared by
//!   every world, a fixed number however many jobs.
//! - [`terrain`]: the surface of each body: height, biomes, liquids and ore deposits.
//! - [`maths_types`]: exact numbers, vectors, rotations and ticks.
//! - [`data`]: items, recipes, belt tiers and bodies, read from files.

pub mod data;
mod jump;
pub mod maths_types;
pub mod objects;
pub mod orbits;
pub mod physics;
mod pool;
pub mod ships;
pub mod terrain;
pub mod world;

pub use data::{BeltTierId, GameData, ItemId, RecipeId};
pub use maths_types::fx::{Fx, Mm};
pub use maths_types::real::{Angle, Pos, Real, Vec3};
pub use maths_types::time::{TICKS_PER_SECOND, Tick};
pub use objects::{BuildingKind, Entity, EntityId, InPort, OutPort};
pub use orbits::bodies::{BodyId, Place};
pub use orbits::watch::{Watch, WatchId};
pub use physics::{Bubble, Kind, ThingId};
pub use ships::design::{Block, Design, DriveMode, Part};
pub use ships::{Cargo, Ship, ShipId, Stop};
pub use world::command::{Command, CommandLog, Outcome, PlayerId, Rejection, Stamped};
pub use world::layout::{Cell, GridId, Placement, Rotation};
pub use world::notice::{About, Notice};
pub use world::profile::{Profile, Span};
pub use world::{IslandInfo, Tier, World, WorldState};
