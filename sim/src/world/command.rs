//! Player commands: the only way anything outside the core changes the world.

use crate::data::{BeltTierId, BuildingKind, ItemId, RecipeId};
use crate::maths_types::fx::Mm;
use crate::maths_types::real::{Angle, Pos};
use crate::maths_types::time::Tick;
use crate::objects::{EntityId, InPort, OutPort};
use crate::orbits::bodies::BodyId;
use crate::orbits::watch::{Watch, WatchId};
use crate::world::layout::{Cell, GridId, Placement, Rotation};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct PlayerId(pub u16);

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Command {
    // Only append: saves store the position.
    /// Makes a building without a position. It can only be linked to others like it.
    /// For tests and benchmarks: players use [`Build`](Self::Build).
    PlaceBuilding {
        kind: BuildingKind,
    },
    /// Makes a belt of any length between buildings without a position, and links
    /// both of its ends. Players use [`LayBelt`](Self::LayBelt).
    PlaceBelt {
        from: OutPort,
        to: InPort,
        tier: BeltTierId,
        length: Mm,
    },
    /// Removes any entity, its links and its contents.
    RemoveBuilding {
        id: EntityId,
    },
    /// Changing recipe discards the machine's contents and current craft.
    SetRecipe {
        machine: EntityId,
        recipe: RecipeId,
    },
    /// Sets or clears the filter on an output of a filter splitter or storage.
    SetFilter {
        building: EntityId,
        port: u8,
        item: Option<ItemId>,
    },
    /// Links two ports directly, with no belt between them.
    Connect {
        from: OutPort,
        to: InPort,
    },
    Disconnect {
        from: OutPort,
    },
    /// Adds foundations around a point near the surface, to a grid that they touch or
    /// else as a new grid. `heading` is where their x axis points, anticlockwise from
    /// east.
    PlaceFoundations {
        body: BodyId,
        at: Pos,
        heading: Angle,
        width: u8,
        depth: u8,
    },
    /// Only if nothing stands on it.
    RemoveFoundation {
        grid: GridId,
        cell: Cell,
    },
    Build(Placement),
    /// Turns a building to face another way. Its links have to be removed first.
    Rotate {
        building: EntityId,
        rotation: Rotation,
    },
    /// Lays a belt from port to port, as long as the way there, and links its ends.
    LayBelt {
        from: OutPort,
        to: InPort,
        tier: BeltTierId,
    },
    /// Asks for a notice whenever something begins or ends.
    Watch(Watch),
    Unwatch(WatchId),
    /// Makes a building on bare ground, with a point in its middle. `heading` is where
    /// its x axis points, as for [`PlaceFoundations`](Self::PlaceFoundations).
    BuildOnGround {
        kind: BuildingKind,
        body: BodyId,
        at: Pos,
        heading: Angle,
    },
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Stamped {
    /// The tick whose step applies the command.
    pub tick: Tick,
    pub player: PlayerId,
    /// Order within this player's commands for this tick.
    pub seq: u32,
    pub cmd: Command,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Rejection {
    /// Stamped for a tick that has already run.
    TooLate,
    /// Another command has the same `(tick, player, seq)`.
    DuplicateStamp,
    NoSuchEntity,
    NoSuchPort,
    PortInUse,
    NotConnected,
    NoSuchRecipe,
    NoSuchItem,
    NoSuchBeltTier,
    WrongBuilding,
    BadBeltLength,
    NoSuchGrid,
    NoSuchBody,
    /// Something else is there.
    SpaceTaken,
    NoFoundation,
    /// The ports don't touch, or only one of them has a position.
    PortsDontMeet,
    /// Its links have to go first.
    StillLinked,
    /// A size or rotation that doesn't exist.
    BadSize,
    TooFar,
    /// It was made without a position.
    NotPlaced,
    NoSuchWatch,
    /// It can't stand on foundations.
    NeedsGround,
}

/// What happened to a command when its tick came.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Outcome {
    pub tick: Tick,
    pub player: PlayerId,
    pub seq: u32,
    /// The created entity, for commands that create one.
    pub result: Result<Option<EntityId>, Rejection>,
}
