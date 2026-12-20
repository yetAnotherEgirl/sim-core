//! Player commands: the only way anything outside the core changes the world.

use crate::data::{BeltTierId, BuildingKind, GameData, ItemId, RecipeId};
use crate::maths_types::fx::Mm;
use crate::maths_types::real::{Angle, Pos};
use crate::maths_types::time::Tick;
use crate::objects::{EntityId, InPort, OutPort};
use crate::orbits::bodies::BodyId;
use crate::orbits::watch::{Watch, WatchId};
use crate::physics::{Bubble, Kind, ThingId};
use crate::ships::design::{Design, DriveMode};
use crate::ships::insertion::OrbitTarget;
use crate::ships::{ShipId, Stop};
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
    /// Builds a ship standing on a docking pad, with full tanks. Gives its hold, the
    /// entity that its cargo is in. Ships get IDs in the order they are built.
    BuildShip {
        pad: EntityId,
        design: Design,
    },
    /// Removes a ship, and its hold with everything in it.
    RemoveShip {
        ship: ShipId,
    },
    /// Visits the stops in turn, for ever, loading or unloading at each. Flights are
    /// planned for at most `cruise` mm/s² besides holding up against gravity.
    SetRoute {
        ship: ShipId,
        stops: Vec<Stop>,
        cruise: u32,
    },
    SetDriveMode {
        ship: ShipId,
        mode: DriveMode,
    },
    /// Lets a player fly a ship by hand. It leaves its pad, and its route waits.
    TakeControl {
        ship: ShipId,
    },
    /// Back to its route, from wherever it is.
    ReleaseControl {
        ship: ShipId,
    },
    /// For a ship flown by hand: the throttle in thousandths, and how fast to turn
    /// around its own x, y and z axes, in thousandths of the fastest it can.
    Steer {
        ship: ShipId,
        throttle: u16,
        turn: [i16; 3],
    },
    /// Turns a ring of a ship towards this rate, in rpm, as fast as its motors can.
    SetSpin {
        ship: ShipId,
        ring: u8,
        rpm: i16,
    },
    /// Puts a crate or a robot somewhere in a bubble, at rest in it. `at` is in µm.
    Drop {
        bubble: Bubble,
        at: [i64; 3],
        kind: Kind,
    },
    /// What a robot is to do until told otherwise: see [`Walk`](crate::physics::Walk).
    Walk {
        thing: ThingId,
        dir: [i16; 3],
        jump: bool,
    },
    RemoveThing {
        thing: ThingId,
    },
    /// Flies into a circular orbit around a body of the same planet's system, from
    /// wherever it is, and stays there, on rails. It leaves its route. Planned for at
    /// most `cruise` mm/s² besides holding up against gravity, as for a route.
    SetOrbit {
        ship: ShipId,
        target: OrbitTarget,
        cruise: u32,
    },
}

impl Command {
    /// The ship it is about, if it is about an existing one.
    pub fn ship(&self) -> Option<ShipId> {
        match *self {
            Self::RemoveShip { ship }
            | Self::SetRoute { ship, .. }
            | Self::SetDriveMode { ship, .. }
            | Self::TakeControl { ship }
            | Self::ReleaseControl { ship }
            | Self::Steer { ship, .. }
            | Self::SetSpin { ship, .. }
            | Self::SetOrbit { ship, .. } => Some(ship),
            _ => None,
        }
    }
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

/// What the game saves for the `headless` tool to play again: the commands sent, and
/// the terrain seed of the world they were sent to (see
/// [`GameData::with_terrain_seed`]). With seed 0 it is written as only the list of
/// commands, as logs were before there were seeds, and such a list reads as seed 0.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CommandLog {
    #[serde(default)]
    pub terrain_seed: u64,
    pub commands: Vec<Stamped>,
}

impl CommandLog {
    pub fn from_ron(text: &str) -> Result<Self, String> {
        match ron::from_str::<Vec<Stamped>>(text) {
            Ok(commands) => Ok(Self {
                terrain_seed: 0,
                commands,
            }),
            Err(list) => ron::from_str(text).map_err(|log| match text.contains("commands") {
                true => log.to_string(),
                false => list.to_string(),
            }),
        }
    }

    pub fn to_ron(&self) -> Result<String, String> {
        let config = ron::ser::PrettyConfig::default();
        match self.terrain_seed {
            0 => ron::ser::to_string_pretty(&self.commands, config),
            _ => ron::ser::to_string_pretty(self, config),
        }
        .map_err(|e| e.to_string())
    }

    /// The built-in game data with this log's terrain seed.
    pub fn data(&self) -> GameData {
        GameData::built_in().with_terrain_seed(self.terrain_seed)
    }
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
    NoSuchShip,
    /// The game data has no ship parts.
    NoShipParts,
    BadDesign,
    NotAPad,
    /// Another ship stands there.
    PadTaken,
    /// No stops, too many, a stop that isn't a pad, or a cruise out of range.
    BadRoute,
    /// It isn't being flown by hand.
    NotSteered,
    NoSuchThing,
    /// The bubble isn't there: no such body, ship or ring.
    BadPlace,
    NoRing,
    NotARobot,
    /// Nothing can stand there: a star or a gas giant.
    NoGround,
    /// The ground there is under a sea or a lake.
    UnderLiquid,
    /// No ore deposit under a mining drill, or not one of what its recipe mines.
    NoDeposit,
    /// No orbit there: around the star, below the highest ground, or not well inside
    /// the body's sphere of influence.
    BadOrbit,
    /// Around a body of another planet's system, or more than the ship's propellant or
    /// drive can do.
    OutOfReach,
    /// Every way tried would hit a body.
    NoClearWay,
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn logs_keep_their_seed() {
        let stamped = Stamped {
            tick: 3,
            player: PlayerId(0),
            seq: 1,
            cmd: Command::PlaceBuilding {
                kind: BuildingKind::Furnace,
            },
        };
        for terrain_seed in [0, 77] {
            let log = CommandLog {
                terrain_seed,
                commands: vec![stamped.clone()],
            };
            let text = log.to_ron().unwrap();
            assert_eq!(text.contains("terrain_seed"), terrain_seed != 0);
            assert_eq!(CommandLog::from_ron(&text).unwrap(), log);
        }
        // As logs were before: only the list.
        let old = "[(tick: 3, player: (0), seq: 1, cmd: PlaceBuilding(kind: Furnace))]";
        let log = CommandLog::from_ron(old).unwrap();
        assert_eq!((log.terrain_seed, log.commands), (0, vec![stamped]));
        assert!(CommandLog::from_ron("[(tick: 3)]").is_err());
        assert!(CommandLog::from_ron("(terrain_seed: 1, commands: [3])").is_err());
    }
}
