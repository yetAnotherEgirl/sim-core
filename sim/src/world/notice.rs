//! What players have to hear about on time, without looking.

use crate::maths_types::time::Tick;
use crate::objects::EntityId;
use crate::orbits::watch::WatchId;
use crate::ships::ShipId;
use serde::{Deserialize, Serialize};

/// Ordered by tick, then by what it is about.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct Notice {
    pub tick: Tick,
    pub about: About,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum About {
    /// Given once, and not again until the storage has been empty. Otherwise one that
    /// is drained slowly would give one for every item.
    StorageFull(EntityId),
    /// What a watch is about has begun, or ended.
    Watch { id: WatchId, begins: bool },
    /// A ship on a route has docked.
    ShipDocked(ShipId),
    /// A ship on a route wasn't close enough to its pad when its flight ended, or the pad
    /// is gone; or a ship flying into an orbit ended far from it. It has left its route.
    ShipMissed(ShipId),
    /// A ship has flown into the orbit it was told to, and coasts there.
    ShipInOrbit(ShipId),
    // Only append: saves store the position.
}
