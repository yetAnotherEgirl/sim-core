//! Which output port feeds which input port.

use crate::objects::{EntityId, InPort, OutPort};
use serde::de::Error;
use serde::{Deserialize, Deserializer, Serialize, Serializer};
use std::collections::BTreeMap;

/// The most input ports, and the most output ports, that any entity has.
pub const MAX_PORTS: usize = 3;

/// One-to-one links between ports, stored from both ends so that either can be
/// looked up directly.
#[derive(Clone, Debug, Default)]
pub struct Links {
    // Indexed by entity, then port. Rows past the end are empty.
    outgoing: Vec<[Option<InPort>; MAX_PORTS]>,
    incoming: Vec<[Option<OutPort>; MAX_PORTS]>,
}

impl Links {
    /// Where an output port leads.
    pub fn get(&self, from: OutPort) -> Option<InPort> {
        *self.outs(from.entity).get(usize::from(from.port))?
    }

    /// What feeds an input port.
    pub fn source(&self, to: InPort) -> Option<OutPort> {
        *self.ins(to.entity).get(usize::from(to.port))?
    }

    /// Where each output port of an entity leads.
    pub fn outs(&self, id: EntityId) -> [Option<InPort>; MAX_PORTS] {
        self.outgoing.get(id.index()).copied().unwrap_or_default()
    }

    /// What feeds each input port of an entity.
    pub fn ins(&self, id: EntityId) -> [Option<OutPort>; MAX_PORTS] {
        self.incoming.get(id.index()).copied().unwrap_or_default()
    }

    /// Links two ports. The caller checks that both exist and are free.
    pub fn connect(&mut self, from: OutPort, to: InPort) {
        debug_assert!(self.get(from).is_none() && self.source(to).is_none());
        row(&mut self.outgoing, from.entity)[usize::from(from.port)] = Some(to);
        row(&mut self.incoming, to.entity)[usize::from(to.port)] = Some(from);
    }

    /// Returns where the port led, or `None` if it wasn't linked.
    pub fn disconnect(&mut self, from: OutPort) -> Option<InPort> {
        let to = self.get(from)?;
        self.outgoing[from.entity.index()][usize::from(from.port)] = None;
        self.incoming[to.entity.index()][usize::from(to.port)] = None;
        Some(to)
    }

    /// Removes every link to or from an entity.
    pub fn remove_entity(&mut self, id: EntityId) {
        for port in (0..).take(MAX_PORTS) {
            self.disconnect(OutPort { entity: id, port });
        }
        for from in self.ins(id).into_iter().flatten() {
            self.disconnect(from);
        }
    }

    /// All links, in order of their output port.
    pub fn iter(&self) -> impl Iterator<Item = (OutPort, InPort)> {
        let rows = (0..).map(EntityId).zip(&self.outgoing);
        rows.flat_map(|(entity, row)| {
            let ports = (0..).map(move |port| OutPort { entity, port });
            ports.zip(row).filter_map(|(from, to)| Some((from, (*to)?)))
        })
    }
}

fn row<T: Copy + Default>(rows: &mut Vec<T>, id: EntityId) -> &mut T {
    if rows.len() <= id.index() {
        rows.resize(id.index() + 1, T::default());
    }
    &mut rows[id.index()]
}

/// Compares the links only, not how many empty rows are stored.
impl PartialEq for Links {
    fn eq(&self, other: &Self) -> bool {
        self.iter().eq(other.iter())
    }
}

impl Eq for Links {}

/// Written as a map from output to input port.
impl Serialize for Links {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        self.iter()
            .collect::<BTreeMap<_, _>>()
            .serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for Links {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let mut links = Self::default();
        for (from, to) in BTreeMap::<OutPort, InPort>::deserialize(deserializer)? {
            if usize::from(from.port.max(to.port)) >= MAX_PORTS || links.source(to).is_some() {
                return Err(D::Error::custom(format!("bad link {from:?} to {to:?}")));
            }
            links.connect(from, to);
        }
        Ok(links)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::data::all_kinds;

    fn out(entity: u32, port: u8) -> OutPort {
        OutPort {
            entity: EntityId(entity),
            port,
        }
    }

    fn inp(entity: u32, port: u8) -> InPort {
        InPort {
            entity: EntityId(entity),
            port,
        }
    }

    /// 1 feeds 0, 3 and itself; 0 feeds 1. Made out of order.
    fn sample() -> Links {
        let mut links = Links::default();
        links.connect(out(1, 2), inp(1, 0));
        links.connect(out(1, 0), inp(3, 1));
        links.connect(out(0, 0), inp(1, 2));
        links.connect(out(1, 1), inp(0, 0));
        links
    }

    #[test]
    fn every_building_fits() {
        for kind in all_kinds() {
            let (inputs, outputs) = kind.ports();
            assert!(usize::from(inputs.max(outputs)) <= MAX_PORTS, "{kind:?}");
        }
    }

    #[test]
    fn both_ends_are_found() {
        let links = sample();
        assert_eq!(links.get(out(1, 0)), Some(inp(3, 1)));
        assert_eq!(links.source(inp(3, 1)), Some(out(1, 0)));
        assert_eq!(links.outs(EntityId(0)), [Some(inp(1, 2)), None, None]);
        assert_eq!(
            links.ins(EntityId(1)),
            [Some(out(1, 2)), None, Some(out(0, 0))]
        );
        // Missing ports and entities.
        assert_eq!(links.get(out(1, 3)), None);
        assert_eq!(links.source(inp(1, 255)), None);
        assert_eq!(links.get(out(u32::MAX, 0)), None);
        assert_eq!(links.outs(EntityId(99)), [None; MAX_PORTS]);
        assert_eq!(links.ins(EntityId(99)), [None; MAX_PORTS]);
    }

    #[test]
    fn links_are_removed_from_both_ends() {
        let mut links = sample();
        assert_eq!(links.disconnect(out(1, 0)), Some(inp(3, 1)));
        assert_eq!(links.disconnect(out(1, 0)), None);
        assert_eq!(links.disconnect(out(1, 9)), None);
        assert_eq!(links.source(inp(3, 1)), None);

        links.remove_entity(EntityId(99));
        assert_eq!(links.iter().count(), 3);
        links.remove_entity(EntityId(1));
        assert_eq!(links, Links::default());
        assert!(links.incoming.iter().flatten().all(Option::is_none));
    }

    /// State hashes depend on these bytes.
    #[test]
    fn encodes_as_an_ordered_map() {
        let links = sample();
        let map = BTreeMap::from([
            (out(0, 0), inp(1, 2)),
            (out(1, 0), inp(3, 1)),
            (out(1, 1), inp(0, 0)),
            (out(1, 2), inp(1, 0)),
        ]);
        assert!(links.iter().eq(map.clone()));
        let bytes = postcard::to_allocvec(&links).unwrap();
        assert_eq!(bytes, postcard::to_allocvec(&map).unwrap());
        assert_eq!(postcard::from_bytes(&bytes), Ok(links.clone()));
        let text = ron::to_string(&links).unwrap();
        assert_eq!(ron::from_str(&text), Ok(links));
    }

    #[test]
    fn bad_links_are_rejected() {
        for map in [
            BTreeMap::from([(out(0, 3), inp(1, 0))]),
            BTreeMap::from([(out(0, 0), inp(1, 3))]),
            BTreeMap::from([(out(0, 0), inp(1, 0)), (out(0, 1), inp(1, 0))]),
        ] {
            let bytes = postcard::to_allocvec(&map).unwrap();
            assert!(postcard::from_bytes::<Links>(&bytes).is_err(), "{map:?}");
        }
    }
}
