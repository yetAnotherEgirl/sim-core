//! The entity table.

use crate::objects::{Entity, EntityId};
use serde::de::Error;
use serde::{Deserialize, Deserializer, Serialize, Serializer};
use std::collections::BTreeMap;
use std::ops::{Index, IndexMut};

/// Entities by ID. An ID is a position here, so lookups are direct and
/// iteration is in creation order. A removed entity leaves its slot empty for
/// good, because IDs are never reused.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Entities {
    slots: Vec<Option<Entity>>,
}

impl Entities {
    /// The ID the next inserted entity gets.
    pub fn next_id(&self) -> EntityId {
        EntityId(u32::try_from(self.slots.len()).expect("entity IDs exhausted"))
    }

    pub fn insert(&mut self, entity: Entity) -> EntityId {
        let id = self.next_id();
        self.slots.push(Some(entity));
        id
    }

    pub fn remove(&mut self, id: EntityId) -> Option<Entity> {
        self.slots.get_mut(id.index())?.take()
    }

    pub fn get(&self, id: EntityId) -> Option<&Entity> {
        self.slots.get(id.index())?.as_ref()
    }

    pub fn get_mut(&mut self, id: EntityId) -> Option<&mut Entity> {
        self.slots.get_mut(id.index())?.as_mut()
    }

    pub fn iter(&self) -> impl Iterator<Item = (EntityId, &Entity)> {
        let slots = (0..).map(EntityId).zip(&self.slots);
        slots.filter_map(|(id, slot)| Some((id, slot.as_ref()?)))
    }

    pub fn iter_mut(&mut self) -> impl Iterator<Item = (EntityId, &mut Entity)> {
        let slots = (0..).map(EntityId).zip(&mut self.slots);
        slots.filter_map(|(id, slot)| Some((id, slot.as_mut()?)))
    }
}

/// Panics if there is no such entity.
impl Index<EntityId> for Entities {
    type Output = Entity;

    fn index(&self, id: EntityId) -> &Entity {
        self.get(id).expect("a live entity")
    }
}

/// Panics if there is no such entity.
impl IndexMut<EntityId> for Entities {
    fn index_mut(&mut self, id: EntityId) -> &mut Entity {
        self.get_mut(id).expect("a live entity")
    }
}

/// Written as the next ID and a map of the live entities, so removed ones cost
/// a save nothing.
impl Serialize for Entities {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let live: BTreeMap<EntityId, &Entity> = self.iter().collect();
        (self.next_id(), live).serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for Entities {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let (next_id, live) = <(EntityId, BTreeMap<EntityId, Entity>)>::deserialize(deserializer)?;
        if let Some((id, _)) = live.last_key_value().filter(|&(&id, _)| id >= next_id) {
            return Err(D::Error::custom(format!("{id:?} is not below {next_id:?}")));
        }
        let mut slots = Vec::new();
        slots.resize_with(next_id.index(), || None);
        for (id, entity) in live {
            slots[id.index()] = Some(entity);
        }
        Ok(Self { slots })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::data::BuildingKind;

    fn sample() -> Entities {
        let mut entities = Entities::default();
        for kind in [
            BuildingKind::MiningDrill,
            BuildingKind::Storage,
            BuildingKind::Merger,
            BuildingKind::Splitter,
        ] {
            entities.insert(Entity::new(kind));
        }
        entities.remove(EntityId(1)).unwrap();
        entities.remove(EntityId(3)).unwrap();
        entities
    }

    #[test]
    fn ids_are_in_order_and_never_reused() {
        let mut entities = sample();
        assert_eq!(entities.remove(EntityId(3)), None);
        assert_eq!(entities.get(EntityId(3)), None);
        assert_eq!(entities.get(EntityId(99)), None);
        let id = entities.insert(Entity::new(BuildingKind::Furnace));
        assert_eq!(id, EntityId(4));
        assert_eq!(entities[id], Entity::new(BuildingKind::Furnace));
        let ids: Vec<u32> = entities.iter().map(|(id, _)| id.0).collect();
        assert_eq!(ids, [0, 2, 4]);
        assert!(entities.iter_mut().map(|(id, _)| id.0).eq(ids));
    }

    /// State hashes depend on these bytes.
    #[test]
    fn encodes_as_the_next_id_then_a_map() {
        let entities = sample();
        let live: BTreeMap<u32, &Entity> = entities.iter().map(|(id, e)| (id.0, e)).collect();
        assert_eq!(
            postcard::to_allocvec(&entities).unwrap(),
            postcard::to_allocvec(&(4u32, live)).unwrap()
        );
    }

    #[test]
    fn round_trips() {
        for entities in [Entities::default(), sample()] {
            let bytes = postcard::to_allocvec(&entities).unwrap();
            assert_eq!(postcard::from_bytes(&bytes), Ok(entities.clone()));
            let text = ron::to_string(&entities).unwrap();
            assert_eq!(ron::from_str(&text), Ok(entities));
        }
    }

    #[test]
    fn ids_from_the_future_are_rejected() {
        let entity = Entity::new(BuildingKind::MiningDrill);
        for (id, valid) in [(4, true), (5, false), (u32::MAX, false)] {
            let live = BTreeMap::from([(id, &entity)]);
            let bytes = postcard::to_allocvec(&(5u32, live)).unwrap();
            let loaded = postcard::from_bytes::<Entities>(&bytes);
            assert_eq!(loaded.is_ok(), valid, "id {id}");
        }
    }
}
