//! Buildings that run recipes. They all work the same way, as a [`Machine`],
//! and differ in their ports and in which recipes are made in them.

pub mod crafter;
pub mod furnace;
pub mod mining_drill;

use super::{BuildingKind, Flow, Object, Side, Timers};
use crate::data::{GameData, ItemId, Recipe, RecipeId, Stack};
use crate::jump::cycle::{Bound, Limit, Skip};
use crate::maths_types::time::Tick;
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

/// How many crafts' worth of items each machine slot holds.
pub const SLOT_CRAFTS: u32 = 2;

/// Runs one recipe over and over. Port N uses the recipe's Nth input or output.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Machine {
    pub kind: BuildingKind,
    pub recipe: Option<RecipeId>,
    /// Items held for each recipe input.
    pub inputs: Vec<u32>,
    /// Items held for each recipe output.
    pub outputs: Vec<u32>,
    /// When the running craft finishes. Stays set, in the past, while the
    /// finished craft has no room for its outputs.
    pub craft_done: Option<Tick>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MachineStatus {
    NoRecipe,
    WaitingForInput,
    Crafting,
    OutputFull,
}

impl Machine {
    pub(super) fn new(kind: BuildingKind) -> Self {
        Self {
            kind,
            recipe: None,
            inputs: Vec::new(),
            outputs: Vec::new(),
            craft_done: None,
        }
    }

    /// What the machine is doing between steps, where `now` is the next tick to
    /// run. A craft due at `now` is still `Crafting` unless its outputs lack
    /// room, and so is one that has its inputs and is about to start: neither
    /// is a wait, so neither should flicker in the UI.
    pub fn status(&self, now: Tick, data: &GameData) -> MachineStatus {
        let Some(recipe) = self.recipe(data) else {
            return MachineStatus::NoRecipe;
        };
        match self.craft_done {
            Some(done) if done <= now && !self.has_room(recipe) => MachineStatus::OutputFull,
            None if !self.has_inputs(recipe) => MachineStatus::WaitingForInput,
            _ => MachineStatus::Crafting,
        }
    }

    fn recipe<'a>(&self, data: &'a GameData) -> Option<&'a Recipe> {
        data.recipe(self.recipe?)
    }

    pub(super) fn set_recipe(&mut self, id: RecipeId, data: &GameData) {
        if self.recipe == Some(id) {
            return;
        }
        let Some(recipe) = data.recipe(id) else {
            debug_assert!(false, "unknown recipe {id:?}");
            return;
        };
        *self = Self {
            recipe: Some(id),
            inputs: vec![0; recipe.inputs.len()],
            outputs: vec![0; recipe.outputs.len()],
            ..Self::new(self.kind)
        };
    }

    fn has_inputs(&self, recipe: &Recipe) -> bool {
        let mut slots = self.inputs.iter().zip(&recipe.inputs);
        slots.all(|(&held, stack)| held >= stack.count)
    }

    fn has_room(&self, recipe: &Recipe) -> bool {
        let mut slots = self.outputs.iter().zip(&recipe.outputs);
        slots.all(|(&held, stack)| held + stack.count <= slot_size(stack))
    }
}

fn slot_size(stack: &Stack) -> u32 {
    SLOT_CRAFTS * stack.count
}

impl Object for Machine {
    fn ports(&self) -> (u8, u8) {
        self.kind.ports()
    }

    fn update(
        &mut self,
        now: Tick,
        data: &GameData,
        _side: Side,
        _linked: impl Fn(u8) -> bool,
        flow: &mut Flow,
    ) -> bool {
        let Some(recipe) = self.recipe(data) else {
            return false;
        };
        let before = self.craft_done;
        // Finishing before starting lets back-to-back crafts share a tick, so
        // they finish exactly `duration` apart.
        if self.craft_done.is_some_and(|done| done <= now) && self.has_room(recipe) {
            self.craft_done = None;
            for (held, stack) in self.outputs.iter_mut().zip(&recipe.outputs) {
                *held += stack.count;
                flow.produced.push((stack.item, stack.count.into()));
            }
        }
        if self.craft_done.is_none() && self.has_inputs(recipe) {
            self.craft_done = Some(now + recipe.duration);
            for (held, stack) in self.inputs.iter_mut().zip(&recipe.inputs) {
                *held -= stack.count;
                flow.consumed.push((stack.item, stack.count.into()));
            }
        }
        // Finishing and starting both change this, and so does doing both,
        // because a craft takes at least a tick.
        self.craft_done != before
    }

    /// A craft that is overdue is waiting for room, not for time.
    fn timers(&self) -> Timers {
        [self.craft_done, None]
    }

    fn offers(&self, port: u8, _now: Tick, data: &GameData) -> Option<ItemId> {
        let port = usize::from(port);
        let stack = self.recipe(data)?.outputs.get(port)?;
        (self.outputs[port] > 0).then_some(stack.item)
    }

    fn accepts(&self, port: u8, item: ItemId, _now: Tick, data: &GameData) -> bool {
        let port = usize::from(port);
        self.recipe(data)
            .and_then(|recipe| recipe.inputs.get(port))
            .is_some_and(|stack| stack.item == item && self.inputs[port] < slot_size(stack))
    }

    fn take(&mut self, port: u8, now: Tick, data: &GameData) -> Option<ItemId> {
        let item = self.offers(port, now, data)?;
        self.outputs[usize::from(port)] -= 1;
        Some(item)
    }

    fn put(&mut self, port: u8, _item: ItemId, _now: Tick, _data: &GameData) {
        self.inputs[usize::from(port)] += 1;
    }

    fn contents(&self, data: &GameData, mut add: impl FnMut(ItemId, u64)) {
        if let Some(recipe) = self.recipe(data) {
            let inputs = recipe.inputs.iter().zip(&self.inputs);
            let outputs = recipe.outputs.iter().zip(&self.outputs);
            inputs
                .chain(outputs)
                .for_each(|(stack, &held)| add(stack.item, held.into()));
        }
    }

    fn recurs(&self, t: Tick, old: &Self, s: Tick, _side: Side) -> bool {
        // `craft_done` is only ever tested with `done <= now`.
        let left = |done: Option<Tick>, clock| done.map(|done| done.saturating_sub(clock));
        (self.kind, self.recipe) == (old.kind, old.recipe)
            && (&self.inputs, &self.outputs) == (&old.inputs, &old.outputs)
            && left(self.craft_done, t) == left(old.craft_done, s)
    }

    /// If `craft_done` was written during the loop it is different: a craft
    /// started in the loop ends later than one started before.
    fn repeat(&mut self, old: &Self, skip: &Skip) {
        if self.craft_done != old.craft_done
            && let Some(done) = &mut self.craft_done
        {
            *done += skip.ticks();
        }
    }

    fn acts_rarely(&self) -> bool {
        true
    }

    /// What its slots hold, and then as fast as it crafts.
    fn flow_bound(&self, port: u8, is_output: bool, data: &GameData) -> Bound {
        let Some(recipe) = self.recipe(data) else {
            return Bound::Limit(Limit {
                count: 0,
                ..Limit::PORT
            });
        };
        let stacks = if is_output {
            &recipe.outputs
        } else {
            &recipe.inputs
        };
        let count = stacks
            .get(usize::from(port))
            .map_or(0, |s| u64::from(s.count));
        Bound::Limit(Limit {
            burst: count * u64::from(SLOT_CRAFTS),
            count: count.min(recipe.duration),
            period: recipe.duration,
        })
    }

    /// What it makes, whether or not it holds any now.
    fn kinds(&self, _side: Side, data: &GameData) -> BTreeSet<ItemId> {
        let outputs = self.recipe(data).into_iter().flat_map(|r| &r.outputs);
        outputs.map(|stack| stack.item).collect()
    }

    fn passes_items_on(&self) -> bool {
        false
    }
}

#[cfg(test)]
mod tests {
    use crate::objects::BuildingKind;
    use crate::objects::testing::{A, data, machine, update};

    #[test]
    fn only_a_different_recipe_resets() {
        let data = data();
        let mut drill = machine(BuildingKind::MiningDrill, "mine", &data);
        update(&mut drill, 0, &data);
        let before = drill.clone();
        drill.set_recipe(data.recipe_id("mine").unwrap(), &data);
        assert_eq!(drill, before);

        let mut press = machine(BuildingKind::Furnace, "press", &data);
        press.put(0, A, 0, &data);
        press.set_recipe(data.recipe_id("mine").unwrap(), &data);
        assert_eq!(press.contents(&data), []);
        assert_eq!(press, machine(BuildingKind::Furnace, "mine", &data));
    }
}
