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

/// What a machine is set to make.
///
/// Only append: the first two variants encode exactly as the
/// `Option<RecipeId>` this used to be, so states without picked recipes keep
/// their hashes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Choice {
    /// Nothing yet. A machine that [picks its own](BuildingKind::picks_recipe)
    /// takes the first item it is given that it has a recipe for.
    None,
    /// Set by `SetRecipe`. Kept until another is set.
    Set(RecipeId),
    /// Picked by the machine itself from the item it was given. Kept while it
    /// holds or makes anything; once empty again it is back to `None`.
    Picked(RecipeId),
}

impl Choice {
    pub fn id(self) -> Option<RecipeId> {
        match self {
            Self::None => None,
            Self::Set(id) | Self::Picked(id) => Some(id),
        }
    }
}

/// Runs one recipe over and over. Port N uses the recipe's Nth input or output.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Machine {
    pub kind: BuildingKind,
    pub recipe: Choice,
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
            recipe: Choice::None,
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
            return if self.picks() {
                MachineStatus::WaitingForInput
            } else {
                MachineStatus::NoRecipe
            };
        };
        match self.craft_done {
            Some(done) if done <= now && !self.has_room(recipe) => MachineStatus::OutputFull,
            None if !self.has_inputs(recipe) => MachineStatus::WaitingForInput,
            _ => MachineStatus::Crafting,
        }
    }

    fn recipe<'a>(&self, data: &'a GameData) -> Option<&'a Recipe> {
        data.recipe(self.recipe.id()?)
    }

    /// Whether it picks its recipe by what it is given, rather than being set.
    fn picks(&self) -> bool {
        self.kind.picks_recipe() && !matches!(self.recipe, Choice::Set(_))
    }

    /// Sets the recipe. If it is the one already running, keeps what it holds.
    pub(super) fn set_recipe(&mut self, id: RecipeId, data: &GameData) {
        if self.recipe.id() == Some(id) {
            self.recipe = Choice::Set(id);
            return;
        }
        self.start_recipe(Choice::Set(id), data);
    }

    /// Empties it and sets up its slots for `choice`.
    fn start_recipe(&mut self, choice: Choice, data: &GameData) {
        let Some(id) = choice.id() else {
            *self = Self::new(self.kind);
            return;
        };
        let Some(recipe) = data.recipe(id) else {
            debug_assert!(false, "unknown recipe {id:?}");
            return;
        };
        *self = Self {
            recipe: choice,
            inputs: vec![0; recipe.inputs.len()],
            outputs: vec![0; recipe.outputs.len()],
            ..Self::new(self.kind)
        };
    }

    /// A picked recipe is let go of as soon as nothing is held or made.
    fn forget_if_empty(&mut self) {
        let empty = self.craft_done.is_none()
            && self
                .inputs
                .iter()
                .chain(&self.outputs)
                .all(|&held| held == 0);
        if empty && matches!(self.recipe, Choice::Picked(_)) {
            *self = Self::new(self.kind);
        }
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
        // because a craft takes at least a tick. Only finishing can empty it.
        let changed = self.craft_done != before;
        self.forget_if_empty();
        changed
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
        if self.recipe == Choice::None && self.picks() {
            return port == 0 && data.recipe_for_input(self.kind, item).is_some();
        }
        let port = usize::from(port);
        self.recipe(data)
            .and_then(|recipe| recipe.inputs.get(port))
            .is_some_and(|stack| stack.item == item && self.inputs[port] < slot_size(stack))
    }

    fn take(&mut self, port: u8, now: Tick, data: &GameData) -> Option<ItemId> {
        let item = self.offers(port, now, data)?;
        self.outputs[usize::from(port)] -= 1;
        self.forget_if_empty();
        Some(item)
    }

    fn put(&mut self, port: u8, item: ItemId, _now: Tick, data: &GameData) {
        if self.recipe == Choice::None
            && let Some(id) = data.recipe_for_input(self.kind, item)
        {
            self.start_recipe(Choice::Picked(id), data);
        }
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

    /// What its slots hold, and then as fast as it crafts. One that picks its
    /// recipe may change to another, faster one, so nothing is known.
    fn flow_bound(&self, port: u8, is_output: bool, data: &GameData) -> Bound {
        if self.picks() {
            return Bound::Unknown;
        }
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

    /// One that picks its recipe makes whatever its recipe for the item makes.
    fn made_from(&self, item: ItemId, data: &GameData) -> Vec<ItemId> {
        if !self.picks() {
            return Vec::new();
        }
        let recipe = data
            .recipe_for_input(self.kind, item)
            .and_then(|id| data.recipe(id));
        let outputs = recipe.into_iter().flat_map(|recipe| &recipe.outputs);
        outputs.map(|stack| stack.item).collect()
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
