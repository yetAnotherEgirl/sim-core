//! The jump engine: gets the world to a later tick without running every tick
//! in between, and with exactly the same result.
//!
//! [`schedule`] cuts the world into islands at its storages and decides how far
//! each may run alone. [`island`] runs one of them, only looking at entities
//! when something can happen to them and skipping whole loops. [`cycle`] has the
//! terms in which loops and flows are described.
//!
//! None of it knows one object from another, storages excepted: the rest is asked
//! through [`Entity`](crate::Entity).

pub(crate) mod cycle;
mod island;
mod schedule;

pub(crate) use island::Ctx;
pub(crate) use schedule::Schedule;
