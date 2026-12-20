//! What the world spent its effort on, for finding out where time goes. Counts are
//! always kept: they're cheap, and the same on every computer. Timings are only taken
//! with the `profile` feature.
//!
//! Nothing here is part of the state or ever affects a result.

/// Parts of the work that are timed. Spans nest (a plan is made inside `ShipEvents`,
/// inside `PassTo`), so each time includes those of the spans inside it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Span {
    /// All of [`World::pass_to`](super::World::pass_to).
    PassTo,
    /// Applying commands, in `pass_to` or `step`.
    Commands,
    /// Docking and leaving, in `pass_to`, including the flight plans made then.
    ShipEvents,
    /// Starting to run a whole flight in advance, on the worker pool.
    MakePlan,
    /// Bringing a ship up to a tick, from a checkpoint or its own clock.
    BringShip,
    /// Physics bubbles, in `pass_to`.
    Physics,
    /// The islands, in `pass_to`.
    Islands,
    /// [`World::settle`](super::World::settle).
    Settle,
    /// [`World::catch_up`](super::World::catch_up).
    CatchUp,
    /// [`World::observe`](super::World::observe).
    Observe,
    /// All of [`World::step`](super::World::step).
    Step,
    /// Waiting for a flight plan being run to get far enough.
    WaitPlan,
    /// The rules of docking and leaving, in `pass_to`: planning legs, and looking for
    /// when the way will be clear.
    ShipRules,
}

impl Span {
    pub const ALL: [Span; 13] = [
        Span::PassTo,
        Span::Commands,
        Span::ShipEvents,
        Span::MakePlan,
        Span::BringShip,
        Span::Physics,
        Span::Islands,
        Span::Settle,
        Span::CatchUp,
        Span::Observe,
        Span::Step,
        Span::WaitPlan,
        Span::ShipRules,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Span::PassTo => "pass_to",
            Span::Commands => "commands",
            Span::ShipEvents => "ship_events",
            Span::MakePlan => "make_plan",
            Span::BringShip => "bring_ship",
            Span::Physics => "physics",
            Span::Islands => "islands",
            Span::Settle => "settle",
            Span::CatchUp => "catch_up",
            Span::Observe => "observe",
            Span::Step => "step",
            Span::WaitPlan => "wait_plan",
            Span::ShipRules => "ship_rules",
        }
    }
}

/// Counts, and with the `profile` feature times, since the last
/// [`World::take_profile`](super::World::take_profile).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Profile {
    /// Calls that brought a ship along, which had to run it at least one tick.
    pub ships_brought: u64,
    /// Ticks of ships run to bring them along: for drawing, observing, events.
    pub ship_ticks: u64,
    /// Of those, ticks spent docking, which run physics.
    pub docking_ticks: u64,
    /// Ships rebuilt from a checkpoint of their flight plan.
    pub checkpoints_restored: u64,
    /// Ticks of ships run for the physics of things aboard.
    pub ship_ticks_for_physics: u64,
    /// Flight plans started, and the ticks that they will run.
    pub plans_made: u64,
    pub plan_ticks: u64,
    /// Times a flight plan had to be waited for.
    pub plan_waits: u64,
    /// Ships drawn from their flight plan's poses, without running them.
    pub poses: u64,
    /// Bubbles stepped, one per bubble per tick.
    pub bubble_steps: u64,
    /// Times `pass_to` had to stop on its way, by why: a command, a watch, a ship due.
    pub stops_command: u64,
    pub stops_watch: u64,
    pub stops_ship: u64,
    /// Times the islands were made again from scratch.
    pub schedules_made: u64,
    /// Updates of entities: see [`World::work_done`](super::World::work_done).
    pub entity_updates: u64,
    /// Nanoseconds spent in each [`Span`], by its position in [`Span::ALL`]. Zero
    /// without the `profile` feature.
    pub nanos: [u64; Span::ALL.len()],
}

impl Profile {
    pub fn nanos(&self, span: Span) -> u64 {
        self.nanos[span as usize]
    }

    /// Every count, by name, always in the same order.
    pub fn counts(&self) -> [(&'static str, u64); 15] {
        [
            ("ships_brought", self.ships_brought),
            ("ship_ticks", self.ship_ticks),
            ("docking_ticks", self.docking_ticks),
            ("checkpoints_restored", self.checkpoints_restored),
            ("ship_ticks_for_physics", self.ship_ticks_for_physics),
            ("plans_made", self.plans_made),
            ("plan_ticks", self.plan_ticks),
            ("plan_waits", self.plan_waits),
            ("poses", self.poses),
            ("bubble_steps", self.bubble_steps),
            ("stops_command", self.stops_command),
            ("stops_watch", self.stops_watch),
            ("stops_ship", self.stops_ship),
            ("schedules_made", self.schedules_made),
            ("entity_updates", self.entity_updates),
        ]
    }

    /// Adds the time since `timer` was started to a span.
    pub(crate) fn add(&mut self, span: Span, timer: Timer) {
        #[cfg(feature = "profile")]
        {
            let nanos = u64::try_from(timer.0.elapsed().as_nanos()).unwrap_or(u64::MAX);
            let slot = &mut self.nanos[span as usize];
            *slot = slot.saturating_add(nanos);
        }
        #[cfg(not(feature = "profile"))]
        let _ = (span, timer);
    }
}

/// When a span began. Holds nothing without the `profile` feature.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Timer(#[cfg(feature = "profile")] std::time::Instant);

impl Timer {
    pub(crate) fn start() -> Self {
        #[cfg(feature = "profile")]
        return Self(std::time::Instant::now());
        #[cfg(not(feature = "profile"))]
        Self()
    }
}
