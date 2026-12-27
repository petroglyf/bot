//! [`TimerAction`]: waits a fixed time.

use std::time::Duration;

use super::{Action, Ctx, ResourceSet};

/// Waits for a duration of **clock** time (so it stands still while the clock is
/// paused). Optionally holds resources while it waits, which is useful for reserving
/// joints or for tests.
#[derive(Clone, Debug)]
pub struct TimerAction {
    wait_us: u64,
    started_us: Option<u64>,
    sets: Vec<ResourceSet>,
}

impl TimerAction {
    /// Wait for `duration`.
    #[must_use]
    pub fn wait_for(duration: Duration) -> Self {
        Self {
            wait_us: u64::try_from(duration.as_micros()).unwrap_or(u64::MAX),
            started_us: None,
            sets: Vec::new(),
        }
    }

    /// Also offer `set` as a way to run (add several for alternatives).
    #[must_use]
    pub fn with_resources(mut self, set: ResourceSet) -> Self {
        self.sets.push(set);
        self
    }
}

impl Action for TimerAction {
    fn resource_sets(&self) -> Vec<ResourceSet> {
        self.sets.clone()
    }

    fn start(&mut self, ctx: &Ctx) {
        self.started_us = Some(ctx.t_us);
    }

    fn postconditions(&mut self, ctx: &Ctx) -> bool {
        self.started_us
            .is_some_and(|t| ctx.t_us.saturating_sub(t) >= self.wait_us)
    }
}
