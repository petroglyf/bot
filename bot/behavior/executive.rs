//! [`BehaviorExecutive`]: starts, queues, aborts and steps behaviors, and owns the
//! motors while it runs.

use std::collections::{BTreeMap, HashMap};

use super::event::{EventId, Trigger};
use super::graph::{ActionId, ActionSlot, Behavior};
use super::{Ctx, Resource};
use crate::ledger::Clock;
use crate::motion::{MotorControl, Targets};

/// A behavior handed to the executive.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct BehaviorId(u64);

/// Where a behavior is in its life.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    /// Queued until no running behavior needs its resources.
    Waiting,
    /// Its events are being visited.
    Running,
    /// Stopped early (by [`BehaviorExecutive::abort`], preemption, or a resource it
    /// couldn't get).
    Aborted,
    /// Every event fired.
    Finished,
}

/// What [`BehaviorExecutive::update`] did.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Update {
    /// A new pose was published (the clock had ticked).
    pub published: bool,
    /// A different robot was loaded; every behavior was aborted, since joint ids now
    /// mean other joints.
    pub model_changed: bool,
}

struct Execution {
    id: BehaviorId,
    behavior: Behavior,
    status: Status,
    fired: Vec<bool>,
}

impl Execution {
    fn running(&self, slot: &ActionSlot) -> bool {
        self.fired[slot.events.start.0]
            && !self.fired[slot.events.end.0]
            && !self.fired[slot.events.abort.0]
    }
}

/// Runs behaviors. Built around the motors ([`BehaviorExecutive::new`]) or without them
/// ([`BehaviorExecutive::headless`]).
#[derive(Default)]
pub struct BehaviorExecutive {
    motor: Option<MotorControl>,
    executions: Vec<Execution>,
    /// Final status of behaviors that have left `executions`.
    ended: HashMap<BehaviorId, Status>,
    /// Which running action holds each resource.
    assignment: BTreeMap<Resource, (BehaviorId, ActionId)>,
    next_id: u64,
    now: Ctx,
    last_tick: Option<u64>,
    targets: Targets,
}

impl BehaviorExecutive {
    /// Take over the motors: from now on, poses come from running behaviors (through
    /// the motor control's idle pose, speed limits and joint limits).
    #[must_use]
    pub fn new(motor: MotorControl) -> Self {
        Self {
            motor: Some(motor),
            ..Self::default()
        }
    }

    /// An executive without motors: behaviors run, and their joint targets are
    /// available from [`BehaviorExecutive::targets`], but nothing is published.
    #[must_use]
    pub fn headless() -> Self {
        Self::default()
    }

    /// Start `behavior` now. Every running behavior that needs any of the same resources
    /// is aborted first (preemption).
    pub fn start(&mut self, behavior: Behavior) -> BehaviorId {
        let conflicting: Vec<BehaviorId> = self
            .executions
            .iter()
            .filter(|e| e.status == Status::Running && e.behavior.conflicts_with(&behavior))
            .map(|e| e.id)
            .collect();
        for id in conflicting {
            self.abort(id);
        }
        self.push(behavior, Status::Running)
    }

    /// Queue `behavior`: it starts on the first update where no running behavior needs
    /// its resources.
    pub fn queue(&mut self, behavior: Behavior) -> BehaviorId {
        self.push(behavior, Status::Waiting)
    }

    /// Abort a waiting or running behavior: each of its running actions gets
    /// [`super::Action::abort`] and its ABORT listeners, and its resources are released.
    /// Returns whether the behavior was still active.
    pub fn abort(&mut self, id: BehaviorId) -> bool {
        let Some(index) = self.executions.iter().position(|e| e.id == id) else {
            return false;
        };
        self.abort_at(index);
        let execution = self.executions.remove(index);
        self.ended.insert(execution.id, execution.status);
        true
    }

    /// The status of a behavior this executive was given.
    #[must_use]
    pub fn status(&self, id: BehaviorId) -> Option<Status> {
        self.executions
            .iter()
            .find(|e| e.id == id)
            .map(|e| e.status)
            .or_else(|| self.ended.get(&id).copied())
    }

    /// The running action that holds `resource`, if any.
    #[must_use]
    pub fn holder(&self, resource: &Resource) -> Option<(BehaviorId, ActionId)> {
        self.assignment.get(resource).copied()
    }

    /// True when no behavior is waiting or running.
    #[must_use]
    pub fn is_idle(&self) -> bool {
        self.executions.is_empty()
    }

    /// The joint targets the last step produced.
    #[must_use]
    pub fn targets(&self) -> &Targets {
        &self.targets
    }

    /// The motors, if this executive owns them.
    #[must_use]
    pub fn motor(&self) -> Option<&MotorControl> {
        self.motor.as_ref()
    }

    /// Once per clock tick: step every behavior at the clock's time, then publish the
    /// pose. Does nothing while the clock hasn't ticked (paused).
    pub fn update(&mut self, clock: &Clock) -> Update {
        if self.last_tick == Some(clock.ticks) {
            return Update::default();
        }
        self.last_tick = Some(clock.ticks);
        let model_changed = self.motor.as_mut().is_some_and(MotorControl::refresh);
        if model_changed {
            let ids: Vec<BehaviorId> = self.executions.iter().map(|e| e.id).collect();
            for id in ids {
                self.abort(id);
            }
        }
        self.step(clock.elapsed_us);
        if let Some(motor) = &mut self.motor {
            motor.tick(clock, &self.targets);
        }
        Update {
            published: self.motor.is_some(),
            model_changed,
        }
    }

    /// Run one step at clock time `t_us` (µs) without touching the motors: fire every
    /// ready event, finish behaviors, start queued ones, and collect joint targets.
    /// [`BehaviorExecutive::update`] calls this; call it directly for a headless
    /// executive or a simulated clock.
    pub fn step(&mut self, t_us: u64) {
        self.now = Ctx { t_us };
        for index in 0..self.executions.len() {
            if self.executions[index].status == Status::Running {
                self.advance(index);
            }
        }
        self.retire();

        // Queued behaviors start once nothing running conflicts, and get their first
        // events this same step (so a queued behavior follows on without a gap).
        let mut started = Vec::new();
        for index in 0..self.executions.len() {
            if self.executions[index].status != Status::Waiting {
                continue;
            }
            let blocked = self.executions.iter().any(|other| {
                other.status == Status::Running
                    && other
                        .behavior
                        .conflicts_with(&self.executions[index].behavior)
            });
            if !blocked {
                self.executions[index].status = Status::Running;
                started.push(index);
            }
        }
        for index in started {
            self.advance(index);
        }
        self.retire();
        self.collect_targets();
    }

    fn push(&mut self, behavior: Behavior, status: Status) -> BehaviorId {
        let id = BehaviorId(self.next_id);
        self.next_id += 1;
        let fired = vec![false; behavior.events.len()];
        self.executions.push(Execution {
            id,
            behavior,
            status,
            fired,
        });
        id
    }

    /// Visit execution `index`'s events in order, firing each one that is ready.
    fn advance(&mut self, index: usize) {
        let ctx = self.now;
        let Self {
            executions,
            assignment,
            ..
        } = self;
        let execution = &mut executions[index];
        let mut abort = false;
        for e in 0..execution.behavior.events.len() {
            if execution.fired[e] || !execution.behavior.events[e].in_sequence() {
                continue;
            }
            if !execution.behavior.predecessors[e]
                .iter()
                .all(|p| execution.fired[p.0])
            {
                continue;
            }
            let behavior = &mut execution.behavior;
            let ready = match &mut behavior.events[e].trigger {
                Trigger::Start(a) => behavior.actions[a.0].action.preconditions(&ctx),
                Trigger::End(a) => behavior.actions[a.0].action.postconditions(&ctx),
                Trigger::Custom(condition) => condition(&ctx),
                Trigger::Abort => false,
            };
            if !ready {
                continue;
            }
            match behavior.events[e].trigger {
                Trigger::Start(a) => {
                    let slot = &mut behavior.actions[a.0];
                    if !slot.sets.is_empty() {
                        // The best option whose resources are all free.
                        let free = slot.sets.iter().position(|set| {
                            set.resources().iter().all(|r| !assignment.contains_key(r))
                        });
                        let Some(choice) = free else {
                            abort = true; // no option fits: give up, as smurfs did
                            break;
                        };
                        for r in slot.sets[choice].resources() {
                            assignment.insert(*r, (execution.id, a));
                        }
                        slot.assigned = Some(choice);
                        slot.action
                            .on_resource_set_change(None, Some(&slot.sets[choice]));
                    }
                    slot.action.start(&ctx);
                }
                Trigger::End(a) => {
                    let slot = &mut behavior.actions[a.0];
                    release(assignment, slot);
                    slot.action.finish(&ctx);
                }
                Trigger::Custom(_) | Trigger::Abort => {}
            }
            behavior.events[e].notify(ctx);
            execution.fired[e] = true;
        }

        if abort {
            self.abort_at(index);
            return;
        }
        let execution = &mut self.executions[index];
        let done = execution
            .behavior
            .events
            .iter()
            .enumerate()
            .all(|(e, event)| !event.in_sequence() || execution.fired[e]);
        if done {
            execution.status = Status::Finished;
        }
    }

    /// Abort execution `index` in place (it stays in `executions` until retired).
    fn abort_at(&mut self, index: usize) {
        let ctx = self.now;
        let Self {
            executions,
            assignment,
            ..
        } = self;
        let execution = &mut executions[index];
        if execution.status == Status::Running {
            for a in 0..execution.behavior.actions.len() {
                if !execution.running(&execution.behavior.actions[a]) {
                    continue;
                }
                let behavior = &mut execution.behavior;
                let slot = &mut behavior.actions[a];
                let abort_event: EventId = slot.events.abort;
                release(assignment, slot);
                slot.action.abort(&ctx);
                behavior.events[abort_event.0].notify(ctx);
                execution.fired[abort_event.0] = true;
            }
        }
        execution.status = Status::Aborted;
    }

    /// Move finished and aborted executions out, remembering their status.
    fn retire(&mut self) {
        let ended = &mut self.ended;
        self.executions.retain(|e| {
            if matches!(e.status, Status::Aborted | Status::Finished) {
                ended.insert(e.id, e.status);
                false
            } else {
                true
            }
        });
    }

    /// Ask every running action for targets, keeping only joints it holds.
    fn collect_targets(&mut self) {
        let ctx = self.now;
        self.targets.clear();
        let mut scratch = Targets::new();
        for execution in &mut self.executions {
            for a in 0..execution.behavior.actions.len() {
                if !execution.running(&execution.behavior.actions[a]) {
                    continue;
                }
                let slot = &mut execution.behavior.actions[a];
                let Some(choice) = slot.assigned else {
                    continue; // needs no resources, so it drives nothing
                };
                scratch.clear();
                let set = &slot.sets[choice];
                slot.action.targets(&ctx, set, &mut scratch);
                for resource in set.resources() {
                    if let Resource::Joint(id) = resource {
                        if let Some(q) = scratch.get(*id) {
                            self.targets.set(*id, q);
                        }
                    }
                }
            }
        }
    }
}

/// Give back an action's resources.
fn release(assignment: &mut BTreeMap<Resource, (BehaviorId, ActionId)>, slot: &mut ActionSlot) {
    if let Some(choice) = slot.assigned.take() {
        for r in slot.sets[choice].resources() {
            assignment.remove(r);
        }
        slot.action
            .on_resource_set_change(Some(&slot.sets[choice]), None);
    }
}
