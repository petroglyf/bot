//! Events: instants that align a behavior. Each has a condition (when it may fire) and
//! listeners (callbacks run when it fires).

use super::graph::ActionId;
use super::Ctx;

/// A callback run when an event fires.
pub type Listener = Box<dyn FnMut(&Ctx) + Send>;

/// A custom event's condition: it fires on the first update where this returns true
/// (and every event it is sequenced after has fired).
pub(crate) type Condition = Box<dyn FnMut(&Ctx) -> bool + Send>;

/// An event in a [`super::Behavior`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct EventId(pub(crate) usize);

/// What makes an event fire.
pub(crate) enum Trigger {
    /// The action's preconditions; firing calls `Action::start`.
    Start(ActionId),
    /// The action's postconditions; firing calls `Action::finish`.
    End(ActionId),
    /// Fired only by the executive when it aborts the action; calls `Action::abort`.
    Abort,
    /// A user condition.
    Custom(Condition),
}

pub(crate) struct Event {
    pub label: String,
    pub trigger: Trigger,
    pub listeners: Vec<Listener>,
}

impl Event {
    pub fn new(label: String, trigger: Trigger) -> Self {
        Self {
            label,
            trigger,
            listeners: Vec::new(),
        }
    }

    /// Whether this event is part of the behavior's sequence. ABORT is not: it only
    /// fires when the executive aborts, and a behavior can finish without it.
    pub fn in_sequence(&self) -> bool {
        !matches!(self.trigger, Trigger::Abort)
    }

    /// Run every listener.
    pub fn notify(&mut self, ctx: Ctx) {
        for listener in &mut self.listeners {
            listener(&ctx);
        }
    }
}
