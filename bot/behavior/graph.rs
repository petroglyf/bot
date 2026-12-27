//! [`Behavior`]: a graph of events across one or more actions.

use super::event::{Event, EventId, Trigger};
use super::resource::options_conflict;
use super::{Action, Ctx, ResourceSet};

/// An action in a [`Behavior`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ActionId(pub(crate) usize);

/// An added action and its three built-in events, for sequencing and listening.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ActionEvents {
    pub action: ActionId,
    /// Fires when the action's preconditions hold; starts it.
    pub start: EventId,
    /// Fires when its postconditions hold; finishes it.
    pub end: EventId,
    /// Fires only if the executive aborts it while running.
    pub abort: EventId,
}

pub(crate) struct ActionSlot {
    pub action: Box<dyn Action>,
    /// Options, best first.
    pub sets: Vec<ResourceSet>,
    pub events: ActionEvents,
    /// Index into `sets` while the action holds resources.
    pub assigned: Option<usize>,
}

/// A behavior: actions plus the ordering of their events.
///
/// Two calls build everything, as in smurfs: [`Behavior::add_action`] (whose START
/// precedes its END) and [`Behavior::sequence`]. Actions with no ordering between them
/// run in parallel.
#[derive(Default)]
pub struct Behavior {
    pub(crate) actions: Vec<ActionSlot>,
    /// Every event, in the order they were added (the order they are visited).
    pub(crate) events: Vec<Event>,
    /// `predecessors[e]`: events that must fire before event `e` may.
    pub(crate) predecessors: Vec<Vec<EventId>>,
}

impl Behavior {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// A behavior of one action.
    pub fn of(action: impl Action + 'static) -> Self {
        let mut behavior = Self::new();
        behavior.add_action(action);
        behavior
    }

    /// Add an action; its START is sequenced before its END.
    pub fn add_action(&mut self, action: impl Action + 'static) -> ActionEvents {
        let id = ActionId(self.actions.len());
        let name = format!("{}#{}", action.name(), id.0);
        let mut sets = action.resource_sets();
        sets.sort_by(ResourceSet::rank);
        sets.dedup_by(|a, b| a.resources() == b.resources());

        let start = self.push_event(Event::new(format!("{name}-START"), Trigger::Start(id)));
        let end = self.push_event(Event::new(format!("{name}-END"), Trigger::End(id)));
        let abort = self.push_event(Event::new(format!("{name}-ABORT"), Trigger::Abort));
        let events = ActionEvents {
            action: id,
            start,
            end,
            abort,
        };
        self.actions.push(ActionSlot {
            action: Box::new(action),
            sets,
            events,
            assigned: None,
        });
        self.sequence(start, end);
        events
    }

    /// Add a custom event that fires once `condition` holds (after its predecessors).
    pub fn add_event(
        &mut self,
        label: impl Into<String>,
        condition: impl FnMut(&Ctx) -> bool + Send + 'static,
    ) -> EventId {
        self.push_event(Event::new(
            label.into(),
            Trigger::Custom(Box::new(condition)),
        ))
    }

    /// Make `after` wait until `before` has fired.
    ///
    /// # Panics
    ///
    /// If either event isn't part of this behavior, or `after` is an ABORT event (those
    /// fire only on abort).
    pub fn sequence(&mut self, before: EventId, after: EventId) -> &mut Self {
        assert!(
            before.0 < self.events.len(),
            "event {before:?} is not in this behavior"
        );
        assert!(
            after.0 < self.events.len(),
            "event {after:?} is not in this behavior"
        );
        assert!(
            self.events[after.0].in_sequence(),
            "ABORT events can't be sequenced after others"
        );
        let preds = &mut self.predecessors[after.0];
        if !preds.contains(&before) {
            preds.push(before);
        }
        self
    }

    /// Run `listener` whenever `event` fires.
    ///
    /// # Panics
    ///
    /// If the event isn't part of this behavior.
    pub fn on(&mut self, event: EventId, listener: impl FnMut(&Ctx) + Send + 'static) -> &mut Self {
        assert!(
            event.0 < self.events.len(),
            "event {event:?} is not in this behavior"
        );
        self.events[event.0].listeners.push(Box::new(listener));
        self
    }

    /// An event's label, such as `"TimerAction#0-END"`.
    #[must_use]
    pub fn label(&self, event: EventId) -> Option<&str> {
        self.events.get(event.0).map(|e| e.label.as_str())
    }

    /// Whether any action here conflicts with any action there (conservatively: a
    /// staggered schedule might still fit both).
    #[must_use]
    pub fn conflicts_with(&self, other: &Self) -> bool {
        self.actions.iter().any(|a| {
            other
                .actions
                .iter()
                .any(|b| options_conflict(&a.sets, &b.sets))
        })
    }

    fn push_event(&mut self, event: Event) -> EventId {
        self.events.push(event);
        self.predecessors.push(Vec::new());
        EventId(self.events.len() - 1)
    }
}
