//! The [`Action`] trait.

use super::{Ctx, ResourceSet};
use crate::motion::Targets;

/// A temporally extended piece of a behavior. The executive calls these hooks; an
/// action does nothing on its own.
///
/// Every hook has a default except [`Action::postconditions`], so a minimal action is
/// "done when ...".
pub trait Action: Send {
    /// A readable name for logs and event labels.
    fn name(&self) -> String {
        let full = std::any::type_name::<Self>();
        full.rsplit("::").next().unwrap_or(full).to_string()
    }

    /// The ways this action can run, as resource options. Asked once, when the action is
    /// added to a behavior. Empty means it needs nothing (it never conflicts).
    fn resource_sets(&self) -> Vec<ResourceSet> {
        Vec::new()
    }

    /// Whether the action may start (its START event fires when this holds).
    fn preconditions(&mut self, _ctx: &Ctx) -> bool {
        true
    }

    /// Called once when the action starts.
    fn start(&mut self, _ctx: &Ctx) {}

    /// Whether the action is done (its END event fires when this holds).
    fn postconditions(&mut self, ctx: &Ctx) -> bool;

    /// Called once when the action finishes normally.
    fn finish(&mut self, _ctx: &Ctx) {}

    /// Called once if the executive aborts the action while it runs (instead of
    /// [`Action::finish`]).
    fn abort(&mut self, _ctx: &Ctx) {}

    /// The executive assigned (`Some`) or released (`None`) one of the action's
    /// resource sets.
    fn on_resource_set_change(&mut self, _prev: Option<&ResourceSet>, _next: Option<&ResourceSet>) {
    }

    /// While running: joint positions this action wants. Only joints in `assigned` are
    /// used; the rest of `out` is ignored, so an action can't move joints it doesn't
    /// hold.
    fn targets(&mut self, _ctx: &Ctx, _assigned: &ResourceSet, _out: &mut Targets) {}
}
