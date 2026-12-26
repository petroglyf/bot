//! Resources: what actions need exclusive use of while they run.

use std::cmp::Ordering;
use std::collections::BTreeSet;

/// Something only one action may control at a time.
///
/// smurfs hard-coded an enum for one robot (`HEAD_PAN`, `ARM_LEFT_TILT`, ...). Here
/// joints are the loaded robot's joint ids, so any robot works, and anything else
/// (a voice, a screen) is named.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Resource {
    /// A joint id from the loaded joint model.
    Joint(usize),
    /// A non-joint resource, such as `"voice"`.
    Named(&'static str),
}

/// One way to run an action: the resources it would hold, and how much that option is
/// preferred (higher `priority` first, then more resources first).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ResourceSet {
    priority: i32,
    resources: BTreeSet<Resource>,
}

impl ResourceSet {
    /// A set of `resources` at `priority`.
    pub fn new(priority: i32, resources: impl IntoIterator<Item = Resource>) -> Self {
        Self {
            priority,
            resources: resources.into_iter().collect(),
        }
    }

    /// A set at the default priority, 0.
    pub fn of(resources: impl IntoIterator<Item = Resource>) -> Self {
        Self::new(0, resources)
    }

    /// The joints `ids`, at the default priority.
    pub fn joints(ids: impl IntoIterator<Item = usize>) -> Self {
        Self::of(ids.into_iter().map(Resource::Joint))
    }

    #[must_use]
    pub fn priority(&self) -> i32 {
        self.priority
    }

    #[must_use]
    pub fn resources(&self) -> &BTreeSet<Resource> {
        &self.resources
    }

    #[must_use]
    pub fn is_disjoint(&self, other: &Self) -> bool {
        self.resources.is_disjoint(&other.resources)
    }

    /// Preference order: higher priority first, then larger sets first ("more resources
    /// are assumed to give more expressive behavior", as smurfs put it).
    pub(crate) fn rank(a: &Self, b: &Self) -> Ordering {
        b.priority
            .cmp(&a.priority)
            .then(b.resources.len().cmp(&a.resources.len()))
    }
}

/// Whether two actions' options conflict: true when **every** pair of their options
/// shares a resource, so they can never run side by side. An action with no options
/// needs nothing and never conflicts.
#[must_use]
pub fn options_conflict(a: &[ResourceSet], b: &[ResourceSet]) -> bool {
    if a.is_empty() || b.is_empty() {
        return false;
    }
    a.iter()
        .all(|set_a| b.iter().all(|set_b| !set_a.is_disjoint(set_b)))
}
