//! [`AnimAction`]: plays the loaded animation on its joints.

use super::{Action, Ctx, ResourceSet};
use crate::anim::{looped, sample};
use crate::data_pool;
use crate::motion::Targets;
use crate::types::{Animation, Joint};

/// Plays an animation on the joints it animates, timed from the action's own start
/// (ported from smurfs' `StaticAnimAction`). It holds those joints while it runs, so a
/// behavior that needs any of them preempts it (or waits, if queued); released joints
/// ease back to their idle pose at their speed limits.
///
/// Plays once by default; see [`AnimAction::loop_for`] and [`AnimAction::loop_forever`].
#[derive(Clone, Debug)]
pub struct AnimAction {
    /// `(joint id, keyframes)` for every animated joint.
    tracks: Vec<(usize, Vec<Joint>)>,
    duration: f64,
    /// `None` loops forever.
    loops: Option<u32>,
    started_us: u64,
}

impl AnimAction {
    /// The loaded robot's animation, on every animated joint. `None` when no robot is
    /// loaded or nothing is animated.
    #[must_use]
    pub fn all_joints() -> Option<Self> {
        data_pool::with_state(|ch| Self::from_animation(&ch.animation, None)).flatten()
    }

    /// The loaded animation on just these joint ids (the animated ones among them).
    #[must_use]
    pub fn on_joints(ids: &[usize]) -> Option<Self> {
        data_pool::with_state(|ch| Self::from_animation(&ch.animation, Some(ids))).flatten()
    }

    /// From an animation directly (a snapshot: later loads don't change it).
    #[must_use]
    pub fn from_animation(animation: &Animation, only: Option<&[usize]>) -> Option<Self> {
        let tracks: Vec<(usize, Vec<Joint>)> = animation
            .joints
            .iter()
            .enumerate()
            .filter(|(id, joint)| {
                !joint.keyframes.is_empty() && only.is_none_or(|ids| ids.contains(id))
            })
            .map(|(id, joint)| (id, joint.keyframes.clone()))
            .collect();
        (!tracks.is_empty()).then_some(Self {
            tracks,
            duration: animation.duration,
            loops: Some(1),
            started_us: 0,
        })
    }

    /// Play `times` times, then finish.
    #[must_use]
    pub fn loop_for(mut self, times: u32) -> Self {
        self.loops = Some(times);
        self
    }

    /// Play until aborted or preempted.
    #[must_use]
    pub fn loop_forever(mut self) -> Self {
        self.loops = None;
        self
    }

    /// The joint ids this action drives.
    #[must_use]
    pub fn joints(&self) -> Vec<usize> {
        self.tracks.iter().map(|(id, _)| *id).collect()
    }

    fn elapsed_secs(&self, ctx: Ctx) -> f64 {
        // µs → s; precision is irrelevant at these magnitudes.
        #[allow(clippy::cast_precision_loss)]
        let us = ctx.t_us.saturating_sub(self.started_us) as f64;
        us / 1e6
    }
}

impl Action for AnimAction {
    fn resource_sets(&self) -> Vec<ResourceSet> {
        vec![ResourceSet::joints(self.joints())]
    }

    fn start(&mut self, ctx: &Ctx) {
        self.started_us = ctx.t_us;
    }

    fn postconditions(&mut self, ctx: &Ctx) -> bool {
        match self.loops {
            None => false,
            Some(_) if self.duration <= 0.0 => true,
            Some(n) => self.elapsed_secs(*ctx) >= f64::from(n) * self.duration,
        }
    }

    fn targets(&mut self, ctx: &Ctx, _assigned: &ResourceSet, out: &mut Targets) {
        let t = looped(self.elapsed_secs(*ctx), self.duration);
        for (id, keyframes) in &self.tracks {
            if let Some(q) = sample(keyframes, t) {
                out.set(*id, q);
            }
        }
    }
}
