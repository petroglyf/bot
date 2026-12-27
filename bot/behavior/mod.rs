//! The behavior layer: a high-level API that takes over the motors at startup.
//!
//! Ported from smurfs' behavior system (`com.huawei.smurfs.behavior`):
//!
//! - An [`Action`] is a stretch of execution that needs a [`ResourceSet`] (joints, or
//!   named resources such as a voice) while it runs. [`TimerAction`] waits;
//!   [`AnimAction`] plays the animation on its joints.
//! - Each action brings three events: START (fires when its preconditions hold), END
//!   (when its postconditions hold) and ABORT. A [`Behavior`] is a graph of events:
//!   [`Behavior::sequence`] makes one event wait for another, and
//!   [`Behavior::add_event`] adds custom ones. Callbacks subscribe with [`Behavior::on`].
//! - The [`BehaviorExecutive`] runs behaviors: [`start`](BehaviorExecutive::start)
//!   (preempting any running behavior that needs the same resources),
//!   [`queue`](BehaviorExecutive::queue) (waits until they are free) and
//!   [`abort`](BehaviorExecutive::abort).
//!
//! Optional by construction: [`BehaviorExecutive::new`] takes the
//! [`MotorControl`](crate::motion::MotorControl), and a program that doesn't want
//! behaviors drives the motors directly (for example with
//! [`crate::anim::Animator`]). Only one can own the motors.
//!
//! ```no_run
//! use bot::behavior::{AnimAction, Behavior, BehaviorExecutive};
//! use bot::motion::MotorControl;
//!
//! let mut executive = BehaviorExecutive::new(MotorControl::claim().unwrap());
//! if let Some(anim) = AnimAction::all_joints() {
//!     executive.start(Behavior::of(anim.loop_forever()));
//! }
//! loop {
//!     executive.update(&bot::timer::clock().pin());
//!     # break;
//! }
//! ```
//!
//! All times are the ledger clock's ([`crate::timer`]), so pausing the clock pauses
//! behaviors, timers and animations together.

mod action;
mod anim_action;
mod event;
mod executive;
mod graph;
mod resource;
mod timer;

pub use action::Action;
pub use anim_action::AnimAction;
pub use event::{EventId, Listener};
pub use executive::{BehaviorExecutive, BehaviorId, Status, Update};
pub use graph::{ActionEvents, ActionId, Behavior};
pub use resource::{Resource, ResourceSet};
pub use timer::TimerAction;

/// What callbacks and actions see when they run.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Ctx {
    /// Ledger clock time, µs since the timer started (excluding pauses).
    pub t_us: u64,
}
