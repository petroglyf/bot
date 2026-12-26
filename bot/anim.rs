//! Animation: turns the global clock into joint poses and publishes them to the ledger.
//!
//! The current pose is a process-wide ledger entry, like the clock, so any code can read
//! it without a handle being passed in:
//!
//! ```
//! let pose = bot::anim::pose().pin(); // stable for as long as `pose` lives
//! println!("pose {} at {} µs: {:?}", pose.seq, pose.t_us, pose.angles());
//! ```
//!
//! The entry's single writer is a [`MotorControl`], owned by whichever driver runs the
//! robot: the low-level [`Animator`] here, or the behavior layer
//! ([`crate::behavior::BehaviorExecutive`]). Either computes one pose per clock tick, so
//! pausing the clock ([`crate::timer::TimerControl::pause`]) pauses the motion: no new
//! poses are published until the clock resumes.
//!
//! C++ reads the same entry through `ledger_anim_pose()` and
//! `ledger::ReadGuard<JointFrame>`.

use crate::data_pool;
use crate::ledger::{Clock, Entry, EntryHeader, JointFrame, WriterBusy, LEDGER};
use crate::motion::{MotorControl, Targets};
use crate::types::Joint;

/// The global pose entry (`LEDGER.pose`). Pin it to read the latest pose from anywhere.
/// It lives in the static ledger, so its C++ handle is valid forever.
#[must_use]
pub fn pose() -> &'static Entry<JointFrame> {
    &LEDGER.pose
}

/// The global pose as a C++ handle (`EntryHeader*`). Valid for the whole process.
#[no_mangle]
pub extern "C" fn ledger_anim_pose() -> *mut EntryHeader {
    pose().as_handle()
}

/// The low-level driver: plays the loaded animation on every joint, looping, through
/// [`MotorControl`] (so idle, speed limits and joint limits still apply).
///
/// Use it when no behavior layer is wanted; [`crate::behavior::BehaviorExecutive`] is
/// the high-level alternative, and the two can't run at once (each owns the motors).
pub struct Animator {
    motor: MotorControl,
    /// The clock tick of the last published pose.
    last_tick: Option<u64>,
}

impl Animator {
    /// Take over the motors.
    ///
    /// # Errors
    ///
    /// [`WriterBusy`] if another driver already controls them.
    pub fn new() -> Result<Self, WriterBusy> {
        Ok(Self {
            motor: MotorControl::claim()?,
            last_tick: None,
        })
    }

    /// Publish the pose for `clock`'s current time, if the clock has ticked since the
    /// last call. Returns whether a new pose was published.
    ///
    /// While the clock is paused its tick count stands still, so nothing is published
    /// and readers keep seeing the last pose.
    pub fn update(&mut self, clock: &Clock) -> bool {
        if self.last_tick == Some(clock.ticks) {
            return false;
        }
        self.last_tick = Some(clock.ticks);

        let mut targets = Targets::new();
        data_pool::with_state(|ch| {
            let t = looped(clock.elapsed_secs(), ch.animation.duration);
            for (id, joint) in ch.animation.joints.iter().enumerate() {
                if let Some(q) = sample(&joint.keyframes, t) {
                    targets.set(id, q);
                }
            }
        });
        self.motor.tick(clock, &targets);
        true
    }
}

/// `t` wrapped into `[0, duration)` (0 for an empty animation).
#[must_use]
pub fn looped(t: f64, duration: f64) -> f64 {
    if duration > 0.0 {
        t % duration
    } else {
        0.0
    }
}

/// A joint's position at `t` seconds, by linear interpolation between keyframes; `None`
/// for a joint without keyframes (it isn't animated).
#[must_use]
pub fn sample(keyframes: &[Joint], t: f64) -> Option<f64> {
    // Keyframe times are f32, so narrowing here is intentional.
    #[allow(clippy::cast_possible_truncation)]
    let t = t as f32;
    let (first, last) = (keyframes.first()?, keyframes.last()?);
    if keyframes.len() == 1 || t <= first.t {
        return Some(first.rpos.into());
    }
    if t >= last.t {
        return Some(last.rpos.into());
    }
    let idx = keyframes.partition_point(|k| k.t <= t).saturating_sub(1);
    let (a, b) = (&keyframes[idx], &keyframes[idx + 1]);
    let alpha = (t - a.t) / (b.t - a.t);
    Some((a.rpos + alpha * (b.rpos - a.rpos)).into())
}
