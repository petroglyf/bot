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
//! [`Animator`] holds the entry's single writer. It computes one pose per clock tick,
//! so pausing the clock ([`crate::timer::TimerControl::pause`]) pauses the animation:
//! no new poses are published until the clock resumes.
//!
//! C++ reads the same entry through `ledger_anim_pose()` and
//! `ledger::ReadGuard<JointFrame>`.

use crate::data_pool;
use crate::ledger::{Clock, Entry, EntryHeader, JointFrame, Writer, WriterBusy, LEDGER};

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

/// Publishes the loaded animation to [`pose`], one pose per clock tick.
///
/// Currently plays a single looping animation (all of the character's joint tracks).
pub struct Animator {
    writer: Writer<'static, JointFrame>,
    /// The clock tick of the last published pose.
    last_tick: Option<u64>,
    seq: u64,
}

impl Animator {
    /// Claim the pose entry's writer.
    ///
    /// # Errors
    ///
    /// [`WriterBusy`] if another `Animator` already owns the pose.
    pub fn new() -> Result<Self, WriterBusy> {
        Ok(Self {
            writer: pose().writer()?,
            last_tick: None,
            seq: 0,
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
        self.seq += 1;

        let mut frame = JointFrame {
            t_us: clock.elapsed_us,
            seq: self.seq,
            ..JointFrame::default()
        };
        data_pool::with_state(|ch| {
            let anim = &ch.animation;
            let t = clock.elapsed_secs();
            let looped_t = if anim.duration > 0.0 {
                t % anim.duration
            } else {
                0.0
            };
            // Keyframe times are f32, so narrowing here is intentional.
            #[allow(clippy::cast_possible_truncation)]
            let t32 = looped_t as f32;

            // The loader guarantees at most CAPACITY joints.
            for (slot, joint) in frame.rpos.iter_mut().zip(&anim.joints) {
                *slot = interpolate(&joint.keyframes, t32).into();
            }
            // Mimic joints without their own keyframes follow their master.
            for (id, joint) in ch.joints.iter().enumerate() {
                if let Some(m) = joint.mimic {
                    if anim.joints[id].keyframes.is_empty() {
                        frame.rpos[id] = m.multiplier * frame.rpos[m.joint] + m.offset;
                    }
                }
            }
            // Never publish a position outside a joint's limits: these drive hardware.
            // (max/min rather than clamp: infinite limits and NaN must not panic.)
            for (rpos, joint) in frame.rpos.iter_mut().zip(&ch.joints) {
                *rpos = rpos.max(joint.lower).min(joint.upper);
            }
            frame.count = anim.joints.len().min(JointFrame::CAPACITY) as u64;
        });
        self.writer.write(frame);
        true
    }
}

/// Linear interpolation between two adjacent keyframes.
fn interpolate(keyframes: &[crate::types::Joint], t: f32) -> f32 {
    if keyframes.is_empty() {
        return 0.0;
    }
    if keyframes.len() == 1 || t <= keyframes[0].t {
        return keyframes[0].rpos;
    }
    let last = keyframes.last().unwrap();
    if t >= last.t {
        return last.rpos;
    }

    // Find the surrounding pair
    let idx = keyframes.partition_point(|k| k.t <= t).saturating_sub(1);
    let a = &keyframes[idx];
    let b = &keyframes[idx + 1];
    let alpha = (t - a.t) / (b.t - a.t);
    a.rpos + alpha * (b.rpos - a.rpos)
}
