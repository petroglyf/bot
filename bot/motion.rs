//! Motor control: the last stage before a pose reaches the ledger (and the motors).
//!
//! Whatever drives the robot (the plain [`crate::anim::Animator`], or the behavior layer
//! in [`crate::behavior`]) hands [`MotorControl::tick`] a set of [`Targets`] once per
//! clock tick. Every published pose then goes through the same safety pipeline, ported
//! from smurfs' `NominalBlender`:
//!
//! 1. **Idle:** joints without a target go to their idle value. That is the animation's
//!    first keyframe for animated joints, otherwise 0 (the zero pose).
//! 2. **Mimic:** an undriven mimic joint follows its master: `multiplier · q + offset`.
//! 3. **Speed limit:** each joint moves at most `velocity · dt` from its last published
//!    position, where `dt` is the clock time since the last tick (so a paused clock means
//!    no motion). A velocity of 0 means "unknown", which leaves the joint unlimited.
//!    When the motors' encoders report positions (`LEDGER.measured`), the first fresh
//!    reading after each robot load **seeds** those last positions, so motion ramps from
//!    where the motors really are rather than from the idle pose.
//! 4. **Clamp** to `[lower, upper]`.
//!
//! The limits are the glTF's: the `JointDef`s that [`crate::loader`] reads from a
//! `to_gltf` file's `UNSTR_robotics` (velocity, effort) and KHR physics joint limits
//! (lower, upper). Animation-only files have no limits, so nothing is constrained.
//!
//! [`MotorControl`] holds the ledger pose's single writer, so exactly one driver
//! controls the motors at a time.

use crate::data_pool;
use crate::ledger::{Clock, JointFrame, Writer, WriterBusy, LEDGER};
use crate::types::{JointDef, Mimic};

/// Desired positions for one tick: `Some` for every joint a driver controls.
#[derive(Clone, Debug, PartialEq)]
pub struct Targets {
    positions: [Option<f64>; JointFrame::CAPACITY],
}

impl Default for Targets {
    fn default() -> Self {
        Self {
            positions: [None; JointFrame::CAPACITY],
        }
    }
}

impl Targets {
    /// No joint driven.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Drive joint `id` to `position` (radians, or metres when prismatic). Ids past
    /// [`JointFrame::CAPACITY`] are ignored.
    pub fn set(&mut self, id: usize, position: f64) {
        if let Some(slot) = self.positions.get_mut(id) {
            *slot = Some(position);
        }
    }

    /// The target for joint `id`, if it is driven.
    #[must_use]
    pub fn get(&self, id: usize) -> Option<f64> {
        self.positions.get(id).copied().flatten()
    }

    /// Stop driving every joint.
    pub fn clear(&mut self) {
        self.positions = [None; JointFrame::CAPACITY];
    }
}

/// One joint's limits and resting value, as the blender uses them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointLimits {
    pub lower: f64,
    pub upper: f64,
    /// Speed limit (rad/s or m/s); 0 means unlimited.
    pub velocity: f64,
    /// Where the joint goes when nothing drives it (already inside the limits).
    pub idle: f64,
    pub mimic: Option<Mimic>,
}

impl JointLimits {
    /// Limits from a loaded joint, idling at `idle` (clamped into the limits).
    #[must_use]
    pub fn new(def: &JointDef, idle: f64) -> Self {
        Self {
            lower: def.lower,
            upper: def.upper,
            velocity: def.velocity,
            idle: clamp(idle, def.lower, def.upper),
            mimic: def.mimic,
        }
    }
}

/// `max/min` rather than `f64::clamp`: infinite limits must work, and it never panics.
fn clamp(q: f64, lower: f64, upper: f64) -> f64 {
    q.max(lower).min(upper)
}

/// The blending pipeline on its own, without the ledger.
#[derive(Clone, Debug, Default)]
pub struct Blender {
    joints: Vec<JointLimits>,
    /// The last positions produced (starts at the idle pose).
    last: Vec<f64>,
    /// Clock time of the last [`Blender::blend`], µs.
    last_t_us: Option<u64>,
}

impl Blender {
    /// A blender for these joints, resting at their idle pose.
    #[must_use]
    pub fn new(joints: Vec<JointLimits>) -> Self {
        let last = joints.iter().map(|j| j.idle).collect();
        Self {
            joints,
            last,
            last_t_us: None,
        }
    }

    /// The joints this blender was built for.
    #[must_use]
    pub fn joints(&self) -> &[JointLimits] {
        &self.joints
    }

    /// The positions produced by the last blend (the idle pose before the first).
    #[must_use]
    pub fn last(&self) -> &[f64] {
        &self.last
    }

    /// Start from measured positions instead of wherever the blender thinks the joints
    /// are: every joint with a finite reading in `measured` (indexed by joint id) gets it
    /// as its last position (clamped into its limits), so speed limiting ramps from
    /// where the motors actually are.
    pub fn seed(&mut self, measured: &[f64]) {
        for ((last, j), q) in self.last.iter_mut().zip(&self.joints).zip(measured) {
            if q.is_finite() {
                *last = clamp(*q, j.lower, j.upper);
            }
        }
    }

    /// Run the pipeline for clock time `t_us` and return the new positions.
    ///
    /// The first blend has `dt = 0`, so speed-limited joints start exactly at their idle
    /// pose and move from there.
    pub fn blend(&mut self, t_us: u64, targets: &Targets) -> &[f64] {
        // Clock time only moves forward; µs → s is exact enough for any real runtime.
        #[allow(clippy::cast_precision_loss)]
        let dt = self
            .last_t_us
            .map_or(0.0, |t| t_us.saturating_sub(t) as f64 / 1e6);
        self.last_t_us = Some(t_us);

        // 1. Targets, or idle for undriven joints.
        let mut proposed: Vec<f64> = self
            .joints
            .iter()
            .enumerate()
            .map(|(id, j)| targets.get(id).unwrap_or(j.idle))
            .collect();
        // 2. Undriven mimic joints follow their master.
        for (id, j) in self.joints.iter().enumerate() {
            if let (Some(m), None) = (j.mimic, targets.get(id)) {
                if let Some(&master) = proposed.get(m.joint) {
                    proposed[id] = m.multiplier * master + m.offset;
                }
            }
        }
        // 3. Speed limit, then 4. clamp.
        for ((q, j), last) in proposed.iter_mut().zip(&self.joints).zip(&mut self.last) {
            if !q.is_finite() {
                *q = *last; // never pass on NaN or ±inf
            }
            if j.velocity > 0.0 {
                let max_step = j.velocity * dt;
                *q = q.max(*last - max_step).min(*last + max_step);
            }
            *q = clamp(*q, j.lower, j.upper);
            *last = *q;
        }
        &self.last
    }
}

/// The ledger pose's only writer, with the blender in front of it.
pub struct MotorControl {
    writer: Writer<'static, JointFrame>,
    blender: Blender,
    /// `LEDGER.model.version` the blender was built for; 0 before any robot is loaded.
    model_version: u64,
    seq: u64,
    /// Whether the blender has started from measured encoder positions for this model.
    seeded: bool,
}

impl MotorControl {
    /// Take over the ledger pose (`LEDGER.pose`).
    ///
    /// # Errors
    ///
    /// [`WriterBusy`] if another driver already controls the motors.
    pub fn claim() -> Result<Self, WriterBusy> {
        let mut motor = Self {
            writer: LEDGER.pose.writer()?,
            blender: Blender::default(),
            model_version: 0,
            seq: 0,
            seeded: false,
        };
        motor.refresh();
        Ok(motor)
    }

    /// Rebuild the limits and idle pose if a different robot was loaded since the last
    /// call (`LEDGER.model.version` changed). Returns whether it did; joint ids may mean
    /// different joints afterwards.
    pub fn refresh(&mut self) -> bool {
        let version = LEDGER.model.pin().version;
        if version == self.model_version {
            return false;
        }
        self.model_version = version;
        let joints = data_pool::with_state(|ch| {
            ch.joints
                .iter()
                .zip(&ch.animation.joints)
                .map(|(def, anim)| {
                    let idle = anim.keyframes.first().map_or(0.0, |k| f64::from(k.rpos));
                    JointLimits::new(def, idle)
                })
                .collect()
        })
        .unwrap_or_default();
        self.blender = Blender::new(joints);
        self.seeded = false; // start from the motors' measured positions again
        true
    }

    /// Whether the motors' measured positions have seeded the blender for this model.
    #[must_use]
    pub fn seeded(&self) -> bool {
        self.seeded
    }

    /// The blender, for inspection (limits, idle pose, last positions).
    #[must_use]
    pub fn blender(&self) -> &Blender {
        &self.blender
    }

    /// Blend `targets` for `clock`'s time and publish the pose to the ledger.
    pub fn tick(&mut self, clock: &Clock, targets: &Targets) {
        self.refresh();
        if !self.seeded {
            let measured = LEDGER.measured.pin(); // a reference: no copy of the frame
            if measured.is_fresh(crate::timer::now_unix_us()) {
                let count = usize::try_from(measured.count).unwrap_or(0);
                self.blender
                    .seed(&measured.rpos[..count.min(measured.rpos.len())]);
                self.seeded = true;
            }
        }
        self.seq += 1;
        let positions = self.blender.blend(clock.elapsed_us, targets);
        let count = positions.len().min(JointFrame::CAPACITY);
        let mut frame = self.writer.begin();
        frame.t_us = clock.elapsed_us;
        frame.seq = self.seq;
        frame.count = count as u64;
        frame.rpos[..count].copy_from_slice(&positions[..count]);
        frame.rpos[count..].fill(0.0);
    }
}

#[cfg(test)]
// Exact comparisons are intended (clamped and idle values are exact); casts are on
// small test constants.
#[allow(
    clippy::float_cmp,
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss
)]
mod tests {
    use super::*;

    const TICK_US: u64 = 33_333;

    fn joint(velocity: f64, lower: f64, upper: f64, idle: f64) -> JointLimits {
        JointLimits {
            lower,
            upper,
            velocity,
            idle,
            mimic: None,
        }
    }

    fn drive(id: usize, q: f64) -> Targets {
        let mut t = Targets::new();
        t.set(id, q);
        t
    }

    #[test]
    fn seeding_starts_speed_limiting_from_measured_positions() {
        let mut b = Blender::new(vec![joint(1.0, -2.0, 2.0, 0.0), joint(1.0, -2.0, 2.0, 0.0)]);
        b.seed(&[1.5, f64::NAN]); // joint 1 has no reading: unchanged
        assert_eq!(b.last(), [1.5, 0.0]);
        // Driven back to 0 at 1 rad/s: the first step is from 1.5, not from idle.
        let mut t = Targets::new();
        t.set(0, 0.0);
        b.blend(0, &t);
        let after = b.blend(500_000, &t)[0];
        assert!((after - 1.0).abs() < 1e-12, "{after}");
        b.seed(&[9.0]);
        assert_eq!(b.last()[0], 2.0, "seeds are clamped into the limits");
    }

    #[test]
    fn speed_is_capped_at_velocity_times_dt() {
        let mut b = Blender::new(vec![joint(3.5, -10.0, 10.0, 0.0)]);
        let target = drive(0, 1.0);
        assert_eq!(
            b.blend(0, &target),
            [0.0],
            "first blend: dt = 0, so no motion"
        );
        let step = 3.5 * TICK_US as f64 / 1e6;
        let mut ticks = 0;
        let mut t = 0;
        while b.last()[0] < 1.0 {
            t += TICK_US;
            let before = b.last()[0];
            let after = b.blend(t, &target)[0];
            assert!(
                after - before <= step + 1e-12,
                "moved {} > {step}",
                after - before
            );
            ticks += 1;
        }
        assert_eq!(ticks, (1.0 / step).ceil() as u32);
    }

    #[test]
    fn zero_velocity_means_unlimited() {
        let mut b = Blender::new(vec![joint(0.0, -10.0, 10.0, 0.0)]);
        assert_eq!(b.blend(0, &drive(0, 5.0)), [5.0]);
    }

    #[test]
    fn undriven_joints_return_to_idle_at_their_speed() {
        let mut b = Blender::new(vec![joint(1.0, -10.0, 10.0, 0.5)]);
        b.blend(0, &drive(0, 0.5));
        b.blend(1_000_000, &drive(0, 1.5)); // 1 s at 1 rad/s: reaches 1.5
        assert!((b.last()[0] - 1.5).abs() < 1e-12);
        b.blend(1_500_000, &Targets::new()); // released: half a second back toward idle
        assert!((b.last()[0] - 1.0).abs() < 1e-12);
        b.blend(3_000_000, &Targets::new());
        assert!((b.last()[0] - 0.5).abs() < 1e-12, "settles at idle");
    }

    #[test]
    fn clamp_applies_after_the_speed_limit() {
        let mut b = Blender::new(vec![joint(0.0, -1.2, 2.1, 0.0)]);
        assert_eq!(b.blend(0, &drive(0, 5.0)), [2.1]);
        assert_eq!(b.blend(TICK_US, &drive(0, -5.0)), [-1.2]);
        assert_eq!(
            b.blend(2 * TICK_US, &drive(0, f64::NAN)),
            [-1.2],
            "NaN holds"
        );
    }

    #[test]
    fn no_time_means_no_motion() {
        let mut b = Blender::new(vec![joint(2.0, -10.0, 10.0, 0.0)]);
        b.blend(TICK_US, &drive(0, 1.0));
        let held = b.last()[0];
        b.blend(TICK_US, &drive(0, 1.0)); // same clock time (paused)
        assert_eq!(b.last()[0], held);
    }

    #[test]
    fn idle_is_clamped_and_undriven_mimics_follow_their_master() {
        let def = JointDef {
            name: "j".into(),
            node: 0,
            node_name: "n".into(),
            kind: crate::types::JointKind::Revolute,
            axis: nalgebra::Vector3::x_axis(),
            lower: 0.0,
            upper: 1.0,
            velocity: 0.0,
            effort: 0.0,
            mimic: None,
            encoder: None,
        };
        assert_eq!(JointLimits::new(&def, -3.0).idle, 0.0);

        let mut follower = joint(0.0, -10.0, 10.0, 0.0);
        follower.mimic = Some(Mimic {
            joint: 0,
            multiplier: 2.0,
            offset: 0.1,
        });
        let mut b = Blender::new(vec![joint(0.0, -10.0, 10.0, 0.0), follower]);
        let out = b.blend(0, &drive(0, 0.5)).to_vec();
        assert!((out[1] - 1.1).abs() < 1e-12, "{out:?}");
        let out = b.blend(TICK_US, &{
            let mut t = drive(0, 0.5);
            t.set(1, -1.0); // a driven mimic joint obeys its own target
            t
        });
        assert!((out[1] + 1.0).abs() < 1e-12);
    }
}
