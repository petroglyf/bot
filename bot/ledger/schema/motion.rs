//! Motion schemas: joint state and anything else that drives the body.

use zerocopy::{FromBytes, FromZeros, Immutable, IntoBytes, KnownLayout};

/// One animation pose: signed joint angles in radians, stamped with the clock tick that
/// produced it.
///
/// Published by [`crate::anim`] once per clock tick. While the clock is paused no new
/// poses are written, so `seq` and `t_us` stand still.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, FromBytes, IntoBytes, Immutable, KnownLayout)]
pub struct JointFrame {
    /// Clock time this pose was computed for (`Clock::elapsed_us`), in microseconds.
    pub t_us: u64,
    /// Pose number, starting at 1; 0 means no pose has been published yet.
    pub seq: u64,
    /// Number of valid entries in `rpos`.
    pub count: u64,
    /// Joint positions indexed by joint id: radians for rotating joints, metres for
    /// prismatic ones. Only the first `count` are meaningful.
    pub rpos: [f64; MAX_JOINTS],
}

// `Default` is only derived for arrays of up to 32 elements; all-zero is the default.
impl Default for JointFrame {
    fn default() -> Self {
        Self::new_zeroed()
    }
}

/// Most joints a robot can have: the length of [`JointFrame::rpos`] and
/// [`JointModel::joints`].
pub const MAX_JOINTS: usize = 64;

impl JointFrame {
    /// [`MAX_JOINTS`].
    pub const CAPACITY: usize = MAX_JOINTS;
}

/// The robot's measured joint positions, from its motor encoders (via `meerkat`).
///
/// Indexed like [`JointFrame::rpos`]. `NaN` means no reading for that joint (no
/// encoder, a prismatic joint, or the Feather sent `-`).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, FromBytes, IntoBytes, Immutable, KnownLayout)]
pub struct MeasuredFrame {
    /// The Feather's frame number; 0 means nothing has been received.
    pub seq: u64,
    /// When `meerkat` read it, µs since the Unix epoch (the robot computer's clock).
    pub t_unix_us: i64,
    /// When `bot` received it, µs since the Unix epoch (this computer's clock).
    pub received_unix_us: i64,
    /// Number of valid entries in `rpos`.
    pub count: u64,
    /// Measured positions in radians; only the first `count` are meaningful.
    pub rpos: [f64; MAX_JOINTS],
}

impl Default for MeasuredFrame {
    fn default() -> Self {
        Self::new_zeroed()
    }
}

impl MeasuredFrame {
    /// Readings older than this (by `received_unix_us`) are stale.
    pub const STALE_AFTER_US: i64 = 500_000;

    /// Whether this frame holds readings received within [`Self::STALE_AFTER_US`] of
    /// `now_unix_us`.
    #[must_use]
    pub fn is_fresh(&self, now_unix_us: i64) -> bool {
        self.seq > 0 && now_unix_us.saturating_sub(self.received_unix_us) < Self::STALE_AFTER_US
    }

    /// Joint `id`'s measured position, or `NaN` when it has none or the frame is stale.
    #[must_use]
    pub fn position(&self, id: usize, now_unix_us: i64) -> f64 {
        let count = usize::try_from(self.count).unwrap_or(0).min(MAX_JOINTS);
        if id < count && self.is_fresh(now_unix_us) {
            self.rpos[id]
        } else {
            f64::NAN
        }
    }
}

/// How a joint moves. Stored as [`JointSpec::kind`].
pub mod joint_kind {
    /// Rotates about its axis between `lower` and `upper` (radians).
    pub const REVOLUTE: u64 = 0;
    /// Rotates about its axis without limits.
    pub const CONTINUOUS: u64 = 1;
    /// Slides along its axis between `lower` and `upper` (metres).
    pub const PRISMATIC: u64 = 2;
}

/// One joint of the loaded robot: how it moves and its limits.
///
/// Combined with [`JointFrame::rpos`], this is the full joint state: joint `i` is
/// rotated (or slid) by `rpos[i]` about (along) `axis`, from its zero pose.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, FromBytes, IntoBytes, Immutable, KnownLayout)]
pub struct JointSpec {
    /// A [`joint_kind`] constant.
    pub kind: u64,
    /// Unit axis in the joint's (child link's) frame.
    pub axis: [f64; 3],
    /// Lowest position (radians or metres); `-inf` when unlimited.
    pub lower: f64,
    /// Highest position (radians or metres); `+inf` when unlimited.
    pub upper: f64,
    /// Speed limit (rad/s or m/s); 0 when unknown.
    pub velocity: f64,
    /// Effort limit (N·m or N); 0 when unknown.
    pub effort: f64,
    /// Id of the joint this one copies, or -1. A mimic joint's position is
    /// `multiplier * position[mimic] + offset`.
    pub mimic: i64,
    /// Mimic scale (1 when not a mimic joint).
    pub multiplier: f64,
    /// Mimic offset (0 when not a mimic joint).
    pub offset: f64,
}

/// The loaded robot's joints, written once per load.
///
/// Joint ids index both [`JointModel::joints`] and [`JointFrame::rpos`].
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, FromBytes, IntoBytes, Immutable, KnownLayout)]
pub struct JointModel {
    /// Load counter, starting at 1; 0 means no robot is loaded. Changes on every load,
    /// so readers can tell when to refresh anything derived from the model.
    pub version: u64,
    /// Number of valid entries in `joints`.
    pub count: u64,
    /// The joints, indexed by joint id; only the first `count` are meaningful.
    pub joints: [JointSpec; MAX_JOINTS],
}

impl Default for JointModel {
    fn default() -> Self {
        Self::new_zeroed()
    }
}

impl JointModel {
    /// The valid joints: `joints[..count]`.
    #[must_use]
    pub fn specs(&self) -> &[JointSpec] {
        let count = usize::try_from(self.count)
            .map_or(JointFrame::CAPACITY, |c| c.min(JointFrame::CAPACITY));
        &self.joints[..count]
    }
}

impl JointFrame {
    /// The valid joint angles: `rpos[..count]`.
    #[must_use]
    pub fn angles(&self) -> &[f64] {
        let count = usize::try_from(self.count).map_or(Self::CAPACITY, |c| c.min(Self::CAPACITY));
        &self.rpos[..count]
    }
}
