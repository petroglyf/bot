//! Motion schemas: joint state and anything else that drives the body.

use zerocopy::{FromBytes, Immutable, IntoBytes, KnownLayout};

/// One animation pose: signed joint angles in radians, stamped with the clock tick that
/// produced it.
///
/// Published by [`crate::anim`] once per clock tick. While the clock is paused no new
/// poses are written, so `seq` and `t_us` stand still.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, FromBytes, IntoBytes, Immutable, KnownLayout)]
pub struct JointFrame {
    /// Clock time this pose was computed for (`Clock::elapsed_us`), in microseconds.
    pub t_us: u64,
    /// Pose number, starting at 1; 0 means no pose has been published yet.
    pub seq: u64,
    /// Number of valid entries in `rpos`.
    pub count: u64,
    /// Signed joint angles in radians, indexed by joint id; only the first `count` are
    /// meaningful. (A literal length, because cbindgen can't evaluate
    /// `JointFrame::CAPACITY` for the C++ header.)
    pub rpos: [f64; 32],
}

impl JointFrame {
    /// Most joints a frame can hold (a full NAO has 25 motors).
    pub const CAPACITY: usize = 32;
}

// The array length above must equal CAPACITY.
const _: () = assert!(size_of::<[f64; 32]>() == JointFrame::CAPACITY * size_of::<f64>());

impl JointFrame {
    /// The valid joint angles: `rpos[..count]`.
    #[must_use]
    pub fn angles(&self) -> &[f64] {
        let count = usize::try_from(self.count).map_or(Self::CAPACITY, |c| c.min(Self::CAPACITY));
        &self.rpos[..count]
    }
}
