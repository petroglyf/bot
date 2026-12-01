//! Motion schemas: joint state and anything else that drives the body.

use zerocopy::{FromBytes, Immutable, IntoBytes, KnownLayout};

/// One frame of joint positions, in radians.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, FromBytes, IntoBytes, Immutable, KnownLayout)]
pub struct JointFrame {
    /// Joint positions; only the first `count` are meaningful.
    pub rpos: [f64; 32],
    /// Number of valid entries in `rpos`.
    pub count: u64,
}
