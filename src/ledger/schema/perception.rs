//! Perception schemas: points and targets in the world.

use zerocopy::{FromBytes, Immutable, IntoBytes, KnownLayout};

/// A 3-D target point, such as a look-at or point-at location.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, FromBytes, IntoBytes, Immutable, KnownLayout)]
pub struct Target {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}
