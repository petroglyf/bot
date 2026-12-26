//! Perception schemas: points and targets in the world.

// cbindgen copies array lengths into C++ verbatim, so they stay plain literals.
#![allow(clippy::unreadable_literal)]

use zerocopy::{FromBytes, FromZeros, Immutable, IntoBytes, KnownLayout};

/// A 3-D target point, such as a look-at or point-at location.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, FromBytes, IntoBytes, Immutable, KnownLayout)]
pub struct Target {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

/// The latest point cloud from the remote sensor (`meerkat`), in the sensor's frame.
///
/// Points are `i16` millimetres, `[x0, y0, z0, x1, y1, z1, ...]`: the Azure Kinect's
/// native point-cloud format, so a frame is copied in without conversion.
///
/// About 6 MB: **never copy it out of the ledger** (`*entry.pin()` would put it on the
/// stack). Read it through the pin guard, and write it in place with `Writer::begin`.
#[repr(C)]
#[derive(Clone, Copy, PartialEq, FromBytes, IntoBytes, Immutable, KnownLayout)]
pub struct PointCloud {
    /// Frame number from the sensor, starting at 1; 0 means no cloud has arrived.
    pub seq: u64,
    /// When the sensor captured it, in microseconds since the Unix epoch (sensor clock).
    pub t_unix_us: i64,
    /// Number of valid points in `xyz_mm`.
    pub count: u64,
    /// The sensor kept every `stride`-th pixel in each direction.
    pub stride: u64,
    /// `x, y, z` per point, in millimetres; only the first `3 * count` are meaningful.
    /// (A literal length, `3 * PointCloud::CAPACITY`, because cbindgen can't evaluate
    /// constants.)
    pub xyz_mm: [i16; 3145728],
}

impl PointCloud {
    /// Most points a cloud holds: the Azure Kinect's largest depth mode, 1024 × 1024.
    pub const CAPACITY: usize = 1024 * 1024;

    /// The valid coordinates: `xyz_mm[..3 * count]`.
    #[must_use]
    pub fn coords(&self) -> &[i16] {
        let count = usize::try_from(self.count).map_or(Self::CAPACITY, |c| c.min(Self::CAPACITY));
        &self.xyz_mm[..3 * count]
    }
}

const _: () = assert!(size_of::<[i16; 3145728]>() == 3 * PointCloud::CAPACITY * size_of::<i16>());

impl Default for PointCloud {
    fn default() -> Self {
        Self::new_zeroed()
    }
}

// Only the header: the points would print millions of numbers.
impl std::fmt::Debug for PointCloud {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PointCloud")
            .field("seq", &self.seq)
            .field("t_unix_us", &self.t_unix_us)
            .field("count", &self.count)
            .field("stride", &self.stride)
            .finish_non_exhaustive()
    }
}
