//! Messages and names shared by `bot` and `meerkat`.
//!
//! Encoded like the rest of the wire protocol: msgpack with named fields
//! ([`crate::kits::visualization::protocol::encode`] / `decode`).

use serde::{Deserialize, Serialize};

/// Point-cloud stream port (`ZMQ` PUB on `meerkat`).
pub const CLOUD_PORT: u16 = 31339;

/// Topic frame that precedes every [`Cloud`] (multipart `[topic, payload]`).
pub const CLOUD_TOPIC: &[u8] = b"cloud";

/// Topic frame that precedes every [`Encoders`] message, on the same socket as clouds.
pub const ENCODERS_TOPIC: &[u8] = b"encoders";

/// Raw motor encoder counts, as the Feather read them.
///
/// `counts` is in joint-id order (the order of the `H` header the Feather was sent);
/// `None` means no reading for that joint. `bot` converts counts to angles with each
/// joint's encoder settings from the robot glb.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Encoders {
    /// The Feather's frame number.
    pub seq: u64,
    /// When `meerkat` read the line, µs since the Unix epoch.
    pub t_unix_us: i64,
    pub counts: Vec<Option<i64>>,
}

/// DNS-SD service `bot` advertises: port is the joint stream
/// ([`crate::kits::visualization::protocol::STREAM_PORT`]), and the TXT record's
/// [`TXT_RPC_PORT`] key holds the RPC port.
pub const BOT_SERVICE: &str = "_bot-joints._tcp.local.";

/// DNS-SD service `meerkat` advertises: port is [`CLOUD_PORT`].
pub const MEERKAT_SERVICE: &str = "_meerkat._tcp.local.";

/// TXT key carrying `bot`'s RPC port.
pub const TXT_RPC_PORT: &str = "rpc";

/// One point cloud.
///
/// `xyz_mm` is `count` points of little-endian `i16` `x, y, z` in millimetres (6 bytes
/// per point), in the sensor's frame: the Azure Kinect's native layout. It travels as a
/// msgpack `bin`, so there is no per-point overhead.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Cloud {
    /// Frame number, starting at 1.
    pub seq: u64,
    /// Capture time, in microseconds since the Unix epoch (sensor clock).
    pub t_unix_us: i64,
    /// Number of points.
    pub count: u32,
    /// Every `stride`-th pixel was kept in each direction.
    pub stride: u32,
    /// `6 * count` bytes: `i16` LE `x, y, z` per point.
    #[serde(with = "serde_bytes")]
    pub xyz_mm: Vec<u8>,
}

/// Bytes per point in [`Cloud::xyz_mm`].
pub const BYTES_PER_POINT: usize = 6;

/// Why a [`Cloud`] is malformed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum CloudError {
    /// `xyz_mm` isn't `6 * count` bytes.
    #[error("cloud claims {count} points but carries {bytes} bytes")]
    Length { count: u32, bytes: usize },
    /// More points than the ledger holds.
    #[error("cloud has {count} points; at most {capacity} fit the ledger")]
    TooLarge { count: u32, capacity: usize },
}

impl Cloud {
    /// Check the payload length and size against the ledger's capacity.
    ///
    /// # Errors
    ///
    /// A [`CloudError`] saying what is wrong.
    pub fn validate(&self) -> Result<(), CloudError> {
        let count = self.count as usize;
        if count > crate::ledger::PointCloud::CAPACITY {
            return Err(CloudError::TooLarge {
                count: self.count,
                capacity: crate::ledger::PointCloud::CAPACITY,
            });
        }
        if self.xyz_mm.len() != count * BYTES_PER_POINT {
            return Err(CloudError::Length {
                count: self.count,
                bytes: self.xyz_mm.len(),
            });
        }
        Ok(())
    }
}

/// Parse `HOST` or `HOST:PORT` into a `ZeroMQ` TCP endpoint, using `default_port`.
#[must_use]
pub fn endpoint(host: &str, default_port: u16) -> String {
    // A bare IPv6 address has several colons; only treat a single colon as a port.
    match host.rsplit_once(':') {
        Some((h, p)) if !h.contains(':') && p.parse::<u16>().is_ok() => format!("tcp://{h}:{p}"),
        _ => format!("tcp://{host}:{default_port}"),
    }
}
