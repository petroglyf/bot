//! Remote kit: `bot` ⇄ `meerkat` (the robot-side process on the Jetson).
//!
//! - [`discovery`]: both sides find each other with mDNS / DNS-SD (zeroconf).
//! - [`protocol`]: service names, ports, and the point-cloud message.
//! - [`uplink`]: `bot` subscribes to what `meerkat` sends back, point clouds and motor
//!   encoder counts, and writes them to the ledger (`LEDGER.cloud`, `LEDGER.measured`).
//!
//! Joints go the other way on the existing 30 Hz stream
//! ([`crate::kits::visualization::server`]), which `meerkat` subscribes to like any
//! other client.

pub mod discovery;
pub mod protocol;
pub mod uplink;
