//! Remote kit: `bot` ⇄ `meerkat` (the robot-side process on the Jetson).
//!
//! - [`discovery`]: both sides find each other with mDNS / DNS-SD (zeroconf).
//! - [`protocol`]: service names, ports, and the point-cloud message.
//! - [`cloud`]: `bot` subscribes to `meerkat`'s point clouds and writes them to the
//!   ledger (`LEDGER.cloud`).
//!
//! Joints go the other way on the existing 30 Hz stream
//! ([`crate::kits::visualization::server`]), which `meerkat` subscribes to like any
//! other client.

pub mod cloud;
pub mod discovery;
pub mod protocol;
