//! Visualization kit: the wire protocol and the `ZeroMQ` server that the Viser viewer
//! (`bot/viz/`) connects to.
//!
//! - Port **31337**: request/reply RPC ([`protocol::Request`] → [`protocol::Reply`]).
//! - Port **31338**: the joint stream, one [`protocol::Pose`] per frame on topic
//!   [`protocol::POSE_TOPIC`].
//!
//! Everything on the wire is msgpack, produced by serde (`rmp-serde`).

pub mod protocol;
pub mod server;
