//! `bot`: the robot animation server, the ledger, and the kits built on them.
//!
//! Everything lives in the library so the `bot` binary, the integration tests and C++
//! (through `libbot.a`) share one build. The Python viewer in `bot/viz/` talks to the
//! server over the wire protocol in [`kits::visualization::protocol`].
//!
//! - [`ledger`]: double-buffered, fixed-layout shared memory (Rust and C++).
//! - [`timer`]: the global 30 Hz clock, published to the ledger.
//! - [`loader`] and [`kinematics`]: read a glTF robot and its joint model.
//! - [`motion`]: motor control: idle pose, speed and joint limits, then the ledger pose.
//! - [`anim`]: the low-level driver (looping animation); [`behavior`]: the high-level
//!   one (actions, events, resources), which takes over the motors at startup.
//! - [`data_pool`], [`state`]: runtime state for the server.
//! - [`kits`]: feature kits, such as the visualization server.

#![deny(clippy::all)]
#![deny(clippy::pedantic)]
#![allow(clippy::module_name_repetitions)]

pub mod anim;
pub mod behavior;
pub mod data_pool;
pub mod kinematics;
pub mod kits;
pub mod ledger;
pub mod loader;
pub mod motion;
pub mod state;
pub mod timer;
pub mod types;

/// An error and all of its causes, joined with `": "`, e.g.
/// `"could not load x.glb: could not import the glTF file: No such file or directory"`.
#[must_use]
pub fn error_chain(error: &dyn std::error::Error) -> String {
    let mut text = error.to_string();
    let mut source = error.source();
    while let Some(cause) = source {
        text.push_str(": ");
        text.push_str(&cause.to_string());
        source = cause.source();
    }
    text
}
