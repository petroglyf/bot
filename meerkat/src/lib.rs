//! `meerkat`: the robot-side companion to `bot`, meant for a Jetson on the robot.
//!
//! - [`joints`]: follows `bot`'s 30 Hz joint stream (found over mDNS) and forwards each
//!   frame to [`serial`], which writes it to the Feather (see `FEATHER_PROTOCOL.md`).
//! - [`cloud`]: captures point clouds (synthetic, or an Azure Kinect with the `kinect`
//!   feature) and publishes them to `bot`, advertised over mDNS.
//! - [`install`]: runs meerkat as a systemd user service, and removes it again.

#![deny(clippy::all)]
#![deny(clippy::pedantic)]
#![allow(clippy::module_name_repetitions)]

pub mod cloud;
pub mod install;
pub mod joints;
pub mod serial;
