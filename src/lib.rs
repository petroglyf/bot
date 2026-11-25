//! Library half of `bot`: the ledger, shared with the binary and with C++.
//!
//! Built as both an `rlib` (for Rust) and a `staticlib` (`libbot.a`, for C++).

#![deny(clippy::all)]
#![deny(clippy::pedantic)]
#![allow(clippy::module_name_repetitions)]

pub mod ledger;
pub mod timer;
