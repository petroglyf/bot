//! The schema registry: every type that can live in the ledger.
//!
//! Schemas are grouped by domain, one file per group (`motion.rs`, `perception.rs`,
//! ...), and re-exported here so callers always write `bot::ledger::Target` no matter
//! which file defines it.
//!
//! # Registering a schema
//!
//! Add a `Copy` struct deriving zerocopy's `FromZeros` (see the existing files) to any
//! `.rs` file in this directory; for a new file, also add `mod <file>;` and
//! `pub use <file>::*;` below. Then give it an entry in [`super::registry`].
//!
//! Only fixed-size plain data compiles: no `Vec`, `String`, `Box` or references.
//! Fixed-size arrays are fine. Schema names must be unique across all files
//! (duplicates are a compile error here: ambiguous glob re-exports).
//!
//! Keep this file free of `pub struct`s; it only wires the groups together.

mod motion;
mod perception;
mod time;

pub use motion::*;
pub use perception::*;
pub use time::*;
