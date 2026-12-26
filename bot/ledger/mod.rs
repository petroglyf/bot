//! The ledger: double-buffered, fixed-layout shared memory for parallel functions.
//!
//! Each data element is an [`Entry`] holding one value of a [`Schema`] type in two
//! same-sized buffers. Functions pin an entry's **front** buffer for reading
//! ([`Entry::pin`]) for the length of their call, and each output entry has a single
//! writer ([`Entry::writer`]) that fills the **back** buffer. See [`entry`] for the
//! swap protocol.
//!
//! Schemas are registered in [`schema`] and are shared with C++ through the generated
//! `include/ledger.h` plus the RAII wrappers in `include/ledger.hpp`.
//!
//! The process-wide entries all live in one static, [`LEDGER`], declared in
//! [`registry`]. Its size is a compile-time constant ([`LEDGER_BYTES`]), checked against
//! a budget and printed by `cargo run --bin footprint`.
//!
//! ```
//! use bot::ledger::{Entry, Target};
//!
//! let entry = Entry::new(Target::default());
//! let mut writer = entry.writer().expect("first writer");
//! writer.write(Target { x: 1.0, y: 2.0, z: 3.0 });
//!
//! let view = entry.pin(); // stable for as long as `view` lives
//! assert_eq!(view.x, 1.0);
//! ```
//!
//! Variable-sized data cannot be a schema:
//!
//! ```compile_fail
//! use bot::ledger::Entry;
//!
//! #[derive(Clone, Copy)]
//! #[repr(C)]
//! struct NotFixed {
//!     name: &'static str, // a pointer, so it is not `FromBytes`
//! }
//!
//! let _ = Entry::new(NotFixed { name: "x" });
//! ```
//!
//! ```compile_fail
//! use zerocopy::{FromBytes, Immutable, IntoBytes};
//!
//! #[derive(FromBytes, IntoBytes, Immutable)]
//! #[repr(C)]
//! struct Growable {
//!     items: Vec<f64>, // heap data cannot derive `FromBytes`
//! }
//! ```

pub mod entry;
pub mod ffi;
pub mod registry;
pub mod schema;

pub use entry::{Entry, EntryHeader, ReadGuard, Schema, WriteGuard, Writer, WriterBusy};
pub use registry::{Ledger, BUDGET_BYTES, LEDGER, LEDGER_BYTES};
pub use schema::{joint_kind, Clock, JointFrame, JointModel, JointSpec, PointCloud, Target};
