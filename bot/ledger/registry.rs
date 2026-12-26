//! The ledger registry: every global entry, declared in one place.
//!
//! Every schema is fixed-size plain data, so the whole ledger is one `#[repr(C)]`
//! struct, [`Ledger`], whose size is known at compile time: [`LEDGER_BYTES`]. A `const`
//! assert fails the build if it ever exceeds [`BUDGET_BYTES`], and the `footprint`
//! binary prints the breakdown:
//!
//! ```text
//! cargo run --bin footprint
//! ```
//!
//! [`LEDGER`] is a plain `static` of all-zero bytes. That means:
//!
//! - no lazy initialization: it is ready before `main` runs;
//! - it never moves, so `&'static` references to its entries are always valid;
//! - it goes in the executable's zero-fill section (`.bss` / `__bss`), so even a
//!   multi-gigabyte ledger adds nothing to the file on disk. The OS reserves the
//!   address space at load time and backs pages with RAM as they are first written.
//!
//! The numbers cover the ledger only, not the heap or stacks of the rest of the process.
//!
//! # Adding an entry
//!
//! Add a line to the `ledger!` block below. Then give it an accessor next to the code
//! that owns its writer, as [`crate::timer::clock`] and [`crate::anim::pose`] do.

use std::mem::size_of;

use super::entry::Entry;
use super::schema::{Clock, JointFrame, JointModel, MeasuredFrame, PointCloud, Target};

/// Most memory the ledger may use: 16 GiB. Going over it is a compile error.
pub const BUDGET_BYTES: u64 = 16 << 30;

/// The compile-time size of one registered entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EntrySize {
    /// Field name in [`Ledger`].
    pub name: &'static str,
    /// Schema type, as written in the registry.
    pub schema: &'static str,
    /// Size of one value (`size_of::<Schema>()`).
    pub schema_bytes: usize,
    /// Size of the whole entry: header plus front and back buffers, with padding.
    pub entry_bytes: usize,
}

impl EntrySize {
    /// Bytes spent on the entry's header (and alignment padding) rather than its data.
    #[must_use]
    pub const fn overhead_bytes(&self) -> usize {
        self.entry_bytes - 2 * self.schema_bytes
    }
}

/// Declares [`Ledger`], [`LEDGER`] and [`ENTRIES`] from one list of `name: Schema`.
macro_rules! ledger {
    ($( $(#[$meta:meta])* $name:ident : $schema:ty ),* $(,)?) => {
        /// Every global ledger entry, laid out as one block of memory.
        #[repr(C)]
        pub struct Ledger {
            $( $(#[$meta])* pub $name: Entry<$schema>, )*
        }

        /// The process-wide ledger.
        pub static LEDGER: Ledger = Ledger {
            $( $name: Entry::zeroed(), )*
        };

        /// The size of every registered entry, in declaration order.
        pub const ENTRIES: &[EntrySize] = &[
            $(
                EntrySize {
                    name: stringify!($name),
                    schema: stringify!($schema),
                    schema_bytes: size_of::<$schema>(),
                    entry_bytes: size_of::<Entry<$schema>>(),
                },
            )*
        ];
    };
}

ledger! {
    /// The global 30 Hz clock, written by [`crate::timer`].
    clock: Clock,
    /// The latest animation pose, written by [`crate::anim`].
    pose: JointFrame,
    /// The loaded robot's joints (kind, axis, limits), written by [`crate::data_pool`]
    /// on every load.
    model: JointModel,
    /// Measured joint positions from the motor encoders (via `meerkat`), written by
    /// [`crate::kits::remote::uplink`].
    measured: MeasuredFrame,
    /// The latest point cloud from `meerkat`, written by [`crate::kits::remote::uplink`].
    cloud: PointCloud,
    /// Reserved: where the robot should look. Nothing writes it yet (the `LookAt` RPC
    /// still stores into `state::SharedState`).
    look_at: Target,
    /// Reserved: where the robot should point. Nothing writes it yet.
    point_at: Target,
}

/// Exact size of the ledger in bytes, padding between entries included.
pub const LEDGER_BYTES: usize = size_of::<Ledger>();

const _: () = assert!(
    LEDGER_BYTES as u64 <= BUDGET_BYTES,
    "the ledger is over its memory budget (BUDGET_BYTES in bot/ledger/registry.rs)"
);
