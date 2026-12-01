//! `footprint`: print the ledger's memory footprint.
//!
//! ```text
//! cargo run --bin footprint
//! ```
//!
//! Every size is a compile-time constant from `bot::ledger::registry`; the build
//! itself fails if the ledger exceeds its budget, so this only reports.

#![deny(clippy::all)]
#![deny(clippy::pedantic)]

fn main() {
    print!("{}", bot::kits::footprint::report());
}
