//! The ledger registry: compile-time sizes, the static `LEDGER`, and C++ handles into it.

use std::mem::size_of;

use bot::ledger::ffi::{ledger_entry_pin, ledger_entry_unpin};
use bot::ledger::registry::ENTRIES;
use bot::ledger::{
    Clock, Entry, EntryHeader, JointFrame, Ledger, BUDGET_BYTES, LEDGER, LEDGER_BYTES,
};

#[test]
fn the_size_table_matches_the_ledger_struct() {
    let names: Vec<_> = ENTRIES.iter().map(|e| e.name).collect();
    assert_eq!(
        names,
        ["clock", "pose", "model", "cloud", "look_at", "point_at"]
    );

    assert_eq!(ENTRIES[0].schema_bytes, size_of::<Clock>());
    assert_eq!(ENTRIES[0].entry_bytes, size_of::<Entry<Clock>>());
    assert_eq!(ENTRIES[1].schema_bytes, size_of::<JointFrame>());

    let summed: usize = ENTRIES.iter().map(|e| e.entry_bytes).sum();
    assert_eq!(LEDGER_BYTES, size_of::<Ledger>());
    assert!(LEDGER_BYTES >= summed, "the total includes any padding");
    assert!(LEDGER_BYTES as u64 <= BUDGET_BYTES);
}

#[test]
fn accessors_point_into_the_static_ledger() {
    assert!(std::ptr::eq(bot::timer::clock(), &LEDGER.clock));
    assert!(std::ptr::eq(bot::anim::pose(), &LEDGER.pose));
}

#[test]
fn cpp_handles_find_the_slots_of_a_zeroed_static() {
    // The static starts with the slot geometry zeroed; the handle accessor must set it,
    // or C++ would read the header itself as the clock.
    let handle = bot::timer::ledger_timer_clock();
    let start = std::ptr::from_ref(&LEDGER.clock).cast::<u8>();
    let end = start.wrapping_add(size_of::<Entry<Clock>>());

    // SAFETY: the handle is the live static clock entry; the pin is released below.
    let slot = unsafe { ledger_entry_pin(handle) }.cast::<u8>();
    let rust_view = *LEDGER.clock.pin();
    // SAFETY: the pinned slot holds a `Clock` and stays stable until unpinned.
    let cpp_view = unsafe { *slot.cast::<Clock>() };
    unsafe { ledger_entry_unpin(handle) };

    assert!(
        slot >= start.wrapping_add(size_of::<EntryHeader>()),
        "past the header"
    );
    assert!(
        slot.wrapping_add(size_of::<Clock>()) <= end,
        "inside the entry"
    );
    assert_eq!(cpp_view, rust_view, "C++ and Rust see the same value");
}

#[test]
fn the_report_lists_every_entry_and_the_total() {
    let report = bot::kits::footprint::report();
    for entry in ENTRIES {
        assert!(report.contains(entry.name), "{report}");
    }
    assert!(
        report.contains(&format!("({LEDGER_BYTES} bytes)")),
        "{report}"
    );
    assert!(report.contains("16.0 GiB"), "{report}");
}
