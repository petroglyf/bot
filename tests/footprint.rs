//! The ledger registry: compile-time sizes and the static `LEDGER`.

use std::mem::size_of;

use bot::ledger::registry::ENTRIES;
use bot::ledger::{Clock, Entry, JointFrame, Ledger, BUDGET_BYTES, LEDGER, LEDGER_BYTES};

#[test]
fn the_size_table_matches_the_ledger_struct() {
    let names: Vec<_> = ENTRIES.iter().map(|e| e.name).collect();
    assert_eq!(
        names,
        ["clock", "pose", "model", "measured", "cloud", "look_at", "point_at"]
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
