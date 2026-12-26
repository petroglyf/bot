//! Footprint kit: reports how much memory the ledger occupies.
//!
//! Every number comes from a `size_of` evaluated at compile time (see
//! [`crate::ledger::registry`]), so the report is exact and needs nothing to be running.
//! The `footprint` binary prints it:
//!
//! ```text
//! cargo run --bin footprint
//! ```

use std::fmt::Write;

use crate::ledger::registry::{EntrySize, BUDGET_BYTES, ENTRIES, LEDGER_BYTES};

/// The ledger's memory footprint as a printable table.
#[must_use]
pub fn report() -> String {
    render(ENTRIES, LEDGER_BYTES, BUDGET_BYTES)
}

fn render(entries: &[EntrySize], total: usize, budget: u64) -> String {
    let name_w = entries
        .iter()
        .map(|e| e.name.len())
        .chain([5])
        .max()
        .unwrap_or(5);
    let schema_w = entries
        .iter()
        .map(|e| e.schema.len())
        .chain([6])
        .max()
        .unwrap_or(6);
    let summed: usize = entries.iter().map(|e| e.entry_bytes).sum();

    let mut out = String::new();
    // Writing to a `String` cannot fail.
    let _ = writeln!(out, "Ledger footprint (compile-time sizes)\n");
    let _ = writeln!(
        out,
        "{:<name_w$}  {:<schema_w$}  {:>12}  {:>10}  {:>12}",
        "entry", "schema", "value", "header", "entry (2x)"
    );
    for e in entries {
        let _ = writeln!(
            out,
            "{:<name_w$}  {:<schema_w$}  {:>12}  {:>10}  {:>12}",
            e.name,
            e.schema,
            bytes(e.schema_bytes as u64),
            bytes(e.overhead_bytes() as u64),
            bytes(e.entry_bytes as u64),
        );
    }
    let _ = writeln!(out);
    let _ = writeln!(out, "entries   {}", bytes(summed as u64));
    let _ = writeln!(
        out,
        "padding   {}",
        bytes(total.saturating_sub(summed) as u64)
    );
    let _ = writeln!(out, "total     {}  ({total} bytes)", bytes(total as u64));
    let _ = writeln!(
        out,
        "budget    {}  ({} used)",
        bytes(budget),
        percent(total as u64, budget)
    );
    out
}

/// `704 B`, `1.5 KiB`, `16.0 GiB`.
fn bytes(n: u64) -> String {
    const UNITS: [&str; 5] = ["B", "KiB", "MiB", "GiB", "TiB"];
    if n < 1024 {
        return format!("{n} B");
    }
    // Display only: precision loss past 2^53 bytes doesn't matter here.
    #[allow(clippy::cast_precision_loss)]
    let mut value = n as f64;
    let mut unit = 0;
    while value >= 1024.0 && unit < UNITS.len() - 1 {
        value /= 1024.0;
        unit += 1;
    }
    format!("{value:.1} {}", UNITS[unit])
}

/// `part / whole` as a percentage, with enough digits to show tiny fractions.
fn percent(part: u64, whole: u64) -> String {
    if whole == 0 {
        return "n/a".into();
    }
    #[allow(clippy::cast_precision_loss)] // display only
    let pct = part as f64 / whole as f64 * 100.0;
    if pct >= 0.01 {
        format!("{pct:.2}%")
    } else {
        format!("{pct:.2e}%")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn byte_units() {
        assert_eq!(bytes(704), "704 B");
        assert_eq!(bytes(1536), "1.5 KiB");
        assert_eq!(bytes(16 << 30), "16.0 GiB");
    }

    #[test]
    fn tiny_fractions_stay_visible() {
        assert_eq!(percent(1, 2), "50.00%");
        assert_eq!(percent(704, 16 << 30), "4.10e-6%");
    }
}
