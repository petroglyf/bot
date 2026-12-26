//! Behavioural tests for the ledger's double-buffer protocol and its C ABI.

use std::ffi::CString;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use bot::ledger::ffi::{
    ledger_entry_claim_writer, ledger_entry_free, ledger_entry_new, ledger_entry_pin,
    ledger_entry_release_writer, ledger_entry_unpin, ledger_entry_write_begin,
    ledger_entry_write_commit, ledger_schema_size,
};
use bot::ledger::{Entry, Target, WriterBusy};

fn target(n: f64) -> Target {
    Target { x: n, y: n, z: n }
}

/// One writer commits as fast as it can while readers pin, "work", and re-check.
/// A pinned value must be internally consistent and must never change under a reader.
#[test]
fn pinned_reads_are_stable_under_concurrent_writes() {
    let entry = Entry::new(target(0.0));
    let done = AtomicBool::new(false);
    let reads = AtomicU64::new(0);

    thread::scope(|s| {
        s.spawn(|| {
            let mut writer = entry.writer().expect("single writer");
            let mut n = 0.0;
            let start = Instant::now();
            while start.elapsed() < Duration::from_secs(1) {
                n += 1.0;
                writer.write(target(n));
            }
            done.store(true, Ordering::Release);
        });

        for _ in 0..4 {
            s.spawn(|| {
                let mut last_seen = 0.0;
                while !done.load(Ordering::Acquire) {
                    let view = entry.pin();
                    let snapshot = *view;
                    assert!(
                        snapshot.x == snapshot.y && snapshot.y == snapshot.z,
                        "torn read"
                    );
                    assert!(snapshot.x >= last_seen, "front went backwards");
                    thread::sleep(Duration::from_micros(50)); // simulated function body
                    assert_eq!(*view, snapshot, "value changed while pinned");
                    last_seen = snapshot.x;
                    reads.fetch_add(1, Ordering::Relaxed);
                }
            });
        }
    });

    assert!(reads.load(Ordering::Relaxed) > 0);
    // With no readers left, the final commit has been published.
    assert!(entry.pin().x > 0.0);
}

/// Commits made while the front is pinned merge: the newest one is published.
#[test]
fn latest_commit_wins_while_front_is_pinned() {
    let entry = Entry::new(target(0.0));
    let mut writer = entry.writer().unwrap();

    let view = entry.pin();
    writer.write(target(1.0));
    writer.write(target(2.0));
    writer.write(target(3.0));
    assert_eq!(view.x, 0.0, "front must not change while pinned");
    drop(view);

    assert_eq!(entry.pin().x, 3.0);
    assert!(entry.deferred_commits() >= 1);
}

/// The swap waits for the *last* reader of the front, not just any reader.
#[test]
fn swap_happens_on_last_unpin() {
    let entry = Entry::new(target(0.0));
    let mut writer = entry.writer().unwrap();

    let first = entry.pin();
    let second = entry.pin();
    writer.write(target(7.0));

    drop(first);
    {
        let peek = entry.pin(); // the front is still pinned by `second`
        assert_eq!(peek.x, 0.0);
    }
    drop(second);

    assert_eq!(entry.pin().x, 7.0);
}

/// With nobody reading, a commit is published immediately.
#[test]
fn commit_without_readers_publishes_immediately() {
    let entry = Entry::new(target(0.0));
    let mut writer = entry.writer().unwrap();
    {
        let mut back = writer.begin();
        back.y = 5.0; // in-place field write
    }
    assert_eq!(entry.pin().y, 5.0);
    assert_eq!(entry.deferred_commits(), 0);
}

#[test]
fn only_one_writer_at_a_time() {
    let entry = Entry::new(target(0.0));
    let first = entry.writer();
    assert!(first.is_ok());
    assert_eq!(entry.writer().err(), Some(WriterBusy));
    drop(first);
    assert!(entry.writer().is_ok());
}

/// Drive a Rust-owned entry purely through the C ABI, as C++ would.
#[test]
fn ffi_round_trip_on_rust_owned_entry() {
    let entry = Box::new(Entry::new(target(0.0)));
    let handle = entry.as_handle();

    unsafe {
        assert!(ledger_entry_claim_writer(handle));
        assert!(!ledger_entry_claim_writer(handle));

        let back = ledger_entry_write_begin(handle).cast::<Target>();
        (*back).x = 9.0;
        ledger_entry_write_commit(handle);

        let front = ledger_entry_pin(handle).cast::<Target>();
        assert_eq!((*front).x, 9.0);
        ledger_entry_unpin(handle);

        ledger_entry_release_writer(handle);
        ledger_entry_free(handle); // no-op: Rust owns this entry
    }

    // The Rust API sees what the C ABI wrote.
    assert_eq!(entry.pin().x, 9.0);
}

/// Entries allocated through the C ABI start zeroed and can be freed.
#[test]
fn ffi_allocated_entry() {
    let handle = ledger_entry_new(size_of::<Target>(), align_of::<Target>());
    assert!(!handle.is_null());
    unsafe {
        let front = ledger_entry_pin(handle).cast::<Target>();
        assert_eq!(*front, Target::default());
        ledger_entry_unpin(handle);
        ledger_entry_free(handle);
    }
    assert!(ledger_entry_new(0, 8).is_null());
    assert!(ledger_entry_new(8, 3).is_null());
}

#[test]
fn schema_sizes_are_registered() {
    let size_of_named = |name: &str| {
        let name = CString::new(name).unwrap();
        unsafe { ledger_schema_size(name.as_ptr()) }
    };
    assert_eq!(size_of_named("Target"), size_of::<Target>());
    assert_eq!(size_of_named("JointFrame"), (3 + 64) * 8);
    // kind + axis[3] + lower, upper, velocity, effort + mimic + multiplier, offset
    assert_eq!(size_of_named("JointSpec"), 11 * 8);
    assert_eq!(size_of_named("JointModel"), 2 * 8 + 64 * 11 * 8);
    assert_eq!(size_of_named("NotASchema"), 0);
}
