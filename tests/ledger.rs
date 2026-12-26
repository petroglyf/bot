//! Behavioural tests for the ledger's double-buffer protocol.

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::thread;
use std::time::{Duration, Instant};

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
