//! Behaviour of the global 30 Hz ledger timer.
//!
//! The clock is a process-wide static, so everything runs in one test to keep the
//! sequence deterministic.

use std::thread::sleep;
use std::time::Duration;

use bot::timer::{self, TICK};

#[test]
fn timer_ticks_pauses_and_resumes() {
    let timer = timer::start().expect("first start");
    assert!(timer::start().is_none(), "only one timer may own the clock");

    let start_unix_ns = timer::clock().pin().start_unix_ns;
    assert!(start_unix_ns > 0, "wall-clock time is read at start");

    // Runs at roughly 30 Hz: ~9 ticks in 300 ms.
    sleep(Duration::from_millis(300));
    let running = *timer::clock().pin();
    assert!(
        (5..=12).contains(&running.ticks),
        "ticks = {}",
        running.ticks
    );
    assert_eq!(running.elapsed_ns, running.ticks * TICK.as_nanos() as u64);
    assert!(!running.is_paused());

    // Paused: the clock stops advancing and says so.
    timer.pause();
    sleep(TICK * 2); // let the thread publish the paused flag
    let paused = *timer::clock().pin();
    assert!(paused.is_paused());
    sleep(Duration::from_millis(200));
    let still_paused = *timer::clock().pin();
    assert_eq!(still_paused, paused, "nothing changes while paused");

    // Resumed: it continues from where it stopped, not from wall-clock time.
    timer.resume();
    sleep(Duration::from_millis(200));
    let resumed = *timer::clock().pin();
    assert!(!resumed.is_paused());
    assert!(resumed.ticks > paused.ticks);
    assert!(
        resumed.ticks < paused.ticks + 12,
        "the pause must not be counted"
    );
    assert_eq!(
        resumed.start_unix_ns, start_unix_ns,
        "start time is read only once"
    );

    // Dropping the timer releases the writer, so it can be started again.
    drop(timer);
    let restarted = timer::start().expect("restart after drop");
    drop(restarted);
}
