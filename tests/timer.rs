//! Behaviour of the global 30 Hz ledger timer.
//!
//! The clock is a process-wide static, so everything runs in one test to keep the
//! sequence deterministic.

use std::thread::sleep;
use std::time::Duration;

use bot::ledger::Clock;
use bot::timer::{self, TICK, TICK_HZ};

#[test]
fn timer_ticks_pauses_and_resumes() {
    let timer = timer::start().expect("first start");
    assert!(
        matches!(timer::start(), Err(timer::TimerError::AlreadyRunning(_))),
        "only one timer may own the clock"
    );

    let start_unix_us = timer::clock().pin().start_unix_us;
    assert!(start_unix_us > 0, "wall-clock time is read at start");

    // Runs at roughly 30 Hz: ~9 ticks in 300 ms.
    sleep(Duration::from_millis(300));
    let running = *timer::clock().pin();
    assert!(
        (5..=12).contains(&running.ticks),
        "ticks = {}",
        running.ticks
    );
    assert_eq!(running.elapsed_us, running.ticks * 1_000_000 / TICK_HZ);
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
        resumed.start_unix_us, start_unix_us,
        "start time is read only once"
    );

    // Microseconds stay exact: 30 ticks is exactly one second, with no drift from the
    // non-integer 33,333.3 µs period.
    assert_eq!(Clock::elapsed_us_for(30, TICK_HZ), 1_000_000);
    assert_eq!(Clock::elapsed_us_for(30 * 3600, TICK_HZ), 3_600_000_000);

    // Dropping the timer releases the writer, so it can be started again.
    drop(timer);
    let restarted = timer::start().expect("restart after drop");
    drop(restarted);
}
