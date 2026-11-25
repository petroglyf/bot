//! The global 30 Hz timer, published to the ledger as a [`Clock`] entry.
//!
//! The clock entry is a process-wide `static`, so any code can read it without having
//! a handle passed in:
//!
//! ```
//! let now = bot::timer::clock().pin(); // stable for as long as `now` lives
//! println!("t = {:.3}s, paused = {}", now.elapsed_secs(), now.is_paused());
//! ```
//!
//! [`start`] spawns the timer thread, which holds the entry's single writer for its whole
//! life, so nothing else can write the clock. The returned [`Timer`] pauses and resumes
//! it, and stops the thread when dropped.
//!
//! # Time model
//!
//! - Wall-clock time is read **once**, at start (`Clock::start_unix_ns`).
//! - Each unpaused tick adds exactly one period (1/30 s) to `elapsed_ns`. Ticks are
//!   scheduled against absolute deadlines, so the rate doesn't drift.
//! - While paused, the clock entry isn't written at all, apart from one write that
//!   sets `paused = 1`. Resuming continues from the same `elapsed_ns`.
//! - If the thread falls more than one tick behind (for example, the process was
//!   suspended), missed ticks are skipped rather than replayed in a burst, so `elapsed_ns`
//!   can lag wall-clock time.
//!
//! C++ reads the same entry through `ledger_timer_clock()` and `ledger::ReadGuard<Clock>`.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, LazyLock};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::ledger::{Clock, Entry, EntryHeader, Writer};

/// Tick rate of the global timer.
pub const TICK_HZ: u64 = 30;

/// Length of one tick: 1/30 s.
pub const TICK: Duration = Duration::from_nanos(1_000_000_000 / TICK_HZ);

/// The global clock entry. A `static` never moves, so its C++ handle is valid forever.
static CLOCK: LazyLock<Entry<Clock>> = LazyLock::new(|| Entry::new(Clock::default()));

/// The global clock entry. Pin it to read the current time from anywhere.
#[must_use]
pub fn clock() -> &'static Entry<Clock> {
    &CLOCK
}

/// The global clock as a C++ handle (`EntryHeader*`). Valid for the whole process.
#[no_mangle]
pub extern "C" fn ledger_timer_clock() -> *mut EntryHeader {
    clock().as_handle()
}

/// Control for the running timer thread. Dropping it stops and joins the thread.
pub struct Timer {
    control: Arc<Control>,
    thread: Option<JoinHandle<()>>,
}

struct Control {
    paused: AtomicBool,
    stop: AtomicBool,
}

/// Start the global timer: read the wall clock once, publish it, then tick at 30 Hz.
///
/// Returns `None` if the timer is already running (another thread holds the clock's
/// writer).
///
/// # Panics
///
/// Panics if the OS refuses to spawn the timer thread.
#[must_use]
pub fn start() -> Option<Timer> {
    let mut writer = clock().writer()?;

    // The only wall-clock read. Saturates rather than fails for absurd system times.
    let start_unix_ns = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| u64::try_from(d.as_nanos()).unwrap_or(u64::MAX));
    let state = Clock {
        start_unix_ns,
        ..Clock::default()
    };
    writer.write(state);

    let control = Arc::new(Control {
        paused: AtomicBool::new(false),
        stop: AtomicBool::new(false),
    });
    let thread_control = Arc::clone(&control);
    let thread = thread::Builder::new()
        .name("ledger-timer".into())
        .spawn(move || run(writer, state, &thread_control))
        .expect("spawn timer thread");

    Some(Timer {
        control,
        thread: Some(thread),
    })
}

impl Timer {
    /// Freeze the clock. `elapsed_ns` stops advancing until [`Timer::resume`].
    pub fn pause(&self) {
        self.control.paused.store(true, Ordering::Release);
    }

    /// Unfreeze the clock; it continues from where it was paused.
    pub fn resume(&self) {
        self.control.paused.store(false, Ordering::Release);
    }

    /// Whether [`Timer::pause`] is in effect. Can be up to one tick ahead of the
    /// `paused` field readers see in the clock entry.
    #[must_use]
    pub fn is_paused(&self) -> bool {
        self.control.paused.load(Ordering::Acquire)
    }
}

impl Drop for Timer {
    fn drop(&mut self) {
        self.control.stop.store(true, Ordering::Release);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

/// The timer thread: owns the clock's writer until it is told to stop.
fn run(mut writer: Writer<'static, Clock>, mut state: Clock, control: &Control) {
    let tick_ns = u64::try_from(TICK.as_nanos()).expect("tick fits u64");
    let mut next = Instant::now() + TICK;

    while !control.stop.load(Ordering::Acquire) {
        thread::sleep(next.saturating_duration_since(Instant::now()));
        next += TICK;
        let now = Instant::now();
        if now > next {
            next = now + TICK; // fell behind: skip missed ticks instead of bursting
        }

        let paused = control.paused.load(Ordering::Acquire);
        if paused {
            if !state.is_paused() {
                state.paused = 1;
                writer.write(state); // publish "paused" once, then stay quiet
            }
            continue;
        }

        state.paused = 0;
        state.ticks += 1;
        state.elapsed_ns += tick_ns;
        writer.write(state);
    }
}
