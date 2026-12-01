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
//! - All times are **microseconds** (`u64`).
//! - Wall-clock time is read **once**, at start (`Clock::start_unix_us`).
//! - Each unpaused tick advances `elapsed_us` by one period (1/30 s). It is computed
//!   from the tick count, so the non-integer 33,333.3 µs period never accumulates
//!   rounding error. Ticks are scheduled against absolute deadlines, so the rate doesn't
//!   drift either.
//! - While paused, the clock entry isn't written at all, apart from one write that
//!   sets `paused = 1`. Resuming continues from the same `elapsed_us`.
//! - If the thread falls more than one tick behind (for example, the process was
//!   suspended), missed ticks are skipped rather than replayed in a burst, so `elapsed_us`
//!   can lag wall-clock time.
//!
//! C++ reads the same entry through `ledger_timer_clock()` and `ledger::ReadGuard<Clock>`.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, LazyLock};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::ledger::{Clock, Entry, EntryHeader, Writer, WriterBusy};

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

/// Why [`start`] failed.
#[derive(Debug, thiserror::Error)]
pub enum TimerError {
    /// Another [`Timer`] already owns the clock's writer.
    #[error("the global timer is already running")]
    AlreadyRunning(#[from] WriterBusy),
    /// The OS refused to spawn the timer thread.
    #[error("could not spawn the timer thread")]
    Spawn(#[source] std::io::Error),
}

/// Start the global timer: read the wall clock once, publish it, then tick at 30 Hz.
///
/// # Errors
///
/// [`TimerError::AlreadyRunning`] if a timer is already running, or
/// [`TimerError::Spawn`] if its thread can't be started.
pub fn start() -> Result<Timer, TimerError> {
    let mut writer = clock().writer()?;

    // The only wall-clock read. Saturates rather than fails for absurd system times.
    let start_unix_us = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| u64::try_from(d.as_micros()).unwrap_or(u64::MAX));
    let state = Clock {
        start_unix_us,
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
        .map_err(TimerError::Spawn)?;

    Ok(Timer {
        control,
        thread: Some(thread),
    })
}

impl Timer {
    /// A cloneable handle that can pause and resume this timer from other threads (for
    /// example the RPC server). It does not keep the timer thread alive.
    #[must_use]
    pub fn control(&self) -> TimerControl {
        TimerControl(Arc::clone(&self.control))
    }

    /// Freeze the clock. `elapsed_us` stops advancing until [`Timer::resume`].
    pub fn pause(&self) {
        self.control().pause();
    }

    /// Unfreeze the clock; it continues from where it was paused.
    pub fn resume(&self) {
        self.control().resume();
    }

    /// Whether [`Timer::pause`] is in effect. Can be up to one tick ahead of the
    /// `paused` field readers see in the clock entry.
    #[must_use]
    pub fn is_paused(&self) -> bool {
        self.control().is_paused()
    }
}

/// Pause and resume the global timer from any thread. Get one from [`Timer::control`].
#[derive(Clone)]
pub struct TimerControl(Arc<Control>);

impl TimerControl {
    /// Freeze the clock (and with it the animation).
    pub fn pause(&self) {
        self.0.paused.store(true, Ordering::Release);
    }

    /// Unfreeze the clock; it continues from where it was paused.
    pub fn resume(&self) {
        self.0.paused.store(false, Ordering::Release);
    }

    /// Whether a pause is in effect.
    #[must_use]
    pub fn is_paused(&self) -> bool {
        self.0.paused.load(Ordering::Acquire)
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
        state.elapsed_us = Clock::elapsed_us_for(state.ticks, TICK_HZ);
        writer.write(state);
    }
}
