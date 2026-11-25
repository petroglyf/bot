//! Time schemas: the global clock published by [`crate::timer`].

use zerocopy::{FromBytes, Immutable, IntoBytes, KnownLayout};

/// The global clock, ticked at 30 Hz by the timer thread. All times are microseconds.
///
/// Wall-clock time is read exactly once, when the timer starts. After that,
/// `elapsed_us` advances by one tick period per unpaused tick, so it is a deterministic
/// "robot time" that stands still while paused.
///
/// A tick (1/30 s) is not a whole number of microseconds, so `elapsed_us` is computed
/// from `ticks` each time ([`Clock::elapsed_us_for`]) rather than accumulated, which
/// keeps it exact with no drift.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, FromBytes, IntoBytes, Immutable, KnownLayout)]
pub struct Clock {
    /// Wall-clock start time, in microseconds since the Unix epoch (read once).
    pub start_unix_us: u64,
    /// Running time in microseconds since the start, excluding pauses.
    pub elapsed_us: u64,
    /// Number of unpaused ticks since the timer started.
    pub ticks: u64,
    /// 1 while paused, 0 while running (a `u64`, since `bool` is not allowed in schemas).
    pub paused: u64,
}

impl Clock {
    /// `elapsed_us` after `ticks` unpaused ticks at `tick_hz`: `ticks * 1e6 / tick_hz`,
    /// rounded down. Exact for any run shorter than ~584,000 years.
    #[must_use]
    pub const fn elapsed_us_for(ticks: u64, tick_hz: u64) -> u64 {
        // u128 so the multiplication cannot overflow.
        let us = ticks as u128 * 1_000_000 / tick_hz as u128;
        #[allow(clippy::cast_possible_truncation)]
        let us = us as u64;
        us
    }

    /// Running time in seconds, excluding pauses.
    #[must_use]
    pub fn elapsed_secs(&self) -> f64 {
        // Microsecond precision is only lost past ~285 years of runtime (2^53 µs).
        #[allow(clippy::cast_precision_loss)]
        let us = self.elapsed_us as f64;
        us / 1e6
    }

    /// Whether the timer is currently paused.
    #[must_use]
    pub fn is_paused(&self) -> bool {
        self.paused != 0
    }
}
