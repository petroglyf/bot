//! Time schemas: the global clock published by [`crate::timer`].

use zerocopy::{FromBytes, Immutable, IntoBytes, KnownLayout};

/// The global clock, ticked at 30 Hz by the timer thread.
///
/// Wall-clock time is read exactly once, when the timer starts. After that,
/// `elapsed_ns` advances by exactly one tick period per unpaused tick, so it is a
/// deterministic "robot time" that stands still while paused.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, FromBytes, IntoBytes, Immutable, KnownLayout)]
pub struct Clock {
    /// Wall-clock start time, in nanoseconds since the Unix epoch (read once).
    pub start_unix_ns: u64,
    /// Running time in nanoseconds, excluding pauses.
    pub elapsed_ns: u64,
    /// Number of unpaused ticks since the timer started.
    pub ticks: u64,
    /// 1 while paused, 0 while running (a `u64`, since `bool` is not allowed in schemas).
    pub paused: u64,
}

impl Clock {
    /// Running time in seconds, excluding pauses.
    #[must_use]
    pub fn elapsed_secs(&self) -> f64 {
        // Nanosecond precision is only lost past ~104 days of runtime (2^53 ns).
        #[allow(clippy::cast_precision_loss)]
        let ns = self.elapsed_ns as f64;
        ns / 1e9
    }

    /// Whether the timer is currently paused.
    #[must_use]
    pub fn is_paused(&self) -> bool {
        self.paused != 0
    }
}
