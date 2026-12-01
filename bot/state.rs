//! Short-term memory: stores named 3-D targets (look-at, point-at) shared
//! between the main loop and the ZMQ server threads.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};

/// Thread-safe map from target name (e.g. `"LookAt"`) to a 3-D point.
///
/// Every method panics if a thread panicked while holding the lock.
#[derive(Debug, Clone, Default)]
pub struct SharedState {
    inner: Arc<Mutex<HashMap<String, [f64; 3]>>>,
}

impl SharedState {
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Insert or update a named 3-D target.
    ///
    /// # Panics
    ///
    /// Panics if the lock is poisoned.
    pub fn set(&self, name: &str, value: [f64; 3]) {
        self.inner.lock().unwrap().insert(name.to_string(), value);
    }

    /// Read a named 3-D target, returning `None` if not present.
    ///
    /// # Panics
    ///
    /// Panics if the lock is poisoned.
    #[must_use]
    pub fn get(&self, name: &str) -> Option<[f64; 3]> {
        self.inner.lock().unwrap().get(name).copied()
    }
}
