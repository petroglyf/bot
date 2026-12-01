//! Global character state: a singleton holding the loaded animation and kinematic
//! model, guarded by `OnceLock` + `Mutex` for concurrent access.

use std::path::Path;
use std::sync::{Mutex, OnceLock};

use crate::kinematics::Kinematics;
use crate::loader::{self, LoadError};
use crate::types::Animation;

/// The complete loaded state for one character.
pub struct LoadedCharacter {
    pub animation: Animation,
    pub kinematics: Kinematics,
    /// Filename without extension, used as the character name.
    pub name: String,
}

static STATE: OnceLock<Mutex<Option<LoadedCharacter>>> = OnceLock::new();

fn state() -> &'static Mutex<Option<LoadedCharacter>> {
    STATE.get_or_init(|| Mutex::new(None))
}

/// Load a character from a `.glb` file, replacing any previously loaded one.
///
/// # Errors
///
/// A [`LoadError`] if the file cannot be loaded; the previous character stays loaded.
///
/// # Panics
///
/// Panics if a thread panicked while holding the character lock.
pub fn load(path: &Path) -> Result<(), LoadError> {
    let (animation, kinematics) = loader::load_character(path)?;
    let name = path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("unknown")
        .to_string();

    let mut guard = state().lock().unwrap();
    *guard = Some(LoadedCharacter {
        animation,
        kinematics,
        name,
    });
    Ok(())
}

/// Run a closure with shared access to the loaded character.
///
/// Returns `None` if no character has been loaded yet.
///
/// # Panics
///
/// Panics if a thread panicked while holding the character lock.
pub fn with_state<F, R>(f: F) -> Option<R>
where
    F: FnOnce(&LoadedCharacter) -> R,
{
    let guard = state().lock().unwrap();
    guard.as_ref().map(f)
}
