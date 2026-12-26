//! Global robot state: a singleton holding the loaded animation, kinematic model and
//! joints, guarded by `OnceLock` + `Mutex` for concurrent access.
//!
//! Every load also publishes the joint model to the ledger (`LEDGER.model`), so other
//! code (and C++) can read joint kinds, axes and limits without this lock.

use std::path::Path;
use std::sync::{Mutex, OnceLock};

use crate::kinematics::Kinematics;
use crate::ledger::{JointModel, Writer, LEDGER};
use crate::loader::{self, LoadError, LoadWarning, ModelSource};
use crate::types::{Animation, JointDef};

/// The complete loaded state for one robot.
pub struct LoadedCharacter {
    pub animation: Animation,
    pub kinematics: Kinematics,
    /// The robot's joints, indexed by id.
    pub joints: Vec<JointDef>,
    /// Filename without extension, used as the character name.
    pub name: String,
}

/// What a load found, for logging.
#[derive(Clone, Debug)]
pub struct LoadSummary {
    pub source: ModelSource,
    /// Number of joints.
    pub joints: usize,
    /// How many of them have keyframes.
    pub animated: usize,
    /// Animation length in seconds.
    pub duration: f64,
    pub warnings: Vec<LoadWarning>,
}

static STATE: OnceLock<Mutex<Option<LoadedCharacter>>> = OnceLock::new();

/// The joint model's single writer, claimed on the first load and kept for good.
static MODEL_WRITER: Mutex<Option<Writer<'static, JointModel>>> = Mutex::new(None);

fn state() -> &'static Mutex<Option<LoadedCharacter>> {
    STATE.get_or_init(|| Mutex::new(None))
}

/// Load a robot from a `.glb` file, replacing any previously loaded one.
///
/// # Errors
///
/// A [`LoadError`] if the file cannot be loaded; the previous robot stays loaded.
///
/// # Panics
///
/// Panics if a thread panicked while holding a data-pool lock, or if something outside
/// this module claimed the ledger's joint-model writer.
pub fn load(path: &Path) -> Result<LoadSummary, LoadError> {
    load_with(path, None)
}

/// [`load`], taking the animation from `anim` instead of the robot file when given.
///
/// # Errors
///
/// A [`LoadError`] if a file cannot be loaded; the previous robot stays loaded.
///
/// # Panics
///
/// As [`load`].
pub fn load_with(path: &Path, anim: Option<&Path>) -> Result<LoadSummary, LoadError> {
    let loaded = loader::load_robot(path, anim)?;
    let summary = LoadSummary {
        source: loaded.source,
        joints: loaded.joints.len(),
        animated: loaded.animated,
        duration: loaded.animation.duration,
        warnings: loaded.warnings,
    };
    let name = path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("unknown")
        .to_string();

    // Hold the state lock while publishing, so loads publish in the order they land.
    let mut guard = state().lock().unwrap();
    publish_model(&loaded.joints);
    *guard = Some(LoadedCharacter {
        animation: loaded.animation,
        kinematics: loaded.kinematics,
        joints: loaded.joints,
        name,
    });
    Ok(summary)
}

/// Write `joints` to `LEDGER.model` with the next version number.
fn publish_model(joints: &[JointDef]) {
    let mut writer = MODEL_WRITER.lock().unwrap();
    let writer = writer.get_or_insert_with(|| {
        LEDGER
            .model
            .writer()
            .expect("data_pool is the only writer of the joint model")
    });
    let version = LEDGER.model.pin().version + 1;
    let mut model = writer.begin();
    model.version = version;
    model.count = joints.len() as u64;
    // The back buffer holds an older model: overwrite every slot, clearing unused ones.
    for (i, slot) in model.joints.iter_mut().enumerate() {
        *slot = joints.get(i).map(JointDef::spec).unwrap_or_default();
    }
}

/// Run a closure with shared access to the loaded robot.
///
/// Returns `None` if no robot has been loaded yet.
///
/// # Panics
///
/// Panics if a thread panicked while holding the robot lock.
pub fn with_state<F, R>(f: F) -> Option<R>
where
    F: FnOnce(&LoadedCharacter) -> R,
{
    let guard = state().lock().unwrap();
    guard.as_ref().map(f)
}
