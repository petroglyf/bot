//! `bot`: robot animation server.
//!
//! Loads a glTF robot model (defaults to `nao.glb`), then serves joint animation over
//! `ZeroMQ` with msgpack messages (see `bot::kits::visualization`):
//!
//! - Port **31337**: request/reply RPC (`ZMQ` REP)
//! - Port **31338**: ~60 Hz joint stream (`ZMQ` PUB)
//!
//! View it with the Viser app: `uv run python -m bot.viz`.
//!
//! # Usage
//!
//! ```text
//! cargo run -- [path/to/robot.glb]
//! ```

#![deny(clippy::all)]
#![deny(clippy::pedantic)]
#![allow(clippy::module_name_repetitions)]

use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use bot::kits::visualization::server::{self, ServerError};
use bot::ledger::WriterBusy;
use bot::loader::LoadError;
use bot::timer::TimerError;
use bot::{anim, data_pool, state, timer};

/// Why the server could not start.
#[derive(Debug, thiserror::Error)]
enum StartupError {
    #[error("could not start the clock")]
    Timer(#[from] TimerError),
    #[error("could not load {path}")]
    Load {
        path: PathBuf,
        #[source]
        source: LoadError,
    },
    #[error("could not start the animator")]
    Animator(#[from] WriterBusy),
    #[error("could not install the Ctrl-C handler")]
    Signal(#[from] ctrlc::Error),
    #[error("could not start the network server")]
    Server(#[from] ServerError),
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("Fatal: {}", bot::error_chain(&e));
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<(), StartupError> {
    // The global 30 Hz clock lives in the ledger; any code can read it with
    // `timer::clock().pin()`. Dropping `clock_timer` at the end stops it.
    let clock_timer = timer::start()?;

    let glb_path: PathBuf = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "nao.glb".to_string())
        .into();

    println!("Loading {}", glb_path.display());
    data_pool::load(&glb_path).map_err(|source| StartupError::Load {
        path: glb_path.clone(),
        source,
    })?;
    data_pool::with_state(|ch| {
        println!(
            "Loaded '{}': {} joints, {:.2}s duration",
            ch.name,
            ch.animation.joints.len(),
            ch.animation.duration
        );
    });

    let stop = Arc::new(AtomicBool::new(false));
    let shared_state = state::SharedState::new();
    // The current pose also lives in the ledger (`anim::pose().pin()`); `animator`
    // is its only writer.
    let mut animator = anim::Animator::new()?;

    let stop_flag = Arc::clone(&stop);
    ctrlc::set_handler(move || {
        println!("\nShutting down…");
        stop_flag.store(true, Ordering::Relaxed);
    })?;

    server::start(&stop, &shared_state, &clock_timer.control())?;
    println!("REP on tcp://*:31337  |  PUB on tcp://*:31338");

    while !stop.load(Ordering::Relaxed) {
        // One pose per clock tick, so pausing the clock (StopAnim) pauses the animation.
        let clock = *timer::clock().pin();
        animator.update(&clock);
        std::thread::sleep(Duration::from_millis(10));
    }

    drop(clock_timer); // stop and join the timer thread
    println!("Exited.");
    Ok(())
}
