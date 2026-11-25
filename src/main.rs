//! SMURFS robotics animation server.
//!
//! Loads a glTF robot model (defaults to `nao.glb`), then serves joint
//! animation data over `ZeroMQ`:
//!
//! - Port **31337** — `FlatBuffers` RPC (`ZMQ` REP)
//! - Port **31338** — 60 Hz joint stream (`ZMQ` PUB)
//!
//! # Usage
//!
//! ```text
//! cargo run -- [path/to/robot.glb]
//! ```

#![deny(clippy::all)]
#![deny(clippy::pedantic)]
#![allow(clippy::module_name_repetitions)]
// The kinematic tree and some metadata are loaded but not yet consumed;
// they are scaffolding for the IK port.
#![allow(dead_code)]

mod anim;
mod behavior;
mod data_pool;
mod loader;
mod server;
mod state;
mod types;

use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use bot::timer;

fn main() {
    // The global 30 Hz clock lives in the ledger; any code can read it with
    // `timer::clock().pin()`. Dropping `clock_timer` at the end of main stops it.
    let clock_timer = timer::start().expect("timer already running");

    let glb_path: PathBuf = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "nao.glb".to_string())
        .into();

    println!("Loading {}", glb_path.display());
    if let Err(e) = data_pool::load(&glb_path) {
        eprintln!("Fatal: {e}");
        std::process::exit(1);
    }
    data_pool::with_state(|ch| {
        println!(
            "Loaded '{}' — {} joints, {:.2}s duration",
            ch.name,
            ch.animation.joints.len(),
            ch.animation.duration
        );
    });

    let stop = Arc::new(AtomicBool::new(false));
    let shared_state = state::SharedState::new();
    let anim_graph = Arc::new(Mutex::new(anim::AnimGraph::default()));

    {
        let stop_flag = Arc::clone(&stop);
        ctrlc::set_handler(move || {
            println!("\nShutting down…");
            stop_flag.store(true, Ordering::Relaxed);
        })
        .expect("ctrlc handler");
    }

    server::start(&stop, &shared_state, &anim_graph);

    println!("REP on tcp://*:31337  |  PUB on tcp://*:31338");

    let mut behavior = behavior::BehaviorExecutive::new();

    while !stop.load(Ordering::Relaxed) {
        // Animation follows the ledger clock, so pausing the timer freezes it too.
        let t = timer::clock().pin().elapsed_secs();
        anim_graph.lock().unwrap().update(t);
        behavior.update();
        std::thread::sleep(Duration::from_millis(10));
    }

    drop(clock_timer); // stop and join the timer thread
    println!("Exited.");
}
