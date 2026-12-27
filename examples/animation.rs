//! The low-level way to run the robot: no behaviors, just the loaded animation looping
//! on every joint.
//!
//! ```text
//! cargo run --example animation -- [robot.glb]      # default: nao.glb
//! uv run python -m bot.viz                         # in another terminal, to watch
//! ```
//!
//! The pipeline is: clock tick → `Animator` samples the animation → `MotorControl`
//! (idle pose, speed and joint limits from the glb) → `LEDGER.pose` → the 30 Hz stream.

use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use bot::anim::Animator;
use bot::kits::visualization::server;
use bot::state::SharedState;
use bot::{data_pool, timer};

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {}", bot::error_chain(e.as_ref()));
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let robot: PathBuf = std::env::args().nth(1).unwrap_or("nao.glb".into()).into();

    // 1. The global 30 Hz clock (it lives in the ledger: `timer::clock()`).
    let clock_timer = timer::start()?;

    // 2. Load the robot: joints, limits and animation all come from the glb.
    let loaded = data_pool::load(&robot)?;
    println!(
        "{}: {} joints, {} animated, {:.2}s",
        robot.display(),
        loaded.joints,
        loaded.animated,
        loaded.duration
    );

    // 3. Serve the pose stream so the viewer (or meerkat) can follow along.
    let stop = Arc::new(AtomicBool::new(false));
    server::start(&stop, &SharedState::new(), &clock_timer.control())?;
    let flag = Arc::clone(&stop);
    ctrlc::set_handler(move || flag.store(true, Ordering::Relaxed))?;

    // 4. Take over the motors with the plain animator, and run it once per tick.
    let mut animator = Animator::new()?;
    println!("Playing; Ctrl-C to stop");
    while !stop.load(Ordering::Relaxed) {
        animator.update(&timer::clock().pin());
        std::thread::sleep(Duration::from_millis(10));
    }
    Ok(())
}
