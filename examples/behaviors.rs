//! The high-level way to run the robot: the behavior layer owns the motors and runs a
//! short script of behaviors.
//!
//! ```text
//! cargo run --example behaviors -- [robot.glb]      # default: nao.glb
//! uv run python -m bot.viz                         # in another terminal, to watch
//! ```
//!
//! The script (clock time, so pausing the clock pauses all of it):
//!
//! 1. **0 s, "greet"**: play the animation once, wait 1 s, play it once more. Listeners
//!    print every event as it fires.
//! 2. **1.5 s into the second play, "freeze"**: hold every animated joint for 2 s. It
//!    needs the same joints, so starting it **preempts** "greet" (you'll see greet's
//!    ABORT). With nothing driving them, the joints ease back to their idle pose at
//!    their speed limits.
//! 3. **"forever"** is **queued** at the same moment: it loops the animation, and starts
//!    on its own once "freeze" releases the joints.

use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use bot::behavior::{AnimAction, Behavior, BehaviorExecutive, EventId, ResourceSet, TimerAction};
use bot::kits::visualization::server;
use bot::motion::MotorControl;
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

/// Print `label` with the clock time whenever `event` fires.
fn announce(behavior: &mut Behavior, event: EventId, label: &'static str) {
    behavior.on(event, move |ctx| {
        // µs → s, for printing only.
        #[allow(clippy::cast_precision_loss)]
        let t = ctx.t_us as f64 / 1e6;
        println!("{t:6.2}s  {label}");
    });
}

/// Play once, pause 1 s, play once more.
fn greet() -> Option<Behavior> {
    let mut behavior = Behavior::new();
    let first = behavior.add_action(AnimAction::all_joints()?.loop_for(1));
    let pause = behavior.add_action(TimerAction::wait_for(Duration::from_secs(1)));
    let second = behavior.add_action(AnimAction::all_joints()?.loop_for(1));
    behavior.sequence(first.end, pause.start);
    behavior.sequence(pause.end, second.start);

    announce(&mut behavior, first.start, "greet: first play");
    announce(&mut behavior, pause.start, "greet: pause");
    announce(&mut behavior, second.start, "greet: second play");
    announce(&mut behavior, second.end, "greet: done");
    for action in [first, pause, second] {
        announce(&mut behavior, action.abort, "greet: ABORTED (preempted)");
    }
    Some(behavior)
}

/// Hold every animated joint still for 2 s (no targets: they relax to idle).
fn freeze(joints: Vec<usize>) -> Behavior {
    let mut behavior = Behavior::new();
    let hold = behavior.add_action(
        TimerAction::wait_for(Duration::from_secs(2)).with_resources(ResourceSet::joints(joints)),
    );
    announce(
        &mut behavior,
        hold.start,
        "freeze: holding the joints (easing to idle)",
    );
    announce(&mut behavior, hold.end, "freeze: released");
    behavior
}

/// Loop the animation until stopped.
fn forever() -> Option<Behavior> {
    let mut behavior = Behavior::new();
    let play = behavior.add_action(AnimAction::all_joints()?.loop_forever());
    announce(&mut behavior, play.start, "forever: looping");
    Some(behavior)
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let robot: PathBuf = std::env::args().nth(1).unwrap_or("nao.glb".into()).into();

    // 1. Clock, robot and the pose stream: the same as the low-level example.
    let clock_timer = timer::start()?;
    let loaded = data_pool::load(&robot)?;
    let stop = Arc::new(AtomicBool::new(false));
    server::start(&stop, &SharedState::new(), &clock_timer.control())?;
    let flag = Arc::clone(&stop);
    ctrlc::set_handler(move || flag.store(true, Ordering::Relaxed))?;

    // 2. The behavior layer takes over the motors.
    let mut executive = BehaviorExecutive::new(MotorControl::claim()?);
    let Some(greet) = greet() else {
        return Err("the robot has no animation to play".into());
    };
    let animated = AnimAction::all_joints()
        .map(|a| a.joints())
        .unwrap_or_default();
    executive.start(greet);

    // 3. Step it once per tick; 1.5 s into greet's second play (animation + 1 s pause
    //    + 1.5 s), preempt and queue.
    // Seconds → µs for a comparison; fractions of a µs don't matter.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let preempt_at_us = ((loaded.duration + 2.5) * 1e6) as u64;
    let mut scripted = false;
    println!("Running the script; Ctrl-C to stop");
    while !stop.load(Ordering::Relaxed) {
        let clock = *timer::clock().pin();
        if !scripted && clock.elapsed_us >= preempt_at_us {
            scripted = true;
            executive.start(freeze(animated.clone())); // preempts "greet"
            if let Some(forever) = forever() {
                executive.queue(forever); // waits for "freeze" to release the joints
            }
        }
        executive.update(&clock);
        std::thread::sleep(Duration::from_millis(10));
    }
    Ok(())
}
