//! `bot`: robot animation server.
//!
//! Loads a glTF robot model (defaults to `nao.glb`), then serves joint animation over
//! `ZeroMQ` with msgpack messages (see `bot::kits::visualization`):
//!
//! - Port **31337**: request/reply RPC (`ZMQ` REP)
//! - Port **31338**: 30 Hz joint stream (`ZMQ` PUB), advertised over mDNS as
//!   `_bot-joints._tcp` so `meerkat` finds it
//!
//! It also subscribes to `meerkat`'s point clouds (found over mDNS, or `--meerkat`) and
//! keeps the latest one in the ledger (`LEDGER.cloud`).
//!
//! View it with the Viser app: `uv run python -m bot.viz`.
//!
//! # Usage
//!
//! ```text
//! cargo run -- [path/to/robot.glb] [--anim path/to/animation.glb]
//! ```
//!
//! The robot `.glb` is used for as much as it contains: a `to_gltf` joint model
//! (axes, limits), an animation, or both. See `bot::loader`.

#![deny(clippy::all)]
#![deny(clippy::pedantic)]
#![allow(clippy::module_name_repetitions)]

use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use bot::behavior::{AnimAction, Behavior, BehaviorExecutive};
use bot::kits::remote::discovery::Discovery;
use bot::kits::remote::protocol::{endpoint, BOT_SERVICE, CLOUD_PORT, TXT_RPC_PORT};
use bot::kits::remote::uplink;
use bot::kits::visualization::protocol::{RPC_PORT, STREAM_PORT};
use bot::kits::visualization::server::{self, ServerError};
use bot::ledger::WriterBusy;
use bot::loader::{LoadError, ModelSource};
use bot::motion::MotorControl;
use bot::timer::TimerError;
use bot::{data_pool, state, timer};
use clap::Parser;

/// The robot animation server.
#[derive(Parser)]
#[command(version, about)]
struct Cli {
    /// The robot `.glb`: a `to_gltf` file (joint model), an animated file, or both.
    #[arg(default_value = "nao.glb")]
    robot: PathBuf,
    /// Take the animation from this file instead, matched to joints by node name.
    #[arg(long)]
    anim: Option<PathBuf>,
    /// Subscribe to point clouds from this `meerkat` (`HOST` or `HOST:PORT`) instead of
    /// finding it over mDNS.
    #[arg(long, value_name = "HOST")]
    meerkat: Option<String>,
}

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
    #[error("could not take over the motors")]
    Motors(#[from] WriterBusy),
    #[error("could not install the Ctrl-C handler")]
    Signal(#[from] ctrlc::Error),
    #[error("could not start the network server")]
    Server(#[from] ServerError),
    #[error("could not start the uplink from meerkat")]
    Uplink(#[from] uplink::StartError),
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
    let cli = Cli::parse();

    // The global 30 Hz clock lives in the ledger; any code can read it with
    // `timer::clock().pin()`. Dropping `clock_timer` at the end stops it.
    let clock_timer = timer::start()?;

    println!("Loading {}", cli.robot.display());
    let summary = data_pool::load_with(&cli.robot, cli.anim.as_deref()).map_err(|source| {
        StartupError::Load {
            path: cli.robot.clone(),
            source,
        }
    })?;
    for warning in &summary.warnings {
        eprintln!("warning: {warning}");
    }
    let source = match summary.source {
        ModelSource::Robotics => "joint model from UNSTR_robotics",
        ModelSource::Animation => "joints inferred from the animation",
    };
    println!(
        "Loaded {} joints ({source}); {} animated, {:.2}s",
        summary.joints, summary.animated, summary.duration
    );

    let stop = Arc::new(AtomicBool::new(false));
    let shared_state = state::SharedState::new();
    // The behavior layer takes over the motors (their only writer is `MotorControl`;
    // the pose lives in the ledger as `anim::pose()`). It starts with one behavior: the
    // loaded animation, looping on every animated joint, like smurfs' DesktopEntry.
    // Without behaviors, drive the motors directly instead:
    //     let mut animator = bot::anim::Animator::new()?;  // then animator.update(&clock)
    let mut executive = BehaviorExecutive::new(MotorControl::claim()?);
    start_default_behavior(&mut executive);

    let stop_flag = Arc::clone(&stop);
    ctrlc::set_handler(move || {
        println!("\nShutting down…");
        stop_flag.store(true, Ordering::Relaxed);
    })?;

    server::start(&stop, &shared_state, &clock_timer.control())?;
    println!("REP on tcp://*:{RPC_PORT}  |  PUB on tcp://*:{STREAM_PORT}");

    // Zeroconf: advertise the joint stream, and find meerkat's point clouds. Discovery is
    // optional: without it, `--meerkat` still works.
    let discovery = Discovery::new()
        .inspect_err(|e| {
            eprintln!(
                "warning: mDNS discovery unavailable: {}",
                bot::error_chain(e)
            );
        })
        .ok();
    let _advertisement = discovery.as_ref().and_then(|d| {
        d.advertise(
            BOT_SERVICE,
            "bot",
            STREAM_PORT,
            &[(TXT_RPC_PORT, RPC_PORT.to_string())],
        )
        .inspect(|_| println!("Advertising {BOT_SERVICE} as 'bot on {}'", d.host()))
        .inspect_err(|e| eprintln!("warning: could not advertise: {}", bot::error_chain(e)))
        .ok()
    });
    let cloud_source = match (cli.meerkat.as_deref(), discovery) {
        (Some(host), _) => Some(uplink::Source::Fixed(endpoint(host, CLOUD_PORT))),
        (None, Some(d)) => Some(uplink::Source::Discover(d)),
        (None, None) => None,
    };
    match cloud_source {
        Some(source) => drop(uplink::start(&stop, source)?), // runs until `stop`
        None => eprintln!(
            "warning: no uplink (clouds, encoders): discovery is off and --meerkat isn't set"
        ),
    }

    while !stop.load(Ordering::Relaxed) {
        // One step per clock tick, so pausing the clock (StopAnim) pauses everything.
        let clock = *timer::clock().pin();
        if executive.update(&clock).model_changed {
            // LoadChar loaded another robot: its behaviors were aborted (joint ids
            // changed), so start the default one again on the new robot.
            start_default_behavior(&mut executive);
        }
        std::thread::sleep(Duration::from_millis(10));
    }

    drop(clock_timer); // stop and join the timer thread
    println!("Exited.");
    Ok(())
}

/// Loop the loaded animation on every animated joint; without one, joints hold idle.
fn start_default_behavior(executive: &mut BehaviorExecutive) {
    match AnimAction::all_joints() {
        Some(anim) => {
            executive.start(Behavior::of(anim.loop_forever()));
        }
        None => println!("No animation: joints hold their idle pose"),
    }
}
