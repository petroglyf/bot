//! `meerkat`: relays `bot`'s joints to a Feather over serial and publishes point clouds.
//!
//! ```text
//! meerkat run [--serial /dev/ttyUSB0] [--baud 115200] [--bot HOST]
//!             [--cloud-hz 5] [--stride 2] [--source synthetic|kinect]
//! meerkat install [--no-udev] [RUN FLAGS...]
//! meerkat uninstall
//! ```

#![deny(clippy::all)]
#![deny(clippy::pedantic)]

use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;
use std::sync::Arc;
use std::time::Duration;

use bot::kits::remote::discovery::Discovery;
use bot::kits::remote::protocol::{endpoint, CLOUD_PORT};
use bot::kits::visualization::protocol::{RPC_PORT, STREAM_PORT};
use clap::{Args, Parser, Subcommand};
use meerkat::cloud::{self, SourceKind};
use meerkat::joints::{self, BotSource};
use meerkat::{install, serial};

#[derive(Parser)]
#[command(
    version,
    about = "Robot-side companion to bot: joints to a Feather, point clouds to bot"
)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Relay joints and publish point clouds until interrupted.
    Run(RunArgs),
    /// Install as a systemd user service running `meerkat run` with these flags.
    Install {
        /// Don't install the udev rule (it needs sudo).
        #[arg(long)]
        no_udev: bool,
        #[command(flatten)]
        run: RunArgs,
    },
    /// Remove everything `install` set up.
    Uninstall,
}

#[derive(Args, Clone)]
struct RunArgs {
    /// Serial device of the Feather (`-` writes to stdout).
    #[arg(long, default_value = serial::DEFAULT_PORT, env = "MEERKAT_SERIAL")]
    serial: String,
    /// Serial baud rate.
    #[arg(long, default_value_t = serial::DEFAULT_BAUD)]
    baud: u32,
    /// Follow this bot (`HOST` or `HOST:STREAM_PORT`) instead of finding it over mDNS.
    #[arg(long, value_name = "HOST")]
    bot: Option<String>,
    /// Point clouds per second.
    #[arg(long, default_value_t = 5.0)]
    cloud_hz: f64,
    /// Keep every N-th depth pixel in each direction (2 → a quarter of the points).
    #[arg(long, default_value_t = 2, value_parser = clap::value_parser!(u32).range(1..=16))]
    stride: u32,
    /// Where point clouds come from.
    #[arg(long, value_enum, default_value_t = SourceKind::Synthetic)]
    source: SourceKind,
}

impl RunArgs {
    /// These flags as command-line arguments, for the service's `ExecStart`.
    fn to_args(&self) -> Vec<String> {
        let mut args = vec![
            "--serial".into(),
            self.serial.clone(),
            "--baud".into(),
            self.baud.to_string(),
            "--cloud-hz".into(),
            self.cloud_hz.to_string(),
            "--stride".into(),
            self.stride.to_string(),
            "--source".into(),
            match self.source {
                SourceKind::Synthetic => "synthetic".into(),
                SourceKind::Kinect => "kinect".into(),
            },
        ];
        if let Some(bot) = &self.bot {
            args.extend(["--bot".into(), bot.clone()]);
        }
        args
    }
}

/// Why `meerkat run` stopped.
#[derive(Debug, thiserror::Error)]
enum RunError {
    #[error("could not install the Ctrl-C handler")]
    Signal(#[from] ctrlc::Error),
    #[error("could not start the serial thread")]
    Serial(#[source] std::io::Error),
    #[error("could not start the joint relay")]
    Joints(#[from] joints::StartError),
    #[error("could not open the point-cloud source")]
    Source(#[from] cloud::SourceError),
    #[error("could not start the uplink to bot")]
    Cloud(#[from] cloud::StartError),
    #[error(transparent)]
    Install(#[from] install::InstallError),
}

fn main() -> ExitCode {
    let result = match Cli::parse().command {
        Command::Run(args) => run(&args),
        Command::Install { no_udev, run } => {
            install::install(&run.to_args(), !no_udev).map_err(RunError::from)
        }
        Command::Uninstall => install::uninstall().map_err(RunError::from),
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {}", bot::error_chain(&e));
            ExitCode::FAILURE
        }
    }
}

fn run(args: &RunArgs) -> Result<(), RunError> {
    let stop = Arc::new(AtomicBool::new(false));
    let flag = Arc::clone(&stop);
    ctrlc::set_handler(move || flag.store(true, Ordering::Relaxed))?;

    let discovery = Discovery::new()
        .inspect_err(|e| {
            eprintln!(
                "warning: mDNS discovery unavailable: {}",
                bot::error_chain(e)
            );
        })
        .ok();

    // Joints: bot → serial. Encoder readings: serial → uplink.
    let (tx, rx) = mpsc::sync_channel(8);
    let (encoders_tx, encoders_rx) = mpsc::sync_channel(32);
    let serial = serial::spawn(
        args.serial.clone(),
        args.baud,
        rx,
        encoders_tx,
        Arc::clone(&stop),
    )
    .map_err(RunError::Serial)?;
    let source = match (&args.bot, &discovery) {
        (Some(host), _) => BotSource::Fixed {
            stream: endpoint(host, STREAM_PORT),
            rpc: endpoint(
                host.rsplit_once(':').map_or(host.as_str(), |(h, _)| h),
                RPC_PORT,
            ),
        },
        (None, Some(d)) => BotSource::Discover(d.clone()),
        (None, None) => {
            eprintln!("warning: no joints: discovery is off and --bot isn't set");
            BotSource::Fixed {
                stream: endpoint("127.0.0.1", STREAM_PORT),
                rpc: endpoint("127.0.0.1", RPC_PORT),
            }
        }
    };
    let joints = joints::spawn(source, tx, &stop)?;

    // Uplink to bot: encoder readings and point clouds.
    let points = cloud::spawn(
        cloud::open(args.source)?,
        args.cloud_hz,
        args.stride,
        CLOUD_PORT,
        discovery.as_ref(),
        encoders_rx,
        &stop,
    )?;

    println!("meerkat running; Ctrl-C to stop");
    while !stop.load(Ordering::Relaxed) {
        std::thread::sleep(Duration::from_millis(100));
    }
    for handle in [joints, points, serial] {
        let _ = handle.join();
    }
    println!("meerkat stopped");
    Ok(())
}
