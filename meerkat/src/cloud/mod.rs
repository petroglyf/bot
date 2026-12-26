//! Point clouds: a [`PointSource`] captures frames and the publisher sends them to `bot`
//! as [`Cloud`] messages on [`CLOUD_PORT`], advertised as [`MEERKAT_SERVICE`].

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use bot::kits::remote::discovery::{Discovery, DiscoveryError};
use bot::kits::remote::protocol::{Cloud, CLOUD_PORT, CLOUD_TOPIC, MEERKAT_SERVICE};
use bot::kits::visualization::protocol::encode;

#[cfg(feature = "kinect")]
mod kinect;
mod synthetic;

pub use synthetic::Synthetic;

/// Something that produces point clouds.
pub trait PointSource: Send {
    /// Capture one frame into `out` (cleared first) as little-endian `i16` `x, y, z`
    /// millimetres per point, keeping every `stride`-th pixel in each direction and
    /// skipping invalid (zero-depth) pixels. Returns the number of points.
    ///
    /// # Errors
    ///
    /// A [`SourceError`] if the sensor fails; the publisher logs it and tries again.
    fn capture(&mut self, stride: u32, out: &mut Vec<u8>) -> Result<u32, SourceError>;
}

/// Why a source failed.
#[derive(Debug, thiserror::Error)]
pub enum SourceError {
    /// The Azure Kinect SDK reported an error.
    #[error("Azure Kinect: {0}")]
    Kinect(&'static str),
    /// `--source kinect` on a build without the `kinect` feature.
    #[error("this meerkat was built without Kinect support (cargo feature `kinect`)")]
    NotBuilt,
}

/// Which source to use (`--source`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, clap::ValueEnum)]
pub enum SourceKind {
    /// A moving test surface: no hardware needed.
    Synthetic,
    /// An Azure Kinect DK over USB (needs the `kinect` build).
    Kinect,
}

/// Open a source.
///
/// # Errors
///
/// A [`SourceError`] if the device can't be opened or support isn't built in.
pub fn open(kind: SourceKind) -> Result<Box<dyn PointSource>, SourceError> {
    match kind {
        SourceKind::Synthetic => Ok(Box::new(Synthetic::new())),
        #[cfg(feature = "kinect")]
        SourceKind::Kinect => Ok(Box::new(kinect::Kinect::open()?)),
        #[cfg(not(feature = "kinect"))]
        SourceKind::Kinect => Err(SourceError::NotBuilt),
    }
}

/// Why [`spawn`] failed.
#[derive(Debug, thiserror::Error)]
pub enum StartError {
    #[error("could not bind the point-cloud port {CLOUD_PORT}")]
    Socket(#[from] zmq::Error),
    #[error("could not advertise the point-cloud service")]
    Discovery(#[from] DiscoveryError),
    #[error("could not spawn the cloud thread")]
    Spawn(#[source] std::io::Error),
}

/// Bind [`CLOUD_PORT`], advertise it (when `discovery` is given), and publish from
/// `source` at `hz` until `stop` is set.
///
/// # Errors
///
/// A [`StartError`] if the port can't be bound or the thread can't start.
pub fn spawn(
    mut source: Box<dyn PointSource>,
    hz: f64,
    stride: u32,
    discovery: Option<&Discovery>,
    stop: &Arc<AtomicBool>,
) -> Result<JoinHandle<()>, StartError> {
    let ctx = zmq::Context::new();
    let publisher = ctx.socket(zmq::PUB)?;
    publisher.set_sndhwm(2)?; // a slow network drops old clouds instead of queueing
    publisher.bind(&format!("tcp://*:{CLOUD_PORT}"))?;
    let advertisement = discovery
        .map(|d| d.advertise(MEERKAT_SERVICE, "meerkat", CLOUD_PORT, &[]))
        .transpose()?;
    println!("cloud: publishing on tcp://*:{CLOUD_PORT} at {hz} Hz, stride {stride}");

    let period = Duration::from_secs_f64(1.0 / hz.max(0.1));
    let stop = Arc::clone(stop);
    thread::Builder::new()
        .name("cloud".into())
        .spawn(move || {
            let _keep = (ctx, advertisement);
            let mut buf = Vec::new();
            let mut seq = 0_u64;
            let mut last_error = String::new();
            let mut next = Instant::now();
            while !stop.load(Ordering::Relaxed) {
                next += period;
                thread::sleep(next.saturating_duration_since(Instant::now()));
                if Instant::now() > next + period {
                    next = Instant::now(); // fell behind: don't burst
                }

                let count = match source.capture(stride, &mut buf) {
                    Ok(count) => count,
                    Err(e) => {
                        let text = e.to_string();
                        if text != last_error {
                            eprintln!("cloud: capture failed: {text}");
                            last_error = text;
                        }
                        continue;
                    }
                };
                last_error.clear();
                seq += 1;
                let cloud = Cloud {
                    seq,
                    t_unix_us: unix_us(),
                    count,
                    stride,
                    xyz_mm: std::mem::take(&mut buf),
                };
                if let Ok(payload) = encode(&cloud) {
                    if publisher.send(CLOUD_TOPIC, zmq::SNDMORE).is_ok() {
                        let _ = publisher.send(payload, 0);
                    }
                }
                buf = cloud.xyz_mm; // reuse the allocation
            }
        })
        .map_err(StartError::Spawn)
}

fn unix_us() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| i64::try_from(d.as_micros()).unwrap_or(i64::MAX))
}
