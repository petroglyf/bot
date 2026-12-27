//! The uplink from `meerkat`: point clouds and motor encoder counts, written into the
//! ledger (`LEDGER.cloud` and `LEDGER.measured`).
//!
//! Both travel on `meerkat`'s one PUB socket, under the topics [`CLOUD_TOPIC`] and
//! [`ENCODERS_TOPIC`]. `meerkat` is found by discovery ([`MEERKAT_SERVICE`]) or given
//! explicitly; when it reappears at a new address, the subscription moves there.
//!
//! Encoder counts are raw: each is converted here, with that joint's encoder settings
//! from the loaded robot glb ([`crate::types::JointDef::measured`]).

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::{self, JoinHandle};

use super::discovery::{Discovery, DiscoveryError};
use super::protocol::{Cloud, Encoders, CLOUD_TOPIC, ENCODERS_TOPIC, MEERKAT_SERVICE};
use crate::data_pool;
use crate::kits::visualization::protocol::decode;
use crate::ledger::{MeasuredFrame, PointCloud, Writer, WriterBusy, LEDGER};
use crate::types::JointDef;

/// Where to find `meerkat`.
pub enum Source {
    /// Browse for [`MEERKAT_SERVICE`].
    Discover(Discovery),
    /// A fixed `tcp://HOST:PORT` endpoint.
    Fixed(String),
}

/// Why [`start`] failed.
#[derive(Debug, thiserror::Error)]
pub enum StartError {
    #[error("could not set up the ZeroMQ subscriber")]
    Socket(#[from] zmq::Error),
    #[error("could not browse for meerkat")]
    Discovery(#[from] DiscoveryError),
    #[error("the ledger's point cloud or measured pose already has a writer")]
    WriterBusy(#[from] WriterBusy),
    #[error("could not spawn the uplink thread")]
    Spawn(#[source] std::io::Error),
}

/// Spawn the subscriber thread. It runs until `stop` is set.
///
/// # Errors
///
/// A [`StartError`] if the socket, browser or ledger writers can't be set up; nothing is
/// left running in that case.
pub fn start(stop: &Arc<AtomicBool>, source: Source) -> Result<JoinHandle<()>, StartError> {
    let mut writers = Writers {
        cloud: LEDGER.cloud.writer()?,
        measured: LEDGER.measured.writer()?,
        clouds: 0,
        encoders: 0,
    };
    let ctx = zmq::Context::new();
    let sub = ctx.socket(zmq::SUB)?;
    sub.set_rcvhwm(8)?; // small encoder frames mustn't queue behind big clouds for long
    sub.set_rcvtimeo(100)?; // so the loop sees `stop` and discovery events
    sub.set_subscribe(CLOUD_TOPIC)?;
    sub.set_subscribe(ENCODERS_TOPIC)?;

    let (browser, mut current) = match source {
        Source::Discover(discovery) => (Some(discovery.browse(MEERKAT_SERVICE)?), None),
        Source::Fixed(endpoint) => {
            sub.connect(&endpoint)?;
            println!("uplink: subscribed to {endpoint}");
            (None, Some(endpoint))
        }
    };

    let stop = Arc::clone(stop);
    thread::Builder::new()
        .name("uplink".into())
        .spawn(move || {
            let _ctx = ctx; // keep the context alive with its socket
            while !stop.load(Ordering::Relaxed) {
                for found in browser.iter().flat_map(super::discovery::Browser::poll) {
                    let endpoint = found.endpoint();
                    if current.as_deref() == Some(endpoint.as_str()) {
                        continue;
                    }
                    if let Some(old) = current.take() {
                        let _ = sub.disconnect(&old);
                    }
                    match sub.connect(&endpoint) {
                        Ok(()) => {
                            println!("uplink: found {} at {endpoint}", found.instance);
                            current = Some(endpoint);
                        }
                        Err(e) => eprintln!("uplink: could not connect to {endpoint}: {e}"),
                    }
                }

                let parts = match sub.recv_multipart(0) {
                    Ok(parts) => parts,
                    Err(zmq::Error::EAGAIN) => continue,
                    Err(e) => {
                        eprintln!("uplink: receive error: {e}");
                        break;
                    }
                };
                if let [topic, payload] = parts.as_slice() {
                    writers.handle(topic, payload);
                }
            }
        })
        .map_err(StartError::Spawn)
}

/// The uplink's ledger writers, plus counters for first-message logging.
struct Writers {
    cloud: Writer<'static, PointCloud>,
    measured: Writer<'static, MeasuredFrame>,
    clouds: u64,
    encoders: u64,
}

impl Writers {
    fn handle(&mut self, topic: &[u8], payload: &[u8]) {
        if topic == CLOUD_TOPIC {
            match decode::<Cloud>(payload)
                .map_err(|e| e.to_string())
                .and_then(|c| c.validate().map(|()| c).map_err(|e| e.to_string()))
            {
                Ok(cloud) => {
                    store(&mut self.cloud, &cloud);
                    self.clouds += 1;
                    if self.clouds == 1 {
                        println!("uplink: first point cloud, {} points", cloud.count);
                    }
                }
                Err(e) => eprintln!("uplink: dropped a bad point cloud: {e}"),
            }
        } else if topic == ENCODERS_TOPIC {
            match decode::<Encoders>(payload) {
                Ok(encoders) => {
                    let received = crate::timer::now_unix_us();
                    data_pool::with_state(|ch| {
                        store_encoders(&mut self.measured, &encoders, &ch.joints, received);
                    });
                    self.encoders += 1;
                    if self.encoders == 1 {
                        println!(
                            "uplink: first encoder reading ({} joints)",
                            encoders.counts.len()
                        );
                    }
                }
                Err(e) => eprintln!("uplink: dropped bad encoder counts: {e}"),
            }
        }
    }
}

/// Write a validated cloud into the ledger's back buffer, in place.
pub fn store(writer: &mut Writer<'_, PointCloud>, cloud: &Cloud) {
    let mut slot = writer.begin();
    slot.seq = cloud.seq;
    slot.t_unix_us = cloud.t_unix_us;
    slot.count = u64::from(cloud.count);
    slot.stride = u64::from(cloud.stride);
    for (dst, src) in slot.xyz_mm.iter_mut().zip(cloud.xyz_mm.chunks_exact(2)) {
        *dst = i16::from_le_bytes([src[0], src[1]]);
    }
}

/// Convert raw encoder counts to joint positions with each joint's encoder settings
/// (`NaN` for joints without one, or without a reading) and publish them to the
/// measured pose. Counts beyond the loaded robot's joints are ignored.
pub fn store_encoders(
    writer: &mut Writer<'_, MeasuredFrame>,
    encoders: &Encoders,
    joints: &[JointDef],
    received_unix_us: i64,
) {
    let mut frame = writer.begin();
    frame.seq = encoders.seq;
    frame.t_unix_us = encoders.t_unix_us;
    frame.received_unix_us = received_unix_us;
    frame.count = joints.len().min(frame.rpos.len()) as u64;
    for (id, slot) in frame.rpos.iter_mut().enumerate() {
        *slot = match (joints.get(id), encoders.counts.get(id).copied().flatten()) {
            (Some(joint), Some(count)) => joint.measured(count),
            _ => f64::NAN,
        };
    }
}
