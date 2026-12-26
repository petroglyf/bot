//! Point-cloud subscriber: receives [`Cloud`]s from `meerkat` and writes the latest one
//! into the ledger (`LEDGER.cloud`), in place.
//!
//! `meerkat` is found by discovery ([`MEERKAT_SERVICE`]) or given explicitly. When it
//! reappears at a new address, the subscription moves there.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::{self, JoinHandle};

use super::discovery::{Discovery, DiscoveryError};
use super::protocol::{Cloud, CLOUD_TOPIC, MEERKAT_SERVICE};
use crate::kits::visualization::protocol::decode;
use crate::ledger::{PointCloud, Writer, WriterBusy, LEDGER};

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
    #[error("the ledger's point cloud already has a writer")]
    WriterBusy(#[from] WriterBusy),
    #[error("could not spawn the cloud thread")]
    Spawn(#[source] std::io::Error),
}

/// Spawn the subscriber thread. It runs until `stop` is set.
///
/// # Errors
///
/// A [`StartError`] if the socket, browser or ledger writer can't be set up; nothing is
/// left running in that case.
pub fn start(stop: &Arc<AtomicBool>, source: Source) -> Result<JoinHandle<()>, StartError> {
    let writer = LEDGER.cloud.writer()?;
    let ctx = zmq::Context::new();
    let sub = ctx.socket(zmq::SUB)?;
    sub.set_rcvhwm(2)?; // keep only the newest clouds while we're busy
    sub.set_rcvtimeo(100)?; // so the loop sees `stop` and discovery events
    sub.set_subscribe(CLOUD_TOPIC)?;

    let (browser, mut current) = match source {
        Source::Discover(discovery) => (Some(discovery.browse(MEERKAT_SERVICE)?), None),
        Source::Fixed(endpoint) => {
            sub.connect(&endpoint)?;
            println!("cloud: subscribed to {endpoint}");
            (None, Some(endpoint))
        }
    };

    let stop = Arc::clone(stop);
    thread::Builder::new()
        .name("cloud".into())
        .spawn(move || {
            let _ctx = ctx; // keep the context alive with its socket
            let mut writer = writer;
            let mut received = 0_u64;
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
                            println!("cloud: found {} at {endpoint}", found.instance);
                            current = Some(endpoint);
                        }
                        Err(e) => eprintln!("cloud: could not connect to {endpoint}: {e}"),
                    }
                }

                let parts = match sub.recv_multipart(0) {
                    Ok(parts) => parts,
                    Err(zmq::Error::EAGAIN) => continue,
                    Err(e) => {
                        eprintln!("cloud: receive error: {e}");
                        break;
                    }
                };
                let [_, payload] = parts.as_slice() else {
                    continue;
                };
                match decode::<Cloud>(payload)
                    .map_err(|e| e.to_string())
                    .and_then(|c| c.validate().map(|()| c).map_err(|e| e.to_string()))
                {
                    Ok(cloud) => {
                        store(&mut writer, &cloud);
                        received += 1;
                        if received == 1 {
                            println!("cloud: first frame, {} points", cloud.count);
                        }
                    }
                    Err(e) => eprintln!("cloud: dropped a bad frame: {e}"),
                }
            }
        })
        .map_err(StartError::Spawn)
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
