//! Joint relay: subscribes to `bot`'s 30 Hz joint stream and forwards every frame (and
//! the joint names, from `GetJointModel`) to the serial thread.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{SyncSender, TrySendError};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use bot::kits::remote::discovery::{Browser, Discovery, DiscoveryError};
use bot::kits::remote::protocol::{BOT_SERVICE, TXT_RPC_PORT};
use bot::kits::visualization::protocol::{
    decode, encode, Pose, Reply, Request, POSE_TOPIC, RPC_PORT,
};

use crate::serial::Message;

/// How often the joint names are re-read, to notice a `LoadChar` on the bot.
const MODEL_REFRESH: Duration = Duration::from_secs(5);

/// Where to find `bot`.
pub enum BotSource {
    /// Browse for [`BOT_SERVICE`].
    Discover(Discovery),
    /// Fixed `tcp://` endpoints for the stream and the RPC port.
    Fixed { stream: String, rpc: String },
}

/// Why [`spawn`] failed.
#[derive(Debug, thiserror::Error)]
pub enum StartError {
    #[error("could not set up the ZeroMQ subscriber")]
    Socket(#[from] zmq::Error),
    #[error("could not browse for bot")]
    Discovery(#[from] DiscoveryError),
    #[error("could not spawn the joints thread")]
    Spawn(#[source] std::io::Error),
}

/// Spawn the relay thread. It runs until `stop` is set.
///
/// # Errors
///
/// A [`StartError`] if the socket or browser can't be set up.
pub fn spawn(
    source: BotSource,
    tx: SyncSender<Message>,
    stop: &Arc<AtomicBool>,
) -> Result<JoinHandle<()>, StartError> {
    let ctx = zmq::Context::new();
    let sub = ctx.socket(zmq::SUB)?;
    sub.set_rcvtimeo(100)?;
    sub.set_subscribe(POSE_TOPIC)?;

    let mut relay = Relay {
        ctx,
        sub,
        browser: None,
        current: None,
        names: None,
        refreshed: Instant::now(),
        tx,
    };
    match source {
        BotSource::Discover(discovery) => relay.browser = Some(discovery.browse(BOT_SERVICE)?),
        BotSource::Fixed { stream, rpc } => relay.connect(stream, rpc, "bot"),
    }

    let stop = Arc::clone(stop);
    thread::Builder::new()
        .name("joints".into())
        .spawn(move || relay.run(&stop))
        .map_err(StartError::Spawn)
}

struct Relay {
    ctx: zmq::Context,
    sub: zmq::Socket,
    browser: Option<Browser>,
    /// The connected `(stream, rpc)` endpoints.
    current: Option<(String, String)>,
    /// The joint names last sent to the Feather.
    names: Option<Vec<String>>,
    refreshed: Instant,
    tx: SyncSender<Message>,
}

impl Relay {
    fn connect(&mut self, stream: String, rpc: String, who: &str) {
        if let Some((old, _)) = self.current.take() {
            let _ = self.sub.disconnect(&old);
        }
        match self.sub.connect(&stream) {
            Ok(()) => {
                println!("joints: following {who} at {stream}");
                self.current = Some((stream, rpc));
                self.names = None; // re-read the model from the new bot
            }
            Err(e) => eprintln!("joints: could not connect to {stream}: {e}"),
        }
    }

    fn run(mut self, stop: &AtomicBool) {
        while !stop.load(Ordering::Relaxed) {
            let found = self.browser.as_ref().map(Browser::poll).unwrap_or_default();
            for f in found {
                let stream = f.endpoint();
                if self.current.as_ref().map(|(s, _)| s) == Some(&stream) {
                    continue;
                }
                let rpc_port = f
                    .txt
                    .get(TXT_RPC_PORT)
                    .and_then(|p| p.parse().ok())
                    .unwrap_or(RPC_PORT);
                self.connect(stream, f.endpoint_on(rpc_port), &f.instance);
            }

            if self.current.is_some()
                && (self.names.is_none() || self.refreshed.elapsed() > MODEL_REFRESH)
            {
                self.refresh_names();
            }

            let parts = match self.sub.recv_multipart(0) {
                Ok(parts) => parts,
                Err(zmq::Error::EAGAIN) => continue,
                Err(e) => {
                    eprintln!("joints: receive error: {e}");
                    return;
                }
            };
            let [_, payload] = parts.as_slice() else {
                continue;
            };
            let Ok(pose) = decode::<Pose>(payload) else {
                eprintln!("joints: dropped a bad frame");
                continue;
            };
            if self
                .names
                .as_ref()
                .is_some_and(|n| n.len() != pose.angles.len())
            {
                self.names = None; // the bot loaded another robot: refresh now
            }
            let message = Message::Joints {
                seq: pose.seq,
                positions: pose.angles,
            };
            // A slow port drops frames rather than falling behind.
            if let Err(TrySendError::Disconnected(_)) = self.tx.try_send(message) {
                return;
            }
        }
    }

    /// Ask the bot for its joint names; send a header if they changed.
    fn refresh_names(&mut self) {
        self.refreshed = Instant::now();
        let Some((_, rpc)) = &self.current else {
            return;
        };
        let Some(Reply::JointModel { mut joints }) =
            request(&self.ctx, rpc, &Request::GetJointModel)
        else {
            return; // the bot isn't answering yet; try again next refresh
        };
        joints.sort_by_key(|j| j.id);
        let names: Vec<String> = joints.into_iter().map(|j| j.name).collect();
        if self.names.as_ref() != Some(&names) {
            println!("joints: {} joints: {}", names.len(), names.join(" "));
            let _ = self.tx.send(Message::Header(names.clone()));
            self.names = Some(names);
        }
    }
}

/// One request/reply exchange on a fresh REQ socket (a REQ socket that misses a reply
/// can't send again, so it isn't reused).
fn request(ctx: &zmq::Context, endpoint: &str, request: &Request) -> Option<Reply> {
    let sock = ctx.socket(zmq::REQ).ok()?;
    sock.set_linger(0).ok()?;
    sock.set_rcvtimeo(500).ok()?;
    sock.set_sndtimeo(500).ok()?;
    sock.connect(endpoint).ok()?;
    sock.send(encode(request).ok()?, 0).ok()?;
    decode(&sock.recv_bytes(0).ok()?).ok()
}
