//! `ZeroMQ` server: answers [`Request`]s on a REP socket ([`RPC_PORT`]) and publishes the
//! ledger's animation pose as a [`Pose`] stream on a PUB socket ([`STREAM_PORT`]).
//!
//! The stream runs at a **constant 30 Hz** ([`crate::timer::TICK`], on absolute
//! deadlines so it doesn't drift): every period it sends the latest pose in
//! [`crate::anim::pose`]. While the clock is paused the same pose (same `seq`) keeps
//! going out, so clients can tell "paused" from "disconnected".
//!
//! The stream and the clock tick independently, so a pose reaches the wire up to one
//! period after it is computed, and phase jitter can occasionally repeat or skip a `seq`.
//!
//! The wire encoding is msgpack; see [`super::protocol`].

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use super::protocol::{
    decode, encode, ErrorCode, JointInfo, JointSpec, Pose, Reply, Request, POSE_TOPIC, RPC_PORT,
    STREAM_PORT,
};
use crate::ledger::LEDGER;
use crate::state::SharedState;
use crate::timer::{TimerControl, TICK};
use crate::{anim, data_pool};

/// Stream period: one frame every clock tick's length (30 Hz).
pub const STREAM_PERIOD: Duration = TICK;

/// Why [`start`] failed.
#[derive(Debug, thiserror::Error)]
pub enum ServerError {
    /// A socket could not be created or configured.
    #[error("could not set up a ZeroMQ socket")]
    Socket(#[source] zmq::Error),
    /// A port could not be bound, usually because another process is using it.
    #[error("could not bind port {port}")]
    Bind {
        /// The port that failed.
        port: u16,
        /// The underlying error.
        #[source]
        source: zmq::Error,
    },
    /// A server thread could not be spawned.
    #[error("could not spawn a server thread")]
    Spawn(#[source] std::io::Error),
}

/// Bind both ports, then spawn the RPC and stream threads. Both run until `stop` is set.
///
/// `timer` lets `StartAnim` / `StopAnim` resume and pause the global clock.
///
/// # Errors
///
/// A [`ServerError`] if a socket can't be set up or a port can't be bound. Ports are
/// bound before any thread starts, so a failure here leaves nothing running.
pub fn start(
    stop: &Arc<AtomicBool>,
    state: &SharedState,
    timer: &TimerControl,
) -> Result<(), ServerError> {
    let ctx = zmq::Context::new();
    let rep = bind(&ctx, zmq::REP, RPC_PORT)?;
    rep.set_rcvtimeo(100).map_err(ServerError::Socket)?; // so the loop sees `stop`
    let publisher = bind(&ctx, zmq::PUB, STREAM_PORT)?;

    let stop_rep = Arc::clone(stop);
    let state_rep = state.clone();
    let timer_rep = timer.clone();
    thread::Builder::new()
        .name("rpc".into())
        .spawn(move || run_rpc(&rep, &stop_rep, &state_rep, &timer_rep))
        .map_err(ServerError::Spawn)?;

    let stop_pub = Arc::clone(stop);
    thread::Builder::new()
        .name("stream".into())
        .spawn(move || run_stream(&publisher, &stop_pub))
        .map_err(ServerError::Spawn)?;
    Ok(())
}

/// Create a socket of `kind` and bind it to `port` on all interfaces.
fn bind(ctx: &zmq::Context, kind: zmq::SocketType, port: u16) -> Result<zmq::Socket, ServerError> {
    let sock = ctx.socket(kind).map_err(ServerError::Socket)?;
    sock.bind(&format!("tcp://*:{port}"))
        .map_err(|source| ServerError::Bind { port, source })?;
    Ok(sock)
}

/// REP loop: decode each [`Request`], answer it with one [`Reply`].
fn run_rpc(sock: &zmq::Socket, stop: &AtomicBool, state: &SharedState, timer: &TimerControl) {
    while !stop.load(Ordering::Relaxed) {
        let msg = match sock.recv_bytes(0) {
            Ok(b) => b,
            Err(zmq::Error::EAGAIN) => continue, // timeout: check the stop flag
            Err(e) => {
                eprintln!("REP recv error: {e}");
                break;
            }
        };

        let reply = match decode::<Request>(&msg) {
            Ok(request) => dispatch(&request, state, timer),
            Err(e) => Reply::error(ErrorCode::InvalidRequest, &e),
        };
        let bytes = encode(&reply).expect("replies always encode");
        if let Err(e) = sock.send(bytes, 0) {
            eprintln!("REP send error: {e}");
        }
    }
}

/// PUB loop: publish the latest ledger pose as `[POSE_TOPIC, Pose]` every
/// [`STREAM_PERIOD`].
fn run_stream(sock: &zmq::Socket, stop: &AtomicBool) {
    let mut next = Instant::now();
    while !stop.load(Ordering::Relaxed) {
        next += STREAM_PERIOD;
        thread::sleep(next.saturating_duration_since(Instant::now()));
        let now = Instant::now();
        if now > next + STREAM_PERIOD {
            next = now; // fell behind (suspended?): skip missed frames instead of bursting
        }

        // Copy the pose out so the pin is released before encoding and sending.
        let frame = *anim::pose().pin();
        if frame.seq == 0 {
            continue; // nothing published yet
        }
        let angles = frame.angles().to_vec();
        let now = crate::timer::now_unix_us();
        let measured = {
            let m = LEDGER.measured.pin(); // a reference: no copy of the frame
            (0..angles.len()).map(|id| m.position(id, now)).collect()
        };
        let pose = Pose {
            seq: frame.seq,
            // u64 → i64 only saturates after ~292,000 years of runtime.
            t: i64::try_from(frame.t_us).unwrap_or(i64::MAX),
            angles,
            measured,
        };

        let payload = encode(&pose).expect("poses always encode");
        if sock.send(POSE_TOPIC, zmq::SNDMORE).is_ok() {
            let _ = sock.send(payload, 0);
        }
    }
}

/// Answer one request.
fn dispatch(request: &Request, state: &SharedState, timer: &TimerControl) -> Reply {
    match request {
        Request::GetCharName => Reply::Text {
            value: data_pool::with_state(|ch| ch.name.clone()).unwrap_or_else(|| "none".into()),
        },

        Request::GetMotorJoints => Reply::Joints {
            joints: data_pool::with_state(|ch| {
                ch.animation
                    .joints
                    .iter()
                    .enumerate()
                    .map(|(i, j)| JointInfo {
                        id: u32::try_from(i).unwrap_or(u32::MAX),
                        name: j.name.clone(),
                    })
                    .collect()
            })
            .unwrap_or_default(),
        },

        Request::GetJointModel => Reply::JointModel {
            joints: data_pool::with_state(|ch| {
                ch.joints
                    .iter()
                    .enumerate()
                    .map(|(id, def)| JointSpec::from_def(id, def))
                    .collect()
            })
            .unwrap_or_default(),
        },

        Request::LoadChar { path } => match data_pool::load(std::path::Path::new(path)) {
            Ok(_) => Reply::Ok,
            Err(e) => Reply::error(ErrorCode::from(&e), &e),
        },

        Request::LookAt { x, y, z } => store_target(state, "LookAt", [*x, *y, *z]),
        Request::PointAt { x, y, z } => store_target(state, "PointAt", [*x, *y, *z]),

        // The animation follows the global clock, so these pause and resume both.
        Request::StartAnim => {
            timer.resume();
            Reply::Ok
        }
        Request::StopAnim => {
            timer.pause();
            Reply::Ok
        }

        // Best-effort with PUB, so these are acknowledged only.
        Request::Connect | Request::Disconnect | Request::StreamSpec => Reply::Ok,
    }
}

/// Store a named 3-D target and echo it back.
fn store_target(state: &SharedState, key: &str, value: [f64; 3]) -> Reply {
    state.set(key, value);
    let [x, y, z] = state.get(key).unwrap_or(value);
    Reply::Vec3 { x, y, z }
}
