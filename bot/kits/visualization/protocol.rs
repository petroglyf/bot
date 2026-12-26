//! Wire protocol between the server and its clients (such as the Viser viewer).
//!
//! Every message is msgpack produced by serde ([`encode`] / [`decode`]):
//!
//! - Structs are written as **maps keyed by field name** (`rmp_serde::to_vec_named`),
//!   so Python and other languages decode them as plain dicts.
//! - Enums are **internally tagged**: the variant name is a `"type"` field in the same
//!   map, for example `{"type": "LookAt", "x": 1.0, "y": 2.0, "z": 3.0}`.
//!
//! # Source of truth
//!
//! **This file defines the protocol.** Other languages are generated from it:
//!
//! 1. [`json_schema`] describes every message (and the constants below) as JSON Schema.
//!    It is committed as [`SCHEMA_PATH`]. `cargo test` fails while it is stale;
//!    `UPDATE_SCHEMA=1 cargo test` rewrites it.
//! 2. `uv run datamodel-codegen` turns the schema into `bot/viz/_protocol_gen.py`
//!    (msgspec classes). `uv run pytest` fails while that is stale.
//!
//! Golden-byte tests on both sides pin the actual msgpack encoding.
//!
//! ```
//! use bot::kits::visualization::protocol::{decode, encode, Request};
//!
//! let bytes = encode(&Request::LookAt { x: 1.0, y: 2.0, z: 3.0 }).unwrap();
//! let back: Request = decode(&bytes).unwrap();
//! assert_eq!(back, Request::LookAt { x: 1.0, y: 2.0, z: 3.0 });
//! ```

use schemars::JsonSchema;
use serde::{de::DeserializeOwned, Deserialize, Serialize};

/// The committed JSON Schema, relative to the repo root.
pub const SCHEMA_PATH: &str = "bot/kits/visualization/protocol.schema.json";

/// Request/reply port (`ZMQ` REP on the server).
pub const RPC_PORT: u16 = 31337;

/// Joint stream port (`ZMQ` PUB on the server).
pub const STREAM_PORT: u16 = 31338;

/// Topic frame that precedes every [`Pose`] on the stream (multipart `[topic, payload]`).
pub const POSE_TOPIC: &[u8] = b"joints";

/// A client request on [`RPC_PORT`]. Each one gets exactly one [`Reply`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "type")]
pub enum Request {
    /// Announce a client. Acknowledged with [`Reply::Ok`].
    Connect,
    /// Say goodbye. Acknowledged with [`Reply::Ok`].
    Disconnect,
    /// Reserved for stream configuration. Acknowledged with [`Reply::Ok`].
    StreamSpec,
    /// Resume the global clock, and with it the animation. Replies [`Reply::Ok`].
    StartAnim,
    /// Pause the global clock, and with it the animation. Replies [`Reply::Ok`].
    /// The stream keeps re-sending the last pose as a heartbeat while paused.
    StopAnim,
    /// The loaded character's name, as [`Reply::Text`].
    GetCharName,
    /// The streamed joints in id order, as [`Reply::Joints`].
    GetMotorJoints,
    /// Every joint's kind, axis and limits in id order, as [`Reply::JointModel`]. Ask
    /// once per connection (and again after `LoadChar`); poses carry only positions.
    GetJointModel,
    /// Load a different `.glb` character.
    LoadChar {
        /// Path to the `.glb` file, as seen by the server.
        path: String,
    },
    /// Set the look-at target; replies with the stored target as [`Reply::Vec3`].
    LookAt { x: f64, y: f64, z: f64 },
    /// Set the point-at target; replies with the stored target as [`Reply::Vec3`].
    PointAt { x: f64, y: f64, z: f64 },
}

/// The server's answer to a [`Request`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "type")]
pub enum Reply {
    /// Success with nothing to return.
    Ok,
    /// A string result.
    Text { value: String },
    /// The streamed joints, in id order.
    Joints { joints: Vec<JointInfo> },
    /// The full joint model, in id order.
    JointModel { joints: Vec<JointSpec> },
    /// A 3-D point.
    Vec3 { x: f64, y: f64, z: f64 },
    /// The request failed or could not be decoded. Branch on `code`; `detail` is
    /// human-readable context for logs only.
    Error { code: ErrorCode, detail: String },
}

/// What went wrong with a request. Clients branch on this, never on [`Reply::Error`]'s
/// `detail` text.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
pub enum ErrorCode {
    /// The bytes were not a valid msgpack [`Request`].
    InvalidRequest,
    /// `LoadChar`: the file could not be read or is not valid glTF.
    LoadImport,
    /// `LoadChar`: the file's `UNSTR_robotics` joint model is invalid.
    LoadModel,
    /// `LoadChar`: an animation channel has no keyframe times.
    LoadMissingKeyframeTimes,
    /// `LoadChar`: the file has neither a joint model nor any animated joint.
    LoadNoJoints,
    /// `LoadChar`: the robot has more joints than a ledger frame holds.
    LoadTooManyJoints,
    /// `LoadChar`: the animation moves a joint about a different axis than its model.
    LoadAxisMismatch,
}

impl From<&crate::loader::LoadError> for ErrorCode {
    fn from(e: &crate::loader::LoadError) -> Self {
        use crate::loader::LoadError;
        match e {
            LoadError::Read { .. } | LoadError::Import(_) => Self::LoadImport,
            LoadError::Model(_) => Self::LoadModel,
            LoadError::MissingKeyframeTimes { .. } => Self::LoadMissingKeyframeTimes,
            LoadError::NoJoints => Self::LoadNoJoints,
            LoadError::TooManyJoints { .. } => Self::LoadTooManyJoints,
            LoadError::AxisMismatch { .. } => Self::LoadAxisMismatch,
        }
    }
}

impl Reply {
    /// An error reply: the typed `code`, with `error`'s full message chain as `detail`.
    #[must_use]
    pub fn error(code: ErrorCode, error: &dyn std::error::Error) -> Self {
        Self::Error {
            code,
            detail: crate::error_chain(error),
        }
    }
}

/// One streamed joint: its index into [`Pose::angles`] and its exact glTF node name.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
pub struct JointInfo {
    /// Index into [`Pose::angles`].
    pub id: u32,
    /// The glTF node this joint rotates.
    pub name: String,
}

/// How a joint moves.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
pub enum JointKind {
    /// Rotates about its axis between `lower` and `upper` (radians).
    Revolute,
    /// Rotates about its axis without limits.
    Continuous,
    /// Slides along its axis between `lower` and `upper` (metres).
    Prismatic,
}

impl From<crate::types::JointKind> for JointKind {
    fn from(kind: crate::types::JointKind) -> Self {
        match kind {
            crate::types::JointKind::Revolute => Self::Revolute,
            crate::types::JointKind::Continuous => Self::Continuous,
            crate::types::JointKind::Prismatic => Self::Prismatic,
        }
    }
}

/// A joint that copies another: `position = multiplier * position[joint] + offset`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct MimicSpec {
    /// Id of the joint being copied.
    pub joint: u32,
    pub multiplier: f64,
    pub offset: f64,
}

/// One joint of the loaded robot.
///
/// Joint `id` is moved by `Pose::angles[id]` about (or along) `axis`, from its zero
/// pose. The glTF node it moves is `node`, so a client poses its copy of the `.glb` with
/// this plus the node's rest transform.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct JointSpec {
    /// Index into [`Pose::angles`].
    pub id: u32,
    /// The joint's name (the URDF joint, or the animated node when inferred).
    pub name: String,
    /// The glTF node this joint moves.
    pub node: String,
    pub kind: JointKind,
    /// Unit axis in the node's rest frame.
    pub axis: [f64; 3],
    /// Lowest position (radians or metres); `-inf` when unlimited.
    pub lower: f64,
    /// Highest position; `+inf` when unlimited.
    pub upper: f64,
    /// Speed limit; 0 when unknown.
    pub velocity: f64,
    /// Effort limit; 0 when unknown.
    pub effort: f64,
    /// Set when this joint copies another.
    pub mimic: Option<MimicSpec>,
    /// Set when this joint has a motor encoder (from the robot glb).
    pub encoder: Option<EncoderSpec>,
}

/// A joint's motor encoder: `angle = direction · wrap(count / range · 360° − zero_deg)`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct EncoderSpec {
    /// Counts per full turn (360°).
    pub range: f64,
    /// Encoder angle, in degrees, at the joint's zero pose.
    pub zero_deg: f64,
    /// `1` or `-1`.
    pub direction: i8,
}

impl JointSpec {
    /// The wire form of joint `id`.
    #[must_use]
    pub fn from_def(id: usize, def: &crate::types::JointDef) -> Self {
        let id32 = |i: usize| u32::try_from(i).unwrap_or(u32::MAX);
        Self {
            id: id32(id),
            name: def.name.clone(),
            node: def.node_name.clone(),
            kind: def.kind.into(),
            axis: [def.axis.x, def.axis.y, def.axis.z],
            lower: def.lower,
            upper: def.upper,
            velocity: def.velocity,
            effort: def.effort,
            mimic: def.mimic.map(|m| MimicSpec {
                joint: id32(m.joint),
                multiplier: m.multiplier,
                offset: m.offset,
            }),
            encoder: def.encoder.map(|e| EncoderSpec {
                range: e.range,
                zero_deg: e.zero_deg,
                direction: e.direction,
            }),
        }
    }
}

/// One frame of the joint stream.
///
/// Each angle is a **signed position about (or along) the joint's axis, relative to its
/// rest pose**: radians, or metres for a prismatic joint. Clients get the axes once from
/// [`Request::GetJointModel`] and the rest poses from the same `.glb`, so only the
/// positions travel.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct Pose {
    /// Pose number from the ledger, starting at 1 (one per clock tick). A repeat is a
    /// heartbeat re-send while nothing changed (for example while paused); a gap means
    /// poses were missed.
    pub seq: u64,
    /// Ledger clock time in microseconds since the timer started, excluding pauses
    /// (`Clock::elapsed_us` from [`crate::timer::clock`]). Signed so time differences
    /// can be negative; it holds ~292,000 years.
    pub t: i64,
    /// Signed joint positions (radians, or metres for prismatic joints), indexed by
    /// joint id ([`JointSpec::id`]): what `bot` commands.
    pub angles: Vec<f64>,
    /// Measured positions from the motor encoders, indexed like `angles`. `NaN` where a
    /// joint has no reading, or the readings are stale (older than 0.5 s). Empty from
    /// servers that predate encoders.
    #[serde(default)]
    pub measured: Vec<f64>,
}

/// Encode a message as msgpack with named fields.
///
/// # Errors
///
/// Returns an error if the value cannot be serialized (not possible for the types here).
pub fn encode<T: Serialize>(value: &T) -> Result<Vec<u8>, rmp_serde::encode::Error> {
    rmp_serde::to_vec_named(value)
}

/// Decode a msgpack message.
///
/// # Errors
///
/// Returns an error if the bytes are not valid msgpack for `T`.
pub fn decode<T: DeserializeOwned>(bytes: &[u8]) -> Result<T, rmp_serde::decode::Error> {
    rmp_serde::from_slice(bytes)
}

/// The whole protocol as one JSON Schema document (draft 2020-12).
///
/// - `$defs` holds [`Request`], [`Reply`], [`Pose`] and [`JointInfo`]. Each enum is a
///   `oneOf` whose variants are titled with their `"type"` tag, so code generators name
///   them `LookAt` rather than `Request9`.
/// - `x-constants` holds the ports and the stream topic (`POSE_TOPIC` as UTF-8 text), so
///   clients take those from Rust too.
///
/// # Panics
///
/// Panics if [`POSE_TOPIC`] is not UTF-8 (it is a constant ASCII string).
#[must_use]
pub fn json_schema() -> serde_json::Value {
    let mut generator = schemars::SchemaGenerator::default();
    generator.subschema_for::<Request>();
    generator.subschema_for::<Reply>();
    generator.subschema_for::<Pose>();
    let mut defs = generator.take_definitions(true);

    for def in defs.values_mut() {
        let Some(variants) = def.get_mut("oneOf").and_then(|v| v.as_array_mut()) else {
            continue;
        };
        for variant in variants {
            if let Some(tag) = variant.pointer("/properties/type/const").cloned() {
                variant["title"] = tag;
            }
        }
    }

    serde_json::json!({
        "$schema": "https://json-schema.org/draft/2020-12/schema",
        "title": "Protocol",
        "description": "bot wire protocol. Generated from bot/kits/visualization/protocol.rs; do not edit.",
        "x-constants": {
            "RPC_PORT": RPC_PORT,
            "STREAM_PORT": STREAM_PORT,
            "POSE_TOPIC": std::str::from_utf8(POSE_TOPIC).expect("POSE_TOPIC is ASCII"),
        },
        "$defs": defs,
    })
}

/// [`json_schema`] as the exact text committed at [`SCHEMA_PATH`].
///
/// # Panics
///
/// Never in practice: a `serde_json::Value` always serializes.
#[must_use]
pub fn json_schema_text() -> String {
    let mut text = serde_json::to_string_pretty(&json_schema()).expect("schema serializes");
    text.push('\n');
    text
}
