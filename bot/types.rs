//! Core robot and animation data types.

use nalgebra::{Unit, Vector3};

use crate::ledger::{joint_kind, JointSpec};

/// How a joint moves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointKind {
    /// Rotates about its axis between limits.
    Revolute,
    /// Rotates about its axis without limits.
    Continuous,
    /// Slides along its axis between limits.
    Prismatic,
}

impl JointKind {
    /// The [`joint_kind`] code stored in the ledger.
    #[must_use]
    pub const fn code(self) -> u64 {
        match self {
            Self::Revolute => joint_kind::REVOLUTE,
            Self::Continuous => joint_kind::CONTINUOUS,
            Self::Prismatic => joint_kind::PRISMATIC,
        }
    }

    /// Whether the joint translates rather than rotates.
    #[must_use]
    pub const fn slides(self) -> bool {
        matches!(self, Self::Prismatic)
    }
}

/// A joint that copies another: `position = multiplier * position[joint] + offset`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mimic {
    /// Id of the joint being copied.
    pub joint: usize,
    pub multiplier: f64,
    pub offset: f64,
}

/// One joint of the loaded robot. Its index in the joint list is its id, which indexes
/// stream poses and the ledger's `JointFrame`/`JointModel`.
#[derive(Clone, Debug, PartialEq)]
pub struct JointDef {
    /// The URDF joint name, or the animated node's name when the joint was inferred.
    pub name: String,
    /// The glTF node this joint moves (its child link).
    pub node: usize,
    /// That node's exact name.
    pub node_name: String,
    pub kind: JointKind,
    /// Unit axis in the node's rest frame.
    pub axis: Unit<Vector3<f64>>,
    /// Lowest position (radians or metres); `-inf` when unlimited.
    pub lower: f64,
    /// Highest position; `+inf` when unlimited.
    pub upper: f64,
    /// Speed limit; 0 when unknown.
    pub velocity: f64,
    /// Effort limit; 0 when unknown.
    pub effort: f64,
    pub mimic: Option<Mimic>,
}

impl JointDef {
    /// The fixed-size ledger form.
    #[must_use]
    pub fn spec(&self) -> JointSpec {
        JointSpec {
            kind: self.kind.code(),
            axis: [self.axis.x, self.axis.y, self.axis.z],
            lower: self.lower,
            upper: self.upper,
            velocity: self.velocity,
            effort: self.effort,
            mimic: self
                .mimic
                .map_or(-1, |m| i64::try_from(m.joint).unwrap_or(i64::MAX)),
            multiplier: self.mimic.map_or(1.0, |m| m.multiplier),
            offset: self.mimic.map_or(0.0, |m| m.offset),
        }
    }
}

/// A single joint keyframe: a signed position at a given time.
#[derive(Debug, Clone, Copy)]
pub struct Joint {
    /// Signed position about (or along) the joint's axis, relative to its rest pose:
    /// radians, or metres for a prismatic joint.
    pub rpos: f32,
    /// Time in seconds.
    pub t: f32,
}

/// All keyframes for one streamed joint.
#[derive(Debug, Clone)]
pub struct AnimJoint {
    /// The exact glTF node name.
    pub name: String,
    /// The glTF node index.
    pub node: usize,
    /// Time-ordered keyframes; empty when the joint isn't animated (it stays at 0).
    pub keyframes: Vec<Joint>,
}

/// A loaded animation: name, total duration, and per-joint trajectories. A joint's index
/// in `joints` is its stream id; there is one entry per robot joint.
#[derive(Debug, Clone)]
pub struct Animation {
    pub name: String,
    /// Duration in seconds.
    pub duration: f64,
    pub joints: Vec<AnimJoint>,
}
