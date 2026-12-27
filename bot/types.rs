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

/// A joint's motor encoder (from the robot glb's `UNSTR_robotics`, written by `to_gltf`
/// from the URDF's `<encoder>` element).
///
/// The encoder counts within `range`, and the whole range is one turn.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Encoder {
    /// Counts per full turn (360°).
    pub range: f64,
    /// Encoder angle, in degrees, at the joint's zero pose.
    pub zero_deg: f64,
    /// `1` or `-1`: whether counts increase as the joint turns positively.
    pub direction: i8,
}

impl Encoder {
    /// The joint angle, in radians, for a raw `count`:
    /// `direction · wrap(count / range · 360° − zero_deg)`, wrapped into [−180°, 180°).
    #[must_use]
    pub fn angle(&self, count: i64) -> f64 {
        // Encoder counts are far below 2^53, so the conversion is exact.
        #[allow(clippy::cast_precision_loss)]
        let deg = count as f64 / self.range * 360.0 - self.zero_deg;
        let wrapped = (deg + 180.0).rem_euclid(360.0) - 180.0;
        f64::from(self.direction) * wrapped.to_radians()
    }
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
    /// How to read this joint's position from its motor encoder, if it has one.
    pub encoder: Option<Encoder>,
}

impl JointDef {
    /// This joint's measured position for a raw encoder `count`: radians, or `NaN` when
    /// it has no encoder or is prismatic (linear encoders aren't supported yet).
    #[must_use]
    pub fn measured(&self, count: i64) -> f64 {
        match (self.encoder, self.kind) {
            (Some(encoder), JointKind::Revolute | JointKind::Continuous) => encoder.angle(count),
            _ => f64::NAN,
        }
    }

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

#[cfg(test)]
mod tests {
    use super::*;

    const ENC: Encoder = Encoder {
        range: 4096.0,
        zero_deg: 180.0,
        direction: 1,
    };

    fn deg(rad: f64) -> f64 {
        rad.to_degrees()
    }

    #[test]
    fn encoder_counts_become_wrapped_signed_angles() {
        assert!(
            deg(ENC.angle(2048)).abs() < 1e-9,
            "half a turn minus 180° is the zero pose"
        );
        assert!((deg(ENC.angle(3072)) - 90.0).abs() < 1e-9);
        assert!((deg(ENC.angle(1024)) + 90.0).abs() < 1e-9);
        // 0 counts is -180°: the wrap is [-180, 180).
        assert!((deg(ENC.angle(0)) + 180.0).abs() < 1e-9);
        // Counts past the range wrap around.
        assert!((deg(ENC.angle(4096 + 3072)) - 90.0).abs() < 1e-9);
        let reversed = Encoder {
            direction: -1,
            ..ENC
        };
        assert!(
            (deg(reversed.angle(3072)) + 90.0).abs() < 1e-9,
            "direction flips the sign"
        );
    }

    #[test]
    fn only_rotating_joints_with_encoders_are_measured() {
        let mut joint = JointDef {
            name: "j".into(),
            node: 0,
            node_name: "n".into(),
            kind: JointKind::Revolute,
            axis: Unit::new_normalize(Vector3::x()),
            lower: -1.0,
            upper: 1.0,
            velocity: 0.0,
            effort: 0.0,
            mimic: None,
            encoder: Some(ENC),
        };
        assert!(joint.measured(3072).is_finite());
        joint.kind = JointKind::Prismatic;
        assert!(
            joint.measured(3072).is_nan(),
            "linear encoders aren't supported yet"
        );
        joint.kind = JointKind::Continuous;
        joint.encoder = None;
        assert!(joint.measured(3072).is_nan());
    }
}
