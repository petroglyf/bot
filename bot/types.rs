//! Core animation data types.

/// A single joint keyframe: a signed angle at a given time.
#[derive(Debug, Clone, Copy)]
pub struct Joint {
    /// Signed rotation in radians about the joint's axis, relative to its rest pose.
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
    /// Time-ordered keyframes.
    pub keyframes: Vec<Joint>,
}

/// A loaded animation: name, total duration, and per-joint trajectories. A joint's index
/// in `joints` is its stream id.
#[derive(Debug, Clone)]
pub struct Animation {
    pub name: String,
    /// Duration in seconds.
    pub duration: f64,
    pub joints: Vec<AnimJoint>,
}
