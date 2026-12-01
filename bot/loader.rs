//! glTF character loader: reads every animation's rotation channels and the kinematic
//! model from a `.glb` file.
//!
//! Exporters such as Blender often write one animation per joint (`nao.glb` has 13), so
//! the channels of **all** animations are merged into one [`Animation`]. Each animated
//! node becomes a streamed joint whose keyframes are signed angles about a fixed axis;
//! see [`crate::kinematics`] for the rule.

use std::path::Path;

use gltf::animation::util::ReadOutputs;

use crate::kinematics::{joint_axis, quat_from_xyzw, Kinematics};
use crate::ledger::JointFrame;
use crate::types::{AnimJoint, Animation, Joint};

/// Why a character could not be loaded.
#[derive(Debug, thiserror::Error)]
pub enum LoadError {
    /// The file could not be read or is not valid glTF.
    #[error("could not import the glTF file")]
    Import(#[from] gltf::Error),
    /// A rotation channel has no keyframe times.
    #[error("animation channel for node '{node}' has no keyframe times")]
    MissingKeyframeTimes {
        /// The glTF node the channel animates.
        node: String,
    },
    /// No node is animated by a rotation channel.
    #[error("the file has no rotation animation")]
    NoRotationAnimation,
    /// More animated joints than a ledger [`JointFrame`] can hold.
    #[error("the file animates {found} joints; a JointFrame holds at most {capacity}")]
    TooManyJoints {
        /// Animated joints in the file.
        found: usize,
        /// [`JointFrame::CAPACITY`].
        capacity: usize,
    },
}

/// Loads a character from a `.glb` file.
///
/// Joints are numbered in glTF animation order, then channel order. Nodes that never
/// move from their rest rotation are skipped, and a node animated twice keeps its first
/// channel.
///
/// # Errors
///
/// A [`LoadError`] saying which step failed.
pub fn load_character(path: &Path) -> Result<(Animation, Kinematics), LoadError> {
    let (doc, buffers, _images) = gltf::import(path)?;

    let mut kinematics = Kinematics::from_document(&doc);
    let mut joints: Vec<AnimJoint> = Vec::new();
    let mut duration: f64 = 0.0;
    let mut names: Vec<&str> = Vec::new();

    for anim in doc.animations() {
        names.push(anim.name().unwrap_or("unnamed"));

        for channel in anim.channels() {
            let node = channel.target().node();
            let reader = channel.reader(|buf| Some(&buffers[buf.index()]));

            // Robot joints only rotate; translation and scale channels are ignored.
            let Some(ReadOutputs::Rotations(rots)) = reader.read_outputs() else {
                continue;
            };
            if joints.iter().any(|j| j.node == node.index()) {
                eprintln!(
                    "warning: node '{}' is animated twice; keeping the first",
                    node.name().unwrap_or("")
                );
                continue;
            }

            let times: Vec<f32> = reader
                .read_inputs()
                .ok_or_else(|| LoadError::MissingKeyframeTimes {
                    node: node.name().unwrap_or_default().to_string(),
                })?
                .collect();
            let rotations: Vec<_> = rots.into_f32().map(quat_from_xyzw).collect();

            let rest = kinematics.nodes[node.index()].rest_r;
            let Some((axis, angles)) = joint_axis(&rest, &rotations) else {
                continue; // never moves
            };

            if let Some(&last) = times.last() {
                duration = duration.max(f64::from(last));
            }

            let id = joints.len();
            kinematics.set_joint(node.index(), axis, id);
            joints.push(AnimJoint {
                name: node.name().unwrap_or_default().to_string(),
                node: node.index(),
                keyframes: times
                    .iter()
                    .zip(angles)
                    // Keyframes are stored as f32, like the glTF source.
                    .map(|(&t, angle)| {
                        #[allow(clippy::cast_possible_truncation)]
                        let rpos = angle as f32;
                        Joint { rpos, t }
                    })
                    .collect(),
            });
        }
    }

    if joints.is_empty() {
        return Err(LoadError::NoRotationAnimation);
    }
    if joints.len() > JointFrame::CAPACITY {
        return Err(LoadError::TooManyJoints {
            found: joints.len(),
            capacity: JointFrame::CAPACITY,
        });
    }

    let name = match names.as_slice() {
        [one] => (*one).to_string(),
        many => format!("{} animations", many.len()),
    };
    Ok((
        Animation {
            name,
            duration,
            joints,
        },
        kinematics,
    ))
}
