//! Robot loader: reads a robot `.glb` and uses as much of it as the file contains.
//!
//! | Part of the file | What it gives |
//! |---|---|
//! | `UNSTR_robotics` + `KHR_physics_rigid_bodies` joints (written by `to_gltf`) | The **joint model**: one joint per movable URDF joint, in URDF order, with its kind, axis, limits and mimic relation. |
//! | Rotation and translation animation channels | **Keyframes** for those joints. Without a joint model, the rotation channels *are* the joints: one per animated node, with the axis inferred by the rule in [`crate::kinematics`]. |
//! | The node tree | Rest poses for forward kinematics. |
//!
//! A channel drives the joint whose child-link node it animates. When the animation
//! comes from a separate file (`anim`), nodes are matched by name instead of index.
//!
//! With both a joint model and an animation, each rotation channel's inferred axis must
//! agree with the model's axis (within [`MAX_AXIS_ERROR_DEG`]); the channel's angles are
//! flipped when the two point opposite ways, so positions always follow the model's
//! sign convention.

use std::collections::HashMap;
use std::path::Path;

use gltf::animation::util::ReadOutputs;
use nalgebra::{Unit, UnitQuaternion, Vector3};

use crate::kinematics::{joint_axis, quat_from_xyzw, Kinematics};
use crate::ledger::JointFrame;
use crate::types::{AnimJoint, Animation, Encoder, Joint, JointDef, JointKind, Mimic};

/// Largest angle (degrees) allowed between a channel's inferred axis and the model's.
pub const MAX_AXIS_ERROR_DEG: f64 = 2.0;

/// Why a robot could not be loaded.
#[derive(Debug, thiserror::Error)]
pub enum LoadError {
    /// The file could not be read.
    #[error("could not read {path}")]
    Read {
        /// The file that failed.
        path: std::path::PathBuf,
        /// The underlying error.
        #[source]
        source: std::io::Error,
    },
    /// The file is not valid glTF.
    #[error("could not import the glTF file")]
    Import(#[from] gltf::Error),
    /// The file has `UNSTR_robotics` data, but it is invalid.
    #[error("could not read the robot's joint model")]
    Model(#[from] to_gltf::ConvertError),
    /// An animation channel has no keyframe times.
    #[error("animation channel for node '{node}' has no keyframe times")]
    MissingKeyframeTimes {
        /// The glTF node the channel animates.
        node: String,
    },
    /// The file has neither a joint model nor any animated joint.
    #[error("the file has no joints: no UNSTR_robotics joint model and no rotation animation")]
    NoJoints,
    /// More joints than a ledger [`JointFrame`] can hold.
    #[error("the robot has {found} joints; a JointFrame holds at most {capacity}")]
    TooManyJoints {
        /// Joints in the file.
        found: usize,
        /// [`JointFrame::CAPACITY`].
        capacity: usize,
    },
    /// An animation moves a joint about (or along) a different axis than the model says.
    #[error("the animation moves joint '{joint}' {degrees:.1}° off its model axis")]
    AxisMismatch {
        /// The joint whose channel disagrees.
        joint: String,
        /// Angle between the animated and the model axis.
        degrees: f64,
    },
}

/// Something the loader skipped. Never silent: `bot` prints these at startup.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
pub enum LoadWarning {
    /// An animated node is not the child link of any joint.
    #[error("animated node '{node}' is not moved by any joint; its channel is ignored")]
    UnmatchedChannel { node: String },
    /// A channel that doesn't fit its joint, such as a rotation on a prismatic joint.
    #[error("animation channel for node '{node}' ignored: {reason}")]
    IgnoredChannel { node: String, reason: &'static str },
    /// A joint kind the stream can't express; the joint is held fixed.
    #[error("joint '{joint}' is {kind}, which is not supported; it is held fixed")]
    UnsupportedJoint { joint: String, kind: String },
    /// A mimic joint names a joint that isn't in the model.
    #[error("joint '{joint}' mimics unknown joint '{master}'; the mimic is ignored")]
    UnknownMimic { joint: String, master: String },
}

/// Where the joint model came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ModelSource {
    /// The file's `UNSTR_robotics` data (axes and limits from the URDF).
    Robotics,
    /// Inferred from the animation (axes only; no limits).
    Animation,
}

/// A loaded robot.
pub struct Loaded {
    /// Keyframes, one entry per joint (empty for joints that aren't animated).
    pub animation: Animation,
    pub kinematics: Kinematics,
    /// The joints, indexed by id.
    pub joints: Vec<JointDef>,
    pub source: ModelSource,
    /// How many joints have keyframes.
    pub animated: usize,
    pub warnings: Vec<LoadWarning>,
}

/// Load a robot from `path`, taking the animation from `anim` instead when given.
///
/// # Errors
///
/// A [`LoadError`] saying which step failed.
pub fn load_robot(path: &Path, anim: Option<&Path>) -> Result<Loaded, LoadError> {
    let bytes = read(path)?;
    let (doc, buffers, _images) = gltf::import_slice(&bytes)?;
    let mut kinematics = Kinematics::from_document(&doc);
    let mut warnings = Vec::new();

    let model =
        match to_gltf::glb_to_urdf::convert(&bytes, &to_gltf::glb_to_urdf::Options::default()) {
            Ok(out) => Some(model_joints(&out, &kinematics, &mut warnings)),
            Err(to_gltf::ConvertError::NotARobot) => None,
            Err(e) => return Err(e.into()),
        };

    // Animation channels, from this file or a separate one.
    let (channels, anim_names, same_file) = match anim {
        None => {
            let (channels, names) = read_channels(&doc, &buffers, &mut warnings)?;
            (channels, names, true)
        }
        Some(anim_path) => {
            let (anim_doc, anim_buffers, _) = gltf::import_slice(read(anim_path)?)?;
            let (channels, names) = read_channels(&anim_doc, &anim_buffers, &mut warnings)?;
            (channels, names, false)
        }
    };
    // The node in *this* file that each channel animates.
    let target = |c: &Channel| {
        if same_file {
            Some(c.node)
        } else {
            kinematics.node(&c.name)
        }
    };

    let source = if model.is_some() {
        ModelSource::Robotics
    } else {
        ModelSource::Animation
    };
    let (joints, keyframes) = match model {
        Some(joints) => {
            let keyframes = map_channels(&joints, &channels, target, &mut warnings)?;
            (joints, keyframes)
        }
        None => infer_joints(&kinematics, &channels, target, &mut warnings),
    };

    if joints.is_empty() && source == ModelSource::Animation {
        return Err(LoadError::NoJoints);
    }
    if joints.len() > JointFrame::CAPACITY {
        return Err(LoadError::TooManyJoints {
            found: joints.len(),
            capacity: JointFrame::CAPACITY,
        });
    }
    for (id, joint) in joints.iter().enumerate() {
        kinematics.set_joint(joint.node, joint.axis, id, joint.kind.slides());
    }

    let duration = keyframes
        .iter()
        .filter_map(|k| k.last())
        .map(|k| f64::from(k.t))
        .fold(0.0, f64::max);
    let animated = keyframes.iter().filter(|k| !k.is_empty()).count();
    let animation = Animation {
        name: match anim_names.as_slice() {
            [] => "none".to_string(),
            [one] => one.clone(),
            many => format!("{} animations", many.len()),
        },
        duration,
        joints: joints
            .iter()
            .zip(keyframes)
            .map(|(j, keyframes)| AnimJoint {
                name: j.node_name.clone(),
                node: j.node,
                keyframes,
            })
            .collect(),
    };
    Ok(Loaded {
        animation,
        kinematics,
        joints,
        source,
        animated,
        warnings,
    })
}

/// Load a robot and its own animation: [`load_robot`] without a separate animation file.
///
/// # Errors
///
/// A [`LoadError`] saying which step failed.
pub fn load_character(path: &Path) -> Result<(Animation, Kinematics), LoadError> {
    load_robot(path, None).map(|l| (l.animation, l.kinematics))
}

fn read(path: &Path) -> Result<Vec<u8>, LoadError> {
    std::fs::read(path).map_err(|source| LoadError::Read {
        path: path.to_path_buf(),
        source,
    })
}

/// One animation channel, in the coordinates of the file it came from.
struct Channel {
    /// glTF node index in the animation's file.
    node: usize,
    /// That node's name.
    name: String,
    /// That node's rest pose in the animation's file.
    rest_r: UnitQuaternion<f64>,
    rest_t: Vector3<f64>,
    times: Vec<f32>,
    values: Values,
}

enum Values {
    Rotations(Vec<UnitQuaternion<f64>>),
    Translations(Vec<Vector3<f64>>),
}

/// Every rotation and translation channel, in animation then channel order, plus the
/// animation names. A node animated twice the same way keeps its first channel.
fn read_channels(
    doc: &gltf::Document,
    buffers: &[gltf::buffer::Data],
    warnings: &mut Vec<LoadWarning>,
) -> Result<(Vec<Channel>, Vec<String>), LoadError> {
    let mut channels: Vec<Channel> = Vec::new();
    let mut names = Vec::new();
    for anim in doc.animations() {
        names.push(anim.name().unwrap_or("unnamed").to_string());
        for channel in anim.channels() {
            let node = channel.target().node();
            let name = node.name().unwrap_or_default().to_string();
            let reader = channel.reader(|buf| Some(&buffers[buf.index()]));
            let values = match reader.read_outputs() {
                Some(ReadOutputs::Rotations(r)) => {
                    Values::Rotations(r.into_f32().map(quat_from_xyzw).collect())
                }
                Some(ReadOutputs::Translations(t)) => {
                    Values::Translations(t.map(|v| Vector3::new(v[0], v[1], v[2]).cast()).collect())
                }
                _ => continue, // scale and morph weights don't move joints
            };
            let duplicate = channels.iter().any(|c| {
                c.node == node.index()
                    && matches!(
                        (&c.values, &values),
                        (Values::Rotations(_), Values::Rotations(_))
                            | (Values::Translations(_), Values::Translations(_))
                    )
            });
            if duplicate {
                warnings.push(LoadWarning::IgnoredChannel {
                    node: name,
                    reason: "the node is already animated this way",
                });
                continue;
            }
            let times = reader
                .read_inputs()
                .ok_or_else(|| LoadError::MissingKeyframeTimes { node: name.clone() })?
                .collect();
            let (t, r, _) = node.transform().decomposed();
            channels.push(Channel {
                node: node.index(),
                name,
                rest_r: quat_from_xyzw(r),
                rest_t: Vector3::new(t[0], t[1], t[2]).cast(),
                times,
                values,
            });
        }
    }
    Ok((channels, names))
}

/// The movable joints of a `to_gltf` robot, in URDF order.
fn model_joints(
    out: &to_gltf::glb_to_urdf::Output,
    kinematics: &Kinematics,
    warnings: &mut Vec<LoadWarning>,
) -> Vec<JointDef> {
    use urdf_rs::JointType;

    let mut joints = Vec::new();
    let mut mimics = Vec::new();
    for j in &out.robot.joints {
        let kind = match &j.joint_type {
            JointType::Revolute => JointKind::Revolute,
            JointType::Continuous => JointKind::Continuous,
            JointType::Prismatic => JointKind::Prismatic,
            JointType::Fixed => continue,
            other => {
                warnings.push(LoadWarning::UnsupportedJoint {
                    joint: j.name.clone(),
                    kind: format!("{other:?}").to_lowercase(),
                });
                continue;
            }
        };
        let Some(&node) = out.link_nodes.get(&j.child.link) else {
            continue; // the reader always records child links; nothing to move otherwise
        };
        let axis =
            Unit::try_new(Vector3::from(j.axis.xyz.0), 1e-12).unwrap_or_else(Vector3::x_axis); // URDF's default axis
        let (lower, upper) = match kind {
            JointKind::Continuous => (f64::NEG_INFINITY, f64::INFINITY),
            _ => (j.limit.lower, j.limit.upper),
        };
        mimics.push(j.mimic.clone());
        joints.push(JointDef {
            name: j.name.clone(),
            node,
            node_name: kinematics.nodes[node].name.clone(),
            kind,
            axis,
            lower,
            upper,
            velocity: j.limit.velocity,
            effort: j.limit.effort,
            mimic: None,
            encoder: out.encoders.get(&j.name).map(|e| Encoder {
                range: e.range,
                zero_deg: e.zero_deg,
                direction: e.direction,
            }),
        });
    }

    // Mimic masters are joint names; resolve them to ids now that every id is known.
    let ids: HashMap<String, usize> = joints
        .iter()
        .enumerate()
        .map(|(i, j)| (j.name.clone(), i))
        .collect();
    for (joint, mimic) in joints.iter_mut().zip(mimics) {
        let Some(m) = mimic else { continue };
        match ids.get(&m.joint) {
            Some(&id) => {
                joint.mimic = Some(Mimic {
                    joint: id,
                    multiplier: m.multiplier.unwrap_or(1.0),
                    offset: m.offset.unwrap_or(0.0),
                });
            }
            None => warnings.push(LoadWarning::UnknownMimic {
                joint: joint.name.clone(),
                master: m.joint,
            }),
        }
    }
    joints
}

/// Keyframes for each model joint, taken from the channels that animate its node.
fn map_channels(
    joints: &[JointDef],
    channels: &[Channel],
    target: impl Fn(&Channel) -> Option<usize>,
    warnings: &mut Vec<LoadWarning>,
) -> Result<Vec<Vec<Joint>>, LoadError> {
    let by_node: HashMap<usize, usize> = joints
        .iter()
        .enumerate()
        .map(|(id, j)| (j.node, id))
        .collect();
    let mut keyframes: Vec<Vec<Joint>> = vec![Vec::new(); joints.len()];

    for channel in channels {
        let Some(id) = target(channel).and_then(|n| by_node.get(&n).copied()) else {
            warnings.push(LoadWarning::UnmatchedChannel {
                node: channel.name.clone(),
            });
            continue;
        };
        let joint = &joints[id];
        let positions = match (&channel.values, joint.kind.slides()) {
            (Values::Rotations(rotations), false) => {
                let Some((axis, angles)) = joint_axis(&channel.rest_r, rotations) else {
                    continue; // never moves
                };
                let sign = check_axis(joint, &axis)?;
                angles.into_iter().map(|a| a * sign).collect()
            }
            (Values::Translations(translations), true) => {
                // The joint slides along its axis, which lives in the node's rest frame.
                let along = channel.rest_r * joint.axis;
                let offsets: Vec<Vector3<f64>> =
                    translations.iter().map(|t| t - channel.rest_t).collect();
                if let Some(furthest) = offsets.iter().max_by(|a, b| a.norm().total_cmp(&b.norm()))
                {
                    if let Some(direction) = Unit::try_new(*furthest, 1e-9) {
                        check_axis(joint, &(channel.rest_r.inverse() * direction))?;
                    }
                }
                offsets.iter().map(|d| d.dot(&along)).collect::<Vec<f64>>()
            }
            (Values::Rotations(_), true) => {
                warnings.push(LoadWarning::IgnoredChannel {
                    node: channel.name.clone(),
                    reason: "a rotation on a prismatic joint",
                });
                continue;
            }
            (Values::Translations(_), false) => {
                warnings.push(LoadWarning::IgnoredChannel {
                    node: channel.name.clone(),
                    reason: "a translation on a rotating joint",
                });
                continue;
            }
        };
        keyframes[id] = to_keyframes(&channel.times, positions);
    }
    Ok(keyframes)
}

/// `+1` or `-1`: the sign that turns positions about `inferred` into positions about the
/// model axis. Fails when the two axes aren't parallel.
fn check_axis(joint: &JointDef, inferred: &Unit<Vector3<f64>>) -> Result<f64, LoadError> {
    let dot = inferred.dot(&joint.axis);
    let degrees = dot.abs().min(1.0).acos().to_degrees();
    if degrees > MAX_AXIS_ERROR_DEG {
        return Err(LoadError::AxisMismatch {
            joint: joint.name.clone(),
            degrees,
        });
    }
    Ok(if dot < 0.0 { -1.0 } else { 1.0 })
}

/// Without a joint model: every rotation channel that moves becomes a continuous joint
/// about its inferred axis.
fn infer_joints(
    kinematics: &Kinematics,
    channels: &[Channel],
    target: impl Fn(&Channel) -> Option<usize>,
    warnings: &mut Vec<LoadWarning>,
) -> (Vec<JointDef>, Vec<Vec<Joint>>) {
    let mut joints = Vec::new();
    let mut keyframes = Vec::new();
    for channel in channels {
        let Values::Rotations(rotations) = &channel.values else {
            continue; // translations need a joint model to say which way a joint slides
        };
        let Some(node) = target(channel) else {
            warnings.push(LoadWarning::UnmatchedChannel {
                node: channel.name.clone(),
            });
            continue;
        };
        let Some((axis, angles)) = joint_axis(&channel.rest_r, rotations) else {
            continue; // never moves
        };
        joints.push(JointDef {
            name: channel.name.clone(),
            node,
            node_name: kinematics.nodes[node].name.clone(),
            kind: JointKind::Continuous,
            axis,
            lower: f64::NEG_INFINITY,
            upper: f64::INFINITY,
            velocity: 0.0,
            effort: 0.0,
            mimic: None,
            encoder: None,
        });
        keyframes.push(to_keyframes(&channel.times, angles));
    }
    (joints, keyframes)
}

fn to_keyframes(times: &[f32], positions: Vec<f64>) -> Vec<Joint> {
    times
        .iter()
        .zip(positions)
        // Keyframes are stored as f32, like the glTF source.
        .map(|(&t, position)| {
            #[allow(clippy::cast_possible_truncation)]
            let rpos = position as f32;
            Joint { rpos, t }
        })
        .collect()
}
