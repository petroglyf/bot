//! Kinematic model of a glTF robot: the node tree, each node's rest pose, and the
//! single axis of every joint.
//!
//! Joint axes come from the file's `UNSTR_robotics` joint model when it has one (see
//! [`crate::loader`]); otherwise they are inferred from the animation with the rule
//! below. Either way only signed joint positions travel on the wire: clients get the
//! axes once (`GetJointModel`) and the rest poses from the same `.glb`.
//!
//! # Joint rule (inferred axes)
//!
//! For a node with rest rotation `R` and animated rotations `q_k`:
//!
//! 1. Take the rotation relative to rest, `d_k = R⁻¹ ⊗ q_k`, in the `w ≥ 0` hemisphere.
//! 2. The joint axis is the direction of the `d_k` that rotates furthest, flipped so its
//!    largest-magnitude component is positive.
//! 3. Each keyframe's signed angle is `θ_k = 2·atan2(vec(d_k)·axis, w_k)`.
//!
//! The pose is rebuilt with `q = R ⊗ axis_angle(axis, θ)` ([`joint_rotation`]).
//! Node scale is ignored: robot links are rigid, and `nao.glb` has none.

use nalgebra::{Isometry3, Quaternion, Translation3, Unit, UnitQuaternion, Vector3};

/// Relative rotations smaller than this (radians) count as "no motion".
const MIN_MOTION: f64 = 1e-6;

/// One glTF node.
#[derive(Clone, Debug)]
pub struct Node {
    /// The exact glTF node name.
    pub name: String,
    /// Index of the parent node, or `None` for a scene root.
    pub parent: Option<usize>,
    /// Rest translation relative to the parent, in metres.
    pub rest_t: Vector3<f64>,
    /// Rest rotation relative to the parent.
    pub rest_r: UnitQuaternion<f64>,
    /// Set when this node is a streamed joint.
    pub joint: Option<JointAxis>,
}

/// The axis of a streamed joint.
#[derive(Clone, Copy, Debug)]
pub struct JointAxis {
    /// Rotation (or sliding) axis in the node's rest frame.
    pub axis: Unit<Vector3<f64>>,
    /// Index of this joint's position in a pose (the stream's joint id).
    pub id: usize,
    /// True for a prismatic joint: it translates along `axis` instead of rotating.
    pub slides: bool,
}

/// The kinematic model: every glTF node, indexed by its glTF node index.
#[derive(Clone, Debug, Default)]
pub struct Kinematics {
    /// All nodes; `nodes[i]` is glTF node `i`.
    pub nodes: Vec<Node>,
}

impl Kinematics {
    /// Build the node tree from a glTF document. Joints are attached afterwards with
    /// [`Kinematics::set_joint`].
    #[must_use]
    pub fn from_document(doc: &gltf::Document) -> Self {
        let mut nodes: Vec<Node> = doc
            .nodes()
            .map(|node| {
                let (t, r, _scale) = node.transform().decomposed();
                Node {
                    name: node.name().unwrap_or_default().to_string(),
                    parent: None,
                    rest_t: Vector3::new(t[0], t[1], t[2]).cast(),
                    rest_r: quat_from_xyzw(r),
                    joint: None,
                }
            })
            .collect();
        for node in doc.nodes() {
            for child in node.children() {
                nodes[child.index()].parent = Some(node.index());
            }
        }
        Self { nodes }
    }

    /// Mark node `node` as joint `id` rotating about `axis` (or sliding along it when
    /// `slides`).
    pub fn set_joint(&mut self, node: usize, axis: Unit<Vector3<f64>>, id: usize, slides: bool) {
        self.nodes[node].joint = Some(JointAxis { axis, id, slides });
    }

    /// Index of the node with this exact name.
    #[must_use]
    pub fn node(&self, name: &str) -> Option<usize> {
        self.nodes.iter().position(|n| n.name == name)
    }

    /// Transform of node `i` relative to its parent, for joint positions `pose`
    /// (indexed by joint id; missing positions count as 0).
    ///
    /// A rotating joint is `rest ⊗ axis_angle(axis, q)`; a sliding joint keeps its rest
    /// rotation and moves `q` along `axis` (expressed in its rest frame), as URDF does.
    #[must_use]
    pub fn local(&self, i: usize, pose: &[f64]) -> Isometry3<f64> {
        let node = &self.nodes[i];
        let rest = Isometry3::from_parts(Translation3::from(node.rest_t), node.rest_r);
        let Some(j) = node.joint else {
            return rest;
        };
        let q = pose.get(j.id).copied().unwrap_or(0.0);
        if j.slides {
            rest * Translation3::from(j.axis.into_inner() * q)
        } else {
            Isometry3::from_parts(
                Translation3::from(node.rest_t),
                joint_rotation(&node.rest_r, &j.axis, q),
            )
        }
    }

    /// Forward kinematics: the world transform of every node for joint angles `pose`.
    #[must_use]
    pub fn forward(&self, pose: &[f64]) -> Vec<Isometry3<f64>> {
        let mut world: Vec<Option<Isometry3<f64>>> = vec![None; self.nodes.len()];
        for i in 0..self.nodes.len() {
            self.resolve(i, pose, &mut world);
        }
        world.into_iter().map(Option::unwrap_or_default).collect()
    }

    /// Compute (and memoize) node `i`'s world transform. glTF lists parents in any order,
    /// so this walks up the tree on demand.
    fn resolve(
        &self,
        i: usize,
        pose: &[f64],
        world: &mut [Option<Isometry3<f64>>],
    ) -> Isometry3<f64> {
        if let Some(w) = world[i] {
            return w;
        }
        let local = self.local(i, pose);
        let w = match self.nodes[i].parent {
            Some(p) => self.resolve(p, pose, world) * local,
            None => local,
        };
        world[i] = Some(w);
        w
    }
}

/// A unit quaternion from glTF's `[x, y, z, w]` order.
#[must_use]
pub fn quat_from_xyzw(q: [f32; 4]) -> UnitQuaternion<f64> {
    UnitQuaternion::from_quaternion(Quaternion::new(q[3], q[0], q[1], q[2]).cast())
}

/// The joint rotation for signed angle `angle` about `axis`: `rest ⊗ axis_angle(axis, angle)`.
#[must_use]
pub fn joint_rotation(
    rest: &UnitQuaternion<f64>,
    axis: &Unit<Vector3<f64>>,
    angle: f64,
) -> UnitQuaternion<f64> {
    rest * UnitQuaternion::from_axis_angle(axis, angle)
}

/// Apply the joint rule to one animated node: returns its axis and the signed angle of
/// every keyframe, or `None` if the node never moves away from its rest rotation.
#[must_use]
pub fn joint_axis(
    rest: &UnitQuaternion<f64>,
    keyframes: &[UnitQuaternion<f64>],
) -> Option<(Unit<Vector3<f64>>, Vec<f64>)> {
    // Rotations relative to rest, in the w >= 0 hemisphere.
    let deltas: Vec<Quaternion<f64>> = keyframes
        .iter()
        .map(|q| {
            let d = (rest.inverse() * q).into_inner();
            if d.w < 0.0 {
                -d
            } else {
                d
            }
        })
        .collect();

    // The axis comes from the keyframe that rotates furthest.
    let furthest = deltas
        .iter()
        .max_by(|a, b| a.imag().norm().total_cmp(&b.imag().norm()))?;
    let v = furthest.imag();
    if 2.0 * v.norm().atan2(furthest.w) < MIN_MOTION {
        return None;
    }

    // Sign convention: the largest-magnitude component is positive (first wins ties).
    let mut largest = 0;
    for k in 1..3 {
        if v[k].abs() > v[largest].abs() {
            largest = k;
        }
    }
    let v = if v[largest] < 0.0 { -v } else { v };
    let axis = Unit::new_normalize(v);

    let angles = deltas
        .iter()
        .map(|d| 2.0 * d.imag().dot(&axis).atan2(d.w))
        .collect();
    Some((axis, angles))
}
