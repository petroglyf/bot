//! The subset of `KHR_physics_rigid_bodies` (Draft) and `KHR_implicit_shapes` (Release
//! Candidate) that URDF maps onto. Field names follow the specs exactly.
//!
//! Conventions from the specs: positions are in node space, `inertiaOrientation` rotates
//! from the principal-axis space to node space (glTF `[x, y, z, w]` order), limit axes
//! index the attachment node's own X/Y/Z, and cylinders and capsules run along local Y.

use serde::{Deserialize, Serialize};

/// Extension name for rigid bodies.
pub const PHYSICS: &str = "KHR_physics_rigid_bodies";
/// Extension name for primitive shapes.
pub const SHAPES: &str = "KHR_implicit_shapes";

// ── Node level ────────────────────────────────────────────────────────────────────

/// `nodes[i].extensions.KHR_physics_rigid_bodies`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct NodePhysics {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub motion: Option<Motion>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub collider: Option<Collider>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub joint: Option<NodeJoint>,
}

/// A dynamic rigid body (one URDF link with an `<inertial>`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Motion {
    /// kg.
    pub mass: f64,
    /// Node space, m.
    pub center_of_mass: [f64; 3],
    /// Principal moments, kg·m². Omitted when all moments are zero (a point mass); the
    /// spec reads a zero moment as infinite.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inertia_diagonal: Option<[f64; 3]>,
    /// Principal axes to node space, `[x, y, z, w]`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inertia_orientation: Option<[f64; 4]>,
}

/// A collision shape: exactly one of `shape` (implicit) or `mesh` (glTF mesh index).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Collider {
    pub geometry: Geometry,
}

/// Collider geometry.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Geometry {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shape: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mesh: Option<usize>,
}

/// A joint between this node's frame and `connected_node`'s frame.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct NodeJoint {
    pub connected_node: usize,
    /// Index into the document's `physicsJoints`.
    pub joint: usize,
}

// ── Document level ────────────────────────────────────────────────────────────────

/// `extensions.KHR_physics_rigid_bodies` on the document.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct DocumentPhysics {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub physics_joints: Vec<PhysicsJoint>,
}

/// One joint description: the limits that remove degrees of freedom.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PhysicsJoint {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub limits: Vec<Limit>,
}

/// Restricts translation along (`linear_axes`) or rotation about (`angular_axes`) the
/// attachment frame's axes (0 = X, 1 = Y, 2 = Z). An omitted bound is unbounded.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Limit {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub linear_axes: Option<Vec<u8>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub angular_axes: Option<Vec<u8>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max: Option<f64>,
}

impl Limit {
    /// Lock translation along `axes` (`min = max = 0`).
    #[must_use]
    pub fn lock_linear(axes: &[u8]) -> Self {
        Self {
            linear_axes: Some(axes.to_vec()),
            min: Some(0.0),
            max: Some(0.0),
            ..Self::default()
        }
    }

    /// Lock rotation about `axes` (`min = max = 0`).
    #[must_use]
    pub fn lock_angular(axes: &[u8]) -> Self {
        Self {
            angular_axes: Some(axes.to_vec()),
            min: Some(0.0),
            max: Some(0.0),
            ..Self::default()
        }
    }
}

/// `extensions.KHR_implicit_shapes` on the document.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct DocumentShapes {
    #[serde(default)]
    pub shapes: Vec<Shape>,
}

/// One implicit shape. Serialized as `{"type": "box", "box": {...}}`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "lowercase")]
pub enum Shape {
    Box {
        #[serde(rename = "box")]
        r#box: BoxShape,
    },
    Sphere {
        sphere: SphereShape,
    },
    Cylinder {
        cylinder: RoundShape,
    },
    Capsule {
        capsule: RoundShape,
    },
}

/// Axis-aligned box centred on the origin.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BoxShape {
    pub size: [f64; 3],
}

/// Sphere centred on the origin.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SphereShape {
    pub radius: f64,
}

/// Cylinder or capsule along local Y, centred on the origin. For a capsule, `height` is
/// the length of the cylindrical part, matching URDF's capsule `length`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct RoundShape {
    pub height: f64,
    pub radius_top: f64,
    pub radius_bottom: f64,
}
