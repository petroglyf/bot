//! `UNSTR_robotics`: the URDF data that `KHR_physics_rigid_bodies` can't express.
//!
//! **These types are the source of truth for the extension.** [`json_schema`] exports
//! them as `UNSTR_robotics.schema.json` (committed; `cargo test` fails while it is stale,
//! `UPDATE_SCHEMA=1 cargo test -p to_gltf` rewrites it).
//!
//! Nothing here repeats data stored elsewhere in the glb:
//!
//! - poses, joint axes and mesh scales are node transforms;
//! - mass, centre of mass, inertia, joint lower/upper limits and primitive collision
//!   shapes are `KHR_physics_rigid_bodies` / `KHR_implicit_shapes`;
//! - names are glTF node and material names, except where URDF leaves an element
//!   unnamed (visuals and collisions), which is recorded here.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// Extension name.
pub const NAME: &str = "UNSTR_robotics";

/// Version written by this tool; readers reject newer major versions.
pub const VERSION: u32 = 1;

/// `extensions.UNSTR_robotics` on the glTF document.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "camelCase")]
pub struct Document {
    /// Extension version ([`VERSION`]).
    pub version: u32,
    /// URDF `<robot name>`.
    pub robot: String,
    /// URDF `<robot version>`, when given (for example `"1.2"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub urdf_version: Option<String>,
    /// Names of glTF materials that were declared at robot level (`<robot><material>`),
    /// in order. Their colors are the glTF materials' `baseColorFactor`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub robot_materials: Vec<String>,
}

/// `nodes[i].extensions.UNSTR_robotics`: what this node is in the URDF.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "camelCase")]
pub enum Node {
    /// The scene root: rotates URDF's Z-up into glTF's Y-up.
    Root,
    /// A `<link>`; the node name is the link name.
    Link,
    /// The parent-side frame of a `<joint>`; the node name is the joint name. Its X axis
    /// is the joint axis, and its `KHR_physics_rigid_bodies.joint` links to the
    /// child-side frame.
    Joint(Joint),
    /// The child-side frame of a joint (a child of the child link, X = joint axis).
    JointChildFrame,
    /// A `<visual>`.
    Visual(Visual),
    /// A `<collision>`.
    Collision(Collision),
}

/// URDF joint data beyond its frames and lower/upper limits.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "camelCase")]
pub struct Joint {
    /// URDF joint type.
    #[serde(rename = "type")]
    pub joint_type: JointType,
    /// `<limit effort>` (N or N·m).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub effort: Option<f64>,
    /// `<limit velocity>` (m/s or rad/s).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub velocity: Option<f64>,
    /// `<limit acceleration>` (URDF 1.2).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub acceleration: Option<f64>,
    /// `<limit deceleration>` (URDF 1.2).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub deceleration: Option<f64>,
    /// `<limit jerk>` (URDF 1.2).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jerk: Option<f64>,
    /// `<dynamics>`: viscous damping and static friction (not KHR limit damping).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dynamics: Option<Dynamics>,
    /// `<mimic>`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mimic: Option<Mimic>,
    /// `<safety_controller>`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub safety_controller: Option<SafetyController>,
    /// `<calibration>`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub calibration: Option<Calibration>,
    /// `<encoder>` (a `to_gltf` URDF extension): how to turn the motor encoder's raw
    /// count into this joint's position.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub encoder: Option<Encoder>,
}

/// A joint's motor encoder, from `<encoder range=".." zero_deg=".." direction=".."/>`.
///
/// The encoder counts within `range`, and the whole range is one turn (360°). The joint
/// angle is `direction · wrap₁₈₀(count / range · 360 − zero_deg)` degrees.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "camelCase")]
pub struct Encoder {
    /// Counts per full turn (360°).
    pub range: f64,
    /// Encoder angle, in degrees, at the joint's zero pose.
    pub zero_deg: f64,
    /// `1` if the encoder counts up as the joint turns positively about its axis, `-1`
    /// if it counts down.
    pub direction: i8,
}

/// URDF joint types.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "camelCase")]
pub enum JointType {
    Revolute,
    Continuous,
    Prismatic,
    Fixed,
    Floating,
    Planar,
    Spherical,
}

/// `<dynamics>`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct Dynamics {
    pub damping: f64,
    pub friction: f64,
}

/// `<mimic>`: this joint follows `joint` as `multiplier · q + offset`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct Mimic {
    pub joint: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub multiplier: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub offset: Option<f64>,
}

/// `<safety_controller>`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "camelCase")]
pub struct SafetyController {
    pub soft_lower_limit: f64,
    pub soft_upper_limit: f64,
    pub k_position: f64,
    pub k_velocity: f64,
}

/// `<calibration>`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct Calibration {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rising: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub falling: Option<f64>,
}

/// A `<visual>`: the node's mesh is a rendering, so the URDF source is kept here.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "camelCase")]
pub struct Visual {
    /// URDF `<visual name>`, if it had one (node names are always synthesized).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    /// What the URDF said to draw. A mesh's `scale` is the node scale.
    pub geometry: GeometrySource,
    /// How the URDF referenced the glTF material, if it gave one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<MaterialUse>,
}

/// URDF geometry, as written.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "shape", rename_all = "camelCase")]
pub enum GeometrySource {
    Box { size: [f64; 3] },
    Cylinder { radius: f64, length: f64 },
    Capsule { radius: f64, length: f64 },
    Sphere { radius: f64 },
    Mesh { filename: String },
}

/// A visual's `<material>`: either a reference to a robot-level material by name, or an
/// inline definition. Either way the color lives in the glTF material.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "camelCase")]
pub struct MaterialUse {
    /// URDF material name (may be empty for an unnamed inline material).
    pub name: String,
    /// True if the color was given inline on the visual.
    pub inline: bool,
    /// `<texture filename>`; textures are not embedded in v1.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub texture: Option<String>,
}

/// A `<collision>`. Primitive shapes live in `KHR_implicit_shapes`; meshes in
/// `KHR_physics_rigid_bodies` collider geometry.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "camelCase")]
pub struct Collision {
    /// URDF `<collision name>`, if it had one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    /// For mesh collisions: the URDF filename. A mesh's `scale` is the node scale.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mesh_filename: Option<String>,
}

/// The extension's JSON Schema (draft 2020-12): the document and node objects.
#[must_use]
pub fn json_schema() -> serde_json::Value {
    let mut generator = schemars::SchemaGenerator::default();
    let document = generator.subschema_for::<Document>();
    let node = generator.subschema_for::<Node>();
    let defs = generator.take_definitions(true);
    serde_json::json!({
        "$schema": "https://json-schema.org/draft/2020-12/schema",
        "title": NAME,
        "description": "URDF robot data that KHR_physics_rigid_bodies can't express. Generated from tools/to_gltf/src/ext/unstr.rs; do not edit.",
        "type": "object",
        "properties": { "document": document, "node": node },
        "$defs": defs,
    })
}

/// [`json_schema`] as the exact committed text.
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
