//! glb → URDF.
//!
//! Reads the glTF JSON directly with `serde_json` so transforms keep their `f64`
//! precision; mesh data (for `--export-meshes`) is read through the `gltf` crate.

use std::collections::HashMap;
use std::path::{Path, PathBuf};

use nalgebra::{Translation3, UnitQuaternion, Vector3};
use serde::de::DeserializeOwned;
use serde_json::Value;

use crate::error::{ConvertError, StructureError, Warning};
use crate::ext::{khr, unstr};
use crate::frames::{self, Pose};
use crate::geometry::TriMesh;
use crate::urdf_to_glb::ZERO_MOMENT;

/// Where to write embedded meshes as STL files.
#[derive(Clone, Debug)]
pub struct MeshExport {
    /// Directory the STL files are written to.
    pub dir: PathBuf,
    /// Prefix used for the URDF `filename` (for example a path relative to the URDF).
    pub uri_prefix: String,
}

/// Options for [`convert`].
#[derive(Clone, Debug, Default)]
pub struct Options {
    /// Export embedded meshes and point the URDF at them, instead of the original URIs.
    pub export_meshes: Option<MeshExport>,
}

/// A recovered robot.
pub struct Output {
    pub robot: urdf_rs::Robot,
    /// The glTF node index of every link, by link name. A joint moves the node of its
    /// child link, so this is how a URDF joint is attached to the glTF scene.
    pub link_nodes: HashMap<String, usize>,
    /// `<encoder>` settings by joint name. `urdf_rs::Robot` has no place for them; write
    /// them back into URDF text with [`crate::encoder::with_encoders`].
    pub encoders: HashMap<String, crate::ext::unstr::Encoder>,
    pub warnings: Vec<Warning>,
}

/// Rebuild the URDF robot from glb bytes.
///
/// # Errors
///
/// A [`ConvertError`] if the glb is invalid, wasn't written by this tool, or exporting a
/// mesh fails.
pub fn convert(glb: &[u8], options: &Options) -> Result<Output, ConvertError> {
    let gltf = gltf::Gltf::from_slice(glb)?; // validates the container and JSON
    let raw = gltf::binary::Glb::from_slice(glb)?;
    let json: Value =
        serde_json::from_slice(&raw.json).map_err(|source| ConvertError::Extension {
            extension: unstr::NAME,
            location: "document JSON".into(),
            source,
        })?;
    let reader = Reader {
        json: &json,
        gltf: &gltf,
        options,
        warnings: Vec::new(),
        parents: parents(&json),
        link_nodes: HashMap::new(),
        encoders: HashMap::new(),
    };
    reader.read()
}

struct Reader<'a> {
    json: &'a Value,
    gltf: &'a gltf::Gltf,
    options: &'a Options,
    warnings: Vec<Warning>,
    parents: HashMap<usize, usize>,
    link_nodes: HashMap<String, usize>,
    encoders: HashMap<String, unstr::Encoder>,
}

fn parents(json: &Value) -> HashMap<usize, usize> {
    let mut out = HashMap::new();
    for (i, node) in json["nodes"].as_array().into_iter().flatten().enumerate() {
        for child in node["children"].as_array().into_iter().flatten() {
            if let Some(c) = child.as_u64().and_then(|c| usize::try_from(c).ok()) {
                out.insert(c, i);
            }
        }
    }
    out
}

/// Read `value` (if present) as an extension type.
fn ext<T: DeserializeOwned>(
    value: &Value,
    extension: &'static str,
    location: impl Fn() -> String,
) -> Result<Option<T>, ConvertError> {
    match value.get("extensions").and_then(|e| e.get(extension)) {
        None => Ok(None),
        Some(v) => serde_json::from_value(v.clone())
            .map(Some)
            .map_err(|source| ConvertError::Extension {
                extension,
                location: location(),
                source,
            }),
    }
}

impl Reader<'_> {
    fn node(&self, i: usize) -> &Value {
        &self.json["nodes"][i]
    }

    fn name(&self, i: usize) -> String {
        self.node(i)["name"]
            .as_str()
            .unwrap_or_default()
            .to_string()
    }

    fn robotics(&self, i: usize) -> Result<Option<unstr::Node>, ConvertError> {
        ext(self.node(i), unstr::NAME, || format!("node {i}"))
    }

    fn physics(&self, i: usize) -> Result<khr::NodePhysics, ConvertError> {
        Ok(ext(self.node(i), khr::PHYSICS, || format!("node {i}"))?.unwrap_or_default())
    }

    #[allow(clippy::many_single_char_names)] // t/r/f/n read as vector math
    fn pose(&self, i: usize) -> Pose {
        let n = self.node(i);
        let f =
            |v: &Value, k: usize, default: f64| v.get(k).and_then(Value::as_f64).unwrap_or(default);
        let t = &n["translation"];
        let r = &n["rotation"];
        Pose::from_parts(
            Translation3::new(f(t, 0, 0.0), f(t, 1, 0.0), f(t, 2, 0.0)),
            frames::from_xyzw([f(r, 0, 0.0), f(r, 1, 0.0), f(r, 2, 0.0), f(r, 3, 1.0)]),
        )
    }

    fn scale(&self, i: usize) -> Option<[f64; 3]> {
        let s = self.node(i).get("scale")?;
        Some([0, 1, 2].map(|k| s.get(k).and_then(Value::as_f64).unwrap_or(1.0)))
    }

    fn children(&self, i: usize) -> Vec<usize> {
        self.node(i)["children"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|c| c.as_u64().and_then(|c| usize::try_from(c).ok()))
            .collect()
    }

    fn read(mut self) -> Result<Output, ConvertError> {
        let document: unstr::Document =
            ext(self.json, unstr::NAME, || "document".into())?.ok_or(ConvertError::NotARobot)?;
        if document.version > unstr::VERSION {
            return Err(ConvertError::UnsupportedVersion {
                found: document.version,
            });
        }
        let physics: khr::DocumentPhysics =
            ext(self.json, khr::PHYSICS, || "document".into())?.unwrap_or_default();
        let shapes: khr::DocumentShapes =
            ext(self.json, khr::SHAPES, || "document".into())?.unwrap_or_default();

        let count = self.json["nodes"].as_array().map_or(0, Vec::len);
        let mut root_node = None;
        for i in 0..count {
            if self.robotics(i)? == Some(unstr::Node::Root) {
                root_node = Some(i);
            }
        }
        let root_node = root_node.ok_or(StructureError::MissingRoot)?;
        let mut root_link = None;
        for c in self.children(root_node) {
            if self.robotics(c)? == Some(unstr::Node::Link) {
                root_link = Some(c);
            }
        }
        let root_link = root_link.ok_or(StructureError::MissingRoot)?;

        let mut robot = urdf_rs::Robot {
            name: document.robot.clone(),
            version: document.urdf_version.clone(),
            links: Vec::new(),
            joints: Vec::new(),
            materials: document
                .robot_materials
                .iter()
                .map(|name| urdf_rs::Material {
                    name: name.clone(),
                    color: self
                        .material_color_by_name(name)
                        .map(|rgba| urdf_rs::Color {
                            rgba: urdf_rs::Vec4(rgba),
                        }),
                    texture: None,
                })
                .collect(),
        };
        self.read_link(root_link, &physics, &shapes, &mut robot)?;
        Ok(Output {
            robot,
            link_nodes: self.link_nodes,
            encoders: self.encoders,
            warnings: self.warnings,
        })
    }

    fn read_link(
        &mut self,
        node: usize,
        physics: &khr::DocumentPhysics,
        shapes: &khr::DocumentShapes,
        robot: &mut urdf_rs::Robot,
    ) -> Result<(), ConvertError> {
        self.link_nodes.insert(self.name(node), node);
        let mut link = urdf_rs::Link {
            name: self.name(node),
            inertial: inertial(self.physics(node)?.motion.as_ref()),
            visual: Vec::new(),
            collision: Vec::new(),
        };
        let mut joints = Vec::new();
        for child in self.children(node) {
            match self.robotics(child)? {
                Some(unstr::Node::Visual(v)) => link.visual.push(self.visual(child, v)?),
                Some(unstr::Node::Collision(c)) => {
                    link.collision.push(self.collision(child, c, shapes)?);
                }
                Some(unstr::Node::Joint(j)) => joints.push((child, j)),
                _ => {}
            }
        }
        robot.links.push(link);

        for (frame, data) in joints {
            let name = self.name(frame);
            let khr_joint =
                self.physics(frame)?
                    .joint
                    .ok_or_else(|| StructureError::JointWithoutPhysics {
                        joint: name.clone(),
                    })?;
            let child_frame = khr_joint.connected_node;
            if self.robotics(child_frame)? != Some(unstr::Node::JointChildFrame) {
                return Err(StructureError::BadConnectedNode {
                    joint: name,
                    node: child_frame,
                }
                .into());
            }
            let child_link =
                *self
                    .parents
                    .get(&child_frame)
                    .ok_or(StructureError::BadConnectedNode {
                        joint: name.clone(),
                        node: child_frame,
                    })?;
            let description = physics.physics_joints.get(khr_joint.joint).ok_or(
                StructureError::MissingIndex {
                    node: frame,
                    index: khr_joint.joint,
                },
            )?;

            let axis = self.pose(child_frame).rotation * Vector3::x();
            if let Some(encoder) = data.encoder {
                self.encoders.insert(name.clone(), encoder);
            }
            robot.joints.push(urdf_rs::Joint {
                name,
                joint_type: joint_type(data.joint_type),
                origin: frames::urdf_from_pose(&self.pose(child_link)),
                parent: urdf_rs::LinkName {
                    link: self.name(node),
                },
                child: urdf_rs::LinkName {
                    link: self.name(child_link),
                },
                axis: urdf_rs::Axis {
                    xyz: urdf_rs::Vec3(clean(axis)),
                },
                limit: limit(&data, description),
                calibration: data.calibration.map(|c| urdf_rs::Calibration {
                    rising: c.rising,
                    falling: c.falling,
                }),
                dynamics: data.dynamics.map(|d| urdf_rs::Dynamics {
                    damping: d.damping,
                    friction: d.friction,
                }),
                mimic: data.mimic.map(|m| urdf_rs::Mimic {
                    joint: m.joint,
                    multiplier: m.multiplier,
                    offset: m.offset,
                }),
                safety_controller: data.safety_controller.map(|s| urdf_rs::SafetyController {
                    soft_lower_limit: s.soft_lower_limit,
                    soft_upper_limit: s.soft_upper_limit,
                    k_position: s.k_position,
                    k_velocity: s.k_velocity,
                }),
            });
            self.read_link(child_link, physics, shapes, robot)?;
        }
        Ok(())
    }

    fn visual(
        &mut self,
        node: usize,
        data: unstr::Visual,
    ) -> Result<urdf_rs::Visual, ConvertError> {
        use unstr::GeometrySource as G;
        let scale = self.scale(node).map(urdf_rs::Vec3);
        let geometry = match data.geometry {
            G::Box { size } => urdf_rs::Geometry::Box {
                size: urdf_rs::Vec3(size),
            },
            G::Cylinder { radius, length } => urdf_rs::Geometry::Cylinder { radius, length },
            G::Capsule { radius, length } => urdf_rs::Geometry::Capsule { radius, length },
            G::Sphere { radius } => urdf_rs::Geometry::Sphere { radius },
            G::Mesh { filename } => {
                let mesh = self.node(node)["mesh"]
                    .as_u64()
                    .and_then(|m| usize::try_from(m).ok());
                urdf_rs::Geometry::Mesh {
                    filename: self.mesh_uri(node, mesh, filename)?,
                    scale,
                }
            }
        };
        let material = data.material.map(|m| urdf_rs::Material {
            color: if m.inline {
                self.node_material_color(node).map(|rgba| urdf_rs::Color {
                    rgba: urdf_rs::Vec4(rgba),
                })
            } else {
                None
            },
            texture: m.texture.map(|filename| urdf_rs::Texture { filename }),
            name: m.name,
        });
        Ok(urdf_rs::Visual {
            name: data.name,
            origin: frames::urdf_from_pose(&self.pose(node)),
            geometry,
            material,
        })
    }

    fn collision(
        &mut self,
        node: usize,
        data: unstr::Collision,
        shapes: &khr::DocumentShapes,
    ) -> Result<urdf_rs::Collision, ConvertError> {
        let mut pose = self.pose(node);
        let collider = self.physics(node)?.collider;
        let geometry = match (
            collider.as_ref().and_then(|c| c.geometry.shape),
            data.mesh_filename,
        ) {
            (_, Some(filename)) => {
                let mesh = collider.as_ref().and_then(|c| c.geometry.mesh);
                urdf_rs::Geometry::Mesh {
                    filename: self.mesh_uri(node, mesh, filename)?,
                    scale: self.scale(node).map(urdf_rs::Vec3),
                }
            }
            (Some(shape), None) => {
                let shape = shapes
                    .shapes
                    .get(shape)
                    .ok_or(StructureError::MissingIndex { node, index: shape })?;
                match shape {
                    khr::Shape::Box { r#box } => urdf_rs::Geometry::Box {
                        size: urdf_rs::Vec3(r#box.size),
                    },
                    khr::Shape::Sphere { sphere } => urdf_rs::Geometry::Sphere {
                        radius: sphere.radius,
                    },
                    khr::Shape::Cylinder { cylinder } => {
                        pose.rotation *= frames::z_along_y().inverse();
                        urdf_rs::Geometry::Cylinder {
                            radius: cylinder.radius_bottom,
                            length: cylinder.height,
                        }
                    }
                    khr::Shape::Capsule { capsule } => {
                        pose.rotation *= frames::z_along_y().inverse();
                        urdf_rs::Geometry::Capsule {
                            radius: capsule.radius_bottom,
                            length: capsule.height,
                        }
                    }
                }
            }
            (None, None) => {
                return Err(StructureError::MissingIndex {
                    node,
                    index: usize::MAX,
                }
                .into())
            }
        };
        Ok(urdf_rs::Collision {
            name: data.name,
            origin: frames::urdf_from_pose(&pose),
            geometry,
        })
    }

    /// The URDF filename for a mesh: the original, or an exported STL.
    fn mesh_uri(
        &mut self,
        node: usize,
        mesh: Option<usize>,
        original: String,
    ) -> Result<String, ConvertError> {
        let Some(export) = &self.options.export_meshes else {
            return Ok(original);
        };
        let Some(mesh) = mesh.and_then(|m| self.gltf.meshes().nth(m)) else {
            self.warnings.push(Warning::EmptyMesh {
                node: self.name(node),
            });
            return Ok(original);
        };
        let blob = self.gltf.blob.as_deref();
        let mut out = TriMesh::default();
        for primitive in mesh.primitives() {
            let reader = primitive.reader(|_| blob);
            let positions: Vec<[f32; 3]> = reader.read_positions().into_iter().flatten().collect();
            let indices: Vec<u32> = match reader.read_indices() {
                Some(i) => i.into_u32().collect(),
                None => (0..u32::try_from(positions.len()).unwrap_or(u32::MAX)).collect(),
            };
            out.append(&TriMesh {
                normals: vec![[0.0; 3]; positions.len()],
                positions,
                indices,
            });
        }
        let file = format!("{}.stl", self.name(node).replace(['/', '\\', ' '], "_"));
        let path = export.dir.join(&file);
        std::fs::write(&path, out.to_stl()).map_err(|source| ConvertError::Io { path, source })?;
        Ok(Path::new(&export.uri_prefix)
            .join(file)
            .to_string_lossy()
            .into_owned())
    }

    /// A glTF material's `baseColorFactor` (glTF's default is opaque white).
    fn material_color(&self, material: usize) -> [f64; 4] {
        let c = &self.json["materials"][material]["pbrMetallicRoughness"]["baseColorFactor"];
        [0, 1, 2, 3].map(|k| c.get(k).and_then(Value::as_f64).unwrap_or(1.0))
    }

    fn material_color_by_name(&self, name: &str) -> Option<[f64; 4]> {
        let materials = self.json["materials"].as_array()?;
        let index = materials
            .iter()
            .position(|m| m["name"].as_str() == Some(name))?;
        Some(self.material_color(index))
    }

    fn node_material_color(&self, node: usize) -> Option<[f64; 4]> {
        let mesh = self.node(node)["mesh"].as_u64()?;
        let material = self.json["meshes"][usize::try_from(mesh).ok()?]["primitives"][0]
            ["material"]
            .as_u64()?;
        Some(self.material_color(usize::try_from(material).ok()?))
    }
}

/// URDF `<inertial>` from KHR motion (zero for massless links).
fn inertial(motion: Option<&khr::Motion>) -> urdf_rs::Inertial {
    let Some(motion) = motion else {
        return urdf_rs::Inertial::default();
    };
    let tensor = match (motion.inertia_diagonal, motion.inertia_orientation) {
        (Some(diagonal), orientation) => frames::tensor_from_principal(&frames::Principal {
            // Moments written as ZERO_MOMENT were zero in the URDF.
            diagonal: diagonal.map(|m| if m <= ZERO_MOMENT * 1.5 { 0.0 } else { m }),
            orientation: orientation.map_or_else(UnitQuaternion::identity, frames::from_xyzw),
        }),
        (None, _) => nalgebra::Matrix3::zeros(),
    };
    urdf_rs::Inertial {
        origin: urdf_rs::Pose {
            xyz: urdf_rs::Vec3(motion.center_of_mass),
            rpy: urdf_rs::Vec3([0.0; 3]),
        },
        mass: urdf_rs::Mass { value: motion.mass },
        inertia: urdf_rs::Inertia {
            ixx: tensor[(0, 0)],
            ixy: tensor[(0, 1)],
            ixz: tensor[(0, 2)],
            iyy: tensor[(1, 1)],
            iyz: tensor[(1, 2)],
            izz: tensor[(2, 2)],
        },
    }
}

fn joint_type(t: unstr::JointType) -> urdf_rs::JointType {
    use unstr::JointType as J;
    match t {
        J::Revolute => urdf_rs::JointType::Revolute,
        J::Continuous => urdf_rs::JointType::Continuous,
        J::Prismatic => urdf_rs::JointType::Prismatic,
        J::Fixed => urdf_rs::JointType::Fixed,
        J::Floating => urdf_rs::JointType::Floating,
        J::Planar => urdf_rs::JointType::Planar,
        J::Spherical => urdf_rs::JointType::Spherical,
    }
}

/// `<limit>`: lower/upper from the KHR range limit on the joint axis (X), the rest from
/// `UNSTR_robotics`. A missing bound is infinite (URDF 1.2 "no limit").
fn limit(data: &unstr::Joint, description: &khr::PhysicsJoint) -> urdf_rs::JointLimit {
    let range = match data.joint_type {
        unstr::JointType::Revolute => description
            .limits
            .iter()
            .find(|l| l.angular_axes.as_deref() == Some(&[0])),
        unstr::JointType::Prismatic => description
            .limits
            .iter()
            .find(|l| l.linear_axes.as_deref() == Some(&[0])),
        _ => None,
    };
    let (lower, upper) = match range {
        Some(l) => (
            l.min.unwrap_or(f64::NEG_INFINITY),
            l.max.unwrap_or(f64::INFINITY),
        ),
        None => (0.0, 0.0),
    };
    let acceleration = data.acceleration.unwrap_or(f64::INFINITY);
    urdf_rs::JointLimit {
        lower,
        upper,
        effort: data.effort.unwrap_or(0.0),
        velocity: data.velocity.unwrap_or(0.0),
        acceleration,
        deceleration: data.deceleration.unwrap_or(acceleration),
        jerk: data.jerk.unwrap_or(f64::INFINITY),
    }
}

/// Round away float noise in a recovered axis (e.g. `1e-17` → `0`).
fn clean(v: Vector3<f64>) -> [f64; 3] {
    [v.x, v.y, v.z].map(|c| if c.abs() < 1e-12 { 0.0 } else { c })
}
