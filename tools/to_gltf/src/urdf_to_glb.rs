//! URDF → glb.
//!
//! The glTF JSON is written with `serde_json` (not `gltf-json`, whose transforms are
//! `f32`), so poses keep full `f64` precision as JSON numbers. See the crate docs for
//! the node layout.

use std::borrow::Cow;
use std::collections::HashMap;
use std::path::{Path, PathBuf};

use nalgebra::{UnitQuaternion, Vector3};
use serde_json::{json, Map, Value};

use crate::error::{ConvertError, TopologyError, Warning};
use crate::ext::{khr, unstr};
use crate::frames::{self, Pose};
use crate::geometry::TriMesh;
use crate::meshes::{self, PackageMap};

/// Written instead of a zero principal moment, which `KHR_physics_rigid_bodies` reads as
/// infinite. Read back as zero by [`crate::glb_to_urdf`].
pub const ZERO_MOMENT: f64 = 1e-12;

/// What to do when a referenced mesh file doesn't exist.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, clap::ValueEnum)]
pub enum MissingMeshes {
    /// Fail the conversion.
    #[default]
    Error,
    /// Keep the URDF reference (so `glb2urdf` restores it) but embed no geometry.
    Skip,
}

/// Options for [`convert`].
#[derive(Clone, Debug, Default)]
pub struct Options {
    /// `package://` roots.
    pub packages: PackageMap,
    pub missing_meshes: MissingMeshes,
}

/// A converted robot.
pub struct Output {
    /// The `.glb` bytes.
    pub glb: Vec<u8>,
    pub warnings: Vec<Warning>,
}

/// Convert the URDF at `path`.
///
/// # Errors
///
/// A [`ConvertError`] if the URDF can't be read or parsed, its tree is invalid, or a
/// mesh can't be loaded.
pub fn convert(path: &Path, options: &Options) -> Result<Output, ConvertError> {
    let text = std::fs::read_to_string(path).map_err(|source| ConvertError::Io {
        path: path.to_path_buf(),
        source,
    })?;
    let base = path.parent().unwrap_or(Path::new(".")).to_path_buf();
    convert_str(&text, &base, options)
}

/// Convert URDF text; mesh paths are resolved against `base`.
///
/// # Errors
///
/// As [`convert`].
pub fn convert_str(text: &str, base: &Path, options: &Options) -> Result<Output, ConvertError> {
    let robot = urdf_rs::read_from_string(text)?;
    let mut builder = Builder::new(&robot, base.to_path_buf(), options);
    builder.encoders = crate::encoder::read_encoders(text)?;
    for element in ["gazebo", "transmission"] {
        let count = text.matches(&format!("<{element}")).count();
        if count > 0 {
            builder
                .warnings
                .push(Warning::DroppedElement { element, count });
        }
    }
    builder.build()
}

/// One node, before serialization.
#[derive(Default)]
struct NodeOut {
    name: String,
    pose: Option<Pose>,
    scale: Option<[f64; 3]>,
    mesh: Option<usize>,
    children: Vec<usize>,
    physics: khr::NodePhysics,
    robotics: Option<unstr::Node>,
}

struct Builder<'a> {
    robot: &'a urdf_rs::Robot,
    base: PathBuf,
    options: &'a Options,
    warnings: Vec<Warning>,
    /// `<encoder>` settings by joint name (a URDF extension `urdf-rs` doesn't read).
    encoders: HashMap<String, unstr::Encoder>,

    nodes: Vec<NodeOut>,
    meshes: Vec<Value>,
    accessors: Vec<Value>,
    views: Vec<Value>,
    bin: Vec<u8>,
    materials: Vec<Value>,
    shapes: Vec<khr::Shape>,
    joints: Vec<khr::PhysicsJoint>,

    robot_materials: HashMap<String, usize>,
    /// Loaded mesh files by resolved path.
    files: HashMap<PathBuf, Option<meshes::LoadedMesh>>,
    /// glTF meshes by (geometry key, material).
    mesh_cache: HashMap<(String, Option<usize>), usize>,
    color_materials: HashMap<[u32; 4], usize>,
}

impl<'a> Builder<'a> {
    fn new(robot: &'a urdf_rs::Robot, base: PathBuf, options: &'a Options) -> Self {
        Self {
            robot,
            base,
            options,
            warnings: Vec::new(),
            encoders: HashMap::new(),
            nodes: Vec::new(),
            meshes: Vec::new(),
            accessors: Vec::new(),
            views: Vec::new(),
            bin: Vec::new(),
            materials: Vec::new(),
            shapes: Vec::new(),
            joints: Vec::new(),
            robot_materials: HashMap::new(),
            files: HashMap::new(),
            mesh_cache: HashMap::new(),
            color_materials: HashMap::new(),
        }
    }

    fn build(mut self) -> Result<Output, ConvertError> {
        let robot = self.robot;
        for material in &robot.materials {
            let index =
                self.push_material(&material.name, material.color.as_ref().map(|c| c.rgba.0));
            self.robot_materials.insert(material.name.clone(), index);
            if let Some(texture) = &material.texture {
                self.warnings.push(Warning::TextureNotEmbedded {
                    filename: texture.filename.clone(),
                });
            }
        }

        let tree = Tree::new(robot)?;
        let root_node = self.push_node(NodeOut {
            name: robot.name.clone(),
            pose: Some(Pose::from_parts(
                nalgebra::Translation3::identity(),
                frames::z_up_to_y_up(),
            )),
            robotics: Some(unstr::Node::Root),
            ..NodeOut::default()
        });
        let root_link = self.emit_link(&tree, tree.root, Pose::identity())?;
        self.nodes[root_node].children.push(root_link);

        let document = self.document(root_node);
        let mut json = serde_json::to_vec(&document).expect("document serializes");
        while !json.len().is_multiple_of(4) {
            json.push(b' ');
        }
        let glb = gltf::binary::Glb {
            header: gltf::binary::Header {
                magic: *b"glTF",
                version: 2,
                length: 0, // computed by to_vec
            },
            json: Cow::Owned(json),
            bin: (!self.bin.is_empty()).then(|| Cow::Owned(self.bin.clone())),
        };
        Ok(Output {
            glb: glb.to_vec()?,
            warnings: self.warnings,
        })
    }

    fn push_node(&mut self, node: NodeOut) -> usize {
        self.nodes.push(node);
        self.nodes.len() - 1
    }

    /// Emit a link node (and, recursively, everything below it). `pose` is the link frame
    /// relative to its parent link (the joint origin).
    fn emit_link(
        &mut self,
        tree: &Tree,
        link_index: usize,
        pose: Pose,
    ) -> Result<usize, ConvertError> {
        let link = &self.robot.links[link_index];
        let motion = self.motion(link);
        let node = self.push_node(NodeOut {
            name: link.name.clone(),
            pose: Some(pose),
            physics: khr::NodePhysics {
                motion,
                ..khr::NodePhysics::default()
            },
            robotics: Some(unstr::Node::Link),
            ..NodeOut::default()
        });

        for (i, visual) in link.visual.iter().enumerate() {
            let child = self.emit_visual(&format!("{}/visual{i}", link.name), visual)?;
            self.nodes[node].children.push(child);
        }
        for (i, collision) in link.collision.iter().enumerate() {
            let child = self.emit_collision(&format!("{}/collision{i}", link.name), collision)?;
            self.nodes[node].children.push(child);
        }

        for &joint_index in &tree.children[link_index] {
            let joint = &self.robot.joints[joint_index];
            let origin = frames::pose_from_urdf(&joint.origin);
            let axis_rotation = frames::rotation_x_to(&Vector3::from(joint.axis.xyz.0));

            let child_link = self.emit_link(tree, tree.link_index[&joint.child.link], origin)?;
            let child_frame = self.push_node(NodeOut {
                name: format!("{}/child_frame", joint.name),
                pose: Some(Pose::from_parts(
                    nalgebra::Translation3::identity(),
                    axis_rotation,
                )),
                robotics: Some(unstr::Node::JointChildFrame),
                ..NodeOut::default()
            });
            self.nodes[child_link].children.push(child_frame);

            self.joints.push(physics_joint(joint));
            let frame = self.push_node(NodeOut {
                name: joint.name.clone(),
                pose: Some(
                    origin * Pose::from_parts(nalgebra::Translation3::identity(), axis_rotation),
                ),
                physics: khr::NodePhysics {
                    joint: Some(khr::NodeJoint {
                        connected_node: child_frame,
                        joint: self.joints.len() - 1,
                    }),
                    ..khr::NodePhysics::default()
                },
                robotics: Some(unstr::Node::Joint(unstr::Joint {
                    encoder: self.encoders.get(&joint.name).copied(),
                    ..joint_extension(joint)
                })),
                ..NodeOut::default()
            });
            self.nodes[node].children.push(frame);
            self.nodes[node].children.push(child_link);
        }
        Ok(node)
    }

    /// KHR motion for a link with mass; `None` for massless links.
    fn motion(&mut self, link: &urdf_rs::Link) -> Option<khr::Motion> {
        let inertial = &link.inertial;
        if inertial.mass.value <= 0.0 {
            return None;
        }
        let rotation = frames::pose_from_urdf(&inertial.origin)
            .rotation
            .to_rotation_matrix();
        let tensor =
            rotation.matrix() * frames::tensor(&inertial.inertia) * rotation.matrix().transpose();
        let principal = frames::principal(&tensor);
        let all_zero = principal
            .diagonal
            .iter()
            .all(|m| m.abs() <= f64::EPSILON * tensor.norm().max(1.0));

        let (diagonal, orientation) = if all_zero {
            (None, None)
        } else {
            let mut diagonal = principal.diagonal;
            if diagonal.iter().any(|&m| m <= 0.0) {
                self.warnings.push(Warning::ZeroMoment {
                    link: link.name.clone(),
                });
                for m in &mut diagonal {
                    *m = m.max(ZERO_MOMENT);
                }
            }
            (Some(diagonal), Some(frames::xyzw(&principal.orientation)))
        };
        Some(khr::Motion {
            mass: inertial.mass.value,
            center_of_mass: inertial.origin.xyz.0,
            inertia_diagonal: diagonal,
            inertia_orientation: orientation,
        })
    }

    fn emit_visual(&mut self, name: &str, visual: &urdf_rs::Visual) -> Result<usize, ConvertError> {
        let (source, scale, loaded) = self.geometry(&visual.geometry)?;

        let (material, material_use) = if let Some(m) = &visual.material {
            let inline = m.color.is_some() || !self.robot_materials.contains_key(&m.name);
            let index = if inline {
                self.push_material(&m.name, m.color.as_ref().map(|c| c.rgba.0))
            } else {
                self.robot_materials[&m.name]
            };
            if let Some(t) = &m.texture {
                self.warnings.push(Warning::TextureNotEmbedded {
                    filename: t.filename.clone(),
                });
            }
            (
                Some(index),
                Some(unstr::MaterialUse {
                    name: m.name.clone(),
                    inline,
                    texture: m.texture.as_ref().map(|t| t.filename.clone()),
                }),
            )
        } else {
            let color = loaded.as_ref().and_then(|(_, color)| *color);
            (color.map(|c| self.color_material(c)), None)
        };

        let mesh = loaded.map(|(key, _)| self.mesh_for(&key, &visual.geometry, material));
        Ok(self.push_node(NodeOut {
            name: name.to_string(),
            pose: Some(frames::pose_from_urdf(&visual.origin)),
            scale,
            mesh,
            robotics: Some(unstr::Node::Visual(unstr::Visual {
                name: visual.name.clone(),
                geometry: source,
                material: material_use,
            })),
            ..NodeOut::default()
        }))
    }

    fn emit_collision(
        &mut self,
        name: &str,
        collision: &urdf_rs::Collision,
    ) -> Result<usize, ConvertError> {
        let mut pose = frames::pose_from_urdf(&collision.origin);
        let mut scale = None;
        let mut mesh_filename = None;

        let geometry = match &collision.geometry {
            urdf_rs::Geometry::Box { size } => Some(self.shape(khr::Shape::Box {
                r#box: khr::BoxShape { size: size.0 },
            })),
            urdf_rs::Geometry::Sphere { radius } => Some(self.shape(khr::Shape::Sphere {
                sphere: khr::SphereShape { radius: *radius },
            })),
            urdf_rs::Geometry::Cylinder { radius, length } => {
                pose.rotation *= frames::z_along_y();
                Some(self.shape(khr::Shape::Cylinder {
                    cylinder: round(*radius, *length),
                }))
            }
            urdf_rs::Geometry::Capsule { radius, length } => {
                pose.rotation *= frames::z_along_y();
                Some(self.shape(khr::Shape::Capsule {
                    capsule: round(*radius, *length),
                }))
            }
            urdf_rs::Geometry::Mesh { filename, scale: s } => {
                mesh_filename = Some(filename.clone());
                scale = s.map(|s| s.0);
                self.load_file(filename)?.map(|key| khr::Geometry {
                    shape: None,
                    mesh: Some(self.mesh_for(&key, &collision.geometry, None)),
                })
            }
        };

        Ok(self.push_node(NodeOut {
            name: name.to_string(),
            pose: Some(pose),
            scale,
            physics: khr::NodePhysics {
                collider: geometry.map(|geometry| khr::Collider { geometry }),
                ..khr::NodePhysics::default()
            },
            robotics: Some(unstr::Node::Collision(unstr::Collision {
                name: collision.name.clone(),
                mesh_filename,
            })),
            ..NodeOut::default()
        }))
    }

    fn shape(&mut self, shape: khr::Shape) -> khr::Geometry {
        self.shapes.push(shape);
        khr::Geometry {
            shape: Some(self.shapes.len() - 1),
            mesh: None,
        }
    }

    /// The URDF source record, node scale, and (if there is geometry to draw) a cache key
    /// plus the mesh file's own color.
    #[allow(clippy::type_complexity)]
    fn geometry(
        &mut self,
        geometry: &urdf_rs::Geometry,
    ) -> Result<
        (
            unstr::GeometrySource,
            Option<[f64; 3]>,
            Option<(String, Option<[f32; 4]>)>,
        ),
        ConvertError,
    > {
        use unstr::GeometrySource as G;
        Ok(match geometry {
            urdf_rs::Geometry::Box { size } => (
                G::Box { size: size.0 },
                None,
                Some((format!("box{:?}", size.0), None)),
            ),
            urdf_rs::Geometry::Cylinder { radius, length } => (
                G::Cylinder {
                    radius: *radius,
                    length: *length,
                },
                None,
                Some((format!("cylinder{radius},{length}"), None)),
            ),
            urdf_rs::Geometry::Capsule { radius, length } => (
                G::Capsule {
                    radius: *radius,
                    length: *length,
                },
                None,
                Some((format!("capsule{radius},{length}"), None)),
            ),
            urdf_rs::Geometry::Sphere { radius } => (
                G::Sphere { radius: *radius },
                None,
                Some((format!("sphere{radius}"), None)),
            ),
            urdf_rs::Geometry::Mesh { filename, scale } => {
                let key = self.load_file(filename)?;
                let color = key
                    .as_ref()
                    .and_then(|k| self.files[Path::new(k)].as_ref().and_then(|m| m.color));
                (
                    G::Mesh {
                        filename: filename.clone(),
                    },
                    scale.map(|s| s.0),
                    key.map(|k| (k, color)),
                )
            }
        })
    }

    /// Load (once) the mesh file behind a URDF filename. `None` when it's missing and
    /// `--missing-meshes skip` is set. Returns the cache key (the resolved path).
    fn load_file(&mut self, filename: &str) -> Result<Option<String>, ConvertError> {
        let skip = self.options.missing_meshes == MissingMeshes::Skip;
        let path = match self.options.packages.resolve(filename, &self.base) {
            Ok(path) => path,
            // An unlocatable package is as missing as a missing file.
            Err(ConvertError::UnknownPackage { .. }) if skip => {
                self.warnings.push(Warning::MissingMesh {
                    uri: filename.to_string(),
                });
                return Ok(None);
            }
            Err(e) => return Err(e),
        };
        if !self.files.contains_key(&path) {
            let loaded = if path.is_file() {
                Some(meshes::load(&path)?)
            } else if self.options.missing_meshes == MissingMeshes::Skip {
                self.warnings.push(Warning::MissingMesh {
                    uri: filename.to_string(),
                });
                None
            } else {
                return Err(ConvertError::MeshNotFound {
                    uri: filename.to_string(),
                    path,
                });
            };
            self.files.insert(path.clone(), loaded);
        }
        Ok(self.files[&path]
            .as_ref()
            .map(|_| path.to_string_lossy().into_owned()))
    }

    /// The glTF mesh for `key` with `material`, written once.
    fn mesh_for(
        &mut self,
        key: &str,
        geometry: &urdf_rs::Geometry,
        material: Option<usize>,
    ) -> usize {
        if let Some(&index) = self.mesh_cache.get(&(key.to_string(), material)) {
            return index;
        }
        let mesh = match geometry {
            urdf_rs::Geometry::Box { size } => TriMesh::cuboid(size.0),
            urdf_rs::Geometry::Cylinder { radius, length } => TriMesh::cylinder(*radius, *length),
            urdf_rs::Geometry::Capsule { radius, length } => TriMesh::capsule(*radius, *length),
            urdf_rs::Geometry::Sphere { radius } => TriMesh::sphere(*radius),
            urdf_rs::Geometry::Mesh { .. } => self.files[Path::new(key)]
                .as_ref()
                .map(|m| m.mesh.clone())
                .unwrap_or_default(),
        };
        let primitive = self.push_primitive(&mesh, material);
        self.meshes.push(json!({ "primitives": [primitive] }));
        let index = self.meshes.len() - 1;
        self.mesh_cache.insert((key.to_string(), material), index);
        index
    }

    fn push_primitive(&mut self, mesh: &TriMesh, material: Option<usize>) -> Value {
        let mut min = [f32::INFINITY; 3];
        let mut max = [f32::NEG_INFINITY; 3];
        for p in &mesh.positions {
            for k in 0..3 {
                min[k] = min[k].min(p[k]);
                max[k] = max[k].max(p[k]);
            }
        }
        let count = mesh.positions.len();
        let positions = self.push_view(
            mesh.positions
                .iter()
                .flatten()
                .flat_map(|f| f.to_le_bytes()),
            34962,
        );
        let normals = self.push_view(
            mesh.normals.iter().flatten().flat_map(|f| f.to_le_bytes()),
            34962,
        );
        let indices = self.push_view(mesh.indices.iter().flat_map(|i| i.to_le_bytes()), 34963);

        let position = self.push_accessor(json!({
            "bufferView": positions, "componentType": 5126, "count": count, "type": "VEC3",
            "min": min, "max": max,
        }));
        let normal = self.push_accessor(json!({
            "bufferView": normals, "componentType": 5126, "count": count, "type": "VEC3",
        }));
        let index = self.push_accessor(json!({
            "bufferView": indices, "componentType": 5125, "count": mesh.indices.len(), "type": "SCALAR",
        }));
        let mut primitive = json!({
            "attributes": { "POSITION": position, "NORMAL": normal },
            "indices": index,
        });
        if let Some(material) = material {
            primitive["material"] = json!(material);
        }
        primitive
    }

    fn push_view(&mut self, bytes: impl Iterator<Item = u8>, target: u32) -> usize {
        let offset = self.bin.len();
        self.bin.extend(bytes);
        let length = self.bin.len() - offset;
        while !self.bin.len().is_multiple_of(4) {
            self.bin.push(0);
        }
        self.views.push(
            json!({ "buffer": 0, "byteOffset": offset, "byteLength": length, "target": target }),
        );
        self.views.len() - 1
    }

    fn push_accessor(&mut self, accessor: Value) -> usize {
        self.accessors.push(accessor);
        self.accessors.len() - 1
    }

    fn push_material(&mut self, name: &str, rgba: Option<[f64; 4]>) -> usize {
        let mut material = json!({
            "pbrMetallicRoughness": {
                "baseColorFactor": rgba.unwrap_or([1.0, 1.0, 1.0, 1.0]),
                "metallicFactor": 0.0,
            }
        });
        if !name.is_empty() {
            material["name"] = json!(name);
        }
        if rgba.is_some_and(|c| c[3] < 1.0) {
            material["alphaMode"] = json!("BLEND");
        }
        self.materials.push(material);
        self.materials.len() - 1
    }

    /// An unnamed material for a mesh file's own color (shared by color).
    fn color_material(&mut self, color: [f32; 4]) -> usize {
        let key = color.map(f32::to_bits);
        if let Some(&index) = self.color_materials.get(&key) {
            return index;
        }
        let index = self.push_material("", Some(color.map(f64::from)));
        self.color_materials.insert(key, index);
        index
    }

    fn document(&self, root: usize) -> Value {
        let nodes: Vec<Value> = self.nodes.iter().map(node_json).collect();
        let mut extensions_used = vec![khr::PHYSICS, unstr::NAME];
        let mut extensions = Map::new();
        extensions.insert(
            khr::PHYSICS.into(),
            serde_json::to_value(khr::DocumentPhysics {
                physics_joints: self.joints.clone(),
            })
            .expect("serializes"),
        );
        if !self.shapes.is_empty() {
            extensions_used.insert(1, khr::SHAPES);
            extensions.insert(
                khr::SHAPES.into(),
                serde_json::to_value(khr::DocumentShapes {
                    shapes: self.shapes.clone(),
                })
                .expect("serializes"),
            );
        }
        extensions.insert(
            unstr::NAME.into(),
            serde_json::to_value(unstr::Document {
                version: unstr::VERSION,
                robot: self.robot.name.clone(),
                urdf_version: self.robot.version.clone(),
                robot_materials: self
                    .robot
                    .materials
                    .iter()
                    .map(|m| m.name.clone())
                    .collect(),
            })
            .expect("serializes"),
        );

        let mut document = json!({
            "asset": { "version": "2.0", "generator": concat!("to_gltf ", env!("CARGO_PKG_VERSION")) },
            "extensionsUsed": extensions_used,
            "extensions": extensions,
            "scene": 0,
            "scenes": [{ "name": self.robot.name, "nodes": [root] }],
            "nodes": nodes,
        });
        for (key, items) in [
            ("meshes", &self.meshes),
            ("accessors", &self.accessors),
            ("bufferViews", &self.views),
            ("materials", &self.materials),
        ] {
            if !items.is_empty() {
                document[key] = json!(items);
            }
        }
        if !self.bin.is_empty() {
            document["buffers"] = json!([{ "byteLength": self.bin.len() }]);
        }
        document
    }
}

fn round(radius: f64, length: f64) -> khr::RoundShape {
    khr::RoundShape {
        height: length,
        radius_top: radius,
        radius_bottom: radius,
    }
}

fn node_json(node: &NodeOut) -> Value {
    let mut out = Map::new();
    out.insert("name".into(), json!(node.name));
    if let Some(pose) = node.pose {
        let t = pose.translation.vector;
        if t != Vector3::zeros() {
            out.insert("translation".into(), json!([t.x, t.y, t.z]));
        }
        if pose.rotation != UnitQuaternion::identity() {
            out.insert("rotation".into(), json!(frames::xyzw(&pose.rotation)));
        }
    }
    if let Some(scale) = node.scale {
        out.insert("scale".into(), json!(scale));
    }
    if let Some(mesh) = node.mesh {
        out.insert("mesh".into(), json!(mesh));
    }
    if !node.children.is_empty() {
        out.insert("children".into(), json!(node.children));
    }
    let mut extensions = Map::new();
    if node.physics != khr::NodePhysics::default() {
        extensions.insert(
            khr::PHYSICS.into(),
            serde_json::to_value(&node.physics).expect("serializes"),
        );
    }
    if let Some(robotics) = &node.robotics {
        extensions.insert(
            unstr::NAME.into(),
            serde_json::to_value(robotics).expect("serializes"),
        );
    }
    if !extensions.is_empty() {
        out.insert("extensions".into(), Value::Object(extensions));
    }
    Value::Object(out)
}

/// The KHR limits that leave exactly the URDF joint's degrees of freedom free. The joint
/// frame's X axis is the URDF axis.
fn physics_joint(joint: &urdf_rs::Joint) -> khr::PhysicsJoint {
    use urdf_rs::JointType as J;
    let bound = |v: f64| v.is_finite().then_some(v);
    let range = |linear: bool| khr::Limit {
        linear_axes: linear.then(|| vec![0]),
        angular_axes: (!linear).then(|| vec![0]),
        min: bound(joint.limit.lower),
        max: bound(joint.limit.upper),
    };
    let limits = match joint.joint_type {
        J::Revolute => vec![
            khr::Limit::lock_linear(&[0, 1, 2]),
            range(false),
            khr::Limit::lock_angular(&[1, 2]),
        ],
        J::Continuous => vec![
            khr::Limit::lock_linear(&[0, 1, 2]),
            khr::Limit::lock_angular(&[1, 2]),
        ],
        J::Prismatic => vec![
            range(true),
            khr::Limit::lock_linear(&[1, 2]),
            khr::Limit::lock_angular(&[0, 1, 2]),
        ],
        J::Fixed => vec![
            khr::Limit::lock_linear(&[0, 1, 2]),
            khr::Limit::lock_angular(&[0, 1, 2]),
        ],
        J::Floating => vec![],
        // Motion in the plane normal to the axis: lock X translation and tilt.
        J::Planar => vec![
            khr::Limit::lock_linear(&[0]),
            khr::Limit::lock_angular(&[1, 2]),
        ],
        J::Spherical => vec![khr::Limit::lock_linear(&[0, 1, 2])],
    };
    khr::PhysicsJoint { limits }
}

fn joint_extension(joint: &urdf_rs::Joint) -> unstr::Joint {
    use urdf_rs::JointType as J;
    let finite = |v: f64| v.is_finite().then_some(v);
    let limit = &joint.limit;
    unstr::Joint {
        joint_type: match joint.joint_type {
            J::Revolute => unstr::JointType::Revolute,
            J::Continuous => unstr::JointType::Continuous,
            J::Prismatic => unstr::JointType::Prismatic,
            J::Fixed => unstr::JointType::Fixed,
            J::Floating => unstr::JointType::Floating,
            J::Planar => unstr::JointType::Planar,
            J::Spherical => unstr::JointType::Spherical,
        },
        effort: finite(limit.effort),
        velocity: finite(limit.velocity),
        acceleration: finite(limit.acceleration),
        // urdf-rs copies `acceleration` into an unset `deceleration`, so exact equality
        // means "not given".
        #[allow(clippy::float_cmp)]
        deceleration: (limit.deceleration != limit.acceleration)
            .then_some(limit.deceleration)
            .and_then(finite),
        jerk: finite(limit.jerk),
        dynamics: joint.dynamics.as_ref().map(|d| unstr::Dynamics {
            damping: d.damping,
            friction: d.friction,
        }),
        mimic: joint.mimic.as_ref().map(|m| unstr::Mimic {
            joint: m.joint.clone(),
            multiplier: m.multiplier,
            offset: m.offset,
        }),
        safety_controller: joint
            .safety_controller
            .as_ref()
            .map(|s| unstr::SafetyController {
                soft_lower_limit: s.soft_lower_limit,
                soft_upper_limit: s.soft_upper_limit,
                k_position: s.k_position,
                k_velocity: s.k_velocity,
            }),
        calibration: joint.calibration.as_ref().map(|c| unstr::Calibration {
            rising: c.rising,
            falling: c.falling,
        }),
        encoder: None,
    }
}

/// The link/joint tree, validated.
struct Tree {
    link_index: HashMap<String, usize>,
    /// Child joints of each link.
    children: Vec<Vec<usize>>,
    root: usize,
}

impl Tree {
    fn new(robot: &urdf_rs::Robot) -> Result<Self, TopologyError> {
        let link_index: HashMap<String, usize> = robot
            .links
            .iter()
            .enumerate()
            .map(|(i, l)| (l.name.clone(), i))
            .collect();
        let mut children = vec![Vec::new(); robot.links.len()];
        let mut has_parent = vec![false; robot.links.len()];
        for (j, joint) in robot.joints.iter().enumerate() {
            let find = |link: &str| {
                link_index
                    .get(link)
                    .copied()
                    .ok_or_else(|| TopologyError::UnknownLink {
                        joint: joint.name.clone(),
                        link: link.to_string(),
                    })
            };
            let parent = find(&joint.parent.link)?;
            let child = find(&joint.child.link)?;
            if std::mem::replace(&mut has_parent[child], true) {
                return Err(TopologyError::TwoParents {
                    link: joint.child.link.clone(),
                });
            }
            children[parent].push(j);
        }
        let root_links: Vec<usize> = (0..robot.links.len()).filter(|&i| !has_parent[i]).collect();
        let [root_index] = root_links[..] else {
            return Err(TopologyError::RootCount {
                count: root_links.len(),
            });
        };
        Ok(Self {
            link_index,
            children,
            root: root_index,
        })
    }
}
