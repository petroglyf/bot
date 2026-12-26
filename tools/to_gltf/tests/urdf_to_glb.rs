//! URDF → glb on the fixture: structure, physics extensions, and kinematics, each checked
//! against values computed independently from the URDF.

use std::collections::HashMap;
use std::path::PathBuf;

use nalgebra::{Isometry3, Matrix3, Translation3, UnitQuaternion, Vector3};
use serde_json::Value;
use to_gltf::ext::{khr, unstr};
use to_gltf::urdf_to_glb::{self, MissingMeshes, Options};
use to_gltf::{ConvertError, Warning};

fn fixture() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/mini/robot.urdf")
}

struct Converted {
    json: Value,
    warnings: Vec<Warning>,
}

fn convert() -> Converted {
    let out = urdf_to_glb::convert(&fixture(), &Options::default()).expect("convert fixture");
    gltf::Gltf::from_slice(&out.glb).expect("output is a valid glb");
    let raw = gltf::binary::Glb::from_slice(&out.glb).unwrap();
    Converted {
        json: serde_json::from_slice(&raw.json).unwrap(),
        warnings: out.warnings,
    }
}

fn nodes(json: &Value) -> HashMap<String, usize> {
    json["nodes"]
        .as_array()
        .unwrap()
        .iter()
        .enumerate()
        .map(|(i, n)| (n["name"].as_str().unwrap().to_string(), i))
        .collect()
}

fn local(json: &Value, i: usize) -> Isometry3<f64> {
    let n = &json["nodes"][i];
    let f = |v: &Value, k, d| v.get(k).and_then(Value::as_f64).unwrap_or(d);
    let (t, r) = (&n["translation"], &n["rotation"]);
    Isometry3::from_parts(
        Translation3::new(f(t, 0, 0.0), f(t, 1, 0.0), f(t, 2, 0.0)),
        UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(
            f(r, 3, 1.0),
            f(r, 0, 0.0),
            f(r, 1, 0.0),
            f(r, 2, 0.0),
        )),
    )
}

/// Pose of node `i` relative to the robot root (below the Z-up → Y-up node).
fn from_root(json: &Value, i: usize) -> Isometry3<f64> {
    let mut parent = HashMap::new();
    for (p, n) in json["nodes"].as_array().unwrap().iter().enumerate() {
        for c in n["children"].as_array().into_iter().flatten() {
            parent.insert(usize::try_from(c.as_u64().unwrap()).unwrap(), p);
        }
    }
    let mut pose = Isometry3::identity();
    let mut node = i;
    while let Some(&p) = parent.get(&node) {
        pose = local(json, node) * pose;
        node = p;
    }
    pose // the root's own rotation is not included
}

fn ext<T: serde::de::DeserializeOwned>(value: &Value, name: &str) -> Option<T> {
    value
        .get("extensions")?
        .get(name)
        .map(|v| serde_json::from_value(v.clone()).unwrap())
}

/// URDF rpy, computed by hand (not via the crate) as Rz·Ry·Rx.
fn rpy(r: f64, p: f64, y: f64) -> UnitQuaternion<f64> {
    UnitQuaternion::from_axis_angle(&Vector3::z_axis(), y)
        * UnitQuaternion::from_axis_angle(&Vector3::y_axis(), p)
        * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), r)
}

fn close(a: Isometry3<f64>, b: Isometry3<f64>) -> bool {
    (a.translation.vector - b.translation.vector).norm() < 1e-12
        && a.rotation.angle_to(&b.rotation) < 1e-12
}

#[test]
fn declares_extensions_without_requiring_them() {
    let c = convert();
    let used: Vec<&str> = c.json["extensionsUsed"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_str().unwrap())
        .collect();
    assert_eq!(used, [khr::PHYSICS, khr::SHAPES, unstr::NAME]);
    assert!(
        c.json.get("extensionsRequired").is_none(),
        "viewers must not need them"
    );

    let doc: unstr::Document = ext(&c.json, unstr::NAME).unwrap();
    assert_eq!(doc.robot, "mini");
    assert_eq!(doc.robot_materials, ["blue"]);
    assert_eq!(
        c.warnings,
        [Warning::DroppedElement {
            element: "gazebo",
            count: 1
        }],
        "the dropped <gazebo> is reported, never silent"
    );
}

#[test]
fn link_poses_match_urdf_forward_kinematics() {
    let c = convert();
    let n = nodes(&c.json);
    // By hand from the fixture's joint origins.
    let shoulder = Isometry3::from_parts(Translation3::new(0.1, 0.0, 0.1), rpy(0.0, 0.0, 0.5));
    let extend = Isometry3::from_parts(Translation3::new(0.0, 0.0, 0.3), rpy(0.3, 0.0, 0.0));
    let spin = Isometry3::from_parts(
        Translation3::new(0.0, 0.05, 0.0),
        rpy(0.0, std::f64::consts::FRAC_PI_2, 0.0),
    );
    for (link, expected) in [
        ("base", Isometry3::identity()),
        ("arm", shoulder),
        ("slider", shoulder * extend),
        ("wheel", shoulder * extend * spin),
    ] {
        assert!(close(from_root(&c.json, n[link]), expected), "{link} pose");
    }
}

#[test]
fn inertia_is_principal_form_of_the_urdf_tensor() {
    let c = convert();
    let base = &c.json["nodes"][nodes(&c.json)["base"]];
    let motion = ext::<khr::NodePhysics>(base, khr::PHYSICS)
        .unwrap()
        .motion
        .unwrap();
    assert!((motion.mass - 2.5).abs() < 1e-15);
    assert_eq!(motion.center_of_mass, [0.01, -0.02, 0.05]);

    // Expected: the URDF tensor rotated by the inertial rpy into the link frame.
    let i = Matrix3::new(
        0.03, 0.001, -0.002, 0.001, 0.04, 0.0005, -0.002, 0.0005, 0.05,
    );
    let r = rpy(0.1, 0.2, 0.3).to_rotation_matrix().into_inner();
    let expected = r * i * r.transpose();

    let d = motion.inertia_diagonal.unwrap();
    let q = motion.inertia_orientation.unwrap();
    let q = UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(q[3], q[0], q[1], q[2]));
    let rq = q.to_rotation_matrix().into_inner();
    let rebuilt = rq * Matrix3::from_diagonal(&Vector3::from(d)) * rq.transpose();
    assert!(
        (rebuilt - expected).norm() < 1e-15,
        "R·diag·Rᵀ = URDF tensor"
    );
    assert!(d.iter().all(|&m| m > 0.0));

    // Massless links carry no motion at all.
    let finger = &c.json["nodes"][nodes(&c.json)["finger"]];
    assert!(ext::<khr::NodePhysics>(finger, khr::PHYSICS).is_none_or(|p| p.motion.is_none()));
}

#[test]
fn joints_become_khr_limits_on_an_axis_aligned_frame() {
    let c = convert();
    let n = nodes(&c.json);
    let physics: khr::DocumentPhysics = ext(&c.json, khr::PHYSICS).unwrap();

    let frame = &c.json["nodes"][n["shoulder"]];
    let joint = ext::<khr::NodePhysics>(frame, khr::PHYSICS)
        .unwrap()
        .joint
        .unwrap();
    assert_eq!(joint.connected_node, n["shoulder/child_frame"]);

    // Revolute: translation locked, X rotation in [lower, upper], Y/Z rotation locked.
    let limits = &physics.physics_joints[joint.joint].limits;
    assert_eq!(limits[0], khr::Limit::lock_linear(&[0, 1, 2]));
    assert_eq!(limits[1].angular_axes.as_deref(), Some(&[0][..]));
    assert_eq!((limits[1].min, limits[1].max), (Some(-1.2), Some(2.1)));
    assert_eq!(limits[2], khr::Limit::lock_angular(&[1, 2]));

    // The child-side frame's X is the (normalised) URDF axis, in the child link frame.
    let x = local(&c.json, n["shoulder/child_frame"]).rotation * Vector3::x();
    assert!((x - Vector3::new(0.0, 1.0, 1.0).normalize()).norm() < 1e-12);
    // Both frames coincide at zero joint position.
    assert!(close(
        from_root(&c.json, n["shoulder"]),
        from_root(&c.json, n["shoulder/child_frame"])
    ));

    // Leftovers live in UNSTR_robotics.
    let Some(unstr::Node::Joint(data)) = ext(frame, unstr::NAME) else {
        panic!("joint data")
    };
    assert_eq!(data.joint_type, unstr::JointType::Revolute);
    assert_eq!((data.effort, data.velocity), (Some(12.0), Some(3.5)));
    assert_eq!(
        data.dynamics,
        Some(unstr::Dynamics {
            damping: 0.7,
            friction: 0.05
        })
    );
    // The `<encoder>` URDF extension lands here too.
    assert_eq!(
        data.encoder,
        Some(unstr::Encoder {
            range: 4096.0,
            zero_deg: 180.0,
            direction: -1
        })
    );

    // Continuous: no X rotation limit at all.
    let spin = ext::<khr::NodePhysics>(&c.json["nodes"][n["spin"]], khr::PHYSICS)
        .unwrap()
        .joint
        .unwrap();
    assert!(physics.physics_joints[spin.joint]
        .limits
        .iter()
        .all(|l| l.angular_axes.as_deref() != Some(&[0][..])));
}

#[test]
fn colliders_use_implicit_shapes_and_unrendered_meshes() {
    let c = convert();
    let n = nodes(&c.json);
    let shapes: khr::DocumentShapes = ext(&c.json, khr::SHAPES).unwrap();
    let collider = |name: &str| {
        ext::<khr::NodePhysics>(&c.json["nodes"][n[name]], khr::PHYSICS)
            .unwrap()
            .collider
            .unwrap()
    };

    let cyl = collider("arm/collision0").geometry.shape.unwrap();
    assert_eq!(
        shapes.shapes[cyl],
        khr::Shape::Cylinder {
            cylinder: khr::RoundShape {
                height: 0.3,
                radius_top: 0.03,
                radius_bottom: 0.03
            }
        }
    );
    // URDF cylinders run along Z, KHR along Y: node rotation = origin rpy · Rx(90°).
    let expected = rpy(0.2, 0.0, 0.0)
        * UnitQuaternion::from_axis_angle(&Vector3::x_axis(), std::f64::consts::FRAC_PI_2);
    assert!(
        local(&c.json, n["arm/collision0"])
            .rotation
            .angle_to(&expected)
            < 1e-12
    );

    // A mesh collider references a glTF mesh, but its node has no `mesh`: not rendered.
    let mesh_collider = collider("slider/collision0");
    assert!(mesh_collider.geometry.mesh.is_some());
    assert!(c.json["nodes"][n["slider/collision0"]]
        .get("mesh")
        .is_none());
    assert_eq!(
        c.json["nodes"][n["slider/collision0"]]["scale"],
        serde_json::json!([0.5, 0.5, 2.0])
    );
    assert!(
        c.json["nodes"][n["slider/visual0"]].get("mesh").is_some(),
        "visuals are rendered"
    );
}

#[test]
fn missing_meshes_fail_or_are_kept_by_reference() {
    let urdf = r#"<robot name="m"><link name="a"><visual><geometry><mesh filename="nope.stl"/></geometry></visual></link></robot>"#;
    let dir = std::env::temp_dir();
    let err = urdf_to_glb::convert_str(urdf, &dir, &Options::default())
        .err()
        .unwrap();
    assert!(matches!(err, ConvertError::MeshNotFound { .. }), "{err}");

    let skip = Options {
        missing_meshes: MissingMeshes::Skip,
        ..Options::default()
    };
    let out = urdf_to_glb::convert_str(urdf, &dir, &skip).unwrap();
    assert_eq!(
        out.warnings,
        [Warning::MissingMesh {
            uri: "nope.stl".into()
        }]
    );
    let back = to_gltf::glb_to_urdf::convert(&out.glb, &Default::default()).unwrap();
    let urdf_rs::Geometry::Mesh { filename, .. } = &back.robot.links[0].visual[0].geometry else {
        panic!()
    };
    assert_eq!(
        filename, "nope.stl",
        "the reference survives so glb2urdf restores it"
    );
}

/// The committed schema matches `ext/unstr.rs`. `UPDATE_SCHEMA=1` rewrites it.
#[test]
fn unstr_schema_file_is_up_to_date() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("UNSTR_robotics.schema.json");
    let expected = unstr::json_schema_text();
    if std::env::var_os("UPDATE_SCHEMA").is_some() {
        std::fs::write(&path, &expected).unwrap();
        return;
    }
    assert!(
        std::fs::read_to_string(&path).unwrap_or_default() == expected,
        "UNSTR_robotics.schema.json is stale: run `UPDATE_SCHEMA=1 cargo test -p to_gltf`"
    );
}

#[test]
fn an_invalid_encoder_is_a_typed_error() {
    let text = std::fs::read_to_string(fixture())
        .unwrap()
        .replace("direction=\"-1\"", "direction=\"3\"");
    let base = fixture().parent().unwrap().to_path_buf();
    match urdf_to_glb::convert_str(&text, &base, &Options::default()) {
        Err(to_gltf::ConvertError::BadEncoder { joint, .. }) => assert_eq!(joint, "shoulder"),
        other => panic!("expected BadEncoder, got {:?}", other.map(|o| o.warnings)),
    }
}
