//! The loader on generic robots: a `to_gltf` joint model, an animation, both, or neither.
//!
//! Fixtures are built here from `to_gltf`'s mini URDF, plus animation channels injected
//! into the glb, so nothing depends on a particular robot.

use std::f64::consts::FRAC_1_SQRT_2;
use std::path::{Path, PathBuf};

use bot::loader::{load_robot, LoadError, LoadWarning, ModelSource};
use bot::types::{JointKind, Mimic};
use nalgebra::{Unit, UnitQuaternion, Vector3};
use serde_json::{json, Value};

fn mini_urdf() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tools/to_gltf/tests/fixtures/mini/robot.urdf")
}

fn mini_glb() -> Vec<u8> {
    to_gltf::urdf_to_glb::convert(&mini_urdf(), &to_gltf::urdf_to_glb::Options::default())
        .expect("convert the mini fixture")
        .glb
}

/// Write `bytes` to a per-test temporary file.
fn temp_glb(name: &str, bytes: &[u8]) -> PathBuf {
    let path = std::env::temp_dir().join(format!("bot_model_{}_{name}.glb", std::process::id()));
    std::fs::write(&path, bytes).unwrap();
    path
}

fn load(name: &str, bytes: &[u8]) -> Result<bot::loader::Loaded, LoadError> {
    let path = temp_glb(name, bytes);
    let result = load_robot(&path, None);
    std::fs::remove_file(path).unwrap();
    result
}

/// One animation channel to inject.
enum Track {
    Rotation(Vec<UnitQuaternion<f64>>),
    Translation(Vec<Vector3<f64>>),
}

fn node_index(json: &Value, name: &str) -> usize {
    json["nodes"]
        .as_array()
        .unwrap()
        .iter()
        .position(|n| n["name"] == name)
        .unwrap_or_else(|| panic!("no node named {name}"))
}

fn rest(json: &Value, node: usize) -> (Vector3<f64>, UnitQuaternion<f64>) {
    let n = &json["nodes"][node];
    let f = |v: &Value, k, d| v.get(k).and_then(Value::as_f64).unwrap_or(d);
    let (t, r) = (&n["translation"], &n["rotation"]);
    (
        Vector3::new(f(t, 0, 0.0), f(t, 1, 0.0), f(t, 2, 0.0)),
        UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(
            f(r, 3, 1.0),
            f(r, 0, 0.0),
            f(r, 1, 0.0),
            f(r, 2, 0.0),
        )),
    )
}

/// Add one animation with a channel per `(node name, times, track)` to a glb.
fn with_animation(glb: &[u8], tracks: &[(&str, Vec<f32>, Track)]) -> Vec<u8> {
    let parsed = gltf::binary::Glb::from_slice(glb).unwrap();
    let mut json: Value = serde_json::from_slice(&parsed.json).unwrap();
    let mut bin = parsed.bin.map(|b| b.into_owned()).unwrap_or_default();

    let mut add_accessor = |json: &mut Value, data: &[f32], kind: &str, minmax: bool| {
        while !bin.len().is_multiple_of(4) {
            bin.push(0);
        }
        let offset = bin.len();
        for v in data {
            bin.extend_from_slice(&v.to_le_bytes());
        }
        let views = json["bufferViews"].as_array_mut().unwrap();
        views.push(json!({"buffer": 0, "byteOffset": offset, "byteLength": data.len() * 4}));
        let view = views.len() - 1;
        let width = match kind {
            "SCALAR" => 1,
            "VEC3" => 3,
            _ => 4,
        };
        let mut accessor = json!({
            "bufferView": view, "componentType": 5126, "count": data.len() / width, "type": kind
        });
        if minmax {
            let lo = data.iter().copied().fold(f32::INFINITY, f32::min);
            let hi = data.iter().copied().fold(f32::NEG_INFINITY, f32::max);
            accessor["min"] = json!([lo]);
            accessor["max"] = json!([hi]);
        }
        let accessors = json["accessors"].as_array_mut().unwrap();
        accessors.push(accessor);
        accessors.len() - 1
    };

    let mut samplers = Vec::new();
    let mut channels = Vec::new();
    for (name, times, track) in tracks {
        let node = node_index(&json, name);
        let input = add_accessor(&mut json, times, "SCALAR", true);
        #[allow(clippy::cast_possible_truncation)]
        let (output, path) = match track {
            Track::Rotation(qs) => {
                let data: Vec<f32> = qs
                    .iter()
                    .flat_map(|q| [q.i as f32, q.j as f32, q.k as f32, q.w as f32])
                    .collect();
                (add_accessor(&mut json, &data, "VEC4", false), "rotation")
            }
            Track::Translation(ts) => {
                let data: Vec<f32> = ts
                    .iter()
                    .flat_map(|t| [t.x as f32, t.y as f32, t.z as f32])
                    .collect();
                (add_accessor(&mut json, &data, "VEC3", false), "translation")
            }
        };
        channels.push(json!({"sampler": samplers.len(), "target": {"node": node, "path": path}}));
        samplers.push(json!({"input": input, "output": output}));
    }
    json["animations"] = json!([{"name": "test", "samplers": samplers, "channels": channels}]);
    json["buffers"][0]["byteLength"] = json!(bin.len());

    gltf::binary::Glb {
        header: parsed.header,
        json: serde_json::to_vec(&json).unwrap().into(),
        bin: Some(bin.into()),
    }
    .to_vec()
    .unwrap()
}

fn id_of(loaded: &bot::loader::Loaded, name: &str) -> usize {
    loaded
        .joints
        .iter()
        .position(|j| j.name == name)
        .unwrap_or_else(|| panic!("no joint {name}"))
}

#[test]
fn a_joint_model_alone_gives_every_movable_joint() {
    let loaded = load("model_only", &mini_glb()).expect("load");
    assert_eq!(loaded.source, ModelSource::Robotics);
    assert_eq!(loaded.animated, 0, "no animation in the file");

    let mut names: Vec<_> = loaded.joints.iter().map(|j| j.name.as_str()).collect();
    names.sort_unstable();
    assert_eq!(
        names,
        ["extend", "grip", "shoulder", "spin"],
        "fixed joints are left out"
    );

    let shoulder = &loaded.joints[id_of(&loaded, "shoulder")];
    assert_eq!(shoulder.kind, JointKind::Revolute);
    assert_eq!(
        shoulder.node_name, "arm",
        "a joint moves its child link's node"
    );
    assert!(
        (shoulder.axis.into_inner() - Vector3::new(0.0, FRAC_1_SQRT_2, FRAC_1_SQRT_2)).norm()
            < 1e-12
    );
    assert_eq!((shoulder.lower, shoulder.upper), (-1.2, 2.1));
    assert_eq!((shoulder.velocity, shoulder.effort), (3.5, 12.0));

    let extend = &loaded.joints[id_of(&loaded, "extend")];
    assert_eq!(extend.kind, JointKind::Prismatic);
    assert_eq!((extend.lower, extend.upper), (0.0, 0.12));

    let spin = &loaded.joints[id_of(&loaded, "spin")];
    assert_eq!(spin.kind, JointKind::Continuous);
    assert!(spin.lower.is_infinite() && spin.upper.is_infinite());

    let grip = &loaded.joints[id_of(&loaded, "grip")];
    assert_eq!(
        grip.mimic,
        Some(Mimic {
            joint: id_of(&loaded, "extend"),
            multiplier: 2.5,
            offset: -0.1
        })
    );
}

#[test]
fn animation_follows_the_model_axis_and_sign() {
    let glb = mini_glb();
    let json: Value =
        serde_json::from_slice(&gltf::binary::Glb::from_slice(&glb).unwrap().json).unwrap();

    // spin's model axis is -X; its inferred axis is +X (largest component positive), so
    // the loader must flip the channel's angles back to the model's sign.
    let (_, wheel_r) = rest(&json, node_index(&json, "wheel"));
    let minus_x = Unit::new_normalize(Vector3::new(-1.0, 0.0, 0.0));
    let spin_angles = [0.0, 0.4, 0.8];
    let spin_track = spin_angles
        .iter()
        .map(|&a| wheel_r * UnitQuaternion::from_axis_angle(&minus_x, a))
        .collect();

    // extend slides 0..0.1 m along +Z of its rest frame.
    let (slider_t, slider_r) = rest(&json, node_index(&json, "slider"));
    let extend_positions = [0.0, 0.05, 0.1];
    let extend_track = extend_positions
        .iter()
        .map(|&q| slider_t + slider_r * (Vector3::z() * q))
        .collect();

    let animated = with_animation(
        &glb,
        &[
            ("wheel", vec![0.0, 0.5, 1.0], Track::Rotation(spin_track)),
            (
                "slider",
                vec![0.0, 0.5, 1.0],
                Track::Translation(extend_track),
            ),
        ],
    );
    let loaded = load("model_and_anim", &animated).expect("load");
    assert_eq!(loaded.source, ModelSource::Robotics);
    assert_eq!(loaded.animated, 2);
    assert!(loaded.warnings.is_empty(), "{:?}", loaded.warnings);

    let positions = |name: &str| -> Vec<f64> {
        loaded.animation.joints[id_of(&loaded, name)]
            .keyframes
            .iter()
            .map(|k| f64::from(k.rpos))
            .collect()
    };
    for (got, want) in positions("spin").iter().zip(spin_angles) {
        assert!((got - want).abs() < 1e-5, "spin {got} vs {want}");
    }
    for (got, want) in positions("extend").iter().zip(extend_positions) {
        assert!((got - want).abs() < 1e-5, "extend {got} vs {want}");
    }
    assert!(
        positions("shoulder").is_empty(),
        "unanimated joints have no keyframes"
    );
}

#[test]
fn an_animation_off_the_model_axis_is_rejected() {
    let glb = mini_glb();
    let json: Value =
        serde_json::from_slice(&gltf::binary::Glb::from_slice(&glb).unwrap().json).unwrap();
    let (_, arm_r) = rest(&json, node_index(&json, "arm"));
    // shoulder's axis is (0,1,1)/√2; rotate about +Y instead, 45° away.
    let track = [0.0, 0.5]
        .iter()
        .map(|&a| arm_r * UnitQuaternion::from_axis_angle(&Vector3::y_axis(), a))
        .collect();
    let animated = with_animation(&glb, &[("arm", vec![0.0, 1.0], Track::Rotation(track))]);

    match load("off_axis", &animated) {
        Err(LoadError::AxisMismatch { joint, degrees }) => {
            assert_eq!(joint, "shoulder");
            assert!((degrees - 45.0).abs() < 0.01, "{degrees}");
        }
        other => panic!(
            "expected AxisMismatch, got {:?}",
            other.map(|l| l.joints.len())
        ),
    }
}

#[test]
fn a_channel_on_a_non_joint_node_is_reported() {
    let glb = mini_glb();
    let json: Value =
        serde_json::from_slice(&gltf::binary::Glb::from_slice(&glb).unwrap().json).unwrap();
    // `base` is the root link: no joint moves it.
    let (_, base_r) = rest(&json, node_index(&json, "base"));
    let track = [0.0, 0.3]
        .iter()
        .map(|&a| base_r * UnitQuaternion::from_axis_angle(&Vector3::z_axis(), a))
        .collect();
    let animated = with_animation(&glb, &[("base", vec![0.0, 1.0], Track::Rotation(track))]);

    let loaded = load("unmatched", &animated).expect("load");
    assert_eq!(
        loaded.warnings,
        [LoadWarning::UnmatchedChannel {
            node: "base".into()
        }]
    );
}

#[test]
fn a_file_with_no_joints_is_an_error() {
    let json = json!({"asset": {"version": "2.0"}, "nodes": [{"name": "lonely"}], "scenes": [{"nodes": [0]}]});
    let glb = gltf::binary::Glb {
        header: gltf::binary::Header {
            magic: *b"glTF",
            version: 2,
            length: 0, // computed by to_vec
        },
        json: serde_json::to_vec(&json).unwrap().into(),
        bin: None,
    }
    .to_vec()
    .unwrap();
    assert!(matches!(load("empty", &glb), Err(LoadError::NoJoints)));
}

#[test]
fn loading_publishes_the_joint_model_to_the_ledger() {
    use bot::ledger::{joint_kind, LEDGER};

    let path = temp_glb("ledger", &mini_glb());
    let first = bot::data_pool::load(Path::new(&path)).expect("load");
    assert_eq!(first.joints, 4);

    let model = *LEDGER.model.pin();
    assert_eq!(model.count, 4);
    let version = model.version;
    assert!(version >= 1);

    let shoulder = bot::data_pool::with_state(|ch| {
        ch.joints.iter().position(|j| j.name == "shoulder").unwrap()
    })
    .unwrap();
    let spec = model.joints[shoulder];
    assert_eq!(spec.kind, joint_kind::REVOLUTE);
    assert_eq!((spec.lower, spec.upper), (-1.2, 2.1));
    assert_eq!(spec.mimic, -1);

    bot::data_pool::load(Path::new(&path)).expect("reload");
    assert_eq!(
        LEDGER.model.pin().version,
        version + 1,
        "every load bumps the version"
    );
    std::fs::remove_file(path).unwrap();
}
