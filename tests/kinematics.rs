//! The loader and kinematic model against `nao.glb`, checked independently of the loader
//! by reading the raw glTF data.

use std::collections::HashSet;
use std::path::PathBuf;

use gltf::animation::util::ReadOutputs;
use nalgebra::Matrix4;

use bot::kinematics::{joint_rotation, quat_from_xyzw};
use bot::loader::load_character;

fn nao() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("nao.glb")
}

/// The left-arm wave in `nao.glb`, in stream id order.
const NAO_JOINTS: [&str; 13] = [
    "LShoulder",
    "LBicep",
    "LElbow",
    "LForeArm",
    "l_wrist",
    "LFinger11_link",
    "LFinger12_link",
    "LFinger13_link",
    "LFinger21_link",
    "LFinger22_link",
    "LFinger23_link",
    "LThumb1_link",
    "LThumb2_link",
];

#[test]
fn loads_every_animation_with_exact_names() {
    let (anim, kin) = load_character(&nao()).expect("load nao.glb");
    let names: Vec<&str> = anim.joints.iter().map(|j| j.name.as_str()).collect();
    assert_eq!(names, NAO_JOINTS);
    assert_eq!(
        names.iter().collect::<HashSet<_>>().len(),
        names.len(),
        "unique names"
    );
    assert!(
        (anim.duration - 7.5).abs() < 0.01,
        "duration = {}",
        anim.duration
    );

    for (id, joint) in anim.joints.iter().enumerate() {
        let axis = kin.nodes[joint.node].joint.expect("joint attached").axis;
        assert!(
            (axis.norm() - 1.0).abs() < 1e-9,
            "{} axis is a unit vector",
            joint.name
        );
        assert_eq!(kin.nodes[joint.node].joint.unwrap().id, id);
    }
}

#[test]
fn signed_angles_rebuild_every_keyframe() {
    let (anim, kin) = load_character(&nao()).expect("load nao.glb");
    let (doc, buffers, _) = gltf::import(nao()).expect("import");

    let mut checked = 0;
    let mut worst: f64 = 0.0;
    for channel in doc
        .animations()
        .flat_map(|a| a.channels().collect::<Vec<_>>())
    {
        let reader = channel.reader(|b| Some(&buffers[b.index()]));
        let Some(ReadOutputs::Rotations(rots)) = reader.read_outputs() else {
            continue;
        };
        let node = channel.target().node().index();
        let joint = anim
            .joints
            .iter()
            .find(|j| j.node == node)
            .expect("animated node is a joint");
        let rest = kin.nodes[node].rest_r;
        let axis = kin.nodes[node].joint.unwrap().axis;

        for (raw, key) in rots.into_f32().zip(&joint.keyframes) {
            let rebuilt = joint_rotation(&rest, &axis, f64::from(key.rpos));
            let err = rebuilt.angle_to(&quat_from_xyzw(raw));
            worst = worst.max(err);
            checked += 1;
        }
    }
    assert_eq!(checked, 13 * 180, "every keyframe of every joint");
    assert!(
        worst.to_degrees() < 0.1,
        "worst error {:.4}°",
        worst.to_degrees()
    );
}

#[test]
fn forward_kinematics_at_rest_matches_gltf() {
    let (_, kin) = load_character(&nao()).expect("load nao.glb");
    let (doc, _, _) = gltf::import(nao()).expect("import");

    // World matrices straight from glTF's node matrices, walking down from the roots.
    let mut expected = vec![Matrix4::<f64>::identity(); doc.nodes().count()];
    fn walk(node: &gltf::Node, parent: Matrix4<f64>, out: &mut [Matrix4<f64>]) {
        let local = Matrix4::from(node.transform().matrix()).cast::<f64>();
        let world = parent * local;
        out[node.index()] = world;
        for child in node.children() {
            walk(&child, world, out);
        }
    }
    for scene in doc.scenes() {
        for root in scene.nodes() {
            walk(&root, Matrix4::identity(), &mut expected);
        }
    }

    let rest_pose = vec![0.0; 13];
    for (i, world) in kin.forward(&rest_pose).iter().enumerate() {
        let diff = (world.to_homogeneous() - expected[i]).abs().max();
        assert!(
            diff < 1e-6,
            "node {} ({}) differs by {diff}",
            i,
            kin.nodes[i].name
        );
    }
}
