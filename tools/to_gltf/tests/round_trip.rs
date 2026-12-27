//! URDF → glb → URDF: every field survives. Poses, axes and inertia are compared
//! semantically (the inertia comes back in the link frame with `rpy = 0`).

mod common;

use std::path::PathBuf;

use to_gltf::{glb_to_urdf, urdf_to_glb};

fn fixture() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/mini/robot.urdf")
}

fn round_trip(options: &glb_to_urdf::Options) -> (urdf_rs::Robot, urdf_rs::Robot) {
    let original = urdf_rs::read_file(fixture()).unwrap();
    let glb = urdf_to_glb::convert(&fixture(), &urdf_to_glb::Options::default())
        .unwrap()
        .glb;
    let back = glb_to_urdf::convert(&glb, options).unwrap().robot;
    // Through XML too, so the written URDF parses.
    let text = urdf_rs::write_to_string(&back).unwrap();
    (original, urdf_rs::read_from_string(&text).unwrap())
}

#[test]
fn every_field_survives_the_round_trip() {
    let (a, b) = round_trip(&glb_to_urdf::Options::default());
    common::assert_same_robot(&a, &b);
}

#[test]
fn encoders_survive_the_round_trip_into_urdf_text() {
    let original =
        to_gltf::encoder::read_encoders(&std::fs::read_to_string(fixture()).unwrap()).unwrap();
    assert_eq!(original.len(), 2, "shoulder and spin");
    let glb = urdf_to_glb::convert(&fixture(), &urdf_to_glb::Options::default())
        .unwrap()
        .glb;
    let back = glb_to_urdf::convert(&glb, &glb_to_urdf::Options::default()).unwrap();
    assert_eq!(back.encoders, original);
    // What `glb2urdf` writes: urdf-rs output plus the encoders, still a valid URDF.
    let text = to_gltf::encoder::with_encoders(
        &urdf_rs::write_to_string(&back.robot).unwrap(),
        &back.encoders,
    );
    urdf_rs::read_from_string(&text).unwrap();
    assert_eq!(to_gltf::encoder::read_encoders(&text).unwrap(), original);
}

#[test]
fn exported_meshes_are_readable_stl() {
    let dir = std::env::temp_dir().join(format!("to_gltf_export_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let options = glb_to_urdf::Options {
        export_meshes: Some(glb_to_urdf::MeshExport {
            dir: dir.clone(),
            uri_prefix: "meshes".into(),
        }),
    };
    let (_, back) = round_trip(&options);
    let slider = back.links.iter().find(|l| l.name == "slider").unwrap();
    let urdf_rs::Geometry::Mesh { filename, scale } = &slider.visual[0].geometry else {
        panic!()
    };
    assert_eq!(filename, "meshes/slider_visual0.stl");
    assert_eq!(
        scale.map(|s| s.0),
        Some([0.5, 0.5, 2.0]),
        "scale stays on the URDF, not baked in"
    );

    let stl = mesh_loader::Loader::default()
        .load(dir.join("slider_visual0.stl"))
        .unwrap();
    assert_eq!(stl.meshes[0].faces.len(), 4, "the fixture tetrahedron");
    std::fs::remove_dir_all(dir).unwrap();
}
