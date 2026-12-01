//! Real-world check on the NAO URDF (ros-naoqi/nao_robot). Opt-in, because the URDF and
//! its meshes (which have their own license) are not committed:
//!
//! ```text
//! NAO_URDF=/path/to/nao.urdf cargo test -p to_gltf --test nao -- --ignored
//! ```
//!
//! Without `nao_meshes` on `ROS_PACKAGE_PATH`, meshes are skipped but every reference is
//! kept, so the round trip is still complete.

mod common;

use std::path::PathBuf;

use to_gltf::urdf_to_glb::{MissingMeshes, Options};
use to_gltf::{glb_to_urdf, urdf_to_glb, Warning};

#[test]
#[ignore = "needs NAO_URDF=/path/to/nao.urdf"]
fn nao_round_trips() {
    let path = PathBuf::from(std::env::var("NAO_URDF").expect("set NAO_URDF"));
    let original = urdf_rs::read_file(&path).unwrap();

    let options = Options {
        missing_meshes: MissingMeshes::Skip,
        ..Options::default()
    };
    let out = urdf_to_glb::convert(&path, &options).unwrap();
    gltf::Gltf::from_slice(&out.glb).expect("valid glb");
    for w in &out.warnings {
        assert!(
            matches!(
                w,
                Warning::MissingMesh { .. } | Warning::DroppedElement { .. }
            ),
            "unexpected warning: {w}"
        );
    }

    let back = glb_to_urdf::convert(&out.glb, &glb_to_urdf::Options::default())
        .unwrap()
        .robot;
    let back = urdf_rs::read_from_string(&urdf_rs::write_to_string(&back).unwrap()).unwrap();
    assert_eq!(original.joints.len(), back.joints.len());
    common::assert_same_robot(&original, &back);
}
