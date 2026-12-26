//! The msgpack wire protocol: round trips, golden bytes that pin the format, and the
//! committed JSON Schema that other languages are generated from.
//!
//! The same golden bytes are checked by `bot/viz/tests/test_protocol.py`, so the Rust
//! and Python sides can't drift apart silently.

use std::path::PathBuf;

use bot::kits::visualization::protocol::{
    decode, encode, json_schema_text, ErrorCode, JointInfo, JointKind, JointSpec, MimicSpec, Pose,
    Reply, Request, SCHEMA_PATH,
};

/// The committed schema must match `protocol.rs`. Run `UPDATE_SCHEMA=1 cargo test` to
/// rewrite it, then `uv run datamodel-codegen` to regenerate the Python classes.
#[test]
fn schema_file_is_up_to_date() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(SCHEMA_PATH);
    let expected = json_schema_text();
    if std::env::var_os("UPDATE_SCHEMA").is_some() {
        std::fs::write(&path, &expected).expect("write schema");
        return;
    }
    let committed = std::fs::read_to_string(&path).unwrap_or_default();
    assert!(
        committed == expected,
        "{SCHEMA_PATH} is stale: run `UPDATE_SCHEMA=1 cargo test --test protocol`, \
         then `uv run datamodel-codegen`"
    );
}

/// `Request::LookAt { x: 1.0, y: 2.0, z: 3.0 }`
const GOLDEN_LOOK_AT: &str =
    "84a474797065a64c6f6f6b4174a178cb3ff0000000000000a179cb4000000000000000a17acb4008000000000000";

/// `Pose { seq: 7, t: 500_000, angles: vec![0.25, -1.0] }` (t = 0.5 s in µs)
const GOLDEN_POSE: &str =
    "83a373657107a174ce0007a120a6616e676c657392cb3fd0000000000000cbbff0000000000000";

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

fn round_trip<T>(value: &T)
where
    T: serde::Serialize + serde::de::DeserializeOwned + PartialEq + std::fmt::Debug,
{
    let back: T = decode(&encode(value).unwrap()).unwrap();
    assert_eq!(&back, value);
}

#[test]
fn every_request_round_trips() {
    for request in [
        Request::Connect,
        Request::Disconnect,
        Request::StreamSpec,
        Request::StartAnim,
        Request::StopAnim,
        Request::GetCharName,
        Request::GetMotorJoints,
        Request::GetJointModel,
        Request::LoadChar {
            path: "nao.glb".into(),
        },
        Request::LookAt {
            x: 1.0,
            y: -2.0,
            z: 3.5,
        },
        Request::PointAt {
            x: 0.0,
            y: 0.0,
            z: 1.0,
        },
    ] {
        round_trip(&request);
    }
}

#[test]
fn every_reply_round_trips() {
    for reply in [
        Reply::Ok,
        Reply::Text {
            value: "nao".into(),
        },
        Reply::Joints {
            joints: vec![JointInfo {
                id: 0,
                name: "LShoulder".into(),
            }],
        },
        Reply::JointModel {
            joints: vec![
                JointSpec {
                    id: 0,
                    name: "shoulder".into(),
                    node: "arm".into(),
                    kind: JointKind::Revolute,
                    axis: [0.0, 0.6, 0.8],
                    lower: -1.5,
                    upper: 1.5,
                    velocity: 2.0,
                    effort: 10.0,
                    mimic: None,
                },
                JointSpec {
                    id: 1,
                    name: "spin".into(),
                    node: "wheel".into(),
                    kind: JointKind::Continuous,
                    axis: [-1.0, 0.0, 0.0],
                    lower: f64::NEG_INFINITY,
                    upper: f64::INFINITY,
                    velocity: 0.0,
                    effort: 0.0,
                    mimic: Some(MimicSpec {
                        joint: 0,
                        multiplier: -2.0,
                        offset: 0.1,
                    }),
                },
            ],
        },
        Reply::Vec3 {
            x: 1.0,
            y: 2.0,
            z: 3.0,
        },
        Reply::Error {
            code: ErrorCode::LoadImport,
            detail: "nope".into(),
        },
    ] {
        round_trip(&reply);
    }
}

#[test]
fn pose_round_trips() {
    round_trip(&Pose {
        seq: 42,
        t: 1_250_000,
        angles: vec![0.1, -0.2, 0.3],
    });
}

#[test]
fn golden_bytes_are_stable() {
    let look_at = encode(&Request::LookAt {
        x: 1.0,
        y: 2.0,
        z: 3.0,
    })
    .unwrap();
    assert_eq!(hex(&look_at), GOLDEN_LOOK_AT);

    let pose = encode(&Pose {
        seq: 7,
        t: 500_000,
        angles: vec![0.25, -1.0],
    })
    .unwrap();
    assert_eq!(hex(&pose), GOLDEN_POSE);
}

#[test]
fn unit_variants_are_tagged_maps() {
    // {"type": "GetCharName"}: what a Python client sends.
    let bytes = encode(&Request::GetCharName).unwrap();
    assert_eq!(hex(&bytes), "81a474797065ab476574436861724e616d65");
}

#[test]
fn load_failures_become_typed_codes() {
    let err = bot::loader::load_character(std::path::Path::new("does-not-exist.glb"))
        .expect_err("missing file");
    assert!(matches!(err, bot::loader::LoadError::Read { .. }));

    let Reply::Error { code, detail } = Reply::error(ErrorCode::from(&err), &err) else {
        panic!("expected an error reply");
    };
    assert_eq!(code, ErrorCode::LoadImport);
    // The detail carries the whole cause chain, for humans.
    assert!(
        detail.starts_with("could not read does-not-exist.glb: "),
        "{detail}"
    );

    // On the wire the code is its variant name, and it round-trips as the enum.
    let back: Reply = decode(
        &encode(&Reply::Error {
            code,
            detail: String::new(),
        })
        .unwrap(),
    )
    .unwrap();
    assert_eq!(
        back,
        Reply::Error {
            code: ErrorCode::LoadImport,
            detail: String::new()
        }
    );
}
