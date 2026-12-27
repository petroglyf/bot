//! The remote kit: the point-cloud message, writing it into the ledger, endpoints, and
//! (opt-in, needs multicast) mDNS discovery.

use std::time::{Duration, Instant};

use bot::kits::remote::discovery::Discovery;
use bot::kits::remote::protocol::Encoders;
use bot::kits::remote::protocol::{endpoint, Cloud, CloudError, BYTES_PER_POINT};
use bot::kits::remote::uplink::{store, store_encoders};
use bot::kits::visualization::protocol::{decode, encode};
use bot::ledger::{PointCloud, LEDGER};

fn cloud(points: &[[i16; 3]]) -> Cloud {
    Cloud {
        seq: 3,
        t_unix_us: 1_700_000_000_000_000,
        count: u32::try_from(points.len()).unwrap(),
        stride: 2,
        xyz_mm: points
            .iter()
            .flatten()
            .flat_map(|v| v.to_le_bytes())
            .collect(),
    }
}

#[test]
fn clouds_travel_as_one_msgpack_bin() {
    let c = cloud(&[[1, -2, 3], [400, 500, -600]]);
    let bytes = encode(&c).unwrap();
    assert_eq!(decode::<Cloud>(&bytes).unwrap(), c);

    // The points are a single `bin 8` (0xc4, length 12), not an array of numbers.
    let hex: String = bytes.iter().map(|b| format!("{b:02x}")).collect();
    assert!(
        hex.contains("a678797a5f6d6dc40c"),
        "xyz_mm key then bin8(12): {hex}"
    );
}

#[test]
fn malformed_clouds_are_rejected() {
    let mut c = cloud(&[[1, 2, 3]]);
    assert_eq!(c.validate(), Ok(()));

    c.xyz_mm.pop();
    assert_eq!(
        c.validate(),
        Err(CloudError::Length {
            count: 1,
            bytes: BYTES_PER_POINT - 1
        })
    );

    let too_many = u32::try_from(PointCloud::CAPACITY + 1).unwrap();
    c.count = too_many;
    assert!(matches!(c.validate(), Err(CloudError::TooLarge { .. })));
}

#[test]
fn a_cloud_is_written_into_the_ledger_in_place() {
    // The entry is ~12 MB: never build one on the stack; use the static ledger.
    let mut writer = LEDGER
        .cloud
        .writer()
        .expect("single writer in this test binary");
    store(&mut writer, &cloud(&[[1, -2, 3], [400, 500, -600]]));

    let view = LEDGER.cloud.pin();
    assert_eq!((view.seq, view.count, view.stride), (3, 2, 2));
    assert_eq!(view.coords(), [1, -2, 3, 400, 500, -600]);
}

#[test]
fn endpoints_take_an_optional_port() {
    assert_eq!(endpoint("jetson.local", 31339), "tcp://jetson.local:31339");
    assert_eq!(endpoint("10.0.0.5:4000", 31339), "tcp://10.0.0.5:4000");
}

/// Advertise and browse in one process. Opt-in: needs multicast on a network interface.
#[test]
#[ignore = "needs mDNS multicast; run with --ignored"]
fn discovery_finds_an_advertised_service() {
    const SERVICE: &str = "_bot-test._tcp.local.";
    let discovery = Discovery::new().expect("start mDNS");
    let _ad = discovery
        .advertise(SERVICE, "test", 45678, &[("rpc", "45679".into())])
        .expect("advertise");
    let browser = discovery.browse(SERVICE).expect("browse");

    let deadline = Instant::now() + Duration::from_secs(5);
    while Instant::now() < deadline {
        if let Some(found) = browser.poll().into_iter().find(|f| f.port == 45678) {
            assert_eq!(found.txt.get("rpc").map(String::as_str), Some("45679"));
            assert!(found.endpoint().ends_with(":45678"));
            return;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    panic!("service not found within 5 s");
}

#[test]
fn encoder_counts_are_converted_with_the_glb_settings() {
    // The mini fixture: shoulder has range 4096, zero 180°, direction -1; spin has range
    // 1024; extend (prismatic) and grip have no encoder.
    let urdf = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tools/to_gltf/tests/fixtures/mini/robot.urdf");
    let glb = to_gltf::urdf_to_glb::convert(&urdf, &to_gltf::urdf_to_glb::Options::default())
        .unwrap()
        .glb;
    let path = std::env::temp_dir().join(format!("bot_remote_{}.glb", std::process::id()));
    std::fs::write(&path, glb).unwrap();
    bot::data_pool::load(&path).unwrap();
    std::fs::remove_file(&path).unwrap();

    let (ids, joints) = bot::data_pool::with_state(|ch| {
        let id = |name: &str| ch.joints.iter().position(|j| j.name == name).unwrap();
        (
            [id("shoulder"), id("spin"), id("extend"), id("grip")],
            ch.joints.clone(),
        )
    })
    .unwrap();
    let mut counts = vec![None; joints.len()];
    counts[ids[0]] = Some(3072); // 270° - 180° = 90°, reversed: -90°
    counts[ids[1]] = Some(256); // a quarter turn: +90°
    counts[ids[2]] = Some(100); // prismatic: not converted
                                // grip: no reading at all

    let mut writer = LEDGER
        .measured
        .writer()
        .expect("single writer in this test binary");
    let now = bot::timer::now_unix_us();
    store_encoders(
        &mut writer,
        &Encoders {
            seq: 5,
            t_unix_us: now,
            counts,
        },
        &joints,
        now,
    );

    let m = LEDGER.measured.pin();
    assert_eq!(m.seq, 5);
    assert!((m.position(ids[0], now).to_degrees() + 90.0).abs() < 1e-9);
    assert!((m.position(ids[1], now).to_degrees() - 90.0).abs() < 1e-9);
    assert!(m.position(ids[2], now).is_nan(), "prismatic");
    assert!(m.position(ids[3], now).is_nan(), "no reading");
    let later = now + bot::ledger::MeasuredFrame::STALE_AFTER_US;
    assert!(m.position(ids[0], later).is_nan(), "stale after 0.5 s");
}
