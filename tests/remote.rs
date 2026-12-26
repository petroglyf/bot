//! The remote kit: the point-cloud message, writing it into the ledger, endpoints, and
//! (opt-in, needs multicast) mDNS discovery.

use std::time::{Duration, Instant};

use bot::kits::remote::cloud::store;
use bot::kits::remote::discovery::Discovery;
use bot::kits::remote::protocol::{endpoint, Cloud, CloudError, BYTES_PER_POINT};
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
