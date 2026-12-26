//! The Feather wire format (golden lines) and the synthetic point source.

use meerkat::cloud::{PointSource, Synthetic};
use meerkat::serial::{header_line, joints_line, parse_encoders, Message};

#[test]
fn header_lists_names_in_id_order() {
    let names = ["shoulder", "elbow", "wrist yaw"].map(String::from);
    // Whitespace inside a name would split it, so it becomes `_`.
    assert_eq!(header_line(&names), "H 3 shoulder elbow wrist_yaw\n");
    assert_eq!(header_line(&[]), "H 0\n");
}

#[test]
fn encoder_lines_parse_into_raw_counts() {
    assert_eq!(
        parse_encoders("E 3 2048 - 512\n"),
        Some((3, vec![Some(2048), None, Some(512)]))
    );
    assert_eq!(parse_encoders("E 9"), Some((9, vec![])), "no joints yet");
    assert_eq!(
        parse_encoders("E 1 -12 4096"),
        Some((1, vec![Some(-12), Some(4096)]))
    );
    for bad in ["J 1 0.5", "E", "E x 1", "E 1 2.5", "E 1 abc", "# E 1 2", ""] {
        assert_eq!(parse_encoders(bad), None, "{bad:?}");
    }
}

#[test]
fn joints_have_four_decimals() {
    assert_eq!(
        joints_line(42, &[0.0, -1.234_56, 0.5]),
        "J 42 0.0000 -1.2346 0.5000\n"
    );
    assert_eq!(
        Message::Joints {
            seq: 1,
            positions: vec![]
        }
        .line(),
        "J 1\n"
    );
}

#[test]
fn synthetic_clouds_have_the_kinect_geometry() {
    let mut source = Synthetic::new();
    let mut buf = Vec::new();

    let full = source.capture(1, &mut buf).unwrap();
    assert_eq!(full, 640 * 576, "NFOV unbinned");
    assert_eq!(buf.len(), full as usize * 6);

    let quarter = source.capture(2, &mut buf).unwrap();
    assert_eq!(quarter, 320 * 288);

    // Every point sits about 1.5 m away (±150 mm ripple), z first decoded as i16 LE.
    for point in buf.chunks_exact(6) {
        let z = i16::from_le_bytes([point[4], point[5]]);
        assert!((1349..=1651).contains(&z), "z = {z}");
    }
}

/// Real I/O against a pty pair: the header and joint lines arrive as the Feather would
/// see them.
#[test]
#[cfg(unix)]
fn lines_reach_the_device() {
    use std::io::Read;
    use std::os::fd::FromRawFd;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{mpsc, Arc};
    use std::time::{Duration, Instant};

    // A pty pair: meerkat writes the device end (by path), we read the controller end.
    let (mut controller, mut device) = (0, 0);
    // SAFETY: openpty fills two fresh descriptors, which this test then owns.
    let rc = unsafe {
        openpty(
            &mut controller,
            &mut device,
            std::ptr::null_mut(),
            std::ptr::null(),
            std::ptr::null(),
        )
    };
    assert_eq!(rc, 0, "openpty");
    // SAFETY: ttyname returns a NUL-terminated buffer for a valid tty descriptor.
    let path = unsafe { std::ffi::CStr::from_ptr(ttyname(device)) }
        .to_string_lossy()
        .into_owned();
    // SAFETY: both descriptors are ours; File closes them on drop.
    let (mut feather, _device) = unsafe {
        (
            std::fs::File::from_raw_fd(controller),
            std::fs::File::from_raw_fd(device),
        )
    };

    // Read on a helper thread, so a missing line fails the test instead of hanging it.
    let (text_tx, text_rx) = mpsc::channel::<String>();
    std::thread::spawn(move || {
        let mut buf = [0_u8; 256];
        while let Ok(n) = feather.read(&mut buf) {
            if n == 0
                || text_tx
                    .send(String::from_utf8_lossy(&buf[..n]).into_owned())
                    .is_err()
            {
                return;
            }
        }
    });

    let (tx, rx) = mpsc::sync_channel(8);
    let stop = Arc::new(AtomicBool::new(false));
    let (encoders_tx, _encoders_rx) = mpsc::sync_channel(8);
    let handle = meerkat::serial::spawn(path, 115_200, rx, encoders_tx, Arc::clone(&stop)).unwrap();
    tx.send(Message::Header(vec!["a".into(), "b".into()]))
        .unwrap();
    tx.send(Message::Joints {
        seq: 7,
        positions: vec![0.1, -0.2],
    })
    .unwrap();

    let deadline = Instant::now() + Duration::from_secs(5);
    let mut text = String::new();
    while !text.contains("J 7 0.1000 -0.2000\n") {
        let left = deadline.saturating_duration_since(Instant::now());
        match text_rx.recv_timeout(left) {
            Ok(chunk) => text.push_str(&chunk),
            Err(_) => panic!("lines never arrived; got {text:?}"),
        }
    }
    // A tty may translate \n to \r\n on the way out; compare without \r.
    let text = text.replace('\r', "");
    assert!(text.starts_with("# meerkat "), "{text}");
    assert!(text.contains("H 2 a b\nJ 7 "), "{text}");

    stop.store(true, Ordering::Relaxed);
    drop(tx);
    handle.join().unwrap();
}

/// A fake Feather writes `E` lines; meerkat's serial reader parses them and the uplink
/// publishes them, where a subscriber (standing in for `bot`) receives the raw counts.
#[test]
#[cfg(unix)]
fn encoder_lines_from_the_feather_reach_the_uplink() {
    use std::io::{Read, Write};
    use std::os::fd::FromRawFd;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{mpsc, Arc};
    use std::time::{Duration, Instant};

    use bot::kits::remote::protocol::{Encoders, ENCODERS_TOPIC};
    use bot::kits::visualization::protocol::decode;

    let (mut controller, mut device) = (0, 0);
    // SAFETY: openpty fills two fresh descriptors, which this test then owns.
    let rc = unsafe {
        openpty(
            &mut controller,
            &mut device,
            std::ptr::null_mut(),
            std::ptr::null(),
            std::ptr::null(),
        )
    };
    assert_eq!(rc, 0, "openpty");
    // SAFETY: ttyname returns a NUL-terminated buffer for a valid tty descriptor.
    let path = unsafe { std::ffi::CStr::from_ptr(ttyname(device)) }
        .to_string_lossy()
        .into_owned();
    // SAFETY: both descriptors are ours; File closes them on drop.
    let (mut feather, _device) = unsafe {
        (
            std::fs::File::from_raw_fd(controller),
            std::fs::File::from_raw_fd(device),
        )
    };

    let stop = Arc::new(AtomicBool::new(false));
    let (_joints_tx, joints_rx) = mpsc::sync_channel::<Message>(8);
    let (encoders_tx, encoders_rx) = mpsc::sync_channel(32);
    let serial =
        meerkat::serial::spawn(path, 115_200, joints_rx, encoders_tx, Arc::clone(&stop)).unwrap();
    // A port of our own, so a real meerkat on this machine doesn't interfere.
    let port = 40_000 + u16::try_from(std::process::id() % 20_000).unwrap();
    let uplink = meerkat::cloud::spawn(
        Box::new(Synthetic::new()),
        0.5, // clouds every 2 s: encoder frames must not wait for them
        16,
        port,
        None,
        encoders_rx,
        &stop,
    )
    .unwrap();

    // Wait until meerkat has the port open (it greets the Feather first).
    let mut greeting = [0_u8; 64];
    let n = feather.read(&mut greeting).unwrap();
    assert!(String::from_utf8_lossy(&greeting[..n]).contains("# meerkat"));

    let ctx = zmq::Context::new();
    let sub = ctx.socket(zmq::SUB).unwrap();
    sub.set_subscribe(ENCODERS_TOPIC).unwrap();
    sub.set_rcvtimeo(100).unwrap();
    sub.connect(&format!("tcp://127.0.0.1:{port}")).unwrap();

    // Keep sending until one arrives: a new subscriber misses the first few messages.
    let deadline = Instant::now() + Duration::from_secs(5);
    let reading = loop {
        assert!(
            Instant::now() < deadline,
            "no encoder reading reached the uplink"
        );
        feather.write_all(b"E 3 2048 - 512\n").unwrap();
        if let Ok(parts) = sub.recv_multipart(0) {
            break decode::<Encoders>(&parts[1]).unwrap();
        }
    };
    assert_eq!(reading.seq, 3);
    assert_eq!(reading.counts, [Some(2048), None, Some(512)]);
    assert!(reading.t_unix_us > 0, "stamped when read");

    stop.store(true, Ordering::Relaxed);
    serial.join().unwrap();
    uplink.join().unwrap();
}

#[cfg(unix)]
extern "C" {
    fn openpty(
        controller: *mut i32,
        device: *mut i32,
        name: *mut std::ffi::c_char,
        termp: *const std::ffi::c_void,
        winp: *const std::ffi::c_void,
    ) -> i32;
    fn ttyname(fd: i32) -> *const std::ffi::c_char;
}
