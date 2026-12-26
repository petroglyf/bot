//! Motor control with real glTF limits, driven through the behavior layer.
//!
//! One test: the ledger pose has a single writer per process, and `data_pool` is global.

use std::path::PathBuf;
use std::time::Duration;

use bot::behavior::{AnimAction, Behavior, BehaviorExecutive, Status, TimerAction};
use bot::behavior::{Resource, ResourceSet};
use bot::ledger::{Clock, LEDGER};
use bot::motion::MotorControl;
use bot::types::{AnimJoint, Animation, Joint};

fn clock(ticks: u64) -> Clock {
    Clock {
        ticks,
        elapsed_us: Clock::elapsed_us_for(ticks, 30),
        ..Clock::default()
    }
}

/// Load `to_gltf`'s mini robot: `shoulder` is revolute with velocity 3.5 rad/s and
/// limits [-1.2, 2.1], all read from the glb's KHR/UNSTR joint data.
fn load_mini() -> PathBuf {
    let urdf = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tools/to_gltf/tests/fixtures/mini/robot.urdf");
    let glb = to_gltf::urdf_to_glb::convert(&urdf, &to_gltf::urdf_to_glb::Options::default())
        .unwrap()
        .glb;
    let path = std::env::temp_dir().join(format!("bot_motion_{}.glb", std::process::id()));
    std::fs::write(&path, glb).unwrap();
    bot::data_pool::load(&path).unwrap();
    path
}

fn shoulder_pose() -> f64 {
    let id = shoulder();
    LEDGER.pose.pin().rpos[id]
}

fn shoulder() -> usize {
    bot::data_pool::with_state(|ch| ch.joints.iter().position(|j| j.name == "shoulder"))
        .flatten()
        .unwrap()
}

#[test]
fn glb_limits_govern_every_published_pose() {
    let path = load_mini();
    let id = shoulder();
    let mut executive = BehaviorExecutive::new(MotorControl::claim().unwrap());
    assert!(
        MotorControl::claim().is_err(),
        "the executive owns the motors"
    );

    let limits = executive.motor().unwrap().blender().joints()[id];
    assert_eq!(
        (limits.lower, limits.upper, limits.velocity),
        (-1.2, 2.1, 3.5)
    );
    assert_eq!(limits.idle, 0.0, "no animation: idles at the zero pose");

    // Drive shoulder toward 3.0 rad (past its 2.1 upper limit) forever.
    let reach = Animation {
        name: "reach".into(),
        duration: 1.0,
        joints: (0..=id)
            .map(|j| AnimJoint {
                name: String::new(),
                node: 0,
                keyframes: if j == id {
                    vec![Joint { rpos: 3.0, t: 0.0 }, Joint { rpos: 3.0, t: 1.0 }]
                } else {
                    vec![]
                },
            })
            .collect(),
    };
    let reacher = executive.start(Behavior::of(
        AnimAction::from_animation(&reach, None)
            .unwrap()
            .loop_forever(),
    ));

    // 1/30 s isn't a whole number of µs: ticks are 33,333 or 33,334 µs long, and the
    // blender uses the real interval.
    let max_step = 3.5 * 33_334e-6 + 1e-12;
    let mut previous = 0.0;
    let mut tick = 0;
    for _ in 0..40 {
        executive.update(&clock(tick));
        tick += 1;
        let q = shoulder_pose();
        assert!(
            q - previous <= max_step,
            "tick {tick}: moved {}",
            q - previous
        );
        assert!(q <= 2.1, "never past the glb's upper limit");
        previous = q;
    }
    assert!(
        (previous - 2.1).abs() < 1e-12,
        "settles at the limit: {previous}"
    );

    // A behavior that needs the shoulder preempts the reach; with nobody driving it,
    // the shoulder eases back to idle, still at 3.5 rad/s.
    let holder = executive.start(Behavior::of(
        TimerAction::wait_for(Duration::from_secs(10))
            .with_resources(ResourceSet::of([Resource::Joint(id)])),
    ));
    assert_eq!(executive.status(reacher), Some(Status::Aborted));
    for _ in 0..40 {
        executive.update(&clock(tick));
        tick += 1;
        let q = shoulder_pose();
        assert!(previous - q <= max_step, "returning too fast");
        previous = q;
    }
    assert!(previous.abs() < 1e-12, "back at idle: {previous}");

    // Pausing the clock (no new ticks) publishes nothing new.
    let seq = LEDGER.pose.pin().seq;
    assert!(!executive.update(&clock(tick - 1)).published);
    assert_eq!(LEDGER.pose.pin().seq, seq);

    // Loading a robot again changes joint ids, so every behavior is aborted.
    bot::data_pool::load(&path).unwrap();
    let update = executive.update(&clock(tick));
    assert!(update.model_changed);
    assert!(executive.is_idle());
    assert_eq!(executive.status(holder), Some(Status::Aborted));

    // Encoders report the shoulder at 1.0 rad: after the reload, motor control starts
    // from there (seeding), so the undriven shoulder eases from 1.0 toward idle instead
    // of being published at its idle value.
    assert!(
        !executive.motor().unwrap().seeded(),
        "a reload resets seeding"
    );
    let mut measured = LEDGER.measured.writer().unwrap();
    {
        let mut frame = measured.begin();
        frame.seq = 1;
        frame.received_unix_us = bot::timer::now_unix_us();
        frame.count = (id + 1) as u64;
        frame.rpos.fill(f64::NAN);
        frame.rpos[id] = 1.0;
    }
    tick += 1;
    executive.update(&clock(tick));
    assert!(executive.motor().unwrap().seeded());
    let q = shoulder_pose();
    assert!(
        (1.0 - max_step..=1.0).contains(&q),
        "starts from the measured 1.0: {q}"
    );
    std::fs::remove_file(path).unwrap();
}
