//! The animator publishes one ledger pose per clock tick, and nothing while the clock
//! stands still (paused).
//!
//! The pose entry is a process-wide static with a single writer, so everything runs in
//! one test.

use std::path::PathBuf;

use bot::anim::{self, Animator};
use bot::data_pool;
use bot::ledger::{Clock, JointFrame, WriterBusy};
use bot::timer::TICK_HZ;

fn clock_at(ticks: u64) -> Clock {
    Clock {
        ticks,
        elapsed_us: Clock::elapsed_us_for(ticks, TICK_HZ),
        ..Clock::default()
    }
}

#[test]
fn one_pose_per_tick_and_none_while_paused() {
    let nao = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("nao.glb");
    data_pool::load(&nao).expect("load nao.glb");

    assert_eq!(
        anim::pose().pin().seq,
        0,
        "nothing published before the first tick"
    );
    let mut animator = Animator::new().expect("first animator");
    assert_eq!(
        Animator::new().err(),
        Some(WriterBusy),
        "the pose has a single writer"
    );

    // First tick: a full pose, stamped with the clock time.
    assert!(animator.update(&clock_at(15)));
    let first: JointFrame = *anim::pose().pin();
    assert_eq!(first.seq, 1);
    assert_eq!(first.t_us, 500_000);
    assert_eq!(first.angles().len(), 13);

    // Same tick again (the clock is paused): nothing new is published.
    for _ in 0..5 {
        assert!(!animator.update(&clock_at(15)));
    }
    assert_eq!(
        *anim::pose().pin(),
        first,
        "pose is frozen while the clock is"
    );

    // The clock moves on: a new pose with new angles.
    assert!(animator.update(&clock_at(45)));
    let second = *anim::pose().pin();
    assert_eq!(second.seq, 2);
    assert_eq!(second.t_us, 1_500_000);
    assert_ne!(
        second.angles(),
        first.angles(),
        "the arm moved between 0.5 s and 1.5 s"
    );

    // Every angle stays inside its joint's keyframe range.
    data_pool::with_state(|ch| {
        for (angle, joint) in second.angles().iter().zip(&ch.animation.joints) {
            let (lo, hi) = joint
                .keyframes
                .iter()
                .fold((f64::MAX, f64::MIN), |(lo, hi), k| {
                    (lo.min(k.rpos.into()), hi.max(k.rpos.into()))
                });
            assert!(
                (lo - 1e-6..=hi + 1e-6).contains(angle),
                "{}: {angle} outside [{lo}, {hi}]",
                joint.name
            );
        }
    });
}
