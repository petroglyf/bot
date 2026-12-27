//! The behavior layer, on smurfs' `BehaviorTest` scenarios (`behavior/test/` in the Java
//! tree), run on a simulated 30 Hz clock instead of `Thread.sleep`. That is the
//! "deterministic clock" smurfs' own test asked to be rewritten with.
//!
//! Headless executives: these tests exercise scheduling, not motors.

use std::sync::{Arc, Mutex};
use std::time::Duration;

use bot::behavior::{
    Action, AnimAction, Behavior, BehaviorExecutive, BehaviorId, Ctx, Resource, ResourceSet,
    Status, TimerAction,
};
use bot::ledger::Clock;
use bot::motion::Targets;
use bot::types::{AnimJoint, Animation, Joint};

const HZ: u64 = 30;
/// One tick at 30 Hz, in ms (rounded up), the scheduling granularity.
const TICK_MS: u64 = 34;

fn ms(t: u64) -> Duration {
    Duration::from_millis(t)
}

fn timer(wait_ms: u64) -> TimerAction {
    TimerAction::wait_for(ms(wait_ms))
}

fn head_pan() -> ResourceSet {
    ResourceSet::of([Resource::Named("head_pan")])
}

type Callback = Box<dyn FnMut(&mut BehaviorExecutive)>;

/// Step `executive` at 30 Hz, running each callback once its time (ms) has come, until
/// nothing is left to run. Returns the clock time (ms) of the last step.
fn run(executive: &mut BehaviorExecutive, mut callbacks: Vec<(u64, Callback)>) -> u64 {
    for tick in 0..3_000 {
        let t_us = Clock::elapsed_us_for(tick, HZ);
        callbacks.retain_mut(|(at_ms, callback)| {
            let due = t_us >= *at_ms * 1_000;
            if due {
                callback(executive);
            }
            !due
        });
        executive.step(t_us);
        if executive.is_idle() && callbacks.is_empty() {
            return t_us / 1_000;
        }
    }
    panic!("the executive never went idle");
}

fn assert_near(got_ms: u64, want_ms: u64, what: &str) {
    assert!(
        got_ms.abs_diff(want_ms) <= TICK_MS,
        "{what}: finished at {got_ms} ms, expected {want_ms} ms (±1 tick)"
    );
}

/// `start` this behavior at `at_ms`, storing its id.
fn start_at(
    at_ms: u64,
    behavior: Behavior,
    id: &Arc<Mutex<Option<BehaviorId>>>,
) -> (u64, Callback) {
    let id = Arc::clone(id);
    let mut behavior = Some(behavior);
    (
        at_ms,
        Box::new(move |e| *id.lock().unwrap() = Some(e.start(behavior.take().unwrap()))),
    )
}

fn queue_at(at_ms: u64, behavior: Behavior) -> (u64, Callback) {
    let mut behavior = Some(behavior);
    (
        at_ms,
        Box::new(move |e| {
            e.queue(behavior.take().unwrap());
        }),
    )
}

#[test]
fn sequential_actions_in_one_behavior() {
    let mut behavior = Behavior::new();
    let first = behavior.add_action(timer(500));
    let second = behavior.add_action(timer(250));
    behavior.sequence(first.end, second.start);

    let mut executive = BehaviorExecutive::headless();
    let id = Arc::new(Mutex::new(None));
    let t = run(&mut executive, vec![start_at(0, behavior, &id)]);
    assert_near(t, 750, "sequential");
    let id = id.lock().unwrap().unwrap();
    assert_eq!(executive.status(id), Some(Status::Finished));
}

#[test]
fn parallel_actions_in_one_behavior() {
    let mut behavior = Behavior::new();
    behavior.add_action(timer(500));
    behavior.add_action(timer(250));
    let mut executive = BehaviorExecutive::headless();
    let t = run(&mut executive, vec![start_at(0, behavior, &Arc::default())]);
    assert_near(t, 500, "parallel");
}

#[test]
fn aborting_a_behavior() {
    let id = Arc::new(Mutex::new(None));
    let aborted = Arc::new(Mutex::new(false));
    let mut behavior = Behavior::new();
    let wait = behavior.add_action(timer(500));
    let flag = Arc::clone(&aborted);
    behavior.on(wait.abort, move |_| *flag.lock().unwrap() = true);

    let mut executive = BehaviorExecutive::headless();
    let target = Arc::clone(&id);
    let t = run(
        &mut executive,
        vec![
            start_at(0, behavior, &id),
            (
                300,
                Box::new(move |e| {
                    assert!(e.abort(target.lock().unwrap().unwrap()));
                }),
            ),
        ],
    );
    assert_near(t, 300, "abort");
    let id = id.lock().unwrap().unwrap();
    assert_eq!(executive.status(id), Some(Status::Aborted));
    assert!(*aborted.lock().unwrap(), "ABORT listeners run");
}

#[test]
fn queued_behaviors_without_shared_resources_run_in_parallel() {
    let mut executive = BehaviorExecutive::headless();
    let t = run(
        &mut executive,
        vec![
            queue_at(0, Behavior::of(timer(500))),
            queue_at(0, Behavior::of(timer(500))),
        ],
    );
    assert_near(t, 500, "queue parallel");
}

#[test]
fn queued_behaviors_sharing_a_resource_run_one_after_another() {
    let mut executive = BehaviorExecutive::headless();
    let t = run(
        &mut executive,
        vec![
            queue_at(0, Behavior::of(timer(500).with_resources(head_pan()))),
            queue_at(0, Behavior::of(timer(250).with_resources(head_pan()))),
        ],
    );
    assert_near(t, 750, "queue exclusive");
}

#[test]
fn starting_a_conflicting_behavior_preempts_the_running_one() {
    let first = Arc::new(Mutex::new(None));
    let second = Arc::new(Mutex::new(None));
    let mut executive = BehaviorExecutive::headless();
    let t = run(
        &mut executive,
        vec![
            start_at(
                0,
                Behavior::of(timer(750).with_resources(head_pan())),
                &first,
            ),
            start_at(
                250,
                Behavior::of(timer(250).with_resources(head_pan())),
                &second,
            ),
        ],
    );
    assert_near(t, 500, "preempt");
    let (first, second) = (
        first.lock().unwrap().unwrap(),
        second.lock().unwrap().unwrap(),
    );
    assert_eq!(executive.status(first), Some(Status::Aborted));
    assert_eq!(executive.status(second), Some(Status::Finished));
}

#[test]
fn the_best_free_resource_set_is_assigned_at_start() {
    let pan = Resource::Named("head_pan");
    let tilt = Resource::Named("head_tilt");
    let flexible = || {
        timer(750)
            .with_resources(ResourceSet::new(1, [pan, tilt]))
            .with_resources(ResourceSet::of([pan]))
            .with_resources(ResourceSet::of([tilt]))
    };

    // Nothing else running: the highest-priority option, both joints.
    let mut executive = BehaviorExecutive::headless();
    let alone = executive.start(Behavior::of(flexible()));
    executive.step(0);
    assert_eq!(executive.holder(&pan).map(|h| h.0), Some(alone));
    assert_eq!(executive.holder(&tilt).map(|h| h.0), Some(alone));

    // Pan already held: it doesn't conflict outright (tilt alone would do), so a queued
    // copy starts at once and takes the best set that is free: tilt.
    let mut executive = BehaviorExecutive::headless();
    let holder = executive.start(Behavior::of(
        timer(750).with_resources(ResourceSet::of([pan])),
    ));
    executive.step(0);
    let flexible_id = executive.queue(Behavior::of(flexible()));
    executive.step(33_333);
    assert_eq!(executive.holder(&pan).map(|h| h.0), Some(holder));
    assert_eq!(executive.holder(&tilt).map(|h| h.0), Some(flexible_id));
}

#[test]
fn a_behavior_whose_actions_cannot_share_resources_is_aborted() {
    // Two parallel actions in one behavior that both need head_pan: the second START
    // finds nothing free, so the behavior is aborted (as smurfs did).
    let mut behavior = Behavior::new();
    behavior.add_action(timer(500).with_resources(head_pan()));
    behavior.add_action(timer(500).with_resources(head_pan()));
    let mut executive = BehaviorExecutive::headless();
    let id = executive.start(behavior);
    executive.step(0);
    assert_eq!(executive.status(id), Some(Status::Aborted));
    assert_eq!(
        executive.holder(&Resource::Named("head_pan")),
        None,
        "released"
    );
}

#[test]
fn events_and_listeners_fire_in_graph_order() {
    let log = Arc::new(Mutex::new(Vec::<(String, u64)>::new()));
    let mut behavior = Behavior::new();
    let wait = behavior.add_action(timer(500));
    let halfway = behavior.add_event("halfway", |ctx: &Ctx| ctx.t_us >= 250_000);
    behavior.sequence(wait.start, halfway);
    behavior.sequence(halfway, wait.end);
    for (event, name) in [
        (wait.start, "start"),
        (halfway, "halfway"),
        (wait.end, "end"),
    ] {
        let log = Arc::clone(&log);
        behavior.on(event, move |ctx| {
            log.lock().unwrap().push((name.into(), ctx.t_us / 1_000))
        });
    }
    assert_eq!(behavior.label(halfway), Some("halfway"));

    let mut executive = BehaviorExecutive::headless();
    run(&mut executive, vec![start_at(0, behavior, &Arc::default())]);
    let log = log.lock().unwrap();
    let names: Vec<&str> = log.iter().map(|(n, _)| n.as_str()).collect();
    assert_eq!(names, ["start", "halfway", "end"]);
    assert_near(log[1].1, 250, "halfway event");
    assert_near(log[2].1, 500, "end event");
}

/// A custom action: holds joint 1 at a fixed angle for 100 ms.
struct Hold(f64);

impl Action for Hold {
    fn resource_sets(&self) -> Vec<ResourceSet> {
        vec![ResourceSet::joints([1])]
    }
    fn postconditions(&mut self, ctx: &Ctx) -> bool {
        ctx.t_us >= 100_000
    }
    fn targets(&mut self, _ctx: &Ctx, _assigned: &ResourceSet, out: &mut Targets) {
        out.set(1, self.0);
        out.set(0, 9.9); // not held: must be ignored
    }
}

#[test]
fn actions_only_drive_the_joints_they_hold() {
    let mut executive = BehaviorExecutive::headless();
    executive.start(Behavior::of(Hold(0.25)));
    executive.step(0);
    assert_eq!(executive.targets().get(1), Some(0.25));
    assert_eq!(executive.targets().get(0), None, "joint 0 isn't held");
    executive.step(100_000);
    assert_eq!(executive.targets().get(1), None, "released when it ends");
}

#[test]
fn anim_actions_play_their_joints_and_loop_a_set_number_of_times() {
    let animation = Animation {
        name: "wave".into(),
        duration: 1.0,
        joints: vec![
            AnimJoint {
                name: "a".into(),
                node: 0,
                keyframes: vec![Joint { rpos: 0.0, t: 0.0 }, Joint { rpos: 1.0, t: 1.0 }],
            },
            AnimJoint {
                name: "still".into(),
                node: 1,
                keyframes: vec![],
            },
        ],
    };
    let anim = AnimAction::from_animation(&animation, None)
        .unwrap()
        .loop_for(2);
    assert_eq!(anim.joints(), [0], "only animated joints are held");

    let mut executive = BehaviorExecutive::headless();
    let id = executive.start(Behavior::of(anim));
    executive.step(0);
    executive.step(500_000);
    let q = executive.targets().get(0).unwrap();
    assert!(
        (q - 0.5).abs() < 1e-6,
        "halfway through the first loop: {q}"
    );
    executive.step(1_250_000);
    let q = executive.targets().get(0).unwrap();
    assert!((q - 0.25).abs() < 1e-6, "second loop: {q}");
    executive.step(2_000_000);
    assert_eq!(
        executive.status(id),
        Some(Status::Finished),
        "two loops of 1 s"
    );
}
