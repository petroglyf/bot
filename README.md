
<p align="center" style="font-size: 30pt;">
  <img border=0 src="https://github.com/user-attachments/assets/6dbb3acd-20da-4406-9db5-9d8dcac41c6d" width="30%" height="30%"/> <br />
  bot : The Full robot toolset 
</p>

`bot` animates a robot described by a single `.glb` file and streams its joint positions
to anything that listens: a 3-D viewer, or `meerkat`, which drives the motors on the
robot itself. It is the Rust successor of the Java/C++ **smurfs** architecture.

## Quick start

```bash
cargo run -- nao.glb            # the server: loads the robot, plays its animation
uv run python -m bot.viz        # the viewer, in another terminal: http://localhost:8080
```

`bot` serves request/reply RPC on port **31337** and a 30 Hz joint stream on **31338**
(ZeroMQ + msgpack), and advertises itself over mDNS.

## Two ways to run the architecture

The motors have exactly one driver. Pick it at startup:

| | Low-level: [`examples/animation.rs`](examples/animation.rs) | High-level: [`examples/behaviors.rs`](examples/behaviors.rs) |
|---|---|---|
| Driver | `anim::Animator` | `behavior::BehaviorExecutive` |
| What moves the joints | The loaded animation, looping on every joint | Behaviors: actions sequenced by events, sharing joints as resources |
| Use it for | Playback, testing a robot file | Scripted or reactive behavior: sequencing, preemption, queueing |

```bash
cargo run --example animation -- nao.glb
cargo run --example behaviors -- nao.glb
```

The behaviors example plays a short script and prints each event as it fires:

```text
  0.00s  greet: first play
  7.50s  greet: pause
  8.50s  greet: second play
  9.97s  greet: ABORTED (preempted)
 10.00s  freeze: holding the joints (easing to idle)
 12.00s  freeze: released
 12.00s  forever: looping
```

Both drivers hand their joint targets to the same motor control, so either way every
pose is made safe the same way. The `bot` binary itself ([`bot/main.rs`](bot/main.rs))
uses the behavior layer, starting one looping animation.

## Architecture

```
  driver (pick one at startup)
  ┌──────────────────────┐   ┌───────────────────────────────────┐
  │ Animator             │   │ BehaviorExecutive                 │
  │ loop the animation   │   │ behaviors → actions → targets     │
  └──────────┬───────────┘   └─────────────────┬─────────────────┘
             └────────────── owns ─────────────┘
                       MotorControl (bot/motion.rs)
            idle pose → mimic joints → speed limit → joint limits
                                  │
                 LEDGER.pose ── 30 Hz stream ──► viewer, meerkat
```

- **The ledger** ([`bot/ledger/`](bot/ledger/mod.rs)) is fixed-size, double-buffered
  shared memory: readers get a stable view and the single writer never blocks. Every
  entry is declared in [`registry.rs`](bot/ledger/registry.rs):

  | Entry | Contents | Written by |
  |---|---|---|
  | `clock` | The global 30 Hz clock (µs, pausable) | `timer` |
  | `pose` | Current joint positions | `MotorControl` (the driver) |
  | `model` | Joint kinds, axes and limits | `data_pool`, on every load |
  | `measured` | Joint positions measured by the motor encoders | `kits::remote::uplink` |
  | `cloud` | The latest point cloud from `meerkat` | `kits::remote::uplink` |
  | `look_at`, `point_at` | Reserved for gaze and pointing targets | not yet |

  Its size is a compile-time constant; `cargo run --bin footprint` prints it.
- **The clock** ([`bot/timer.rs`](bot/timer.rs)) ticks at 30 Hz. Everything runs in clock
  time, so pausing it (the `StopAnim` RPC) pauses animation, behaviors and timers together.
- **Loading** ([`bot/loader.rs`](bot/loader.rs)) uses as much of the `.glb` as it has: a
  joint model from `to_gltf` (axes, limits, mimic joints), an animation, or both.
- **Motor control** ([`bot/motion.rs`](bot/motion.rs)) makes every pose safe: joints
  nobody drives return to their idle pose, mimic joints follow their master, speed is
  capped at each joint's velocity limit, and positions are clamped to its limits. The
  limits are the ones in the `.glb`.
- **The behavior layer** ([`bot/behavior/`](bot/behavior/mod.rs)), ported from smurfs:
  - an **Action** is a stretch of execution that needs a **ResourceSet** (joints, or
    named resources such as a voice): `TimerAction` waits, `AnimAction` plays the
    animation on its joints, and you can implement the `Action` trait yourself;
  - each action has START, END and ABORT **events**; a **Behavior** orders events with
    `sequence`, can add custom events, and runs callbacks with `on`;
  - the **BehaviorExecutive** can `start` (preempting behaviors that need the same
    resources), `queue` (wait until they are free) and `abort`. An action only drives
    the joints it holds.

## Robot files

Robots are `.glb` files. Convert a URDF with [`tools/to_gltf`](tools/to_gltf), which
stores the joint model in the glTF physics extensions plus `UNSTR_robotics`:

```bash
cargo run -p to_gltf -- urdf2glb robot.urdf -o robot.glb [--package NAME=DIR]
cargo run -p to_gltf -- inspect robot.glb
cargo run -p to_gltf -- glb2urdf robot.glb -o robot.urdf
```

An animated `.glb` without a joint model (such as `nao.glb`) also works: the joint axes
are inferred from the animation. `cargo run -- robot.glb --anim moves.glb` takes the
animation from a second file.

## On the robot: meerkat

[`meerkat`](meerkat) runs on the robot's computer (a Jetson): it finds `bot` over mDNS,
relays the joint stream to an Adafruit Feather over serial
([protocol](meerkat/FEATHER_PROTOCOL.md)), and sends back what the robot senses: the
motors' raw encoder counts and point clouds. `bot` converts the counts into joint angles
with each joint's `<encoder range zero_deg direction>` from the robot file, stores them
in `LEDGER.measured`, and streams them beside the commanded angles (`Pose.measured`).

```bash
cargo run -p meerkat -- run --serial /dev/ttyACM0
meerkat/packaging/build-appimage.sh                # → dist/meerkat-aarch64.AppImage
./meerkat-aarch64.AppImage install                 # on the Jetson; `uninstall` removes it
```

Azure Kinect support is an opt-in build; see [meerkat/KINECT.md](meerkat/KINECT.md).

## Repository layout

| Path | What |
|---|---|
| `bot/` | The Rust library and server: ledger, clock, loader, motion, behaviors, kits |
| `bot/viz/` | The Python viewer (Viser) |
| `bot/kits/` | Visualization protocol and server, remote (`meerkat`) link, footprint |
| `examples/` | The two ways to run the architecture |
| `tools/to_gltf/` | URDF ⇄ glb converter |
| `meerkat/` | The robot-side process and its AppImage packaging |
| `tests/` | Rust integration tests (`bot/viz/tests/` for Python) |

## Development

```bash
cargo xtask fetch                                    # download nao.glb and other assets
cargo xtask clean                                    # cargo clean + .venv and Python caches
cargo test --workspace                               # Rust tests
cargo clippy --workspace --all-targets -- -D warnings
uv run pytest && uv run ruff check                   # Python tests and lint
UPDATE_SCHEMA=1 cargo test && uv run datamodel-codegen   # after changing the wire protocol
```

The wire protocol is defined in Rust
([`protocol.rs`](bot/kits/visualization/protocol.rs)); the Python classes are generated
from it.
