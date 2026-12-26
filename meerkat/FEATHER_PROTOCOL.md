# Feather serial protocol

`meerkat` sends the robot's joint positions to an Adafruit Feather running CircuitPython over a serial port. This document specifies what goes over that port; the Feather firmware is up to you. The Rust implementation is `meerkat/src/serial.rs` (`header_line`, `joints_line`), and its golden tests in `meerkat/tests/serial.rs` pin the exact bytes.

## Connection

| | |
|---|---|
| Port | `/dev/ttyUSB0` by default; change it with `meerkat run --serial PATH` or the `MEERKAT_SERIAL` environment variable |
| Settings | 115200 baud (`--baud`), 8 data bits, no parity, 1 stop bit |
| Encoding | ASCII text, one message per line, each ending in `\n` |
| Direction | Both ways. meerkat → Feather: `#`, `H`, `J`. Feather → meerkat: `E` (encoder counts); any other line the Feather prints is logged by meerkat as `feather: …` |

A Feather with native USB, which includes every current CircuitPython Feather, usually shows up on Linux as **`/dev/ttyACM0`**, not `/dev/ttyUSB0`. `ttyUSB*` is for boards behind a USB-to-serial bridge chip. Run `ls /dev/ttyACM* /dev/ttyUSB*` with the board plugged in to see which one it is. USB-CDC ports ignore the baud rate.

If the port is missing or unplugged, meerkat retries once a second and carries on when it reappears.

## Messages

Fields are separated by single spaces. Read a line, split it on whitespace, and switch on the first field.

### `#`: comment

```
# meerkat 0.1.0
```

Sent first on every connection. Ignore any line that starts with `#`.

### `H`: header (joint names)

```
H <n> <name_0> <name_1> … <name_n-1>
```

- `n`: the number of joints.
- `name_i`: the name of joint `i`, in id order. Whitespace inside a name is replaced with `_`, so every name is one field.

A header is sent:

- right after the `#` line on every connection, once meerkat knows the robot;
- whenever the robot's joints change, for example after `bot` loads a different robot.

Use it to map joint ids to your servos by name, rather than relying on a fixed order. A `J` line received before any `H` line can still be used by index.

Example:

```
H 4 shoulder extend spin grip
```

### `J`: joint positions

```
J <seq> <q_0> <q_1> … <q_n-1>
```

- `seq`: the frame number from `bot`, an unsigned integer starting at 1.
- `q_i`: the position of joint `i`, with 4 decimals:
  - **radians** for revolute and continuous joints;
  - **metres** for prismatic (sliding) joints;
  - relative to the robot's zero pose and signed about the joint's axis;
  - already clamped to the joint's limits by `bot`.

About 30 lines per second. A repeated `seq` means the robot's clock is paused, so hold position. A jump in `seq` means frames were dropped on the way; just use the newest.

Example:

```
J 1520 0.2500 0.0400 -3.1416 0.1000
```

### `E`: encoder counts (Feather → meerkat)

```
E <seq> <count_0> <count_1> … <count_n-1>
```

- `seq`: your own frame number (an unsigned integer). `bot` stores it, so readings can be told apart.
- `count_i`: the **raw** encoder count of joint `i`, as an integer, in the same id order as the `H` header. Write `-` for a joint you have no reading for.

Send it as often as you read the encoders; 30–100 Hz is plenty. meerkat forwards each line straight to `bot`.

**No conversion is needed on the Feather.** `bot` turns counts into joint angles using each joint's encoder settings from the robot file. In the URDF, these go inside `<joint>`, and `to_gltf` stores them in the glb:

```xml
<encoder range="4096" zero_deg="180" direction="-1"/>
```

- `range`: counts per full turn (360°).
- `zero_deg`: the encoder angle at the joint's zero pose. Default 0.
- `direction`: `-1` if the count decreases as the joint turns positively. Default 1.

The angle is `direction · wrap(count / range · 360° − zero_deg)`, wrapped into [−180°, 180°). Prismatic (sliding) joints aren't supported yet.

Example, for 4 joints where the third has no encoder:

```
E 812 2048 1024 - 3999
```

## Notes for the firmware

- **Line length:** a line is at most about `10 × n + 20` characters (64 joints is about 700). Keep a read buffer at least that big, or process the input as a stream.
- **Keeping up:** at 30 Hz, parse every line but only act on the newest `J`. Servos can't follow faster than that anyway.
- **Losing the stream:** if no `J` line arrives for a while (say 500 ms), the link or `bot` is down. Choose a safe behaviour, such as holding position or going limp.
- **Converting angles:** to turn an angle into a servo command, use your servo's range, for example 0–180° from `degrees(q) + 90`. Apply your own per-servo offsets and direction there.
