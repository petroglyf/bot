"""The Viser app: NAO's meshes in a frame tree, posed live from the server's stream."""

from __future__ import annotations

import enum
import math
import time
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

import numpy as np
import viser

from bot.viz import glb, kinematics, protocol
from bot.viz.link import Link

if TYPE_CHECKING:
  from pathlib import Path

_STALE_AFTER_S = 1.0
# Frames still arrive (heartbeats) but the clock time hasn't moved for this long.
_PAUSED_AFTER_S = 0.5
_RETRY_S = 0.5
_POLL_MS = 100
_SENSOR_AXES_LENGTH = 0.03
_SENSOR_AXES_RADIUS = 0.0015


class LinkState(enum.Enum):
  """The viewer's connection to the server. Values are only the GUI labels."""

  WAITING = "waiting for server"
  RUNNING = "running"
  PAUSED = "paused (clock stopped)"
  STALE = "stale (no frames)"


@dataclass
class _Stats:
  """Stream health, measured from Pose.seq and Pose.t."""

  last_seq: int | None = None
  last_frame: float = 0.0
  last_t: int | None = None
  last_t_change: float = field(default_factory=time.monotonic)
  drops: int = 0
  window_start: float = field(default_factory=time.monotonic)
  window_frames: int = 0
  rate_hz: float = 0.0


def _node_paths(model: glb.Glb) -> list[str]:
  """A Viser scene path for every node, e.g. ``/nao/NaoH25V50/base_link/torso``."""
  paths = []
  for i in range(len(model.nodes)):
    chain = []
    node: int | None = i
    while node is not None:
      chain.append(model.nodes[node].name or f"node{node}")
      node = model.nodes[node].parent
    paths.append("/nao/" + "/".join(reversed(chain)))
  return paths


class Viewer:
  """Builds the scene and GUI, then follows the joint stream."""

  def __init__(self, glb_path: Path, host: str, port: int) -> None:
    """Load the model, start Viser, and connect to the server.

    Args:
      glb_path: The robot ``.glb``, the same file the server loaded.
      host: Server hostname.
      port: Port for the Viser web page.
    """
    self._model = glb.load(glb_path)
    self._joints = kinematics.joints(self._model)
    self._by_name = {j.name: j for j in self._joints}
    self._rest = [
      kinematics.rest_rotation(self._model, i) for i in range(len(self._model.nodes))
    ]
    self._link = Link(host)
    self._stream: list[kinematics.Joint | None] = []  # stream id -> local joint
    self._connected = False
    self._state = LinkState.WAITING
    self._stats = _Stats()

    self._server = viser.ViserServer(port=port)
    self._server.scene.set_up_direction("+y")
    self._build_scene()
    self._build_gui()

  def _build_scene(self) -> None:
    scene = self._server.scene
    self._frames = []
    self._sensors = []
    for i, (node, path) in enumerate(
      zip(self._model.nodes, _node_paths(self._model), strict=True)
    ):
      frame = scene.add_frame(
        path,
        show_axes=False,
        axes_length=_SENSOR_AXES_LENGTH,
        axes_radius=_SENSOR_AXES_RADIUS,
        wxyz=self._rest[i],
        position=node.translation,
      )
      self._frames.append(frame)
      if node.mesh is None:
        self._sensors.append(frame)
        continue
      for k, prim in enumerate(self._model.meshes[node.mesh]):
        scene.add_mesh_simple(
          f"{path}/mesh{k}",
          prim.positions,
          prim.faces,
          color=prim.color,
        )

  def _build_gui(self) -> None:
    gui = self._server.gui
    with gui.add_folder("Status"):
      self._status = gui.add_text("Server", LinkState.WAITING.value, disabled=True)
      self._character = gui.add_text("Character", "-", disabled=True)
      self._rate = gui.add_number("Stream (Hz)", 0.0, disabled=True)
      self._drops = gui.add_number("Dropped", 0, disabled=True)
      show = gui.add_checkbox("Show frames/sensors", initial_value=False)
    with gui.add_folder("Joint angles (deg)"):
      self._angle_fields = [
        gui.add_number(j.name, 0.0, disabled=True) for j in self._joints
      ]

    @show.on_update
    def _(_event: object) -> None:
      for frame in self._sensors:
        frame.show_axes = show.value

  def _connect(self) -> bool:
    """Ask the server which joints it streams and map them onto the local model."""
    reply = self._link.request(protocol.GetMotorJoints())
    if not isinstance(reply, protocol.Joints):
      return False

    self._stream = [None] * len(reply.joints)
    for info in reply.joints:
      local = self._by_name.get(info.name)
      if local is None:
        print(f"warning: server joint '{info.name}' is not in the local model")
      if info.id < len(self._stream):
        self._stream[info.id] = local

    name = self._link.request(protocol.GetCharName())
    self._character.value = name.value if isinstance(name, protocol.Text) else "?"
    self._stats = _Stats(last_frame=time.monotonic())
    return True

  def _apply(self, pose: protocol.Pose) -> None:
    """Pose the robot: set each streamed joint's local rotation."""
    with self._server.atomic():
      for stream_id, angle in enumerate(pose.angles):
        joint = self._stream[stream_id] if stream_id < len(self._stream) else None
        if joint is None:
          continue
        wxyz = kinematics.joint_rotation(self._rest[joint.node], joint.axis, angle)
        self._frames[joint.node].wxyz = wxyz
        self._angle_fields[joint.id].value = round(math.degrees(angle), 2)

  def _track(self, poses: list[protocol.Pose], now: float) -> None:
    """Update drop, rate and paused tracking from received frames.

    A repeated seq is a heartbeat (nothing changed), not a drop.
    """
    stats = self._stats
    for pose in poses:
      if stats.last_seq is not None and pose.seq > stats.last_seq + 1:
        stats.drops += pose.seq - stats.last_seq - 1
      stats.last_seq = pose.seq
      if pose.t != stats.last_t:
        stats.last_t, stats.last_t_change = pose.t, now
    if poses:
      stats.last_frame = now
      stats.window_frames += len(poses)
    if now - stats.window_start >= 1.0:
      stats.rate_hz = stats.window_frames / (now - stats.window_start)
      stats.window_start, stats.window_frames = now, 0
      self._rate.value = round(stats.rate_hz, 1)
      self._drops.value = stats.drops

  @property
  def state(self) -> LinkState:
    """The current connection state."""
    return self._state

  def _set_state(self, state: LinkState) -> None:
    if state is not self._state:
      self._state = state
      self._status.value = state.value

  def run(self) -> None:
    """Follow the stream until interrupted, reconnecting whenever it goes stale."""
    while True:
      if not self._connected:
        self._set_state(LinkState.WAITING)
        self._connected = self._connect()
        if not self._connected:
          time.sleep(_RETRY_S)
          continue

      poses = self._link.poses(_POLL_MS)
      now = time.monotonic()
      if (
        poses and self._stats.last_seq is not None and poses[0].seq < self._stats.last_seq
      ):
        self._connected = False  # server restarted: re-read its joint list
        continue
      self._track(poses, now)
      if poses:
        self._apply(poses[-1])  # Viser keeps only the latest anyway
        paused = now - self._stats.last_t_change > _PAUSED_AFTER_S
        self._set_state(LinkState.PAUSED if paused else LinkState.RUNNING)
      elif now - self._stats.last_frame > _STALE_AFTER_S:
        self._set_state(LinkState.STALE)
        self._connected = False


def check(glb_path: Path, host: str) -> int:
  """Compare the local joint model with a running server, then exit.

  Checks that the server streams the same joints in the same order, and that one
  received frame's angles lie within each joint's keyframe range.

  Args:
    glb_path: The robot ``.glb``.
    host: Server hostname.

  Returns:
    A process exit code: 0 when every joint agrees.
  """
  local = kinematics.joints(glb.load(glb_path))
  link = Link(host)
  try:
    reply = None
    deadline = time.monotonic() + 3.0
    while not isinstance(reply, protocol.Joints) and time.monotonic() < deadline:
      reply = link.request(protocol.GetMotorJoints())
    if not isinstance(reply, protocol.Joints):
      print(f"no reply from tcp://{host}:{protocol.RPC_PORT}")
      return 1

    poses: list[protocol.Pose] = []
    deadline = time.monotonic() + 3.0
    while not poses and time.monotonic() < deadline:
      poses = link.poses(_POLL_MS)
    if not poses:
      print(f"no frames from tcp://{host}:{protocol.STREAM_PORT}")
      return 1
    angles = poses[-1].angles
  finally:
    link.close()

  remote = {info.id: info.name for info in reply.joints}
  agree = 0
  print(f"{'id':>3}  {'local':<16}{'server':<16}{'angle':>8}  {'range':<17} result")
  for joint in local:
    server_name = remote.get(joint.id, "-")
    angle = angles[joint.id] if joint.id < len(angles) else math.nan
    lo, hi = float(np.min(joint.angles)), float(np.max(joint.angles))
    ok = server_name == joint.name and lo - 1e-3 <= angle <= hi + 1e-3
    agree += ok
    print(
      f"{joint.id:>3}  {joint.name:<16}{server_name:<16}{angle:>8.3f}  "
      f"[{lo:+.3f}, {hi:+.3f}]  {'ok' if ok else 'MISMATCH'}"
    )
  extra = len(remote) - len(local)
  if extra:
    print(f"server streams {len(remote)} joints, local model has {len(local)}")
  print(f"{agree}/{len(local)} joints agree")
  return 0 if agree == len(local) and extra == 0 else 1
