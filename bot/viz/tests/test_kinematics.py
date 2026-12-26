"""The Python joint model against ``nao.glb``, matching ``tests/kinematics.rs``."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from bot.viz import glb, kinematics

NAO = Path(__file__).resolve().parents[3] / "nao.glb"

# The left-arm wave in nao.glb, in stream id order (same list as the Rust test).
NAO_JOINTS = [
  "LShoulder",
  "LBicep",
  "LElbow",
  "LForeArm",
  "l_wrist",
  "LFinger11_link",
  "LFinger12_link",
  "LFinger13_link",
  "LFinger21_link",
  "LFinger22_link",
  "LFinger23_link",
  "LThumb1_link",
  "LThumb2_link",
]


def _angle_between(a: np.ndarray, b: np.ndarray) -> float:
  """Rotation angle between two unit quaternions, in radians."""
  return 2.0 * math.acos(min(1.0, abs(float(a @ b))))


def test_joints_match_the_server_order() -> None:
  """Every animation is read, with exact names and unit axes."""
  joints = kinematics.joints(glb.load(NAO))
  assert [j.name for j in joints] == NAO_JOINTS
  assert [j.id for j in joints] == list(range(len(NAO_JOINTS)))
  for joint in joints:
    assert abs(np.linalg.norm(joint.axis) - 1.0) < 1e-9


def test_signed_angles_rebuild_every_keyframe() -> None:
  """``rest * axis_angle(axis, theta)`` reproduces each raw glTF rotation."""
  model = glb.load(NAO)
  joints = {j.node: j for j in kinematics.joints(model)}

  worst = 0.0
  checked = 0
  for anim in model.animations:
    for channel in anim.channels:
      if channel.path != "rotation":
        continue
      joint = joints[channel.node]
      rest = kinematics.rest_rotation(model, channel.node)
      for raw, angle in zip(channel.values, joint.angles, strict=True):
        rebuilt = kinematics.joint_rotation(rest, joint.axis, float(angle))
        worst = max(worst, _angle_between(rebuilt, kinematics.wxyz_from_xyzw(raw)))
        checked += 1
  assert checked == len(NAO_JOINTS) * 180
  assert math.degrees(worst) < 0.1


def test_meshes_are_valid_triangles() -> None:
  """Every face indexes inside its primitive's vertex array."""
  model = glb.load(NAO)
  assert len(model.meshes) == 47
  for mesh in model.meshes:
    for prim in mesh:
      assert prim.faces.shape[1] == 3
      assert int(prim.faces.max()) < len(prim.positions)
