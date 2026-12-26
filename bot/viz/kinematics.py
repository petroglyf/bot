"""Joint math shared with ``bot/kinematics.rs``.

The viewer takes each joint's node, kind and axis from the server (``GetJointModel``)
and poses it with :func:`joint_rotation` or :func:`slide_position`. :func:`joints`
re-derives animated joints locally the way the server infers them when a file has no
joint model; the tests use it to check both sides agree.

Joint rule, for a node with rest rotation ``R`` and animated rotations ``q_k``:

1. ``d_k = R^-1 * q_k``, in the ``w >= 0`` hemisphere.
2. The axis is the direction of the ``d_k`` that rotates furthest (the last one on
   ties), flipped so its largest-magnitude component is positive (the first on ties).
3. Each keyframe's signed angle is ``2 * atan2(vec(d_k) . axis, w_k)``.

The pose is rebuilt as ``R * axis_angle(axis, theta)``. Quaternions here are
``[w, x, y, z]``, Viser's convention; glTF's ``[x, y, z, w]`` is converted on input.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
  from bot.viz.glb import Glb

_MIN_MOTION = 1e-6


@dataclass(frozen=True)
class Joint:
  """One streamed joint.

  Attributes:
    id: Index of this joint's angle in a pose (the stream's joint id).
    name: Exact glTF node name.
    node: glTF node index.
    axis: Unit rotation axis in the node's rest frame, shape (3,).
    times: Keyframe times in seconds, shape (K,).
    angles: Signed keyframe angles in radians, shape (K,).
  """

  id: int
  name: str
  node: int
  axis: np.ndarray
  times: np.ndarray
  angles: np.ndarray


def wxyz_from_xyzw(q: np.ndarray) -> np.ndarray:
  """Convert a glTF ``[x, y, z, w]`` quaternion to a normalised ``[w, x, y, z]``."""
  q = np.asarray(q, dtype=np.float64)
  out = np.array([q[3], q[0], q[1], q[2]])
  return out / np.linalg.norm(out)


def qmul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
  """Hamilton product of two ``[w, x, y, z]`` quaternions."""
  aw, ax, ay, az = a
  bw, bx, by, bz = b
  return np.array(
    [
      aw * bw - ax * bx - ay * by - az * bz,
      aw * bx + ax * bw + ay * bz - az * by,
      aw * by - ax * bz + ay * bw + az * bx,
      aw * bz + ax * by - ay * bx + az * bw,
    ]
  )


def qinv(q: np.ndarray) -> np.ndarray:
  """Inverse of a unit ``[w, x, y, z]`` quaternion."""
  return np.array([q[0], -q[1], -q[2], -q[3]])


def axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
  """The ``[w, x, y, z]`` rotation of ``angle`` radians about unit ``axis``."""
  half = 0.5 * angle
  return np.concatenate([[math.cos(half)], math.sin(half) * np.asarray(axis)])


def joint_rotation(rest: np.ndarray, axis: np.ndarray, angle: float) -> np.ndarray:
  """A joint's local rotation for signed ``angle``: ``rest * axis_angle(axis, angle)``."""
  return qmul(rest, axis_angle(axis, angle))


def rotate(q: np.ndarray, v: np.ndarray) -> np.ndarray:
  """Rotate vector ``v`` by the unit ``[w, x, y, z]`` quaternion ``q``."""
  p = np.concatenate([[0.0], np.asarray(v, dtype=np.float64)])
  return qmul(qmul(q, p), qinv(q))[1:]


def slide_position(
  rest_t: np.ndarray, rest: np.ndarray, axis: np.ndarray, position: float
) -> np.ndarray:
  """A prismatic joint's local translation: ``rest_t + rest * (axis * position)``.

  The axis is in the node's rest frame, as for rotating joints (and as in URDF).
  """
  return np.asarray(rest_t, dtype=np.float64) + rotate(rest, np.asarray(axis) * position)


def joint_axis(
  rest: np.ndarray, keyframes: list[np.ndarray]
) -> tuple[np.ndarray, np.ndarray] | None:
  """Apply the joint rule to one animated node.

  Args:
    rest: Rest rotation, ``[w, x, y, z]``.
    keyframes: Animated rotations, each ``[w, x, y, z]``.

  Returns:
    The unit axis and the signed angle of every keyframe, or None if the node never
    moves away from its rest rotation.
  """
  rest_inv = qinv(rest)
  deltas = []
  for q in keyframes:
    d = qmul(rest_inv, q)
    deltas.append(-d if d[0] < 0.0 else d)
  if not deltas:
    return None

  furthest = deltas[0]
  for d in deltas[1:]:
    if np.linalg.norm(d[1:]) >= np.linalg.norm(furthest[1:]):
      furthest = d  # last maximum wins, like Rust's Iterator::max_by
  v = furthest[1:]
  if 2.0 * math.atan2(np.linalg.norm(v), furthest[0]) < _MIN_MOTION:
    return None

  largest = 0
  for k in (1, 2):
    if abs(v[k]) > abs(v[largest]):
      largest = k
  if v[largest] < 0.0:
    v = -v
  axis = v / np.linalg.norm(v)

  angles = np.array([2.0 * math.atan2(float(d[1:] @ axis), d[0]) for d in deltas])
  return axis, angles


def rest_rotation(glb: Glb, node: int) -> np.ndarray:
  """A node's rest rotation as ``[w, x, y, z]``."""
  return wxyz_from_xyzw(glb.nodes[node].rotation)


def joints(glb: Glb) -> list[Joint]:
  """Derive the streamed joints from a ``.glb``, in the server's id order.

  Joints are numbered in animation order, then channel order. Only rotation channels
  count, a node animated twice keeps its first channel, and nodes that never move are
  skipped, all as in ``bot/loader.rs``.

  Args:
    glb: The loaded file.

  Returns:
    One Joint per streamed joint, indexed by id.
  """
  out: list[Joint] = []
  for anim in glb.animations:
    for channel in anim.channels:
      if channel.path != "rotation" or any(j.node == channel.node for j in out):
        continue
      # f32 keyframes widened to f64 before the math, as on the server.
      keyframes = [wxyz_from_xyzw(q) for q in channel.values.astype(np.float64)]
      result = joint_axis(rest_rotation(glb, channel.node), keyframes)
      if result is None:
        continue
      axis, angles = result
      out.append(
        Joint(
          id=len(out),
          name=glb.nodes[channel.node].name,
          node=channel.node,
          axis=axis,
          times=channel.times.astype(np.float64),
          angles=angles,
        )
      )
  return out
