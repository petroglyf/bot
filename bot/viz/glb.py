"""Minimal binary glTF (``.glb``) reader: nodes, triangle meshes and animations.

Only what the viewer needs: node names, hierarchy and rest transforms, triangle mesh
primitives, and animation channels. Embedded buffers only (a ``.glb`` BIN chunk).
"""

from __future__ import annotations

import json
import struct
from dataclasses import dataclass
from pathlib import Path

import numpy as np

_GLB_MAGIC = 0x46546C67  # "glTF"
_CHUNK_JSON = 0x4E4F534A
_CHUNK_BIN = 0x004E4942
_MODE_TRIANGLES = 4

_COMPONENT_TYPES = {
  5120: np.int8,
  5121: np.uint8,
  5122: np.int16,
  5123: np.uint16,
  5125: np.uint32,
  5126: np.float32,
}
_TYPE_WIDTHS = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}
_DEFAULT_COLOR = (0.8, 0.8, 0.8)


@dataclass(frozen=True)
class Node:
  """One glTF node.

  Attributes:
    name: Exact glTF node name.
    parent: Index of the parent node, or None for a root.
    translation: Rest translation relative to the parent, shape (3,).
    rotation: Rest rotation relative to the parent as ``[x, y, z, w]``, shape (4,).
    mesh: Index into ``Glb.meshes``, or None.
  """

  name: str
  parent: int | None
  translation: np.ndarray
  rotation: np.ndarray
  mesh: int | None


@dataclass(frozen=True)
class Primitive:
  """One triangle mesh primitive.

  Attributes:
    positions: Vertex positions, shape (N, 3), float32.
    faces: Triangle vertex indices, shape (M, 3), uint32.
    color: Base color as RGB floats in [0, 1].
  """

  positions: np.ndarray
  faces: np.ndarray
  color: tuple[float, float, float]


@dataclass(frozen=True)
class Channel:
  """One animation channel.

  Attributes:
    node: Index of the animated node.
    path: "rotation", "translation", "scale" or "weights".
    times: Keyframe times in seconds, shape (K,).
    values: Keyframe values, shape (K, width); rotations are ``[x, y, z, w]``.
  """

  node: int
  path: str
  times: np.ndarray
  values: np.ndarray


@dataclass(frozen=True)
class Animation:
  """A named list of channels."""

  name: str
  channels: list[Channel]


@dataclass(frozen=True)
class Glb:
  """The parts of a ``.glb`` file the viewer uses."""

  nodes: list[Node]
  meshes: list[list[Primitive]]
  animations: list[Animation]


def load(path: str | Path) -> Glb:
  """Read a ``.glb`` file.

  Args:
    path: Path to the file.

  Returns:
    Its nodes, triangle meshes and animations.

  Raises:
    ValueError: If the file is not a valid binary glTF.
  """
  data = Path(path).read_bytes()
  doc, binary = _split_chunks(data)

  def accessor(index: int) -> np.ndarray:
    return _read_accessor(doc, binary, index)

  parents: dict[int, int] = {}
  for i, node in enumerate(doc.get("nodes", [])):
    for child in node.get("children", []):
      parents[child] = i

  nodes = [
    Node(
      name=node.get("name", ""),
      parent=parents.get(i),
      translation=np.array(node.get("translation", [0.0, 0.0, 0.0]), dtype=np.float64),
      rotation=np.array(node.get("rotation", [0.0, 0.0, 0.0, 1.0]), dtype=np.float64),
      mesh=node.get("mesh"),
    )
    for i, node in enumerate(doc.get("nodes", []))
  ]

  meshes = [
    [
      _read_primitive(doc, prim, accessor)
      for prim in mesh["primitives"]
      if prim.get("mode", _MODE_TRIANGLES) == _MODE_TRIANGLES
    ]
    for mesh in doc.get("meshes", [])
  ]

  animations = []
  for anim in doc.get("animations", []):
    channels = []
    for channel in anim["channels"]:
      target = channel["target"]
      if "node" not in target:
        continue
      sampler = anim["samplers"][channel["sampler"]]
      channels.append(
        Channel(
          node=target["node"],
          path=target["path"],
          times=accessor(sampler["input"]).reshape(-1),
          values=accessor(sampler["output"]),
        )
      )
    animations.append(Animation(name=anim.get("name", "unnamed"), channels=channels))

  return Glb(nodes=nodes, meshes=meshes, animations=animations)


def _split_chunks(data: bytes) -> tuple[dict, bytes]:
  """Split a ``.glb`` into its JSON document and BIN chunk."""
  magic, _version, _length = struct.unpack_from("<III", data, 0)
  if magic != _GLB_MAGIC:
    msg = "not a binary glTF file"
    raise ValueError(msg)

  doc: dict | None = None
  binary = b""
  offset = 12
  while offset < len(data):
    length, kind = struct.unpack_from("<II", data, offset)
    chunk = data[offset + 8 : offset + 8 + length]
    if kind == _CHUNK_JSON:
      doc = json.loads(chunk)
    elif kind == _CHUNK_BIN:
      binary = chunk
    offset += 8 + length
  if doc is None:
    msg = "missing JSON chunk"
    raise ValueError(msg)
  return doc, binary


def _read_accessor(doc: dict, binary: bytes, index: int) -> np.ndarray:
  """Read an accessor as an array of shape (count, width)."""
  acc = doc["accessors"][index]
  dtype = np.dtype(_COMPONENT_TYPES[acc["componentType"]])
  width = _TYPE_WIDTHS[acc["type"]]
  count = acc["count"]
  if "bufferView" not in acc:  # sparse or all-zero accessor
    return np.zeros((count, width), dtype=dtype)

  view = doc["bufferViews"][acc["bufferView"]]
  start = view.get("byteOffset", 0) + acc.get("byteOffset", 0)
  element = dtype.itemsize * width
  stride = view.get("byteStride", element)
  if stride == element:
    flat = np.frombuffer(binary, dtype=dtype, count=count * width, offset=start)
    return flat.reshape(count, width).copy()
  rows = [
    np.frombuffer(binary, dtype=dtype, count=width, offset=start + i * stride)
    for i in range(count)
  ]
  return np.stack(rows)


def _read_primitive(doc: dict, prim: dict, accessor: callable) -> Primitive:
  """Read one triangle primitive's positions, faces and base color."""
  positions = accessor(prim["attributes"]["POSITION"]).astype(np.float32)
  if "indices" in prim:
    indices = accessor(prim["indices"]).reshape(-1).astype(np.uint32)
  else:
    indices = np.arange(len(positions), dtype=np.uint32)

  color = _DEFAULT_COLOR
  if "material" in prim:
    material = doc["materials"][prim["material"]]
    factor = material.get("pbrMetallicRoughness", {}).get("baseColorFactor")
    if factor is not None:
      color = (factor[0], factor[1], factor[2])

  return Primitive(positions=positions, faces=indices.reshape(-1, 3), color=color)
