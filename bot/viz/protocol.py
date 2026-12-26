"""The server's msgpack wire protocol.

Nothing here is written by hand to match Rust. The message types come from
``_protocol_gen.py``, which ``uv run datamodel-codegen`` generates from the JSON Schema
that ``bot/kits/visualization/protocol.rs`` exports. The constants are read from that
same schema. This module only adds the encode and decode helpers.
"""

from __future__ import annotations

import json
from pathlib import Path

import msgspec

from bot.viz._protocol_gen import (
  Connect,
  Disconnect,
  Error,
  ErrorCode,
  GetCharName,
  GetJointModel,
  GetMotorJoints,
  JointInfo,
  JointKind,
  JointModel,
  Joints,
  JointSpec,
  LoadChar,
  LookAt,
  MimicSpec,
  Ok,
  PointAt,
  Pose,
  Reply,
  Request,
  StartAnim,
  StopAnim,
  StreamSpec,
  Text,
  Vec3,
)

SCHEMA_PATH = (
  Path(__file__).resolve().parents[1] / "kits" / "visualization" / "protocol.schema.json"
)

_CONSTANTS = json.loads(SCHEMA_PATH.read_text())["x-constants"]
RPC_PORT: int = _CONSTANTS["RPC_PORT"]
STREAM_PORT: int = _CONSTANTS["STREAM_PORT"]
POSE_TOPIC: bytes = _CONSTANTS["POSE_TOPIC"].encode()

__all__ = [
  "POSE_TOPIC",
  "RPC_PORT",
  "SCHEMA_PATH",
  "STREAM_PORT",
  "Connect",
  "Disconnect",
  "Error",
  "ErrorCode",
  "GetCharName",
  "GetJointModel",
  "GetMotorJoints",
  "JointInfo",
  "JointKind",
  "JointModel",
  "JointSpec",
  "Joints",
  "LoadChar",
  "LookAt",
  "MimicSpec",
  "Ok",
  "PointAt",
  "Pose",
  "Reply",
  "Request",
  "StartAnim",
  "StopAnim",
  "StreamSpec",
  "Text",
  "Vec3",
  "decode_pose",
  "decode_reply",
  "decode_request",
  "encode",
]

_encoder = msgspec.msgpack.Encoder()
_reply_decoder = msgspec.msgpack.Decoder(Reply)
_pose_decoder = msgspec.msgpack.Decoder(Pose)
_request_decoder = msgspec.msgpack.Decoder(Request)


def encode(message: msgspec.Struct) -> bytes:
  """Encode a request (or any message) as msgpack."""
  return _encoder.encode(message)


def decode_reply(data: bytes) -> Reply:
  """Decode a server reply."""
  return _reply_decoder.decode(data)


def decode_request(data: bytes) -> Request:
  """Decode a request (used by tests)."""
  return _request_decoder.decode(data)


def decode_pose(data: bytes) -> Pose:
  """Decode one stream frame."""
  return _pose_decoder.decode(data)
