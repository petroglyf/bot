"""The generated protocol: up to date, and byte-compatible with ``tests/protocol.rs``."""

from __future__ import annotations

import math
import shutil
import subprocess
import tempfile
from pathlib import Path

from bot.viz import protocol

REPO = Path(__file__).resolve().parents[3]
GENERATED = REPO / "bot" / "viz" / "_protocol_gen.py"

GOLDEN_LOOK_AT = bytes.fromhex(
  "84a474797065a64c6f6f6b4174a178cb3ff0000000000000a179cb4000000000000000a17acb4008000000000000"
)
GOLDEN_POSE = bytes.fromhex(
  "84a373657107a174ce0007a120a6616e676c657392cb3fd0000000000000cbbff00000000000"
  "00a86d6561737572656492cb3fd0000000000000cb7ff8000000000000"
)
GOLDEN_GET_CHAR_NAME = bytes.fromhex("81a474797065ab476574436861724e616d65")


def test_requests_encode_like_rust() -> None:
  """Python requests are byte-identical to what serde writes."""
  assert protocol.encode(protocol.LookAt(x=1.0, y=2.0, z=3.0)) == GOLDEN_LOOK_AT
  assert protocol.encode(protocol.GetCharName()) == GOLDEN_GET_CHAR_NAME


def test_pose_decodes_rust_bytes() -> None:
  """A Rust-encoded Pose decodes to the same values."""
  pose = protocol.decode_pose(GOLDEN_POSE)
  assert (pose.seq, pose.t, pose.angles) == (7, 500_000, [0.25, -1.0])
  assert pose.measured[0] == 0.25
  assert math.isnan(pose.measured[1]), "no encoder reading travels as NaN"


def test_requests_round_trip() -> None:
  """Every request decodes back to itself."""
  for request in [
    protocol.Connect(),
    protocol.GetMotorJoints(),
    protocol.LoadChar(path="nao.glb"),
    protocol.PointAt(x=0.0, y=0.0, z=1.0),
  ]:
    assert protocol.decode_request(protocol.encode(request)) == request


def test_replies_decode_by_tag() -> None:
  """Replies are told apart by their ``type`` field."""
  joints = protocol.Joints(joints=[protocol.JointInfo(id=0, name="LShoulder")])
  assert protocol.decode_reply(protocol.encode(joints)) == joints
  assert protocol.decode_reply(protocol.encode(protocol.Ok())) == protocol.Ok()


def test_generated_module_is_up_to_date() -> None:
  """``_protocol_gen.py`` matches what the committed schema generates now."""
  codegen = shutil.which("datamodel-codegen")
  assert codegen, "datamodel-codegen missing: run `uv sync`"
  # The generator formats with ruff, which finds ruff.toml from the output's location,
  # so the fresh copy must live inside the repo: target/ is gitignored.
  scratch = REPO / "target" / "pytest"
  scratch.mkdir(parents=True, exist_ok=True)
  with tempfile.TemporaryDirectory(dir=scratch) as tmp:
    fresh = Path(tmp) / "fresh.py"
    # Settings come from [tool.datamodel-codegen] in pyproject.toml; only output moves.
    subprocess.run(  # noqa: S603 (trusted: the venv's own codegen, fixed arguments)
      [codegen, "--output", str(fresh)], cwd=REPO, check=True, capture_output=True
    )
    assert fresh.read_text() == GENERATED.read_text(), (
      "bot/viz/_protocol_gen.py is stale: run `uv run datamodel-codegen`"
    )


def test_constants_come_from_rust() -> None:
  """Ports and topic are read from the schema's ``x-constants``."""
  assert protocol.RPC_PORT == 31337
  assert protocol.STREAM_PORT == 31338
  assert protocol.POSE_TOPIC == b"joints"


def test_error_replies_carry_a_typed_code() -> None:
  """Clients branch on ``ErrorCode``, a generated enum, not on the detail text."""
  wire = protocol.encode(protocol.Error(code=protocol.ErrorCode.LoadImport, detail="x"))
  reply = protocol.decode_reply(wire)
  assert isinstance(reply, protocol.Error)
  assert reply.code is protocol.ErrorCode.LoadImport
