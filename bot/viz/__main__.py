"""Viser viewer for the bot joint stream: ``uv run python -m bot.viz``."""

from __future__ import annotations

import argparse
import contextlib
import sys
from pathlib import Path

from bot.viz.app import Viewer, check


def main() -> int:
  """Parse arguments and run the viewer (or the ``--check`` comparison)."""
  parser = argparse.ArgumentParser(prog="python -m bot.viz", description=__doc__)
  parser.add_argument("--glb", type=Path, default=Path("nao.glb"), help="robot model")
  parser.add_argument("--server", default="localhost", help="bot server host")
  parser.add_argument("--port", type=int, default=8080, help="Viser web port")
  parser.add_argument(
    "--check",
    action="store_true",
    help="compare joints with a running server, then exit",
  )
  args = parser.parse_args()

  if args.check:
    return check(args.glb, args.server)
  with contextlib.suppress(KeyboardInterrupt):
    Viewer(args.glb, args.server, args.port).run()
  return 0


if __name__ == "__main__":
  sys.exit(main())
