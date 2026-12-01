"""ZeroMQ connection to the server: one RPC socket and one stream subscription."""

from __future__ import annotations

import zmq

from bot.viz import protocol


class Link:
  """Talks to the server's RPC port (REQ) and joint stream (SUB).

  A REQ socket that misses a reply refuses to send again, so after a timeout it is
  closed and rebuilt. The SUB socket reconnects on its own when the server restarts.
  """

  def __init__(self, host: str, *, timeout_ms: int = 500) -> None:
    """Open both sockets.

    Args:
      host: Server hostname or IP.
      timeout_ms: How long a request waits for its reply.
    """
    self._ctx = zmq.Context.instance()
    self._host = host
    self._timeout_ms = timeout_ms
    self._req = self._new_req()

    self._sub = self._ctx.socket(zmq.SUB)
    self._sub.setsockopt(zmq.LINGER, 0)
    self._sub.setsockopt(zmq.SUBSCRIBE, protocol.POSE_TOPIC)
    self._sub.connect(f"tcp://{host}:{protocol.STREAM_PORT}")

  def _new_req(self) -> zmq.Socket:
    sock = self._ctx.socket(zmq.REQ)
    sock.setsockopt(zmq.LINGER, 0)
    sock.setsockopt(zmq.RCVTIMEO, self._timeout_ms)
    sock.setsockopt(zmq.SNDTIMEO, self._timeout_ms)
    sock.connect(f"tcp://{self._host}:{protocol.RPC_PORT}")
    return sock

  def request(self, message: protocol.Request) -> protocol.Reply | None:
    """Send one request and wait for its reply.

    Args:
      message: The request.

    Returns:
      The reply, or None if the server did not answer in time.
    """
    try:
      self._req.send(protocol.encode(message))
      return protocol.decode_reply(self._req.recv())
    except zmq.Again:
      self._req.close()
      self._req = self._new_req()
      return None

  def poses(self, timeout_ms: int) -> list[protocol.Pose]:
    """Wait up to ``timeout_ms`` for stream frames, then drain everything queued.

    Args:
      timeout_ms: How long to wait for the first frame.

    Returns:
      Every frame received, oldest first (empty if none arrived).
    """
    out: list[protocol.Pose] = []
    if not self._sub.poll(timeout_ms):
      return out
    while True:
      try:
        _topic, payload = self._sub.recv_multipart(zmq.NOBLOCK)
      except zmq.Again:
        return out
      out.append(protocol.decode_pose(payload))

  def close(self) -> None:
    """Close both sockets."""
    self._req.close()
    self._sub.close()
