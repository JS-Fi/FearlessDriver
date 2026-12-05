"""Wire protocol v0 helpers (see docs/protocol.md)."""

from __future__ import annotations

import json
import time
from typing import Any

PROTOCOL_VERSION = 0
DEFAULT_PORT = 47800
MAX_STATE_BYTES = 4096
DEFAULT_RATE_HZ = 20


class ProtocolError(ValueError):
    """Raised when a datagram cannot be parsed as a protocol message."""


def encode(msg: dict[str, Any]) -> bytes:
    """Serialize a message to compact UTF-8 JSON."""
    return json.dumps(msg, separators=(",", ":")).encode("utf-8")


def decode(data: bytes) -> dict[str, Any]:
    """Parse a datagram; raise ProtocolError if it is not a valid message."""
    try:
        obj = json.loads(data.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ProtocolError(f"invalid JSON: {exc}") from exc
    if not isinstance(obj, dict):
        raise ProtocolError("message is not a JSON object")
    if not isinstance(obj.get("type"), str):
        raise ProtocolError("missing or non-string 'type'")
    return obj


def _base(msg_type: str, seq: int, session: str) -> dict[str, Any]:
    return {"type": msg_type, "v": PROTOCOL_VERSION, "seq": seq, "session": session}


def hello_ack(
    seq: int,
    session: str,
    *,
    ok: bool,
    brain_version: str,
    error: str | None = None,
    profile: str | None = None,
    rate_hz: int = DEFAULT_RATE_HZ,
) -> dict[str, Any]:
    """Build a hello_ack reply."""
    msg = _base("hello_ack", seq, session)
    msg["ok"] = ok
    if ok:
        msg.update(brain_version=brain_version, profile=profile, rate_hz=rate_hz)
    else:
        msg.update(brain_version=brain_version, error=error or "rejected")
    return msg


def pong(seq: int, session: str, *, ping_seq: int | None, t0: Any) -> dict[str, Any]:
    """Build a pong reply echoing the ping's seq and t0."""
    msg = _base("pong", seq, session)
    msg.update(ping_seq=ping_seq, t0=t0, t_brain=time.time())
    return msg


def cmd_echo(seq: int, session: str, *, state_seq: int | None) -> dict[str, Any]:
    """Build the neutral v0.1 cmd (mode 'echo'; the game must not apply it)."""
    msg = _base("cmd", seq, session)
    msg.update(
        state_seq=state_seq,
        t_brain=time.time(),
        mode="echo",
        steer=0.0,
        throttle=0.0,
        brake=0.0,
        target_speed=None,
        debug={},
    )
    return msg
