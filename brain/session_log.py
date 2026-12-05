"""JSON Lines logging of every message the brain receives and sends."""

from __future__ import annotations

import json
import re
import time
from pathlib import Path
from typing import Any, TextIO

SESSIONS_SUBDIR = "sessions"
MALFORMED_FILE = "_malformed.jsonl"
MALFORMED_REPR_LIMIT = 500
_UNSAFE_CHARS = re.compile(r"[^A-Za-z0-9_.-]")


def _safe_name(name: str) -> str:
    return _UNSAFE_CHARS.sub("_", name)[:100] or "unnamed"


def _write(fh: TextIO, record: dict[str, Any]) -> None:
    fh.write(json.dumps(record, separators=(",", ":")) + "\n")
    fh.flush()


class SessionLog:
    """Append-only JSONL log for one session."""

    def __init__(self, data_dir: Path, session: str) -> None:
        directory = data_dir / SESSIONS_SUBDIR
        directory.mkdir(parents=True, exist_ok=True)
        self.path = directory / f"{_safe_name(session)}.jsonl"
        self._fh: TextIO | None = self.path.open("a", encoding="utf-8")

    def log(self, direction: str, addr: str, msg: dict[str, Any]) -> None:
        """Write one message line. direction is 'in' or 'out'."""
        if self._fh is None:
            return
        _write(self._fh, {"dir": direction, "t_wall": time.time(), "addr": addr, "msg": msg})

    def close(self) -> None:
        if self._fh is not None:
            self._fh.close()
            self._fh = None


def log_malformed(data_dir: Path, addr: str, data: bytes) -> None:
    """Record an unparseable datagram (repr truncated)."""
    directory = data_dir / SESSIONS_SUBDIR
    directory.mkdir(parents=True, exist_ok=True)
    with (directory / MALFORMED_FILE).open("a", encoding="utf-8") as fh:
        _write(
            fh,
            {"t_wall": time.time(), "addr": addr, "raw": repr(data)[:MALFORMED_REPR_LIMIT]},
        )
