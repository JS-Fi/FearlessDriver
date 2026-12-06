"""Streaming read of one game log for the AI decision events.

One pass, line by line: ``dec`` / ``dec_out`` / ``meet_sample`` records, the shadow log's ``w_meet`` records, the ``meet`` drop-"fits" records (the
needless-stop test), the weather (``wx`` events), the owner's ``mark`` events, the data-collection mode's ``data_recover`` events and the car identity (``profile`` events). Bad lines are counted, never fatal.
"""

from __future__ import annotations

import json
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any


@dataclass
class RawLog:
    """The decision-related records of one log file, in file order."""

    name: str
    jbeam: str | None = None
    mod_version: str | None = None
    first_key: str | None = None  # the first profile key anywhere in the file
    # (record, car of the run at that point in the file or None)
    decs: list[tuple[dict[str, Any], str | None]] = field(default_factory=list)
    outs: list[dict[str, Any]] = field(default_factory=list)
    samples: list[dict[str, Any]] = field(default_factory=list)
    fits: dict[Any, list[dict[str, Any]]] = field(default_factory=dict)  # run_id -> meet drop/"fits" records
    wmeets: list[dict[str, Any]] = field(default_factory=list)  # ``w_meet``: the hand-driven meetings (shadow log)
    # BeamNG.Earth weather: the ``wx`` records in file order, and for every ``decs`` entry the latest one seen
    # before it (None when the log had none yet)
    wxs: list[dict[str, Any]] = field(default_factory=list)
    marks: list[dict[str, Any]] = field(default_factory=list)  # the owner's ``mark`` events (marks.mark_records)
    recovers: list[dict[str, Any]] = field(default_factory=list)  # data-collection mode's ``data_recover`` events
    dec_wx: list[dict[str, Any] | None] = field(default_factory=list)
    rejects: Counter = field(default_factory=Counter)

    @property
    def fallback_car(self) -> str | None:
        return self.first_key or self.jbeam


class RunEvents:
    """The ``events_of`` surface ``meets._fits_times`` reads, over one run's kept records."""

    def __init__(self, events: list[dict[str, Any]]) -> None:
        self._events = events

    def events_of(self, name: str) -> list[dict[str, Any]]:
        return [e for e in self._events if e.get("event") == name]


def _str(x: Any) -> str | None:
    return x if isinstance(x, str) else None


def read_log(path: Path) -> RawLog:
    """Read ``path`` once. Counts ``bad_json``, ``truncated_tail`` and ``no_did`` in ``rejects``."""
    log = RawLog(path.name)
    last_key: dict[Any, str] = {}
    cur_wx: dict[str, Any] | None = None
    with path.open(encoding="utf-8", errors="replace") as fh:
        for line in fh:
            if not line.strip():
                continue
            try:
                rec = json.loads(line)
            except (ValueError, RecursionError):
                # a last line without its newline is a write cut short, not a corrupt line
                log.rejects["bad_json" if line.endswith("\n") else "truncated_tail"] += 1
                continue
            if not isinstance(rec, dict):
                log.rejects["bad_json" if line.endswith("\n") else "truncated_tail"] += 1
                continue
            if rec.get("type") == "header":
                log.jbeam, log.mod_version = _str(rec.get("jbeam")), _str(rec.get("mod_version"))
                continue
            ev = rec.get("event")
            rid = rec.get("run_id")
            if ev == "profile":
                key = _str(rec.get("key"))
                if key is not None:
                    last_key[rid] = key
                    log.first_key = log.first_key or key
            elif ev in ("dec", "dec_out"):
                if rec.get("did") is None:
                    log.rejects["no_did"] += 1
                elif ev == "dec":
                    log.decs.append((rec, last_key.get(rid)))
                    log.dec_wx.append(cur_wx)
                else:
                    log.outs.append(rec)
            elif ev == "wx":
                cur_wx = rec
                log.wxs.append(rec)
            elif ev == "mark":
                log.marks.append(rec)
            elif ev == "data_recover":
                log.recovers.append(rec)
            elif ev == "meet_sample":
                if rec.get("did") is not None:  # old samples carry none: not a decision's outcome
                    log.samples.append(rec)
            elif ev == "w_meet":
                log.wmeets.append(rec)
            elif ev == "meet" and rec.get("phase") == "drop" and rec.get("reason") == "fits":
                log.fits.setdefault(rid, []).append(rec)
    return log
