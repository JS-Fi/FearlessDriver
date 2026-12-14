"""Streaming read of one game log for the AI decision events.

One pass, line by line: ``dec`` / ``dec_out`` / ``meet_sample`` records, the shadow log's ``w_meet`` records, the ``meet`` drop-"fits" records (the
needless-stop test), the weather (``wx`` events), the owner's ``mark`` events, the per-run ``crash_knobs`` record (q137), the data-collection mode's ``data_recover`` events and the car identity (``profile`` events). Bad lines are counted, never fatal.
"""

from __future__ import annotations

import json
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from brain.acceptance.log import _opt_num


@dataclass
class RawLog:
    """The decision-related records of one log file, in file order."""

    name: str
    jbeam: str | None = None
    mod_version: str | None = None
    first_key: str | None = None  # the first profile key anywhere in the file
    # (record, car of the run at that point in the file or None)
    decs: list[tuple[dict[str, Any], str | None]] = field(default_factory=list)
    encs: list[tuple[dict[str, Any], str | None]] = field(default_factory=list)
    outs: list[dict[str, Any]] = field(default_factory=list)
    samples: list[dict[str, Any]] = field(default_factory=list)
    fits: dict[Any, list[dict[str, Any]]] = field(default_factory=dict)  # run_id -> meet drop/"fits" records
    wmeets: list[dict[str, Any]] = field(default_factory=list)  # ``w_meet``: the hand-driven meetings (shadow log)
    # BeamNG.Earth weather: the ``wx`` records in file order, and for every ``decs`` entry the latest one seen
    # before it (None when the log had none yet)
    wxs: list[dict[str, Any]] = field(default_factory=list)
    marks: list[dict[str, Any]] = field(default_factory=list)  # the owner's ``mark`` events (marks.mark_records)
    recovers: list[dict[str, Any]] = field(default_factory=list)  # data-collection mode's ``data_recover`` events
    tele: list[tuple[float, float]] = field(default_factory=list)  # telemetry (ge_t, damage), file order
    speeds: list[tuple[float, float]] = field(default_factory=list)  # telemetry (ge_t, speed m/s), file order
    # the traffic the AI (``tr_car``) and the owner (``w_tr_car``) saw: (ge_t, cars), a car is (id, dir, s, d, v)
    tr: list[tuple[float, list[tuple[Any, Any, float, float, float]]]] = field(default_factory=list)
    w_tr: list[tuple[float, list[tuple[Any, Any, float, float, float]]]] = field(default_factory=list)
    crosses: list[tuple[float, Any]] = field(default_factory=list)  # ``cross`` events: (ge_t, id of the crossing car)
    # the car's full-throttle envelope: every ``power`` / ``w_power`` record (ge_t, veh_id, speeds, accelerations)
    powers: list[tuple[float, Any, list[float], list[float]]] = field(default_factory=list)
    dec_wx: list[dict[str, Any] | None] = field(default_factory=list)
    # q137: the crash knobs in force per run (run id -> the latest ``crash_knobs`` record); context only, no row column yet
    knobs: dict[Any, dict[str, Any]] = field(default_factory=dict)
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


def _cars(raw: list[Any]) -> list[tuple[Any, Any, float, float, float]]:
    """The cars of a ``tr_car`` row that have an id, a direction and numbers for s, d and v."""
    out = []
    for c in raw:
        if not isinstance(c, dict) or c.get("id") is None:
            continue
        s, d, v = _opt_num(c.get("s")), _opt_num(c.get("d")), _opt_num(c.get("v"))
        if s is not None and d is not None and v is not None:
            out.append((c["id"], c.get("dir"), s, d, v))
    return out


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
            if ev is None and "speed" in rec:
                t, d = _opt_num(rec.get("ge_t")), _opt_num(rec.get("damage"))
                if t is not None and d is not None:
                    log.tele.append((t, d))
                if t is not None and (v := _opt_num(rec.get("speed"))) is not None:
                    log.speeds.append((t, v))
            elif ev == "profile":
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
            elif ev == "enc":
                log.encs.append((rec, last_key.get(rid) if isinstance(rid, str) else None))
            elif ev in ("power", "w_power"):
                t, vs, acc = _opt_num(rec.get("ge_t")), rec.get("v"), rec.get("a")
                if (t is not None and isinstance(vs, list) and isinstance(acc, list) and len(vs) == len(acc)
                        and all(_opt_num(x) is not None for x in vs + acc)):
                    log.powers.append((t, rec.get("veh_id"), vs, acc))
            elif ev == "wx":
                cur_wx = rec
                log.wxs.append(rec)
            elif ev in ("tr_car", "w_tr_car"):
                if (t := _opt_num(rec.get("ge_t"))) is not None and isinstance(rec.get("cars"), list):
                    (log.tr if ev == "tr_car" else log.w_tr).append((t, _cars(rec["cars"])))
            elif ev == "cross":
                if (t := _opt_num(rec.get("ge_t"))) is not None and rec.get("id") is not None:
                    log.crosses.append((t, rec["id"]))
            elif ev == "crash_knobs":
                log.knobs[rid] = rec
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
