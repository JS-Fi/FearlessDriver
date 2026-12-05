"""Reading the mod's game logs (fearless/logs/*.jsonl) into runs.

A log file holds one header line, per-frame samples (no ``event`` key) and
events (``event`` key). Every sample and event of a run carries its
``run_id``; ``ge_t`` is GE time. Samples also retain the vehicle's simulation
clock (``t``, ``dt``) for driving metrics. Samples are slimmed to the fields the
acceptance checks read, so a long session fits in memory.
"""

from __future__ import annotations

import json
import re
from dataclasses import dataclass, field
from functools import cached_property
from math import isfinite
from pathlib import Path
from typing import Any, Iterator

_STAMP = re.compile(r"_(\d{8})_(\d{6})(?:_\d+)?\.jsonl$")

# plan fields the checks read (the rest of the per-frame plan is dropped)
# (veh_vl: the lead's speed, m/s, set only while there is a lead; edge_m_l: present while the
# road-edge probe runs)
PLAN_NUMBERS = ("veh_id", "veh_gap", "veh_vl", "kl", "dev", "veh_wait", "edge_m_l", "v", "beta_r")


@dataclass
class Sample:
    """One slimmed per-frame sample."""

    t: float
    state: str | None
    speed: float
    pos: tuple[float, float] | None
    goal: float | None
    throttle: float
    brake: float
    damage: float | None
    plan: dict[str, Any]
    sim_t: float | None = None
    sim_dt: float | None = None
    speed_known: bool = True


@dataclass
class Run:
    """One AI run (one ``run_id``) of one log file."""

    run_id: str
    file: str
    jbeam: str | None
    mod_version: str | None
    level: str | None = None
    samples: list[Sample] = field(default_factory=list)
    events: list[dict[str, Any]] = field(default_factory=list)

    @cached_property
    def driving(self) -> list[Sample]:
        """The samples while the own driver drives (state ``driving``); read after loading."""
        return [s for s in self.samples if s.state == "driving"]

    def events_of(self, name: str) -> list[dict[str, Any]]:
        return [e for e in self.events if e.get("event") == name]

    @property
    def t0(self) -> float:
        drv = self.driving
        return drv[0].t if drv else (self.samples[0].t if self.samples else 0.0)

    @property
    def t1(self) -> float:
        drv = self.driving
        return drv[-1].t if drv else (self.samples[-1].t if self.samples else 0.0)


def stamp(name: str) -> str:
    """The log's ``YYYYMMDD_HHMMSS`` from its file name ('' when it has none)."""
    m = _STAMP.search(name)
    return f"{m.group(1)}_{m.group(2)}" if m else ""


def _num(x: Any, default: float = 0.0) -> float:
    n = _opt_num(x)
    return n if n is not None else default


def _opt_num(x: Any) -> float | None:
    if not isinstance(x, (int, float)) or isinstance(x, bool):
        return None
    try:
        n = float(x)
    except OverflowError:
        return None
    return n if isfinite(n) else None


def _sample(rec: dict[str, Any]) -> Sample | None:
    t = _opt_num(rec.get("ge_t"))
    if t is None:
        return None
    inp = rec.get("input") if isinstance(rec.get("input"), dict) else {}
    pos = rec.get("pos")
    x, y = map(_opt_num, pos[:2]) if isinstance(pos, list) and len(pos) >= 2 else (None, None)
    raw_plan = rec.get("plan") if isinstance(rec.get("plan"), dict) else {}
    plan = {k: v for k in PLAN_NUMBERS if (v := _opt_num(raw_plan.get(k))) is not None}
    plan.update({k: raw_plan[k] for k in ("surf", "lim") if isinstance(raw_plan.get(k), str)})
    speed = _opt_num(rec.get("speed"))
    state = rec.get("state")
    return Sample(
        t=t,
        state=state if isinstance(state, str) else None,
        speed=speed if speed is not None else 0.0,
        pos=(x, y) if x is not None and y is not None else None,
        goal=_opt_num(rec.get("dist_to_goal")),
        throttle=_num(inp.get("throttle")),
        brake=_num(inp.get("brake")),
        damage=_opt_num(rec.get("damage")),
        plan=plan,
        sim_t=_opt_num(rec.get("t")),
        sim_dt=_opt_num(rec.get("dt")),
        speed_known=speed is not None,
    )


def read_records(path: Path) -> Iterator[dict[str, Any]]:
    """Yield the JSON objects of one log in file order."""
    with path.open(encoding="utf-8", errors="replace") as fh:
        for line in fh:
            try:
                rec = json.loads(line)
            except (ValueError, RecursionError):
                continue
            if isinstance(rec, dict):
                yield rec


def read_runs(path: Path) -> list[Run]:
    """The runs of one log file in time order. Unparseable lines are skipped."""
    runs: dict[str, Run] = {}
    jbeam: str | None = None
    version: str | None = None
    level: str | None = None
    for rec in read_records(path):
        if rec.get("type") == "header":
            jbeam, version, level = (
                rec[k] if isinstance(rec.get(k), str) else None for k in ("jbeam", "mod_version", "level")
            )
            continue
        rid = rec.get("run_id")
        if not isinstance(rid, str):
            continue
        run = runs.get(rid)
        if run is None:
            run = runs[rid] = Run(rid, path.name, jbeam, version, level)
        if "event" in rec:
            if _opt_num(rec.get("ge_t")) is not None:
                run.events.append(rec)
        else:
            s = _sample(rec)
            if s is not None:
                run.samples.append(s)
    return list(runs.values())
