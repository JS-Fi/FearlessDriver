"""Stop and slowdown episodes of the own AI, with the cause of each.

An episode is a stretch where the own driver stops, clearly slows or takes damage.
Each one gets a cause (who braked and why), an outcome and an estimate of the time
it cost. Summed per cause this shows where the lap time goes, and the rows are
labelled samples for the learnable parts (corners, evasions, meetings, junctions).

Usage (repo root): ``python3 -m brain.acceptance.episodes data/pc/logs/x.jsonl``
(``--jsonl out.jsonl`` also writes one row per episode, ``--all`` reads every log
of a folder instead of the newest day's).
"""

from __future__ import annotations

import argparse
import json
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Callable

from .__main__ import select
from .log import _opt_num, read_records

# --- episode detection (tuned on the 2026-12-05 Earth logs; samples come at ~20 Hz) ---
LOOKBACK_S = 3.0  # the reference speed is the fastest speed of this many seconds before
DROP_FRACTION = 0.7  # a slowdown starts when speed < this x the reference ...
SLOW_BELOW = 15.0  # ... and speed is below this (m/s); faster drops are ordinary braking
MIN_DROP = 1.0  # ... and the drop is at least this many m/s (noise at crawl speed)
STOP_SPEED = 0.5  # below this (m/s) the car is stopped ...
STOP_MIN_REF = 1.0  # ... if it was moving at least this fast within the lookback
RESUME_FRACTION = 0.8  # the episode ends when speed is back to this x the start speed ...
RESUME_HOLD_S = 0.5  # ... for this long
DAMAGE_STEP = 1.0  # damage increase (game damage units) between two samples that starts an episode
GAP_S = 1.0  # a longer hole in the own samples ends the segment (takeover, run change, pause)
EVIDENCE_PRE_S = 3.0  # events up to this long before the start count as the cause
OUTCOME_S = 2.0  # takeover/parked events this close to the segment end give the outcome

# plan.lim (the speed profile's binding source) -> cause when no event explains the slowdown
LIM_CAUSE = {
    "vehicle": "lead", "lane": "meet", "passage": "narrow", "curve": "corner", "crest": "corner",
    "corner_wait": "corner", "turn": "turn", "turn_room": "turn", "obstacle": "obstacle",
    "window": "window", "end": "route_end",
}
PARKED_CAUSE = {"turn_room": "turn", "turn": "turn", "narrow": "narrow", "corner": "corner",
                "lost_control": "lost_control"}
CAP_S = 30.0  # default cap on the time lost one episode adds to the totals (a long wait ends in a takeover)


@dataclass
class Pt:
    """One own-AI sample while driving."""

    t: float
    v: float
    dmg: float
    lim: str
    recover: bool
    run: str


@dataclass
class Episode:
    """One slowdown or stop of the own AI."""

    file: str
    run_id: str
    t0: float
    t1: float
    v_before: float
    v_min: float
    stopped: bool
    cause: str
    evidence: str
    detail: str
    outcome: str
    time_lost: float
    dmg: float
    lim: str
    trigger: str = field(default="slow")

    @property
    def dur(self) -> float:
        return self.t1 - self.t0

    def counted(self, cap: float) -> float:
        """The time lost that counts in the totals: capped per episode (``cap <= 0`` means no cap)."""
        return min(self.time_lost, cap) if cap > 0 else self.time_lost

    def row(self, cap: float = CAP_S) -> dict[str, Any]:
        row = asdict(self)
        row["dur"] = self.dur
        row["time_lost_counted"] = self.counted(cap)
        return {k: round(v, 3) if isinstance(v, float) else v for k, v in row.items()}


class Events:
    """The own driver's events of a log, searchable by time."""

    def __init__(self, rows: list[dict[str, Any]]) -> None:
        self.rows = sorted(rows, key=lambda e: e["ge_t"])
        self.times = [e["ge_t"] for e in self.rows]

    def between(self, t0: float, t1: float, *names: str) -> list[dict[str, Any]]:
        """Events named ``names`` (any when none given) with ``t0 <= t <= t1``, oldest first."""
        out = self.rows[bisect_left(self.times, t0):bisect_right(self.times, t1)]
        return [e for e in out if not names or e["event"] in names]


@dataclass
class Window:
    """What the cause rules look at: the events around the start and the limiter of the slow phase."""

    ev: Events
    t0: float  # episode start
    t1: float  # episode end
    t_min: float  # time of the lowest speed (the decision lies before it)
    lim: str  # most frequent non-"none" plan.lim of the slow phase ("none" if none)
    dmg: float
    recovering: bool
    parked: str | None  # reason of a parked event at the end of the episode

    def events(self, *names: str) -> list[dict[str, Any]]:
        """The named events from just before the start to the lowest speed; the latest first."""
        return self.ev.between(self.t0 - EVIDENCE_PRE_S, max(self.t_min, self.t0), *names)[::-1]


def _tag(e: dict[str, Any], *keys: str) -> str:
    """``key=value`` details of an event, e.g. ``why=oncoming id=123``."""
    return " ".join(f"{k}={e[k]}" for k in keys if e.get(k) is not None)


Rule = Callable[[Window], "tuple[str, str, str] | None"]  # -> (cause, evidence event, detail)


def _lost_control(w: Window) -> tuple[str, str, str] | None:
    if w.dmg >= DAMAGE_STEP:
        return "lost_control", "damage", f"dmg={w.dmg:.1f}"
    for e in w.events("stopping", "parked"):
        if e.get("reason") == "lost_control":
            return "lost_control", e["event"], "reason=lost_control"
    return None


def _grip_lift(w: Window) -> tuple[str, str, str] | None:
    # plan.recover is the grip-recovery lift (throttle off, maybe a light brake), not a loss of control
    return ("grip_lift", "recover", "") if w.recovering else None


def _pass_back(w: Window) -> tuple[str, str, str] | None:
    for e in w.events("pass", "dec_out"):
        if e["event"] == "pass" and e.get("phase") in ("back", "abort"):
            return "pass_back", "pass", _tag(e, "phase", "why", "gap", "id")
        if e["event"] == "dec_out" and e.get("res") in ("back", "abort"):
            return "pass_back", "dec_out", _tag(e, "res", "why", "gap", "did")
    return None


def _parked(w: Window) -> tuple[str, str, str] | None:
    if w.parked is None:
        return None
    return PARKED_CAUSE.get(w.parked, "unknown"), "parked", f"reason={w.parked}"


def _guard(w: Window) -> tuple[str, str, str] | None:
    for e in w.events("veh_guard"):
        if e.get("action") in ("brake", "wait"):
            return "guard", "veh_guard", _tag(e, "action", "reason", "id")
    return None


def _narrow(w: Window) -> tuple[str, str, str] | None:
    for e in w.events("narrow_stop"):
        if e.get("phase") in ("made", "blocker"):
            return "narrow", "narrow_stop", _tag(e, "phase", "why", "id")
    for e in w.events("dec"):
        if e.get("act") in ("wait", "stop", "slow") and e.get("why") in ("narrow_stop", "cap_narrow"):
            return "narrow", "dec", _tag(e, "kind", "act", "why")
    return None


def _meet(w: Window) -> tuple[str, str, str] | None:
    for e in w.events("dec"):
        if e.get("kind") == "meet" and e.get("act") in ("wait", "slow", "stop"):
            return "meet", "dec", _tag(e, "act", "why", "tgt")
    if w.lim == "lane":
        for e in w.events("meet_cap", "lane_slow"):
            return "meet", e["event"], _tag(e, "id", "cap", "skip")
    return None


def _junction(w: Window) -> tuple[str, str, str] | None:
    for e in w.events("cross"):
        if e.get("phase") in ("yield", "late"):
            return "junction", "cross", _tag(e, "phase", "why", "id")
    for e in w.events("corner"):
        if e.get("junction") is True and w.lim in ("curve", "corner_wait", "turn", "turn_room"):
            return "junction", "corner", _tag(e, "r", "c")
    return None


def _turn(w: Window) -> tuple[str, str, str] | None:
    if w.lim in ("turn", "turn_room"):
        for e in w.events("turn"):
            return "turn", "turn", _tag(e, "phase", "k")
        return "turn", "lim", f"lim={w.lim}"
    return None


def _corner(w: Window) -> tuple[str, str, str] | None:
    if w.lim in ("curve", "crest", "corner_wait"):
        for e in w.events("corner_wait", "corner"):
            return "corner", e["event"], _tag(e, "phase", "r", "id")
        return "corner", "lim", f"lim={w.lim}"
    return None


def _evade(w: Window) -> tuple[str, str, str] | None:
    for e in w.events("backoff"):
        return "backoff", "backoff", _tag(e, "phase", "why", "id")
    for e in w.events("evade"):
        if e.get("phase") in ("start", "keep", "plan"):
            return "evade", "evade", _tag(e, "phase", "src", "id")
    return None


def _pass_wait(w: Window) -> tuple[str, str, str] | None:
    # held behind a lead while an overtake waits for its gap: the lead brakes, the pass decision is the reason
    if w.lim != "vehicle":
        return None
    for e in w.events("dec"):
        if e.get("kind") == "pass" and e.get("act") in ("wait", "stop"):
            return "pass_wait", "dec", _tag(e, "act", "why", "tgt")
    return None


def _lead(w: Window) -> tuple[str, str, str] | None:
    if w.lim == "vehicle":
        for e in w.events("lead"):
            return "lead", "lead", _tag(e, "phase", "id", "gap")
        return "lead", "lim", "lim=vehicle"
    return None


def _lim_only(w: Window) -> tuple[str, str, str] | None:
    cause = LIM_CAUSE.get(w.lim)
    return (cause, "lim", f"lim={w.lim}") if cause else None


# Ordered, the first rule that fires names the cause: hard facts first (damage, parking), then the
# explicit hold decisions (guard, narrow, meet), then manoeuvres and road geometry, and the
# profile's limiter as the last resort.
RULES: tuple[Rule, ...] = (
    _lost_control, _parked, _pass_back, _guard, _narrow, _meet, _junction, _turn, _corner, _evade, _pass_wait,
    _grip_lift, _lead, _lim_only,
)


def attribute(w: Window) -> tuple[str, str, str]:
    """``(cause, evidence event, detail)`` of the first rule that fires, else ``unknown``."""
    for rule in RULES:
        hit = rule(w)
        if hit:
            return hit
    return "unknown", "", f"lim={w.lim}"


def _segments(pts: list[Pt]) -> list[list[Pt]]:
    """Continuous stretches of one run (a new run or a hole in the samples starts a new one)."""
    out: list[list[Pt]] = []
    for p in pts:
        if out and out[-1][-1].run == p.run and p.t - out[-1][-1].t <= GAP_S:
            out[-1].append(p)
        else:
            out.append([p])
    return out


def _time_lost(seg: list[Pt], i0: int, i1: int, v_before: float) -> float:
    """Seconds lost against driving at ``v_before`` over the samples i0..i1 (trapezoid mean)."""
    dur = seg[i1].t - seg[i0].t
    if dur <= 0 or v_before <= 0:
        return 0.0
    area = sum((seg[i].v + seg[i + 1].v) / 2 * (seg[i + 1].t - seg[i].t) for i in range(i0, i1))
    return max(0.0, dur - area / v_before)


def _dominant_lim(seg: list[Pt], i0: int, i1: int) -> str:
    c = Counter(p.lim for p in seg[i0:i1 + 1] if p.lim != "none")
    return c.most_common(1)[0][0] if c else "none"


def _scan(seg: list[Pt]) -> list[tuple[int, int, int, float, str]]:
    """Episodes of one segment as ``(i0, i_end, i_min, v_before, trigger)``; ``i_end`` is the last sample."""
    found: list[tuple[int, int, int, float, str]] = []
    n = len(seg)
    i = 1
    while i < n:
        p = seg[i]
        j = i
        while j > 0 and p.t - seg[j - 1].t <= LOOKBACK_S:
            j -= 1
        ref = max(q.v for q in seg[j:i + 1])
        trigger = ""
        if p.dmg - seg[i - 1].dmg >= DAMAGE_STEP:
            trigger = "damage"
        elif ref >= STOP_MIN_REF and p.v < STOP_SPEED:
            trigger = "stop"
        elif p.v < DROP_FRACTION * ref and p.v < SLOW_BELOW and ref - p.v >= MIN_DROP:
            trigger = "slow"
        if not trigger:
            i += 1
            continue
        # the episode starts where the speed peaked, not where the drop became clear
        i0 = max(k for k in range(j, i + 1) if seg[k].v >= 0.98 * ref)
        v_before = ref
        end = n - 1
        held = None  # index of the first sample of the current stretch at the resumed speed
        for k in range(i, n):
            if seg[k].v < RESUME_FRACTION * v_before:
                held = None
                continue
            held = k if held is None else held
            if seg[k].t - seg[held].t >= RESUME_HOLD_S:
                end = held
                break
        i_min = min(range(i0, end + 1), key=lambda m: seg[m].v)
        found.append((i0, end, i_min, v_before, trigger))
        i = max(end, i) + 1
    return found


def extract(pts: list[Pt], ev: Events, name: str = "") -> list[Episode]:
    """The episodes of one log's own-driving samples."""
    out: list[Episode] = []
    for seg in _segments(pts):
        last_t = seg[-1].t
        for i0, i1, im, v_before, trigger in _scan(seg):
            at_end = i1 == len(seg) - 1
            outcome = "resumed"
            parked = None
            if at_end:
                outcome = "run_end"
                tail = ev.between(last_t - OUTCOME_S, last_t + OUTCOME_S, "override", "takeover_effective", "parked")
                for e in tail:
                    if e["event"] == "parked":
                        outcome, parked = "parked", str(e.get("reason"))
                if outcome != "parked" and tail:
                    outcome = "takeover"
                    # the time after the human took over does not count
                    t_over = min(e["ge_t"] for e in tail)
                    i_over = max((k for k in range(i0, i1 + 1) if seg[k].t <= t_over), default=i1)
                    if i_over > i0:
                        i1, im = i_over, min(range(i0, i_over + 1), key=lambda m: seg[m].v)
            dmg = seg[i1].dmg - seg[max(i0 - 1, 0)].dmg
            lim = _dominant_lim(seg, i0, im)
            w = Window(ev, seg[i0].t, seg[i1].t, seg[im].t, lim, dmg, any(p.recover for p in seg[i0:i1 + 1]), parked)
            cause, evidence, detail = attribute(w)
            out.append(Episode(
                file=name, run_id=seg[0].run, t0=seg[i0].t, t1=seg[i1].t, v_before=v_before, v_min=seg[im].v,
                stopped=any(p.v < STOP_SPEED for p in seg[i0:i1 + 1]), cause=cause, evidence=evidence,
                detail=detail, outcome=outcome, time_lost=_time_lost(seg, i0, i1, v_before), dmg=dmg,
                lim=lim, trigger=trigger,
            ))
    return out


def read_log(path: Path) -> tuple[list[Pt], Events]:
    """The own driver's driving samples and events of one log file."""
    pts: list[Pt] = []
    events: list[dict[str, Any]] = []
    for rec in read_records(path):
        t = _opt_num(rec.get("ge_t"))
        if t is None or rec.get("drv") not in ("own", None):
            continue
        name = rec.get("event", rec.get("name"))
        if isinstance(name, str):
            events.append({**rec, "event": name, "ge_t": t})
            continue
        speed = _opt_num(rec.get("speed"))
        if rec.get("drv") != "own" or rec.get("state") != "driving" or speed is None:
            continue
        plan = rec.get("plan") if isinstance(rec.get("plan"), dict) else {}
        lim = plan.get("lim")
        pts.append(Pt(
            t=t, v=speed, dmg=_opt_num(rec.get("damage")) or 0.0, lim=lim if isinstance(lim, str) else "none",
            recover=bool(plan.get("recover")), run=str(rec.get("run_id")),
        ))
    pts.sort(key=lambda p: p.t)
    return pts, Events(events)


def summary(name: str, eps: list[Episode], driven: float, cap: float = CAP_S) -> str:
    """The per-cause table of one log; lost seconds are capped per episode, the uncapped total is shown too."""
    by: dict[str, list[Episode]] = defaultdict(list)
    for e in eps:
        by[e.cause].append(e)
    lost = sum(e.counted(cap) for e in eps)
    raw = sum(e.time_lost for e in eps)
    capped = f" | cap {cap:g} s/episode, uncapped {raw:.0f} s" if cap > 0 else " | uncapped"
    lines = [f"\n{name} | {len(eps)} episodes | {driven:.0f} s driven | {lost:.0f} s lost "
             f"({100 * lost / driven if driven else 0:.1f} %){capped}",
             "cause | n | stops | lost s | uncapped s | share | mean dur s | takeovers"]

    def line(label: str, es: list[Episode]) -> str:
        tl = sum(e.counted(cap) for e in es)
        return (f"{label} | {len(es)} | {sum(e.stopped for e in es)} | {tl:.1f} | "
                f"{sum(e.time_lost for e in es):.1f} | {100 * tl / lost if lost else 0:.0f} % | "
                f"{sum(e.t1 - e.t0 for e in es) / len(es) if es else 0:.1f} | "
                f"{sum(e.outcome == 'takeover' for e in es)}")

    for cause in sorted(by, key=lambda c: -sum(e.counted(cap) for e in by[c])):
        lines.append(line(cause, by[cause]))
    lines.append(line("total", eps))
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python3 -m brain.acceptance.episodes", description=__doc__.splitlines()[0])
    ap.add_argument("paths", nargs="+", type=Path, help="JSONL log files or directories")
    ap.add_argument("--all", action="store_true", help="every log of a folder, not only the newest day's")
    ap.add_argument("--cap", type=float, default=CAP_S, metavar="S",
                    help=f"cap on the time lost one episode adds to the totals (default {CAP_S:g}; 0 = no cap)")
    ap.add_argument("--jsonl", type=Path, help="write one row per episode to this file")
    args = ap.parse_args(argv)
    for path in args.paths:
        if not path.exists():
            ap.error(f"not found: {path}")
    rows: list[dict[str, Any]] = []
    shown = False
    for path in dict.fromkeys(p.resolve() for p in select(args.paths, args.all, None)):
        pts, ev = read_log(path)
        eps = extract(pts, ev, path.name)
        driven = sum(s[-1].t - s[0].t for s in _segments(pts))
        if pts:
            print(summary(path.name, eps, driven, args.cap))
            shown = True
        rows += [e.row(args.cap) for e in eps]
    if not shown:
        print("No own-driver samples found.")
    if args.jsonl:
        args.jsonl.write_text("".join(json.dumps(r) + "\n" for r in rows), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
