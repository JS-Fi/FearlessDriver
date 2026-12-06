"""Shadow log analysis: the player's own overtakes against the AI's verdict.

Usage (repo root): ``python3 -m brain.acceptance.overtakes data/pc/logs`` reads
the newest day's logs of a folder (``--all`` every log, ``--since`` from a time
stamp on, ``YYYYMMDD_HHMM``) or the log files given.

While the customer drives by hand the mod logs ``w_*`` records (run_id false):
``w_pass`` (the AI's "would try" verdict on the nearest lead), ``w_tr_car``
(the tracked cars), ``w_start`` / ``w_stop`` / ``w_pause`` / ``w_skip``. This
finds the human overtakes in them, pairs each with the verdict just before the
player committed, and lists the chances the AI saw but the player did not take.
Overtakes that ended in a crash (a telemetry damage jump, a reset, a speed collapse
beside a car), nearside undertakes (passed on the near edge side of the lead without crossing the
divider) and passes of a standing lead are marked and left
out of the clean count the summary gives (the AI's tries are counted among the clean).
The traffic side is not logged: it is inferred per file from where the oncoming cars
(``dir`` oncoming) sit across the road against the own-direction ones (the lateral ``d`` is
positive to the right of the divider); without both in the log, right-hand traffic is assumed.
Each overtake's line prints the paired verdict's ``slack`` (s): how much the
oncoming cars' arrival could shift before the reservation check's answer
changes (> 0 the margin of a free lane, < 0 how far a refusal failed by; "-"
without an oncoming car or before the check).
"""

from __future__ import annotations

import argparse
import json
import sys
from bisect import bisect_right
from collections import Counter
from dataclasses import dataclass, field
from datetime import datetime, timedelta
from statistics import median
from pathlib import Path
from typing import Any

from .__main__ import select
from .log import stamp

BEHIND_WITHIN_S = 40.0  # L must be seen behind the own car within this after the last w_pass of it
EPISODE_GAP_S = 10.0    # w_pass of one lead further apart than this are separate episodes
PAIR_BEFORE_S = 1.0     # the paired verdict is the last one at or before t_cross - this
MISSED_MIN_S = 2.0      # a run of "pass" verdicts at least this long is a chance
MISSED_GRACE_S = 5.0    # a human overtake within this after the run excuses it
RUN_GAP_S = 1.5         # w_pass of a lead come every 0.5 s: a longer gap breaks a run of "pass"
CRASH_PRE_S = 2.0       # a crash within this before the crossing ...
CRASH_POST_S = 2.0      # ... or this after the lead is seen behind belongs to the overtake
DAMAGE_JUMP = 500.0     # a telemetry damage rise of this between two samples is a hit
COLLAPSE_DV = 8.0       # a speed loss of this (m/s) within COLLAPSE_DT_S ...
COLLAPSE_DT_S = 0.5
COLLAPSE_NEAR_M = 5.0   # ... with a car this close is a hit
RIGHT_DIFF_M = 1.0      # the own car this far towards the near edge of the lead (d) without crossing the divider: nearside
SIDE_MIN_CARS = 5       # tracked cars of each direction needed to infer the traffic side of a log
BEHIND_MAX_M = 40.0     # the lead first seen behind further than this was not just passed (a reset moved the car)
STANDING_V = 2.0        # a lead slower than this (m/s) at the crossing is a standing car


@dataclass
class Overtake:
    watch: str
    lead: str
    t_cross: float
    t_behind: float
    pair: dict[str, Any]
    first_pass_t: float | None  # first "pass" verdict of L at or before t_cross
    pair_found: bool = True
    side: str = "far"           # "near": passed on the nearside (own-lane edge) without crossing the divider (an undertake)
    standing: bool = False      # the lead stood (or crawled) at the crossing
    crash: str | None = None    # why the overtake ended in a crash (damage / reset / collapse), else None

    @property
    def clean(self) -> bool:
        """A lane overtake of a moving car that ended without a crash."""
        return self.crash is None and self.side == "far" and not self.standing


@dataclass
class Missed:
    watch: str
    lead: str
    t0: float
    t1: float
    rec: dict[str, Any]


@dataclass
class FileResult:
    name: str
    t0: datetime | None
    has_shadow: bool = False
    overtakes: list[Overtake] = field(default_factory=list)
    missed: list[Missed] = field(default_factory=list)
    holds: Counter = field(default_factory=Counter)
    pauses: Counter = field(default_factory=Counter)
    skips: Counter = field(default_factory=Counter)
    watch_s: float = 0.0
    watches: int = 0
    ge0: float | None = None  # ge_t of the file's first record that has one
    anchors: list[tuple[float, float]] = field(default_factory=list)  # (t, ge_t) pairs, by t


def _num(x: Any) -> float | None:
    return float(x) if isinstance(x, (int, float)) and not isinstance(x, bool) else None


def _t(rec: dict[str, Any]) -> float | None:
    """The record's time: the car's clock ``t`` (the vdrive clock: every car-side
    ``w_*`` record carries it, the tracker's too), never GE's ``ge_t`` (another clock)."""
    return _num(rec.get("t"))


def _start_of(name: str) -> datetime | None:
    s = stamp(name)
    try:
        return datetime.strptime(s, "%Y%m%d_%H%M%S") if s else None
    except ValueError:
        return None


def _lead_id(rec: dict[str, Any]) -> str | None:
    lead = rec.get("lead")
    if isinstance(lead, dict) and lead.get("id") is not None:
        return str(lead["id"])
    return None


def _behind(car: dict[str, Any]) -> bool:
    """Seen behind the own car on the road: a car of class ``off`` (another road leg) is never."""
    if car.get("class") == "off":
        return False
    s = _num(car.get("s"))
    if s is not None:
        return s < 0
    return car.get("class") == "behind" or car.get("dir") == "behind"


def read_shadow(path: Path) -> dict[str, list[dict[str, Any]]]:
    """The ``w_*`` records of a log file by event name (unparseable lines skipped)."""
    out: dict[str, list[dict[str, Any]]] = {}
    with path.open(encoding="utf-8", errors="replace") as fh:
        for line in fh:
            try:
                rec = json.loads(line)
            except ValueError:
                continue
            ev = rec.get("event") if isinstance(rec, dict) else None
            if isinstance(ev, str) and ev.startswith("w_"):
                out.setdefault(ev, []).append(rec)
    return out


def read_clock(path: Path) -> tuple[float | None, list[tuple[float, float]]]:
    """For display only: the first ge_t of the file and every (t, ge_t) pair, sorted by t."""
    first: float | None = None
    pairs: list[tuple[float, float]] = []
    with path.open(encoding="utf-8", errors="replace") as fh:
        for line in fh:
            try:
                rec = json.loads(line)
            except ValueError:
                continue
            if not isinstance(rec, dict):
                continue
            g = _num(rec.get("ge_t"))
            if g is None:
                continue
            if first is None:
                first = g
            t = _num(rec.get("t"))
            if t is not None:
                pairs.append((t, g))
    pairs.sort()
    return first, pairs


def read_telemetry(path: Path) -> list[tuple[float, float, float]]:
    """The car's telemetry samples ``(t, speed, damage)``, sorted by t (event records skipped)."""
    out: list[tuple[float, float, float]] = []
    with path.open(encoding="utf-8", errors="replace") as fh:
        for line in fh:
            if '"speed"' not in line:
                continue
            try:
                rec = json.loads(line)
            except ValueError:
                continue
            if not isinstance(rec, dict) or rec.get("event") is not None or rec.get("type") is not None:
                continue
            t, v = _num(rec.get("t")), _num(rec.get("speed"))
            if t is not None and v is not None:
                out.append((t, v, _num(rec.get("damage")) or 0.0))
    out.sort()
    return out


def _episodes(passes: list[dict[str, Any]]) -> list[list[dict[str, Any]]]:
    """One lead's w_pass records (time order) split where they stop for a while."""
    eps: list[list[dict[str, Any]]] = []
    for p in passes:
        if eps and p["_t"] - eps[-1][-1]["_t"] <= EPISODE_GAP_S:
            eps[-1].append(p)
        else:
            eps.append([p])
    return eps


def traffic_side(cars_recs: list[dict[str, Any]]) -> float:
    """+1 right-hand traffic (the own lane is at d > 0), -1 left-hand traffic, inferred from
    the median lateral ``d`` of the tracked same-direction cars against the oncoming ones
    (the vehicle Lua does not log its ``rhd`` flag). +1 when either is too rare to tell."""
    same: list[float] = []
    onc: list[float] = []
    for rec in cars_recs:
        for c in rec.get("cars") or []:
            d = _num(c.get("d")) if isinstance(c, dict) and c.get("class") != "off" else None
            if d is not None and c.get("dir") == "same":
                same.append(d)
            elif d is not None and c.get("dir") == "oncoming":
                onc.append(d)
    if len(same) < SIDE_MIN_CARS or len(onc) < SIDE_MIN_CARS:
        return 1.0
    return -1.0 if median(same) < median(onc) else 1.0


def _crossing(p: dict[str, Any], sign: float = 1.0) -> bool | None:
    """Is the own car across the divider at this verdict? ``dOwn`` (the own car's lateral
    position, positive right of the divider; ``sign`` the own side, +1 right-hand traffic)
    is the truth: ``across`` is the lead's side and is also < 0 while the player merely
    hugs the centre line. None without dOwn."""
    d = _num(p.get("dOwn"))
    return None if d is None else d * sign < 0


def _stretch_start(upto: list[dict[str, Any]], test: Any) -> float | None:
    """Start time of the last run of records for which ``test`` holds (None: no such record)."""
    last = max((i for i, p in enumerate(upto) if test(p)), default=None)
    if last is None:
        return None
    while last > 0 and test(upto[last - 1]):
        last -= 1
    return upto[last]["_t"]


def _own_minus_lead_d(rec: dict[str, Any], lead: str) -> float | None:
    """Own lateral position minus the lead's (m, > 0 the own car is right of it) in a w_tr_car record."""
    own = rec.get("own")
    own_d = _num(own.get("d")) if isinstance(own, dict) else None
    for c in rec.get("cars") or []:
        if isinstance(c, dict) and str(c.get("id")) == lead and own_d is not None and _num(c.get("d")) is not None:
            return own_d - float(c["d"])
    return None


def _overtake_of(watch: str, lead: str, ep: list[dict[str, Any]], cars: list[dict[str, Any]],
                 t_next: float | None = None, resets: list[float] | None = None, sign: float = 1.0) -> Overtake | None:
    """The overtake closing an episode: L seen behind after it, before the lead's
    next episode begins (``t_next``: a behind sighting closes at most one) and before
    the first reset of the car after the episode began (``resets``: after a reset the
    car stands elsewhere and everything is "behind" it). ``sign``: the own side of the road
    (+1 right-hand traffic, -1 left-hand)."""
    t_first, t_last = ep[0]["_t"], ep[-1]["_t"]
    t_reset = min((r for r in resets or [] if r > t_first), default=None)
    t_behind = None
    for rec in cars:
        if rec["_t"] < t_first:
            continue
        if rec["_t"] > t_last + BEHIND_WITHIN_S or (t_next is not None and rec["_t"] >= t_next) \
                or (t_reset is not None and rec["_t"] >= t_reset):
            break
        mine = [c for c in rec.get("cars") or [] if isinstance(c, dict) and str(c.get("id")) == lead]
        if any(c.get("class") == "off" for c in mine):
            break  # the lead left the road: a later sighting behind is another meeting
        if any(_behind(c) for c in mine):
            if all((_num(c.get("s")) or 0) >= -BEHIND_MAX_M for c in mine if _behind(c)):
                t_behind = rec["_t"]
            break
    if t_behind is None:
        return None
    # the crossing: the start of the last stretch with the own car across the divider
    # (dOwn < 0) before the sighting (an earlier one back into the lane was not this
    # overtake). Without one (old logs, a nearside pass) the lead's ``across`` < 0
    # stretch, else the episode's end.
    upto = [p for p in ep if p["_t"] <= t_behind]
    t_cross = _stretch_start(upto, lambda p: _crossing(p, sign) is True)
    crossed = t_cross is not None
    if t_cross is None:
        t_cross = _stretch_start(upto, lambda p: (_num(p.get("across")) or 0) < 0)
    if t_cross is None:
        if any(p["_t"] > t_behind for p in ep):
            return None
        t_cross = t_last
    before = [p for p in ep if p["_t"] <= t_cross - PAIR_BEFORE_S]
    pair = before[-1] if before else ep[0]
    firsts = [p["_t"] for p in ep if p.get("verdict") == "pass" and p["_t"] <= t_cross]
    ot = Overtake(watch, lead, t_cross, t_behind, pair, firsts[0] if firsts else None, bool(before))
    # an undertake: the own car never across the divider yet well towards the near edge from the lead
    window = [p for p in ep if t_cross - 2.0 <= p["_t"] <= t_behind]
    never_across = bool(window) and all(_crossing(p, sign) is False for p in window) and not crossed
    if never_across:
        diffs = [d for rec in cars if t_cross - 2.0 <= rec["_t"] <= t_behind
                 if (d := _own_minus_lead_d(rec, lead)) is not None]
        if diffs and max(d * sign for d in diffs) >= RIGHT_DIFF_M:
            ot.side = "near"
    # a standing lead: its speed at the crossing (the last verdict at or before it)
    at = [p for p in ep if p["_t"] <= t_cross]
    lead_v = _num((at[-1] if at else ep[0]).get("vL"))
    if lead_v is None:
        lead_v = _num(((at[-1] if at else ep[0]).get("lead") or {}).get("v"))
    ot.standing = lead_v is not None and lead_v < STANDING_V
    return ot


def _crash_of(o: Overtake, tele: list[tuple[float, float, float]], cars: list[dict[str, Any]],
              resets: list[float]) -> str | None:
    """Why the overtake ended in a crash, None if it did not. Looked for from CRASH_PRE_S
    before the crossing to CRASH_POST_S after the lead is seen behind: a telemetry damage
    jump, a reset of the car, or a speed collapse with a car within COLLAPSE_NEAR_M."""
    a, b = o.t_cross - CRASH_PRE_S, o.t_behind + CRASH_POST_S
    if any(a <= r <= b for r in resets):
        return "reset"
    win = [x for x in tele if a - 1.0 <= x[0] <= b]
    if any(y[2] - x[2] > DAMAGE_JUMP for x, y in zip(win, win[1:]) if y[0] >= a):
        return "damage"
    for i, x in enumerate(win):
        if x[0] < a:
            continue
        j = max((k for k in range(i) if x[0] - win[k][0] <= COLLAPSE_DT_S), key=lambda k: win[k][1], default=None)
        if j is None or win[j][1] - x[1] < COLLAPSE_DV:
            continue
        near = [rec for rec in cars if abs(rec["_t"] - x[0]) <= 1.0]
        if any(_near(rec) for rec in near):
            return "collapse"
    return None


def _near(rec: dict[str, Any]) -> bool:
    """A car of the w_tr_car record within COLLAPSE_NEAR_M of the own car (road coordinates)."""
    own = rec.get("own")
    own_d = _num(own.get("d")) if isinstance(own, dict) else None
    for c in rec.get("cars") or []:
        s, d = (_num(c.get("s")), _num(c.get("d"))) if isinstance(c, dict) else (None, None)
        if s is not None and d is not None and own_d is not None and c.get("class") != "off" \
                and (s * s + (d - own_d) ** 2) ** 0.5 < COLLAPSE_NEAR_M:
            return True
    return False


def _missed_runs(watch: str, passes: list[dict[str, Any]], breaks: list[float] | None = None) -> list[Missed]:
    """Runs of consecutive "pass" verdicts for the same lead, >= MISSED_MIN_S long; a
    run breaks at a gap > RUN_GAP_S between its w_pass and at a w_pause / w_stop (``breaks``)."""
    runs: list[Missed] = []
    cur: list[dict[str, Any]] = []
    stops = sorted(breaks or [])

    def close() -> None:
        if cur and cur[-1]["_t"] - cur[0]["_t"] >= MISSED_MIN_S:
            runs.append(Missed(watch, _lead_id(cur[0]) or "?", cur[0]["_t"], cur[-1]["_t"], cur[0]))
        cur.clear()

    for p in passes:
        if cur and (p["_t"] - cur[-1]["_t"] > RUN_GAP_S or any(cur[-1]["_t"] <= b <= p["_t"] for b in stops)):
            close()
        if p.get("verdict") == "pass" and _lead_id(p) is not None and (not cur or _lead_id(cur[0]) == _lead_id(p)):
            cur.append(p)
        else:
            close()
            if p.get("verdict") == "pass" and _lead_id(p) is not None:
                cur.append(p)
    close()
    return runs


def analyse(path: Path) -> FileResult:
    res = FileResult(path.name, _start_of(path.name))
    rec = read_shadow(path)
    res.ge0, res.anchors = read_clock(path)
    tele = read_telemetry(path)
    res.has_shadow = bool(rec)
    if not rec:
        return res
    for p in rec.get("w_skip", []):
        res.skips[str(p.get("why", "?"))] += 1
    for p in rec.get("w_pause", []):
        res.pauses[str(p.get("why", "?"))] += 1
    by_watch: dict[str, dict[str, list[dict[str, Any]]]] = {}
    span: dict[str, list[float]] = {}
    for ev, recs in rec.items():
        key = ev
        for r in recs:
            wid = r.get("watch")
            if not isinstance(wid, str):
                continue
            g = _num(r.get("ge_t"))
            if g is not None:
                span.setdefault(wid, []).append(g)
            t = _t(r)
            if t is None:
                continue
            r["_t"] = t
            by_watch.setdefault(wid, {}).setdefault(key, []).append(r)
    sign = traffic_side(rec.get("w_tr_car", []))
    res.watches = len(span)
    res.watch_s = sum(max(v) - min(v) for v in span.values())
    for wid, kinds in by_watch.items():
        passes = sorted(kinds.get("w_pass", []), key=lambda r: r["_t"])
        cars = sorted(kinds.get("w_tr_car", []), key=lambda r: r["_t"])
        resets = [r["_t"] for r in kinds.get("w_stop", []) if r.get("why") == "reset"]
        leads: dict[str, list[dict[str, Any]]] = {}
        for p in passes:
            lid = _lead_id(p)
            if lid is not None:
                leads.setdefault(lid, []).append(p)
        for lid, lp in leads.items():
            eps = _episodes(lp)
            for i, ep in enumerate(eps):
                ot = _overtake_of(wid, lid, ep, cars, eps[i + 1][0]["_t"] if i + 1 < len(eps) else None, resets, sign)
                if ot:
                    ot.crash = _crash_of(ot, tele, cars, resets)
                    res.overtakes.append(ot)
        breaks = [r["_t"] for ev in ("w_pause", "w_stop") for r in kinds.get(ev, [])]
        for m in _missed_runs(wid, passes, breaks):
            if not any(o.watch == wid and o.lead == m.lead and m.t0 <= o.t_cross <= m.t1 + MISSED_GRACE_S
                       for o in res.overtakes):
                res.missed.append(m)
    res.overtakes.sort(key=lambda o: o.t_cross)
    res.missed.sort(key=lambda m: m.t0)
    for o in res.overtakes:
        if o.clean:
            res.holds[str(o.pair.get("verdict"))] += 1
    return res


def _clock(res: FileResult, t: float) -> str:
    if res.t0 is None:
        return f"t={t:.1f}s"
    if res.ge0 is not None and res.anchors:
        # the car clock starts late and stops in a pause: show GE time (nearest earlier anchor, else first later)
        i = bisect_right(res.anchors, (t, float("inf"))) - 1
        at, ag = res.anchors[max(i, 0)]
        return (res.t0 + timedelta(seconds=ag + (t - at) - res.ge0)).strftime("%H:%M:%S")
    return (res.t0 + timedelta(seconds=t)).strftime("%H:%M:%S")


def _f(x: Any, nd: int = 1) -> str:
    n = _num(x)
    return "-" if n is None else f"{n:.{nd}f}"


def _blk(b: Any) -> str:
    if not isinstance(b, dict):
        return "-"
    return f"d={_f(b.get('d'))} hit={_f(b.get('hit'))}"


def _oncs(p: dict[str, Any]) -> str:
    oncs = p.get("oncs")
    if not isinstance(oncs, list) or not oncs:
        return "0"
    cars = [c for c in oncs if isinstance(c, dict)]
    first = min(cars, key=lambda c: abs(_num(c.get("s")) if _num(c.get("s")) is not None else 1e9), default={})
    return f"{len(oncs)} (nearest s={_f(first.get('s'))} v={_f(first.get('v'))})"


def _bold_why(p: dict[str, Any]) -> str:
    """The bold sight's failing condition on a "sight" verdict (0.4.8 fix I), empty on older logs."""
    if not p.get("boldWhy"):
        return ""
    return f" boldWhy={p['boldWhy']} floor={_f(p.get('floor'))} hardMin={_f(p.get('hardMin'))}"


def _tags(o: Overtake) -> str:
    """The marks of an overtake that is not a clean lane pass."""
    tags = ([f"crash: {o.crash}"] if o.crash else []) + (["nearside"] if o.side == "near" else []) \
        + (["standing lead"] if o.standing else [])
    return f" [{', '.join(tags)}]" if tags else ""


def clean_counts(overtakes: list[Overtake]) -> tuple[int, int]:
    """(clean overtakes, those the AI would have tried at pairing)."""
    clean = [o for o in overtakes if o.clean]
    return len(clean), sum(1 for o in clean if o.pair.get("verdict") == "pass")


def format_overtake(res: FileResult, o: Overtake) -> str:
    p, lead = o.pair, o.pair.get("lead") if isinstance(o.pair.get("lead"), dict) else {}
    verdict = str(p.get("verdict"))
    if p.get("sub"):
        verdict += f"/{p['sub']}"
    first = "never" if o.first_pass_t is None else f"{_clock(res, o.first_pass_t)} ({o.t_cross - o.first_pass_t:.1f} s before)"
    note = "" if o.pair_found else " [no verdict >= 1 s before the crossing: first one used]"
    return (f"{_clock(res, o.t_cross)} lead={o.lead} vL={_f(lead.get('v'))} v={_f(p.get('v'))} "
            f"verdict={verdict} sight={_f(p.get('sight'))} need={_f(p.get('need'))} "
            f"needSpawn={_f(p.get('needSpawn'))}{_bold_why(p)} blk=[{_blk(p.get('blk'))}] oncs={_oncs(p)} "
            f"onc={p.get('onc') if p.get('onc') is not None else '-'} slack={_f(p.get('slack'), 2)} "
            f"first_pass={first}{note}{_tags(o)}")


def format_missed(res: FileResult, m: Missed) -> str:
    return (f"{_clock(res, m.t0)} lead={m.lead} lasted {m.t1 - m.t0:.1f} s "
            f"sight={_f(m.rec.get('sight'))} need={_f(m.rec.get('need'))}")


def format_result(res: FileResult) -> str:
    if not res.has_shadow:
        return f"{res.name}: no shadow log in this file"
    lines = [f"== {res.name}"]
    lines.append(f"Overtakes by the player ({len(res.overtakes)}):")
    lines += [f"  {format_overtake(res, o)}" for o in res.overtakes] or ["  none"]
    lines.append(f"Missed chances, AI said pass >= {MISSED_MIN_S:g} s ({len(res.missed)}):")
    lines += [f"  {format_missed(res, m)}" for m in res.missed] or ["  none"]
    clean, tried = clean_counts(res.overtakes)
    crashed = sum(1 for o in res.overtakes if o.crash)
    near = sum(1 for o in res.overtakes if o.crash is None and o.side == "near")
    standing = sum(1 for o in res.overtakes if o.crash is None and o.side == "far" and o.standing)
    holds = ", ".join(f"{k} {v}" for k, v in sorted(res.holds.items()) if k != "pass") or "-"
    lines.append(f"Summary: {len(res.overtakes)} overtakes: {clean} clean, the AI would have tried {tried} of them; "
                 f"{crashed} crashed, {near} nearside, {standing} of a standing lead; "
                 f"holds at pairing (clean): {holds}; missed chances {len(res.missed)}")
    lines.append(f"Watch ran {res.watch_s:.0f} s in {res.watches} watch(es); pauses "
                 f"{sum(res.pauses.values())} ({', '.join(f'{k} {v}' for k, v in res.pauses.items()) or '-'}); "
                 f"skips {sum(res.skips.values())} ({', '.join(f'{k} {v}' for k, v in res.skips.items()) or '-'})")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python3 -m brain.acceptance.overtakes", description=__doc__.splitlines()[0])
    ap.add_argument("paths", nargs="+", type=Path, help="log file(s) or folder(s), e.g. data/pc/logs")
    ap.add_argument("--all", action="store_true", help="every log of a folder, not only the newest day's")
    ap.add_argument("--since", help="logs of a folder from this time stamp on, e.g. 20261126_1800")
    args = ap.parse_args(argv)
    missing = [str(p) for p in args.paths if not p.exists()]
    if missing:
        print(f"not found: {', '.join(missing)}", file=sys.stderr)
        return 2
    files = select(args.paths, args.all, args.since)  # the stamp compare accepts YYYYMMDD_HHMM
    results = [analyse(f) for f in files]
    for r in results:
        print(format_result(r))
    shadow = [r for r in results if r.has_shadow]
    if len(shadow) > 1:
        clean_n, tried_n = clean_counts([o for r in shadow for o in r.overtakes])
        print(f"TOTAL: {sum(len(r.overtakes) for r in shadow)} overtakes ({clean_n} clean, the AI would have tried {tried_n}), "
              f"{sum(len(r.missed) for r in shadow)} missed chances in {len(shadow)} files")
    return 0


if __name__ == "__main__":
    sys.exit(main())
