"""Measurements behind the 0.4.2 acceptance test (README, "Hyväksymistesti pelissä").

Each check reads one run (or a pair of runs) and returns plain numbers; the
report module turns them into text. ``ok`` is True / False against the
check's limit, or None when the run holds nothing to judge.
"""

from __future__ import annotations

import math
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from typing import Any

from .log import Run, Sample

# 1. a centre episode shorter than this is a line hop (9a)
HOP_MAX_S = 2.0
# 1. the driving line's offset at the car stepping more than this in one frame
DEV_STEP_M = 0.5
DEV_STEP_DT_S = 0.2
# 2. a pedal counts as pressed above this (the 9d brief's switch definition)
PEDAL_ON = 0.02
SWITCH_WINDOW_S = 5.0
SWITCH_LIMIT = 1  # 9d DoD: at most one throttle<->brake switch per 5 s
FOLLOW_MIN_SPEED = 5.0  # m/s; following at a standstill is a queue, not 9d
FOLLOW_MAX_GAP = 80.0  # m; a lead farther ahead does not set the pedals yet
SAMPLE_GAP_S = 0.5  # a longer gap between samples breaks a following stretch
# 3. a learned value lower by more than this is a drop
GRIP_EPS = 0.005
# 4. a traffic wait longer than this is the 50 s wait of 0.4.1 coming back
WAIT_LIMIT_S = 15.0
DAMAGE_LIMIT = 10.0  # damage units; scrapes stay below, a contact does not
# 5. route matching between runs
TRACK_STEP_M = 5.0
MATCH_DIST_M = 8.0
MATCH_HEADING_DOT = 0.8
MATCH_MAX_SKIP = 3  # resampled points a shared stretch may miss in a row
SHARED_MIN_M = 300.0
TELEPORT_M = 30.0  # a position step longer than this is a reset, not driving


# 1. Line hops ----------------------------------------------------------------


@dataclass
class LineResult:
    hops: list[tuple[float, float, str]]  # (start t, centre duration s, why)
    centre_episodes: int
    dev_steps: list[tuple[float, float]]  # (t, step m)
    path_jumps: list[tuple[float, float]] | None  # None: not in the log
    ok: bool


def line_hops(run: Run, max_s: float = HOP_MAX_S) -> LineResult:
    """Centre episodes of the ``line`` events that return within ``max_s``."""
    lines = sorted(run.events_of("line"), key=lambda e: e["ge_t"])
    hops: list[tuple[float, float, str]] = []
    episodes = 0
    for i, e in enumerate(lines):
        if e.get("value") != "centre":
            continue
        episodes += 1
        nxt = lines[i + 1] if i + 1 < len(lines) else None
        if nxt is not None and nxt.get("value") != "centre":
            dur = nxt["ge_t"] - e["ge_t"]
            if dur < max_s:
                hops.append((e["ge_t"], dur, str(e.get("why"))))
    jumps: list[tuple[float, float]] | None = None
    for e in run.events_of("path"):
        size = next((e[k] for k in ("jump", "jump_lat", "jumpLat") if isinstance(e.get(k), (int, float))), None)
        if size is not None:
            jumps = jumps or []
            if size > 0:
                jumps.append((e["ge_t"], float(size)))
    return LineResult(hops, episodes, dev_steps(run.driving), jumps, ok=not hops)


def dev_steps(samples: list[Sample], step: float = DEV_STEP_M) -> list[tuple[float, float]]:
    """Frames where ``plan.dev`` (the line's offset at the car) steps by more than ``step``."""
    out: list[tuple[float, float]] = []
    prev: Sample | None = None
    for s in samples:
        dev = s.plan.get("dev")
        if not isinstance(dev, (int, float)):
            prev = None
            continue
        if prev is not None and s.t - prev.t < DEV_STEP_DT_S:
            d = abs(dev - prev.plan["dev"])
            if d > step:
                out.append((s.t, d))
        prev = s
    return out


# 2. Pedal switches while following -------------------------------------------


@dataclass
class PedalResult:
    follow_s: float
    follow_switches: int
    windows: int  # full 5 s windows while following
    windows_over: int
    worst: tuple[int, float] | None  # (switches, window start t)
    drive_s: float
    drive_switches: int
    ok: bool | None


def switch_times(samples: list[Sample], on: float = PEDAL_ON) -> list[float]:
    """Times the active pedal changes between throttle and brake (a lift keeps the last one)."""
    out: list[float] = []
    active: str | None = None
    for s in samples:
        now = "B" if s.brake > on else "T" if s.throttle > on else None
        if now is None:
            continue
        if active is not None and now != active:
            out.append(s.t)
        active = now
    return out


def _following(s: Sample) -> bool:
    gap = s.plan.get("veh_gap")
    return (s.plan.get("veh_id") is not None and isinstance(gap, (int, float)) and gap <= FOLLOW_MAX_GAP
            and s.speed > FOLLOW_MIN_SPEED)


def stretches(samples: list[Sample], keep: Any) -> list[list[Sample]]:
    """Runs of consecutive samples for which ``keep`` holds, broken by sample gaps."""
    out: list[list[Sample]] = []
    cur: list[Sample] = []
    for s in samples:
        if keep(s) and (not cur or s.t - cur[-1].t <= SAMPLE_GAP_S):
            cur.append(s)
            continue
        if cur:
            out.append(cur)
        cur = [s] if keep(s) else []
    if cur:
        out.append(cur)
    return out


def pedal_switches(run: Run, window: float = SWITCH_WINDOW_S, limit: int = SWITCH_LIMIT) -> PedalResult:
    """Throttle<->brake switches per ``window`` s while following a car ahead."""
    drv = run.driving
    follow_s, follow_n, windows, over = 0.0, 0, 0, 0
    worst: tuple[int, float] | None = None
    for seg in stretches(drv, _following):
        dur = seg[-1].t - seg[0].t
        times = switch_times(seg)
        follow_s += dur
        follow_n += len(times)
        k = 0
        while seg[0].t + (k + 1) * window <= seg[-1].t + 1e-9:
            a = seg[0].t + k * window
            n = sum(1 for t in times if a <= t < a + window)
            windows += 1
            over += n > limit
            if worst is None or n > worst[0]:
                worst = (n, a)
            k += 1
    drive_s = sum(seg[-1].t - seg[0].t for seg in stretches(drv, lambda s: True))
    ok = None if windows == 0 else over == 0
    return PedalResult(follow_s, follow_n, windows, over, worst, drive_s, len(switch_times(drv)), ok)


# 3. Slides and learned grip ---------------------------------------------------


@dataclass
class GripResult:
    slides: Counter[str]  # learn_obs "slide" ctl -> count
    lost_times: list[float]
    losses: Counter[str]  # learn why -> count of lowered values
    lateral: dict[tuple[str, Any], tuple[float, float, int]]  # (surf, bin) -> (start, end, changes)
    kl: dict[str, tuple[float, float]]  # surface -> plan.kl at its first and last sample
    ok: bool | None


def grip(run: Run) -> GripResult:
    slides: Counter[str] = Counter()
    lost: list[float] = []
    for e in run.events_of("learn_obs"):
        if e.get("what") == "slide":
            ctl = str(e.get("ctl"))
            slides[ctl] += 1
            if ctl == "lost":
                lost.append(e["ge_t"])
    losses: Counter[str] = Counter()
    lateral: dict[tuple[str, Any], tuple[float, float, int]] = {}
    for e in sorted(run.events_of("learn"), key=lambda e: e["ge_t"]):
        old, new = e.get("old"), e.get("new")
        if not (isinstance(old, (int, float)) and isinstance(new, (int, float))):
            continue
        if new < old - 1e-9:
            losses[f"{e.get('why')}/{e.get('dir')}"] += 1
        if e.get("dir") == "lat":
            key = (str(e.get("surf")), e.get("bin"))
            start, _, n = lateral.get(key, (float(old), 0.0, 0))
            lateral[key] = (start, float(new), n + 1)
    kl: dict[str, tuple[float, float]] = {}
    for s in run.driving:
        surf, k = s.plan.get("surf"), s.plan.get("kl")
        if isinstance(surf, str) and isinstance(k, (int, float)):
            kl[surf] = (kl[surf][0] if surf in kl else float(k), float(k))
    # start 0: the bin had no learned value yet (the default applied), so no drop from it
    dropped = any(start > 0 and end < start - GRIP_EPS for start, end, _ in lateral.values())
    ok = None if not lateral and not slides else not dropped and not lost
    return GripResult(slides, lost, losses, lateral, kl, ok)


# 4. Meetings, waits and the guard --------------------------------------------


@dataclass
class MeetResult:
    meets: dict[Any, list[tuple[float, str, Any]]]  # id -> [(t, phase, reason)]
    lane_slow: list[dict[str, Any]]
    waits: list[tuple[float, float, Any, Any, bool]]  # (t, s, id, reason, open at run end)
    guard: list[dict[str, Any]]  # veh_guard brake / hold
    damage: float  # damage gained while driving
    ok: bool | None


def meetings(run: Run, wait_limit: float = WAIT_LIMIT_S) -> MeetResult:
    meets: dict[Any, list[tuple[float, str, Any]]] = defaultdict(list)
    for e in run.events_of("meet"):
        meets[e.get("id")].append((e["ge_t"], str(e.get("phase")), e.get("reason")))
    waits: list[tuple[float, float, Any, Any, bool]] = []
    guard: list[dict[str, Any]] = []
    started: dict[str, Any] | None = None
    for e in sorted(run.events_of("veh_guard"), key=lambda e: e["ge_t"]):
        action = e.get("action")
        if action == "wait":
            started = e
        elif action == "go":
            t0 = started["ge_t"] if started else e["ge_t"] - float(e.get("waited") or 0)
            waited = float(e.get("waited") or (e["ge_t"] - t0))
            waits.append((t0, waited, e.get("id"), started.get("reason") if started else None, False))
            started = None
        elif action in ("brake", "hold"):
            guard.append(e)
    if started is not None:
        waits.append((started["ge_t"], run.t1 - started["ge_t"], started.get("id"), started.get("reason"), True))
    dmg = [s.damage for s in run.driving if s.damage is not None]
    damage = max(dmg) - dmg[0] if dmg else 0.0
    lane_slow = sorted(run.events_of("lane_slow"), key=lambda e: e["ge_t"])
    long_wait = any(w[1] > wait_limit for w in waits)
    seen = meets or lane_slow or waits or guard or run.events_of("traffic")
    ok = None if not seen else not long_wait and damage <= DAMAGE_LIMIT
    return MeetResult(dict(meets), lane_slow, waits, guard, damage, ok)


# 5. Shared stretch timing -----------------------------------------------------


@dataclass
class TrackPoint:
    s: float
    t: float
    x: float
    y: float
    hx: float = 0.0
    hy: float = 0.0


@dataclass
class Shared:
    length: float
    a: tuple[float, float]  # (start t, end t) in run a
    b: tuple[float, float]

    @property
    def time_a(self) -> float:
        return self.a[1] - self.a[0]

    @property
    def time_b(self) -> float:
        return self.b[1] - self.b[0]


def track(samples: list[Sample], step: float = TRACK_STEP_M) -> list[TrackPoint]:
    """The driven path resampled every ``step`` m (a reset-sized jump is not distance)."""
    pts: list[TrackPoint] = []
    s_acc, last, next_s = 0.0, None, 0.0
    for smp in samples:
        if smp.pos is None:
            continue
        if last is not None:
            d = math.hypot(smp.pos[0] - last[0], smp.pos[1] - last[1])
            if d <= TELEPORT_M:
                s_acc += d
        last = smp.pos
        if s_acc >= next_s:
            pts.append(TrackPoint(s_acc, smp.t, smp.pos[0], smp.pos[1]))
            next_s = s_acc + step
    for i, p in enumerate(pts):
        q = pts[i + 1] if i + 1 < len(pts) else None
        o = pts[i - 1] if i > 0 else None
        a, b = (p, q) if q else (o, p) if o else (None, None)
        if a and b:
            n = math.hypot(b.x - a.x, b.y - a.y)
            if n > 1e-6:
                p.hx, p.hy = (b.x - a.x) / n, (b.y - a.y) / n
    return pts


def _match(a: list[TrackPoint], b: list[TrackPoint]) -> list[int | None]:
    cell = MATCH_DIST_M
    grid: dict[tuple[int, int], list[int]] = defaultdict(list)
    for j, p in enumerate(b):
        grid[(int(p.x // cell), int(p.y // cell))].append(j)
    out: list[int | None] = []
    for p in a:
        cx, cy = int(p.x // cell), int(p.y // cell)
        best, best_d = None, MATCH_DIST_M
        for gx in (cx - 1, cx, cx + 1):
            for gy in (cy - 1, cy, cy + 1):
                for j in grid.get((gx, gy), ()):
                    q = b[j]
                    d = math.hypot(q.x - p.x, q.y - p.y)
                    if d < best_d and p.hx * q.hx + p.hy * q.hy >= MATCH_HEADING_DOT:
                        best, best_d = j, d
        out.append(best)
    return out


def shared_stretch(a: Run, b: Run, min_len: float = SHARED_MIN_M) -> Shared | None:
    """The longest stretch both runs drove in the same direction, with each run's time over it."""
    ta, tb = track(a.driving), track(b.driving)
    if len(ta) < 2 or len(tb) < 2:
        return None
    m = _match(ta, tb)
    best: tuple[int, int] | None = None
    start = last = None
    for i, j in enumerate(m):
        if j is None:
            if last is not None and i - last > MATCH_MAX_SKIP:
                start = last = None
            continue
        if last is not None and (m[last] is None or j < m[last] or i - last > MATCH_MAX_SKIP):
            start = None
        if start is None:
            start = i
        last = i
        if best is None or ta[i].s - ta[start].s > ta[best[1]].s - ta[best[0]].s:
            best = (start, i)
    if best is None:
        return None
    i0, i1 = best
    j0, j1 = m[i0], m[i1]
    length = ta[i1].s - ta[i0].s
    if j0 is None or j1 is None or length < min_len:
        return None
    return Shared(length, (ta[i0].t, ta[i1].t), (tb[j0].t, tb[j1].t))


def distance(run: Run) -> float:
    pts = track(run.driving, step=1.0)
    return pts[-1].s if pts else 0.0


END_EVENTS = {"parked": "reason", "override": "itype", "released": "reason", "stopped": "reason",
              "ai_refused": "reason", "vehicle_switch": None}


def end_reason(run: Run) -> str:
    """How the run ended: the first end event from the end of its driving on
    (a vehicle switch only when nothing else ended it)."""
    late = sorted((e for e in run.events if e.get("event") in END_EVENTS and e["ge_t"] >= run.t1 - 0.5),
                  key=lambda e: (e["event"] == "vehicle_switch", e["ge_t"]))
    if not late:
        return "loki päättyi"
    e = late[0]
    key = END_EVENTS[e["event"]]
    return f"{e['event']} ({e.get(key)})" if key and e.get(key) is not None else str(e["event"])
