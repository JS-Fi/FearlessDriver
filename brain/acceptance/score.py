"""Raw run metrics of the own AI driver (learning plan L1): no weighted score yet.

Usage (repo root): ``python3 -m brain.acceptance.score data/pc/logs`` reads the
newest day's logs of a folder (``--all`` every log, ``--since`` from a time
stamp on, ``YYYYMMDD_HHMM``) or the log files given; ``--json`` prints one JSON
object per run per line instead of the text table.

One row per own-AI run (``drv`` "own", at least one ``driving`` sample): date,
map, car (the profile key), surface shares, km, driving time, average speed and
the raw signals below. A signal whose source field is absent in the run is
UNKNOWN (``None``, "?" in the text), never 0: log fields vary by mod version.
Malformed fields count as absent.

Driving time sums the vehicle's simulation ``dt`` between driving samples,
falling back to differences in simulation ``t``. The first sample contributes
zero and gaps are capped at MAX_DT_S. Distance is speed x interval. Time and
distance are unknown if a required interval or speed is missing. GE time is
used for wall-clock dates, event ordering and the pass crash association.

Rules:

- damage: the sum of the telemetry ``damage`` rises and the number of rises
  over DAMAGE_JUMP between two samples (the jump of ``overtakes.py``).
- passes: ``pass`` phase ``start`` = committed; its end is the next
  ``done`` (clean finish), ``abort`` or ``back`` (back behind the lead) of the
  same id. A crash during a pass: a damage jump, or a damage drop over
  DAMAGE_JUMP (a reset), from the start to CRASH_POST_S after the end. Known
  when the run observes traffic (plan ``veh_wait``) or logs any ``pass`` event;
  the clean count only from mod 0.4.7 on (older versions log no ``done``).
- stuck: speed < STUCK_V and the car moved < STUCK_MOVE_M over the last
  STUCK_WIN_S (not in the run's first STUCK_WIN_S: the start), EXCLUDING deliberate waits: plan ``veh_wait`` = 1 (a traffic
  wait), a lead within the following distance (plan ``veh_id`` with ``veh_gap``
  <= FOLLOW_MIN_M), the planned limiter ``lim`` in WAIT_LIMS (a lead's stop,
  a corner wait, a standing car's hold) and the route end (``dist_to_goal`` <
  ARRIVE_M). Without positions the speed alone decides.
- behind a slower lead: plan ``veh_id`` set, ``veh_gap`` <= the following
  distance max(FOLLOW_MIN_M, FOLLOW_S x own speed), ``veh_vl`` present, and the
  planned limiter ``lim`` == "vehicle": the planned speed at the car is bound
  by the car ahead, i.e. the lead is slower than the free target speed (the
  free target itself is not logged). Unknown without traffic observation or
  when leads are logged without ``veh_vl`` (older versions). ``behind_s`` is the
  raw time; ``behind_cost_s`` prices each continuous stretch behind one lead (an
  unfollowing sample or another lead id ends it): BEHIND_COST_PER_S x the part
  over BEHIND_FREE_S ("2 s free, then 0.5 s/s", customer 2026-12-05).
- oncoming lane: from the ``opp`` events (on / enter / leave; ``on`` marks the
  logging active, so a run without a crossing is 0 s): time = the sum of
  leave ``dur``, enters counted by ``why``, merge-back gap = numeric ``onc_t``
  on leaves without ``end = true`` or ``nodiv = true`` (min / p10 / median).
  ``near_n`` counts those gaps strictly below 1.0 s. An unmatched enter or a
  missing leave duration makes time and near misses unknown. Without any
  valid ``opp`` phase, all opposing-lane signals are unknown.
- grip: ``learn_obs`` ``what`` "loss" counted as EPISODES (records within
  EPISODE_GAP_S merge): ``grip_loss`` = the time-costing ones (running wide,
  understeer, a slide classified lost / cost; a controlled "ok" slide is no
  loss in learn.lua), ``abs_n`` = ABS braking at the limit (not a fault, the
  customer 4.12.: shown as a raw number only); ``slides`` = "slide" records;
  known when the run logs learning (``learn_obs`` / ``learn``) and the counted
  episodes can be timed; ``edge``
  events (road-edge sightings: kerb / step, not touches), known when the plan
  carries the edge probe (``edge_m_l``) or an ``edge`` event exists.
- grip time lost: freeze the median planned speed (``plan.v``, m/s) over the
  second before each time-costing episode, falling back to the median actual
  speed if there is no positive reference from the plan. Starting at the
  first driving sample at or after the episode onset, sum the fractional
  speed deficit max(0, 1 - speed / reference) times the following sample
  interval (capped at MAX_DT_S). Frames held by traffic or a wait (WAIT_LIMS, veh_wait) add nothing. Stop at 97% recovery at or after the last
  loss record, eight seconds after that record, the next episode, or the end
  of driving, whichever comes first. Event times without simulation ``t``
  are estimated from surrounding sample clock pairs, using the nearest
  sample at the ends. For slide losses, use the matching ``slide`` summary's
  simulation time minus its ``dur`` (or the loss record's own duration if
  present). The summary's duration ends at the last slide sign, so a
  classification delay can still make the estimated onset late. Without
  a duration or other onset information the loss timestamp is the earliest
  available bound. JSON gives the first loss record's simulation time and
  reason (``t0``, ``why``), the first-to-last record span (``dur``) and the
  estimated cost (``lost_s``). Without a positive reference, speed or a
  sample interval the cost is unknown, making the run total unknown.
- spins are always unknown: ``plan.beta_r`` is only computed for forward
  motion, so it cannot show a spin above 90 degrees. ``slide25`` counts
  episodes strictly above 25 degrees of absolute rear slip; over-threshold
  samples less than one simulation second apart belong to one episode.
  The count is unknown without a numeric angle or the timing needed to
  group the samples.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from bisect import bisect_left
from collections import Counter, defaultdict
from datetime import datetime, timedelta
from math import hypot
from pathlib import Path
from typing import Any

from .__main__ import select
from .log import Run, Sample, read_runs, stamp
from .log import _opt_num as _num

MAX_DT_S = 0.5          # a longer gap between two samples counts as this
DAMAGE_JUMP = 500.0     # a damage rise of this between two samples is a hit (as overtakes.py)
CRASH_POST_S = 2.0      # a hit this long after a pass's end still belongs to it
STUCK_V = 0.5           # m/s
STUCK_WIN_S = 2.0       # the car moved less than STUCK_MOVE_M over this ...
STUCK_MOVE_M = 1.0
ARRIVE_M = 20.0         # dist_to_goal below this is the route end (a deliberate stop)
WAIT_LIMS = frozenset({"vehicle", "corner_wait", "stand_hold"})
FOLLOW_MIN_M = 25.0     # the following distance: at least this ...
FOLLOW_S = 3.0          # ... or this time gap at the own speed
BEHIND_FREE_S = 2.0     # s: a continuous stretch behind a slower car is free this long ...
BEHIND_COST_PER_S = 0.5  # ... then costs this many seconds per second (customer 2026-12-05)

DONE_SINCE = (0, 4, 7)  # the first mod version that logs a pass's clean finish (phase "done")

_RUN_STAMP = re.compile(r"r(\d{8})_(\d{6})")


def _version(v: str | None) -> tuple[int, ...] | None:
    """``"0.4.8"`` -> ``(0, 4, 8)``; None when absent or not numeric."""
    try:
        return tuple(int(x) for x in v.split(".")) if isinstance(v, str) else None
    except ValueError:
        return None


def _dts(drv: list[Sample]) -> list[float | None]:
    """Capped simulation intervals between driving samples, with no interval before the first."""
    intervals: list[float | None] = [0.0]
    for a, b in zip(drv, drv[1:]):
        dt = b.sim_dt
        if (dt is None or dt < 0) and a.sim_t is not None and b.sim_t is not None:
            dt = max(b.sim_t - a.sim_t, 0.0)
        intervals.append(min(dt, MAX_DT_S) if dt is not None and dt >= 0 else None)
    return intervals


def _pct(vals: list[float], q: float) -> float:
    """The q-quantile (0..1) by linear interpolation of the sorted values."""
    v = sorted(vals)
    i = q * (len(v) - 1)
    lo = int(i)
    hi = min(lo + 1, len(v) - 1)
    return v[lo] + (v[hi] - v[lo]) * (i - lo)


def is_own(run: Run) -> bool:
    """A run of the own driver: it drives, and its events (if they name a driver) say "own"."""
    drvs = {e["drv"] for e in run.events if isinstance(e.get("drv"), str)}
    return bool(run.driving) and (not drvs or "own" in drvs)


def car_of(run: Run) -> str | None:
    """The car profile key (``model|config|hash``) from a ``profile`` event, else the header's jbeam."""
    for e in run.events_of("profile"):
        if isinstance(e.get("key"), str):
            return e["key"]
    return run.jbeam


def short_car(key: str | None) -> str:
    """``vivace|vehicles/vivace/ardente_S.pc|h`` -> ``vivace/ardente_S``."""
    if not key:
        return "?"
    parts = key.split("|")
    if len(parts) >= 2:
        cfg = parts[1].rsplit("/", 1)[-1].removesuffix(".pc")
        return f"{parts[0]}/{cfg}" if cfg else parts[0]
    return key


def start_time(run: Run, file_t0: float | None) -> str | None:
    """The run's wall-clock start ``YYYY-MM-DD HH:MM:SS``: the file's stamp plus the
    run's first driving sample's offset in the file (the run id's stamp without one)."""
    s = stamp(run.file)
    if s and file_t0 is not None:
        try:
            dt = datetime.strptime(s, "%Y%m%d_%H%M%S") + timedelta(seconds=max(run.t0 - file_t0, 0.0))
            return dt.strftime("%Y-%m-%d %H:%M:%S")
        except (ValueError, OverflowError):
            pass
    m = _RUN_STAMP.match(run.run_id)
    if m:
        try:
            return datetime.strptime(m.group(0), "r%Y%m%d_%H%M%S").strftime("%Y-%m-%d %H:%M:%S")
        except ValueError:
            pass
    return None


def _damage(run: Run) -> tuple[float | None, int | None, list[tuple[float, str]]]:
    """(total rise, jumps, hits as (t, "damage" | "reset")) over the run's samples."""
    ser = [(s.t, s.damage) for s in run.samples if s.damage is not None]
    if not ser:
        return None, None, []
    total, jumps, hits = 0.0, 0, []
    for (_, a), (t, b) in zip(ser, ser[1:]):
        d = b - a
        if d > 0:
            total += d
        if d > DAMAGE_JUMP:
            jumps += 1
            hits.append((t, "damage"))
        elif d < -DAMAGE_JUMP:
            hits.append((t, "reset"))
    return round(total, 1), jumps, hits


def _passes(run: Run, hits: list[tuple[float, str]], traffic: bool) -> dict[str, Any]:
    evs = sorted(run.events_of("pass"), key=lambda e: e["ge_t"])
    out: dict[str, Any] = {k: None for k in ("pass_started", "pass_clean", "pass_abort", "pass_back", "pass_crash")}
    if not evs and not traffic:
        return out
    started = clean = abort = back = crash = 0
    for i, e in enumerate(evs):
        if e.get("phase") != "start":
            continue
        started += 1
        end = next((x for x in evs[i + 1:] if x.get("id") == e.get("id")
                    and x.get("phase") in ("done", "abort", "back")), None)
        phase = end.get("phase") if end else None
        clean += phase == "done"
        abort += phase == "abort"
        back += phase == "back"
        t1 = (end["ge_t"] if end else run.t1) + CRASH_POST_S
        crash += any(e["ge_t"] <= t <= t1 for t, _ in hits)
    ver = _version(run.mod_version)
    logs_done = (ver is not None and ver >= DONE_SINCE) or any(e.get("phase") == "done" for e in evs)
    out.update(pass_started=started, pass_clean=clean if logs_done else None, pass_abort=abort, pass_back=back, pass_crash=crash)
    return out


def _stuck_excused(s: Sample) -> bool:
    p = s.plan
    if p.get("veh_wait") == 1 or p.get("lim") in WAIT_LIMS:
        return True
    gap = _num(p.get("veh_gap"))
    if p.get("veh_id") is not None and gap is not None and gap <= FOLLOW_MIN_M:
        return True
    return s.goal is not None and s.goal < ARRIVE_M


def _stuck_s(drv: list[Sample], dts: list[float | None]) -> float | None:
    timed = [(s, s.sim_t, dt) for s, dt in zip(drv, dts) if s.sim_t is not None]
    if not timed or not any(s.speed_known for s, _, _ in timed):
        return None
    total, j = 0.0, 0
    for s, t, dt in timed:
        if not s.speed_known or s.speed >= STUCK_V or t - timed[0][1] < STUCK_WIN_S or _stuck_excused(s):
            continue
        while timed[j][1] < t - STUCK_WIN_S:
            j += 1
        a = timed[j][0].pos
        if a is not None and s.pos is not None:
            if hypot(s.pos[0] - a[0], s.pos[1] - a[1]) >= STUCK_MOVE_M:
                continue
        if dt is None:
            return None
        total += dt
    return round(total, 1)


def behind_cost(stretches: list[float]) -> float:
    """The following-time cost of the stretches (s each): BEHIND_COST_PER_S x the part over BEHIND_FREE_S."""
    return BEHIND_COST_PER_S * sum(max(0.0, d - BEHIND_FREE_S) for d in stretches)


def _behind(drv: list[Sample], dts: list[float | None]) -> tuple[float | None, float | None]:
    """(raw time behind a slower car, its priced cost), both None when it cannot be told.

    A stretch is a run of consecutive following samples behind one lead car; a sample that is not
    following, or another lead id, ends it.
    """
    if not any("veh_wait" in s.plan for s in drv):
        return None, None  # no traffic observation
    with_lead = [s for s in drv if s.plan.get("veh_id") is not None]
    if with_lead and not any("veh_vl" in s.plan for s in with_lead):
        return None, None  # leads logged without their speed (older versions)
    stretches: list[float] = []
    cur = 0.0
    lead: Any = None
    for s, dt in zip(drv, dts):
        p = s.plan
        gap = _num(p.get("veh_gap"))
        following = False
        if p.get("veh_id") is not None and gap is not None and _num(p.get("veh_vl")) is not None \
                and p.get("lim") == "vehicle":
            if not s.speed_known:
                return None, None
            following = gap <= max(FOLLOW_MIN_M, FOLLOW_S * s.speed)
        if following and cur > 0.0 and p.get("veh_id") != lead:
            stretches.append(cur)
            cur = 0.0
        if not following:
            if cur > 0.0:
                stretches.append(cur)
            cur = 0.0
            continue
        if dt is None:
            return None, None
        cur += dt
        lead = p.get("veh_id")
    if cur > 0.0:
        stretches.append(cur)
    return round(sum(stretches), 1), round(behind_cost(stretches), 2)


def _opp(run: Run) -> dict[str, Any]:
    evs = [e for e in run.events_of("opp") if e.get("phase") in ("on", "enter", "leave")]
    if not evs:
        return dict.fromkeys(("opp_s", "opp_enters", "onc_n", "near_n", "onc_t_min", "onc_t_p10", "onc_t_med"))
    enters: Counter[str] = Counter()
    pending = 0
    for e in sorted(evs, key=lambda e: e["ge_t"]):
        if e["phase"] == "enter":
            why = e.get("why")
            enters[why if isinstance(why, str) else "?"] += 1
            pending += 1
        elif e["phase"] == "leave":
            pending = max(0, pending - 1)
    leaves = [e for e in evs if e.get("phase") == "leave"]
    durations = [_num(e.get("dur")) for e in leaves]
    known = not pending and all(d is not None and d >= 0 for d in durations)
    onc = [t for e in leaves if e.get("end") is not True and e.get("nodiv") is not True
           and (t := _num(e.get("onc_t"))) is not None]
    return {"opp_s": round(sum(durations), 2) if known else None,
            "opp_enters": dict(enters), "onc_n": len(onc), "near_n": sum(t < 1.0 for t in onc) if known else None,
            "onc_t_min": round(min(onc), 2) if onc else None,
            "onc_t_p10": round(_pct(onc, 0.1), 2) if onc else None,
            "onc_t_med": round(_pct(onc, 0.5), 2) if onc else None}


# s: loss records closer than this to the previous one belong to the same episode (a loss
# that goes on is re-told every frame or every learn.lua LOSS_REPEAT_S = 0.5 s)
EPISODE_GAP_S = 1.0


def _learning_times(run: Run, obs: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Put vehicle events on the sample clock, aligning untimed events by GE time."""
    anchors = sorted((s.t, s.sim_t) for s in run.samples if s.sim_t is not None)
    ge_times = [ge for ge, _ in anchors]
    timed = []
    for e in sorted(obs, key=lambda e: e["ge_t"]):
        t = _num(e.get("t"))
        if t is None and anchors:
            ge = e["ge_t"]
            i = bisect_left(ge_times, ge)
            if i == 0 or i == len(anchors):
                t = anchors[0 if i == 0 else -1][1]
            else:
                a_ge, a_t = anchors[i - 1]
                b_ge, b_t = anchors[i]
                fraction = (ge - a_ge) / (b_ge - a_ge)
                t = _num((1 - fraction) * a_t + fraction * b_t)
        timed.append(dict(e, t=t))
    return timed


def _slide_starts(obs: list[dict[str, Any]]) -> None:
    """Attach the duration from the corresponding slide summary to its loss."""
    pending: dict[str, dict[str, Any]] = {}
    for e in obs:
        if e["t"] is None:
            continue
        if e.get("what") == "loss" and e.get("why") in ("slide_cost", "slide_lost"):
            why = e["why"]
            dur = _num(e.get("dur"))
            if dur is not None and dur >= 0:
                e["onset"] = e["t"] - dur
            pending[why] = e
        elif e.get("what") == "slide" and e.get("held") is not True and e.get("ctl") in ("cost", "lost"):
            loss = pending.pop(f"slide_{e['ctl']}", None)
            dur = _num(e.get("dur"))
            if loss is not None and "onset" not in loss and dur is not None and dur >= 0:
                loss["onset"] = min(loss["t"], e["t"] - dur)


def _episodes(evs: list[dict[str, Any]]) -> list[list[dict[str, Any]]]:
    """Group timed records, starting a new episode after a gap over EPISODE_GAP_S."""
    timed = sorted((e for e in evs if e["t"] is not None), key=lambda e: e["t"])
    episodes: list[list[dict[str, Any]]] = []
    for e in timed:
        if not episodes or e["t"] - episodes[-1][-1]["t"] > EPISODE_GAP_S:
            episodes.append([])
        episodes[-1].append(e)
    return episodes


def _grip_time(drv: list[Sample], episodes: list[list[dict[str, Any]]]) -> list[dict[str, Any]]:
    drv = [s for s in drv if s.sim_t is not None]
    times = [s.sim_t for s in drv]
    dts = _dts(drv)
    onsets = [min(e.get("onset", e["t"]) for e in episode) for episode in episodes]
    estimates = []
    for i, episode in enumerate(episodes):
        t0, last = episode[0]["t"], episode[-1]["t"]
        onset = onsets[i]
        start = bisect_left(times, onset)
        before = drv[bisect_left(times, onset - 1.0, hi=start):start]
        planned = [v for s in before if (v := _num(s.plan.get("v"))) is not None]
        ref = _pct(planned, 0.5) if planned else 0.0
        if ref <= 0:
            speeds = [s.speed for s in before if s.speed_known]
            ref = _pct(speeds, 0.5) if speeds else 0.0

        lost = None
        if ref > 0 and start < len(drv) - 1:
            stop = last + 8.0
            if i + 1 < len(episodes):
                stop = min(stop, onsets[i + 1])
            if times[start] < stop:
                lost = 0.0
                for j in range(start, bisect_left(times, stop, lo=start, hi=len(drv) - 1)):
                    s = drv[j]
                    if times[j] >= last and s.speed_known and s.speed >= 0.97 * ref:
                        break
                    if s.plan.get("lim") in WAIT_LIMS or s.plan.get("veh_wait") == 1:
                        continue  # held by traffic or a wait: not the grip loss's cost
                    dt = dts[j + 1]
                    if not s.speed_known or dt is None:
                        lost = None
                        break
                    lost += max(0.0, 1.0 - s.speed / ref) * min(dt, stop - times[j])
        why = episode[0].get("why")
        estimates.append({"t0": t0, "why": why if isinstance(why, str) else "?", "dur": round(last - t0, 3),
                          "lost_s": round(lost, 3) if lost is not None else None})
    return estimates


def _slide25(drv: list[Sample]) -> int | None:
    angles = [(s.sim_t, abs(beta)) for s in drv if (beta := _num(s.plan.get("beta_r"))) is not None]
    if not angles:
        return None
    above = [t for t, angle in angles if angle > 25]
    if None in above and len(above) > 1:
        return None
    return int(bool(above)) + sum(b - a >= EPISODE_GAP_S for a, b in zip(above, above[1:]))


def _grip(run: Run, drv: list[Sample]) -> dict[str, Any]:
    obs = run.events_of("learn_obs")
    learns = bool(obs) or bool(run.events_of("learn"))
    edges = run.events_of("edge")
    edge_known = bool(edges) or any("edge_m_l" in s.plan for s in drv)
    timed = _learning_times(run, obs) if any(e.get("what") == "loss" for e in obs) else []
    _slide_starts(timed)
    losses = [e for e in timed if e.get("what") == "loss" and e.get("why") != "abs"]
    abs_losses = [e for e in timed if e.get("what") == "loss" and e.get("why") == "abs"]
    losses_known = learns and all(e["t"] is not None for e in losses)
    abs_known = learns and all(e["t"] is not None for e in abs_losses)
    episodes = _episodes(losses)
    estimates = _grip_time(drv, episodes) if episodes and losses_known else []
    costs = [e["lost_s"] for e in estimates]
    lost = round(sum(costs), 3) if losses_known and None not in costs else None
    return {"grip_loss": len(episodes) if losses_known else None, "grip_time_lost": lost,
            "grip_episodes": estimates if losses_known else None, "spins": None, "slide25": _slide25(drv),
            "abs_n": len(_episodes(abs_losses)) if abs_known else None,
            "slides": sum(1 for e in obs if e.get("what") == "slide") if learns else None,
            "edges": len(edges) if edge_known else None}


def score_run(run: Run, file_t0: float | None = None) -> dict[str, Any]:
    """The raw metrics of one own-AI run as a flat dict (None = unknown)."""
    drv = run.driving
    dts = _dts(drv)
    dur = sum(dts) if None not in dts else None
    km = (sum(s.speed * (dt or 0.0) / 1000.0 for s, dt in zip(drv, dts))
          if dur is not None and all(s.speed_known or not dt for s, dt in zip(drv, dts)) else None)
    surf: dict[str, float] = defaultdict(float)
    for s, dt in zip(drv, dts):
        if dt is not None and isinstance(s.plan.get("surf"), str):
            surf[s.plan["surf"]] += dt
    st = sum(surf.values())
    dmg, jumps, hits = _damage(run)
    traffic = any("veh_wait" in s.plan for s in drv)
    row: dict[str, Any] = {
        "run_id": run.run_id, "file": run.file, "start": start_time(run, file_t0), "map": run.level,
        "car": car_of(run), "version": run.mod_version,
        "surf": {k: round(v / st, 3) for k, v in sorted(surf.items(), key=lambda kv: -kv[1])} if st > 0 else None,
        "km": round(km, 3) if km is not None else None,
        "dur_s": round(dur, 1) if dur is not None else None,
        "avg_kmh": round(km / dur * 3600, 1) if km is not None and dur else None,
        "damage": dmg, "damage_jumps": jumps,
    }
    row.update(_passes(run, hits, traffic))
    row["stuck_s"] = _stuck_s(drv, dts)
    row["behind_s"], row["behind_cost_s"] = _behind(drv, dts)
    row.update(_opp(run))
    row.update(_grip(run, drv))
    return row


def score_files(files: list[Path]) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    for f in files:
        runs = read_runs(f)
        firsts = [r.samples[0].t for r in runs if r.samples]
        t0 = min(firsts) if firsts else None
        rows += [score_run(r, t0) for r in runs if is_own(r)]
    rows.sort(key=lambda r: (r["start"] or "", r["run_id"]))
    return rows


def _q(x: Any, nd: int = 1) -> str:
    if x is None:
        return "?"
    if isinstance(x, float):
        return f"{x:.{nd}f}"
    return str(x)


def _surf(s: dict[str, float] | None) -> str:
    if not s:
        return "?"
    return ",".join(f"{k.lower()[:4]}{round(v * 100)}" for k, v in s.items() if v >= 0.01) or "?"


def format_row(r: dict[str, Any]) -> str:
    enters = r["opp_enters"]
    ent = "?" if enters is None else (",".join(f"{k}{v}" for k, v in sorted(enters.items())) or "0")
    return (f"{r['start'] or '?'} {r['map'] or '?'} {short_car(r['car'])} [{_surf(r['surf'])}] "
            f"{_q(r['km'], 2)}km {_q(r['dur_s'], 0)}s {_q(r['avg_kmh'])}km/h | "
            f"dmg {_q(r['damage'], 0)}/{_q(r['damage_jumps'])}j | "
            f"pass {_q(r['pass_started'])}: ok {_q(r['pass_clean'])} ab {_q(r['pass_abort'])} "
            f"back {_q(r['pass_back'])} crash {_q(r['pass_crash'])} | "
            f"stuck {_q(r['stuck_s'])}s behind {_q(r['behind_s'])}s cost {_q(r['behind_cost_s'])}s | "
            f"opp {_q(r['opp_s'])}s ({ent}) onc_t min/p10/med {_q(r['onc_t_min'], 2)}/{_q(r['onc_t_p10'], 2)}/"
            f"{_q(r['onc_t_med'], 2)} near_n {_q(r['near_n'])} | grip {_q(r['grip_loss'])} lost {_q(r['grip_time_lost'])}s "
            f"abs {_q(r['abs_n'])} slide {_q(r['slides'])} edge {_q(r['edges'])} "
            f"spins {_q(r['spins'])} slide25 {_q(r['slide25'])}")


def _sum(rows: list[dict[str, Any]], key: str) -> tuple[float, int]:
    """(sum over the rows where the metric is known, how many rows knew it)."""
    known = [r[key] for r in rows if r[key] is not None]
    return float(sum(known)), len(known)


def summarize(rows: list[dict[str, Any]]) -> list[str]:
    """One line per car: sums, rates per 100 km (over the runs that knew the metric), clean pass share."""
    by: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for r in rows:
        by[short_car(r["car"])].append(r)
    lines = []
    for car, rs in sorted(by.items()):
        km, nk = _sum(rs, "km")
        dur, nd = _sum(rs, "dur_s")

        def per100(key: str) -> str:
            tot, n = _sum(rs, key)
            if not n:
                return "?"
            paired = [r for r in rs if r[key] is not None and r["km"] is not None]
            k, _ = _sum(paired, "km")
            count, _ = _sum(paired, key)
            return f"{tot:.0f} ({count / k * 100:.1f}/100km)" if k > 0 else f"{tot:.0f}"

        # the clean share over the runs that log a clean finish (0.4.7 on)
        st = float(sum(r["pass_started"] for r in rs if r["pass_clean"] is not None))
        cl, _ = _sum(rs, "pass_clean")
        stuck, ns = _sum(rs, "stuck_s")
        behind, nb = _sum(rs, "behind_s")
        behind_cost_sum, nbc = _sum(rs, "behind_cost_s")
        opp, no = _sum(rs, "opp_s")
        grip_lost, ng = _sum(rs, "grip_time_lost")
        stuck_text = _q(stuck if ns else None, 0)
        behind_text = _q(behind if nb else None, 0)
        behind_cost_text = _q(behind_cost_sum if nbc else None, 1)
        opp_text = _q(opp if no else None, 0)
        share = f"{cl / st * 100:.0f}%" if st > 0 else ("?" if any(r["pass_started"] for r in rs) else "-")
        lines.append(f"{car}: {len(rs)} runs {_q(km if nk else None)}km {_q(dur / 60 if nd else None, 0)}min | "
                     f"dmg jumps {per100('damage_jumps')} | passes {per100('pass_started')} clean {share}, "
                     f"abort {per100('pass_abort')}, back {per100('pass_back')}, crash {per100('pass_crash')} | "
                     f"stuck {stuck_text}s behind {behind_text}s cost {behind_cost_text}s opp {opp_text}s | "
                     f"grip {per100('grip_loss')} lost {_q(grip_lost if ng else None)}s "
                     f"abs {per100('abs_n')} slides {per100('slides')} "
                     f"spins {per100('spins')} slide25 {per100('slide25')}")
    return lines


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python3 -m brain.acceptance.score", description=__doc__.splitlines()[0])
    ap.add_argument("paths", nargs="+", type=Path, help="log file(s) or folder(s), e.g. data/pc/logs")
    ap.add_argument("--all", action="store_true", help="every log of a folder, not only the newest day's")
    ap.add_argument("--since", help="logs of a folder from this time stamp on, e.g. 20261126_1800")
    ap.add_argument("--json", action="store_true", help="one JSON object per run per line")
    args = ap.parse_args(argv)
    missing = [str(p) for p in args.paths if not p.exists()]
    if missing:
        print(f"not found: {', '.join(missing)}", file=sys.stderr)
        return 2
    rows = score_files(select(args.paths, args.all, args.since))
    if args.json:
        for r in rows:
            print(json.dumps(r, sort_keys=True))
        return 0
    for r in rows:
        print(format_row(r))
    print(f"== per car ({len(rows)} runs)")
    for line in summarize(rows):
        print(line)
    return 0


if __name__ == "__main__":
    sys.exit(main())
