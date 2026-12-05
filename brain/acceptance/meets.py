"""Meeting report (L2b): the AI's narrow oncoming meetings and the player's own.

Usage (repo root): ``python3 -m brain.acceptance.meets data/pc/logs`` reads the
newest day's logs of a folder (``--all`` every log, ``--since`` from a time
stamp on, ``YYYYMMDD_HHMM``) or the log files given; ``--json`` prints the same
as one JSON object.

Two sources:

- ``ai``: the vehicle event ``meet_sample`` (0.4.10 on), one line per narrow
  oncoming meeting with its features, decision and outcome. Scored with the L1
  prices: stuck 1 s/s (``wait_s`` + ``standoff_s``), a contact 30 s. From the
  self-tune phase (a) on a sample also carries ``bind``/``bsrc`` (the limit that
  set the speed at ``v_min``), ``holds``, the bodies' quad gap as ``gap_min``
  (the old centre gap as ``gap_c``), ``own_off``/``onc_off`` (each body's
  distance from the divider on its own side: ``own_off`` is the AI's own share
  of the gap), ``dmg``/``contact_dmg`` (a contact from the damage rise, which
  then decides ``contact``) and the knobs in force (``k_*``). Older samples
  show these as "?". A needless stop (``needless``) is a stop/slow decision with v_min < NEEDLESS_V, no
  contact and either gap_min >= NEEDLESS_GAP_M ("gap") or ``holds`` with a ``meet`` event (phase "drop",
  reason "fits": lanemode found the oncoming car fitting) for the same oncoming ``id`` inside the
  sample's window ("fits"); both gives "gap+fits".
- ``hand``: the customer's own meetings from the shadow log (run_id false). A
  ``w_tr_car`` record (about once a second) lists the tracked cars in road
  coordinates relative to the own car (``s`` along, ``d`` across, ``hw`` the
  road's half width there, ``wid`` the car's width). An oncoming car (``dir``
  "oncoming") whose ``s`` turns from ahead to behind between two records met the
  player; ``s`` = 0 is interpolated for the passing time and the lateral gap.
  The player frames (state ``manual``: ``t``, ``speed``, ``damage``) give the
  approach and minimum speed, whether the player stopped, the stopped time and
  a contact (a damage jump). The own car's width is not logged in shadow mode,
  so the gap is the centre gap (``gap_kind`` "centre") unless a record carries
  ``own.wid`` too ("edges"). The road width is ``2 * own.hw`` (the given width,
  not a probed one).
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict, dataclass
from datetime import datetime, timedelta
from pathlib import Path
from typing import Any

from .__main__ import select
from .log import _opt_num, read_runs, stamp
from .score import _pct, car_of

STUCK_PRICE = 1.0      # s per stuck second (L1)
CRASH_PRICE = 30.0     # s per contact (L1)
STOP_V = 0.5           # m/s: slower than this is standing
PASS_GAP_S = 2.5       # two w_tr_car records of one car further apart than this do not bracket a pass
PASS_REACH_M = 80.0    # |s| of both bracketing records within this (a far jump is a reset or another leg)
BESIDE_MAX_M = 8.0     # a centre gap wider than this at s = 0 is not a meeting beside the player
APPROACH_S = 4.0       # the approach speed is the player's speed this long before the pass
WAIT_BEFORE_S = 15.0   # standing time counts from this long before the pass ...
AFTER_S = 1.0          # ... to this after it (also the v_min window's end)
CONTACT_S = 2.0        # a damage jump within this of the pass is a contact
DAMAGE_JUMP = 500.0    # a telemetry damage rise of this between two frames is a hit
DECISIONS_STOPPED = ("stop", "standoff_pass", "reverse")
NEEDLESS_DECISIONS = ("stop", "slow")
NEEDLESS_V = 5.0       # m/s: a v_min below this in a stop/slow meeting is a (near) stop
NEEDLESS_GAP_M = 0.8   # a body gap at least this wide made the stop needless ...
FITS_PAD_S = 1.0       # ... or a ``meet`` drop-"fits" record of the same car this close to the sample's window
AI_NUMBERS = ("hw", "probed_w", "strip", "own_w", "onc_w", "v0", "onc_v0", "d0", "rcl", "gap_min", "v_min",
              "wait_s", "standoff_s", "stop_room", "stop_need", "dur", "gap_c", "own_off", "onc_off", "dmg",
              "bcap", "k_fgap", "k_fastv", "k_nmeet", "k_stoff")


@dataclass
class Meeting:
    source: str                    # "ai" or "hand"
    file: str
    time: str | None               # wall clock (approximate: file stamp + GE time)
    car: str | None = None
    road_w: float | None = None    # 2 * the given half width
    probed_w: float | None = None
    own_w: float | None = None
    onc_w: float | None = None
    v0: float | None = None        # own speed at approach
    onc_v: float | None = None
    v_min: float | None = None
    gap: float | None = None       # lateral gap at passing (m)
    gap_kind: str | None = None    # "edges" (body to body) or "centre" (centre to centre)
    decision: str | None = None
    stopped: bool | None = None
    contact: bool | None = None
    wait_s: float | None = None
    standoff_s: float | None = None
    outcome: str | None = None
    cost: float | None = None
    # (self-tune (a)) AI samples only; None in older logs and for hand meetings
    bind: str | None = None        # the limit that set the speed at v_min (meet_cap, lead, bend, ...)
    bsrc: str | None = None        # its source (meet_cap: gap | gap_lo | narrow | verge | squeeze | other)
    bcap: float | None = None      # the binding cap's speed (m/s)
    holds: bool | None = None      # the oncoming car held its lane at the closest approach
    gap_c: float | None = None     # the centre-based gap (the pre-(a) gap_min)
    own_off: float | None = None   # own body's distance from the divider on its side: the AI's share of the gap
    onc_off: float | None = None   # the oncoming body's on its side
    dmg: float | None = None       # own damage rise over the meeting
    contact_geo: bool | None = None  # the geometric contact (gap_min <= 0) when contact_dmg decides contact
    knobs: dict[str, float] | None = None  # k_fgap, k_fastv, k_nmeet, k_stoff in force
    onc_id: Any = None             # the oncoming car's id (AI samples)
    ge_t: float | None = None      # GE time of the sample (the meeting's end)
    needless: str | None = None    # why the stop was needless: "gap", "fits" or "gap+fits"

    @property
    def clean(self) -> bool:
        return self.contact is False and self.outcome in (None, "passed")


def _clock(name: str, ge0: float | None, ge_t: float | None) -> str | None:
    s = stamp(name)
    try:
        start = datetime.strptime(s, "%Y%m%d_%H%M%S")
    except ValueError:
        return None
    if ge0 is None or ge_t is None:
        return start.strftime("%H:%M:%S")
    return (start + timedelta(seconds=ge_t - ge0)).strftime("%H:%M:%S")


def _opt_str(x: Any) -> str | None:
    return x if isinstance(x, str) else None


def needless_reason(decision: str | None, v_min: float | None, contact: bool | None, gap_min: float | None,
                    holds: bool | None, fits: bool) -> str | None:
    """Why a meeting's stop was needless ("gap", "fits", "gap+fits"), or None when it was not."""
    if decision not in NEEDLESS_DECISIONS or v_min is None or v_min >= NEEDLESS_V or contact is not False:
        return None
    reasons = []
    if gap_min is not None and gap_min >= NEEDLESS_GAP_M:
        reasons.append("gap")
    if holds is True and fits:
        reasons.append("fits")
    return "+".join(reasons) or None


def _fits_times(run: Any) -> dict[str, list[float]]:
    """GE times of the ``meet`` drop/"fits" records by oncoming id."""
    out: dict[str, list[float]] = {}
    for e in run.events_of("meet"):
        t = _opt_num(e.get("ge_t"))
        if e.get("phase") == "drop" and e.get("reason") == "fits" and e.get("id") is not None and t is not None:
            out.setdefault(str(e["id"]), []).append(t)
    return out


def _ai_meetings(path: Path, ge0: float | None) -> list[Meeting]:
    out: list[Meeting] = []
    for run in read_runs(path):
        car = car_of(run)
        fits = _fits_times(run)
        for e in run.events_of("meet_sample"):
            n = {k: _opt_num(e.get(k)) for k in AI_NUMBERS}
            contact = e.get("contact") if isinstance(e.get("contact"), bool) else None
            contact_geo = None
            if isinstance(e.get("contact_dmg"), bool):   # (self-tune (a)) a real contact: the damage rise
                contact_geo, contact = contact, e["contact_dmg"]
            knobs = {k: n[k] for k in ("k_fgap", "k_fastv", "k_nmeet", "k_stoff") if n[k] is not None}
            decision = e.get("decision") if isinstance(e.get("decision"), str) else None
            outcome = e.get("outcome") if isinstance(e.get("outcome"), str) else None
            stopped = None
            if decision is not None or n["v_min"] is not None:
                stopped = decision in DECISIONS_STOPPED or (n["v_min"] is not None and n["v_min"] < STOP_V)
            cost = None
            if contact is not None or n["wait_s"] is not None or n["standoff_s"] is not None:
                cost = STUCK_PRICE * ((n["wait_s"] or 0.0) + (n["standoff_s"] or 0.0)) + CRASH_PRICE * bool(contact)
            ge_t = _opt_num(e.get("ge_t"))
            holds = e.get("holds") if isinstance(e.get("holds"), bool) else None
            fit = False
            if ge_t is not None and e.get("id") is not None:
                lo = ge_t - (n["dur"] or 0.0) - FITS_PAD_S
                fit = any(lo <= t <= ge_t + FITS_PAD_S for t in fits.get(str(e["id"]), []))
            needless = needless_reason(decision, n["v_min"], contact, n["gap_min"], holds, fit)
            out.append(Meeting(
                "ai", path.name, _clock(path.name, ge0, _opt_num(e.get("ge_t"))), car,
                road_w=2 * n["hw"] if n["hw"] is not None else None, probed_w=n["probed_w"],
                own_w=n["own_w"], onc_w=n["onc_w"], v0=n["v0"], onc_v=n["onc_v0"], v_min=n["v_min"],
                gap=n["gap_min"], gap_kind="edges" if n["gap_min"] is not None else None, decision=decision,
                stopped=stopped, contact=contact, wait_s=n["wait_s"], standoff_s=n["standoff_s"],
                outcome=outcome, cost=cost, bind=_opt_str(e.get("bind")), bsrc=_opt_str(e.get("bsrc")),
                bcap=n["bcap"], holds=holds,
                gap_c=n["gap_c"], own_off=n["own_off"], onc_off=n["onc_off"], dmg=n["dmg"],
                contact_geo=contact_geo, knobs=knobs or None, onc_id=e.get("id"), ge_t=ge_t,
                needless=needless))
    return out


@dataclass
class _Shadow:
    ge0: float | None
    has_meet: bool
    cars: list[dict[str, Any]]                         # w_tr_car records, by t
    frames: list[tuple[float, float, float | None, float | None]]  # manual frames (t, speed, damage, dt)
    resets: list[float]                                # t of w_start / w_stop records


def _read_shadow(path: Path) -> _Shadow:
    sh = _Shadow(None, False, [], [], [])
    with path.open(encoding="utf-8", errors="replace") as fh:
        for line in fh:
            try:
                rec = json.loads(line)
            except (ValueError, RecursionError):
                continue
            if not isinstance(rec, dict):
                continue
            if sh.ge0 is None:
                sh.ge0 = _opt_num(rec.get("ge_t"))
            ev = rec.get("event")
            t = _opt_num(rec.get("t"))
            if ev == "meet_sample":
                sh.has_meet = True
            elif ev == "w_tr_car" and t is not None and isinstance(rec.get("cars"), list):
                sh.cars.append(rec)
            elif ev in ("w_start", "w_stop") and t is not None:
                sh.resets.append(t)
            elif ev is None and rec.get("state") == "manual" and t is not None:
                v = _opt_num(rec.get("speed"))
                if v is not None:
                    sh.frames.append((t, v, _opt_num(rec.get("damage")), _opt_num(rec.get("dt"))))
    sh.cars.sort(key=lambda r: r["t"])
    sh.frames.sort(key=lambda f: f[0])
    return sh


def _lerp(a: float | None, b: float | None, f: float) -> float | None:
    return None if a is None or b is None else a + (b - a) * f


def _hand_meetings(path: Path, sh: _Shadow) -> list[Meeting]:
    tracks: dict[tuple[Any, str], list[tuple[dict[str, Any], dict[str, Any]]]] = {}
    for rec in sh.cars:
        for c in rec["cars"]:
            if isinstance(c, dict) and c.get("dir") == "oncoming" and c.get("class") != "off" \
                    and c.get("id") is not None:
                tracks.setdefault((rec.get("watch"), str(c["id"])), []).append((rec, c))
    out: list[Meeting] = []
    for seq in tracks.values():
        for (r1, c1), (r2, c2) in zip(seq, seq[1:]):
            t1, t2 = r1["t"], r2["t"]
            s1, s2 = _opt_num(c1.get("s")), _opt_num(c2.get("s"))
            if s1 is None or s2 is None or not (0 < s1 <= PASS_REACH_M and -PASS_REACH_M <= s2 <= 0):
                continue
            if t2 - t1 > PASS_GAP_S or any(t1 < r <= t2 for r in sh.resets):
                continue
            f = s1 / (s1 - s2)
            t_pass = t1 + (t2 - t1) * f
            own1, own2 = (r.get("own") if isinstance(r.get("own"), dict) else {} for r in (r1, r2))
            d_own = _lerp(_opt_num(own1.get("d")), _opt_num(own2.get("d")), f)
            d_onc = _lerp(_opt_num(c1.get("d")), _opt_num(c2.get("d")), f)
            centre = abs(d_onc - d_own) if d_onc is not None and d_own is not None else None
            if centre is not None and centre > BESIDE_MAX_M:
                continue
            onc_w = _opt_num(c1.get("wid"))
            own_w = _opt_num(own1.get("wid"))
            gap, kind = centre, "centre" if centre is not None else None
            if centre is not None and onc_w is not None and own_w is not None:
                gap, kind = centre - (onc_w + own_w) / 2, "edges"
            hw = _opt_num(own1.get("hw"))
            m = Meeting("hand", path.name, _clock(path.name, sh.ge0, _opt_num(r1.get("ge_t"))), None,
                        road_w=2 * hw if hw is not None else None, own_w=own_w, onc_w=onc_w,
                        onc_v=_opt_num(c1.get("v")), gap=gap, gap_kind=kind)
            _player(m, sh.frames, t_pass)
            out.append(m)
    out.sort(key=lambda m: m.time or "")
    return out


def _player(m: Meeting, frames: list[tuple[float, float, float | None, float | None]], t_pass: float) -> None:
    """The player's speeds, standing time and contact around a pass, from the manual frames."""
    win = [f for f in frames if t_pass - WAIT_BEFORE_S <= f[0] <= t_pass + AFTER_S]
    if not win:
        return
    near = [f for f in win if f[0] >= t_pass - APPROACH_S]
    if near:
        m.v0 = near[0][1]
        m.v_min = min(f[1] for f in near)
        m.stopped = m.v_min < STOP_V
    wait = 0.0
    for prev, cur in zip(win, win[1:]):
        if cur[1] < STOP_V:
            wait += cur[3] if cur[3] is not None else cur[0] - prev[0]
    m.wait_s = round(wait, 2)
    hits = [f for f in win if abs(f[0] - t_pass) <= CONTACT_S and f[2] is not None]
    m.contact = any(b[2] - a[2] > DAMAGE_JUMP for a, b in zip(hits, hits[1:]))  # type: ignore[operator]
    m.cost = STUCK_PRICE * m.wait_s + CRASH_PRICE * m.contact


def _q(vals: list[float], q: float) -> float | None:
    return round(_pct(vals, q), 2) if vals else None


def summary(meets: list[Meeting]) -> dict[str, Any]:
    clean = [m for m in meets if m.clean]
    gaps = [m.gap for m in clean if m.gap is not None]
    vmins = [m.v_min for m in clean if m.v_min is not None]
    kinds = sorted({m.gap_kind for m in clean if m.gap is not None and m.gap_kind})
    own = [m.own_off for m in clean if m.own_off is not None]
    needless = [m for m in meets if m.needless]
    binds: dict[str, int] = {}
    for m in meets:
        if m.bind is not None:
            key = m.bind + (f"/{m.bsrc}" if m.bsrc else "")
            binds[key] = binds.get(key, 0) + 1
    return {
        "n": len(meets),
        "contacts": sum(m.contact is True for m in meets),
        "stops": sum(m.stopped is True for m in meets),
        "standoff_s": round(sum(m.standoff_s or 0.0 for m in meets), 2),
        "cost_s": round(sum(m.cost or 0.0 for m in meets), 2),
        "clean": len(clean),
        "needless_stops": len(needless),
        "needless_cases": [{"time": m.time, "ge_t": m.ge_t, "id": m.onc_id, "reason": m.needless,
                            "decision": m.decision, "v_min": m.v_min, "gap_min": m.gap} for m in needless],
        "gap_p10": _q(gaps, 0.1), "gap_p50": _q(gaps, 0.5), "gap_kind": "/".join(kinds) or None,
        "v_min_p10": _q(vmins, 0.1), "v_min_p50": _q(vmins, 0.5),
        "own_off_p10": _q(own, 0.1), "own_off_p50": _q(own, 0.5),
        "binds": dict(sorted(binds.items())) or None,
    }


def report_files(files: list[Path]) -> dict[str, Any]:
    ai: list[Meeting] = []
    hand: list[Meeting] = []
    for path in files:
        sh = _read_shadow(path)
        if sh.has_meet:
            ai += _ai_meetings(path, sh.ge0)
        hand += _hand_meetings(path, sh)
    return {"meetings": [asdict(m) for m in ai + hand],
            "summary": {"ai": summary(ai), "hand": summary(hand)}}


def _f(x: Any, nd: int = 1) -> str:
    if x is None:
        return "?"
    if isinstance(x, bool):
        return "yes" if x else "no"
    if isinstance(x, float):
        return f"{x:.{nd}f}"
    return str(x)


def render(rep: dict[str, Any]) -> str:
    lines: list[str] = []
    if not any(m["source"] == "ai" for m in rep["meetings"]):
        lines.append("no AI meeting samples (needs 0.4.10)")
    for m in rep["meetings"]:
        ai = m["source"] == "ai"
        bind = f" | bind {_f(m['bind'])}" + (f"/{m['bsrc']}" if m["bsrc"] else "") if ai else ""
        share = f"; own {_f(m['own_off'], 2)} onc {_f(m['onc_off'], 2)} centre {_f(m['gap_c'], 2)}" if ai else ""
        held = f" holds {_f(m['holds'])}" if ai else ""
        lines.append(
            f"{m['source']:4} {m['file']} {_f(m['time'])} | road {_f(m['road_w'])} m"
            f" (probed {_f(m['probed_w'])}) | own {_f(m['own_w'])} onc {_f(m['onc_w'])} m"
            f" | v0 {_f(m['v0'])} onc {_f(m['onc_v'])} v_min {_f(m['v_min'])} m/s{bind}"
            f" | gap {_f(m['gap'], 2)} m ({_f(m['gap_kind'])}{share}){held} | {_f(m['decision'])}"
            f" stopped {_f(m['stopped'])} contact {_f(m['contact'])} wait {_f(m['wait_s'])} s"
            f" standoff {_f(m['standoff_s'])} s | {_f(m['outcome'])} | cost {_f(m['cost'])} s")
    for src, s in rep["summary"].items():
        lines.append(
            f"{src}: {s['n']} meetings, {s['contacts']} contacts, {s['stops']} stops, standoff {s['standoff_s']} s,"
            f" needless_stop {s['needless_stops']}, cost {s['cost_s']} s | clean {s['clean']}: gap p10 {_f(s['gap_p10'], 2)} p50 {_f(s['gap_p50'], 2)} m"
            f" ({_f(s['gap_kind'])}), v_min p10 {_f(s['v_min_p10'])} p50 {_f(s['v_min_p50'])} m/s"
            + (f" | own share p10 {_f(s['own_off_p10'], 2)} p50 {_f(s['own_off_p50'], 2)} m"
               if s["own_off_p50"] is not None else "")
            + (" | bind " + ", ".join(f"{k} {v}" for k, v in s["binds"].items()) if s["binds"] else ""))
        for c in s["needless_cases"]:
            lines.append(f"  needless_stop {_f(c['time'])} ge_t {_f(c['ge_t'], 1)} id {_f(c['id'])} {c['reason']}"
                         f" ({c['decision']}, v_min {_f(c['v_min'])} m/s, gap {_f(c['gap_min'], 2)} m)")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python3 -m brain.acceptance.meets", description=__doc__.splitlines()[0])
    ap.add_argument("paths", nargs="+", type=Path, help="log file(s) or folder(s), e.g. data/pc/logs")
    ap.add_argument("--all", action="store_true", help="every log of a folder, not only the newest day's")
    ap.add_argument("--since", help="logs of a folder from this time stamp on, e.g. 20261126_1800")
    ap.add_argument("--json", action="store_true", help="the same as one JSON object")
    args = ap.parse_args(argv)
    missing = [str(p) for p in args.paths if not p.exists()]
    if missing:
        print(f"not found: {', '.join(missing)}", file=sys.stderr)
        return 2
    rep = report_files(select(args.paths, args.all, args.since))
    if args.json:
        if not any(m["source"] == "ai" for m in rep["meetings"]):
            rep["note"] = "no AI meeting samples (needs 0.4.10)"
        print(json.dumps(rep, sort_keys=True))
    else:
        print(render(rep))
    return 0


if __name__ == "__main__":
    sys.exit(main())
