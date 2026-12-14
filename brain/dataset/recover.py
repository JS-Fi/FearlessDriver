"""The data-collection mode's ``data_recover`` events as exclusion windows.

In data-collection mode the AI keeps driving unattended: after a stop it retries, and a stuck or broken car is
teleported to a good road point and repaired (``data_recover`` with ``phase`` teleport / repair). What the car
did around such a jump is not driving worth learning from (the decision, its outcome and the damage belong to
two different places), so a dataset row is left out if it overlaps the window from ``BEFORE_S`` before to
``AFTER_S`` after a teleport / repair. One exception: a pass start whose crash caused the recovery is kept
(``crash_recoveries``), else the AI's worst crashes would be missing from the training data. A plain ``retry`` (the AI started again after a park) changes nothing here.

A stall that the recovery ended (owner 13.12.: badly generated steep bridges where "the trip ended", the radar seeing
the ramp as an obstacle or the car losing grip on it): a no-damage ``retry`` whose stall then ends in a teleport /
repair at the same place, or in the owner's cancel, leaves out everything from ``STALL_BEFORE_S`` before the first
such retry (the approach and the stop) to ``AFTER_S`` after the end. A retry the car drives on from changes nothing.
"""

from __future__ import annotations

import math
from collections import Counter
from typing import Any

from brain.acceptance.log import _opt_num

BEFORE_S = 3.0
AFTER_S = 10.0
PHASES = ("teleport", "repair")  # the phases that move or mend the car
STALL_WHYS = ("obstacle", "stopped", "stuck")  # a stall's park reasons (no damage)
STALL_BEFORE_S = 20.0  # the approach and the stop before a stall's first retry
STALL_CHAIN_S = 30.0  # the most from one retry of a stall to its next retry or its end
STALL_PLACE_M = 15.0  # the most the car moved between a stall's retries and its teleport / repair


def recover_windows(raw: list[dict[str, Any]], rej: Counter | None = None) -> list[tuple[float, float]]:
    """``(start, end)`` windows (ge_t) of one log's teleport / repair events, sorted; other phases are ignored."""
    out: list[tuple[float, float]] = []
    for r in raw:
        if r.get("phase") not in PHASES:
            continue
        t = _opt_num(r.get("ge_t"))
        if t is None:
            if rej is not None:
                rej["bad_data_recover"] += 1
            continue
        out.append((t - BEFORE_S, t + AFTER_S))
    out += stall_windows(raw)
    out.sort()
    return out


def _place(r: dict[str, Any]) -> tuple[float, float] | None:
    x, y = _opt_num(r.get("x")), _opt_num(r.get("y"))
    return (x, y) if x is not None and y is not None else None


def stall_windows(raw: list[dict[str, Any]]) -> list[tuple[float, float]]:
    """The windows of the stalls a recovery ended (module doc): no-damage retries at one place followed by a
    teleport / repair there or the owner's cancel."""
    evs = sorted((r for r in raw if _opt_num(r.get("ge_t")) is not None), key=lambda r: _opt_num(r.get("ge_t")))
    out: list[tuple[float, float]] = []
    first: tuple[float, tuple[float, float]] | None = None  # the open stall: its first retry's time and place
    last_t = 0.0
    for r in evs:
        t, phase = _opt_num(r.get("ge_t")), r.get("phase")
        assert t is not None
        if first is not None and t - last_t > STALL_CHAIN_S:
            first = None
        place = _place(r)
        no_damage = not (_opt_num(r.get("damage")) or 0.0) > 0
        if phase == "retry" and r.get("why") in STALL_WHYS and no_damage and place is not None:
            if first is None or math.dist(first[1], place) > STALL_PLACE_M:
                first = (t, place)
            last_t = t
        elif first is not None and (phase == "cancel" or (phase in PHASES and no_damage and place is not None
                                                          and math.dist(first[1], place) <= STALL_PLACE_M)):
            out.append((first[0] - STALL_BEFORE_S, t + AFTER_S))
            first = None
    return out


def crash_recoveries(raw: list[dict[str, Any]], t: Any) -> list[dict[str, Any]]:
    """``raw`` without the damage recoveries after ``t``: what may exclude a pass started at ``t``."""
    start = _opt_num(t)
    if start is None:
        return raw
    return [r for r in raw if not (r.get("why") == "damage" and (_opt_num(r.get("ge_t")) or 0.0) >= start)]


def excluded(windows: list[tuple[float, float]] | None, t: Any, outcome_t: Any = None) -> bool:
    """Whether the decision-to-outcome span overlaps a window (just the decision if no outcome time)."""
    start = _opt_num(t)
    if start is None:
        return False
    outcome = _opt_num(outcome_t)
    end = max(start, outcome) if outcome is not None else start
    return any(start <= b and a <= end for a, b in windows or ())


# Known windows of a log that are no driving to learn from: (a part of the file name, ge_t from, to, reason).
# A row whose decision-to-outcome span overlaps one is left out and counted in the rejects as ``left_out:<reason>``.
LEFT_OUT: list[tuple[str, float, float, str]] = [
    ("20261207_170111", 375.0, 399.0, "owner handed over at 273 km/h"),
    ("20261207_183105", 6022.0, 6032.0, "a fence appeared on the shoulder"),
    ("20261207_183105", 6540.0, 6550.0, "a hole in the ground before a bridge"),
    ("20261213_170757", 158.0, 168.0, "a huge pit in the Earth road"),
]


def left_out(name: str, t: Any, outcome_t: Any = None) -> str | None:
    """The reason of the ``LEFT_OUT`` window of the log ``name`` that the span overlaps; None for none."""
    for part, a, b, reason in LEFT_OUT:
        if part in name and excluded([(a, b)], t, outcome_t):
            return reason
    return None
