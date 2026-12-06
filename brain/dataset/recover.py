"""The data-collection mode's ``data_recover`` events as exclusion windows.

In data-collection mode the AI keeps driving unattended: after a stop it retries, and a stuck or broken car is
teleported to a good road point and repaired (``data_recover`` with ``phase`` teleport / repair). What the car
did around such a jump is not driving worth learning from (the decision, its outcome and the damage belong to
two different places), so a dataset row is left out if it overlaps the window from ``BEFORE_S`` before to
``AFTER_S`` after a teleport / repair. A plain ``retry`` (the AI started again after a park) changes nothing here.
"""

from __future__ import annotations

from collections import Counter
from typing import Any

from brain.acceptance.log import _opt_num

BEFORE_S = 3.0
AFTER_S = 10.0
PHASES = ("teleport", "repair")  # the phases that move or mend the car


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
    out.sort()
    return out


def excluded(windows: list[tuple[float, float]] | None, t: Any, outcome_t: Any = None) -> bool:
    """Whether the decision-to-outcome span overlaps a window (just the decision if no outcome time)."""
    start = _opt_num(t)
    if start is None:
        return False
    outcome = _opt_num(outcome_t)
    end = max(start, outcome) if outcome is not None else start
    return any(start <= b and a <= end for a, b in windows or ())
