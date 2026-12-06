"""The owner's ``mark`` events (key ``fearless_mark_good`` / ``fearless_mark_bad``) as training labels.

A press says "the last ~20 s were good / bad": a mark record covers ``[t - WINDOW_S, t]`` of the same log
(session), and a dataset row whose decision time falls inside that window gets the mark's value.
"""

from __future__ import annotations

from collections import Counter
from typing import Any

from brain.acceptance.log import _opt_num

WINDOW_S = 20.0
VALUES = ("good", "bad")


def mark_records(raw: list[dict[str, Any]], session: str, rej: Counter | None = None) -> list[dict[str, Any]]:
    """Mark records ``{session, t, value, drv, window_start, window_end}`` of one log, sorted by time.

    A ``mark`` event without a numeric ``ge_t`` or a good / bad value is dropped (``bad_mark`` in ``rej``).
    """
    out: list[dict[str, Any]] = []
    for r in raw:
        t = _opt_num(r.get("ge_t"))
        value = r.get("value")
        if t is None or value not in VALUES:
            if rej is not None:
                rej["bad_mark"] += 1
            continue
        drv = r.get("drv")
        out.append({"session": session, "t": t, "value": value, "drv": drv if isinstance(drv, str) else None,
                    "window_start": t - WINDOW_S, "window_end": t})
    out.sort(key=lambda m: m["t"])
    return out


def mark_at(marks: list[dict[str, Any]] | None, t: Any) -> str | None:
    """The value of the first mark whose window holds time ``t`` (None without a time or a covering mark)."""
    tt = _opt_num(t)
    if tt is None:
        return None
    for m in marks or ():
        if m["window_start"] <= tt <= m["window_end"]:
            return m["value"]
    return None


def mark_counts(marks: list[dict[str, Any]]) -> dict[str, int]:
    """``{value: count}`` over the mark records, sorted by value."""
    return dict(sorted(Counter(m["value"] for m in marks).items()))
