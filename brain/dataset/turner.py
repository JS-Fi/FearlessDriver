"""The ``turner`` column: a hit by a traffic car that suddenly turned round in the middle of the road (q119).

The game's traffic cars sometimes U-turn on the road. Hitting one is unforeseeable, so the models are not punished
for it (``brain.learn`` and ``brain.meet`` give such a row no crash / contact label). Only clear cases count. A
row is a turner when a car that was near the own car at the hit (the last ``tr_car`` row within ``NEAR_ROW_S``,
|s| < ``NEAR_S_M``, |d| < ``NEAR_D_M``) had, within ``WINDOW_S`` before the hit,

- a ``cross`` event (the car lay across the road) with no jump in its place after it, or
- a change of ``dir`` between ``same`` and ``oncoming`` in two ``tr_car`` rows less than ``WINDOW_S`` apart.

A jump in place (more than (own speed + the two cars' speeds) * dt + ``JUMP_M`` m between two rows) is another
car under a respawned id: it proves nothing. Rows where a car is ``off`` the road have no reliable s and are skipped
by the jump test.
"""

from __future__ import annotations

from bisect import bisect_left, bisect_right
from typing import Any

WINDOW_S = 8.0     # s before the hit in which the cross event / the change of direction must fall
NEAR_ROW_S = 2.0   # s: the last traffic row before the hit may be this old
NEAR_S_M = 40.0    # m ahead (or behind) of the own car at the hit
NEAR_D_M = 8.0     # m of lateral offset
JUMP_M = 30.0      # m: slack on top of what the speeds can explain
AFTER_S = 0.5      # s after the damage sample that still counts as "at the hit"
TURN_DIRS = ("same", "oncoming")

Car = tuple[Any, Any, float, float, float]  # id, dir, s, d, v
Rows = list[tuple[float, list[Car]]]


def _time(row: tuple[float, Any]) -> float:
    return row[0]


def _own_speed(speeds: list[tuple[float, float]], t: float) -> float | None:
    """The own speed of the telemetry sample nearest to ``t`` (None without one within 3 s)."""
    i = bisect_left(speeds, (t,))
    near = [speeds[j] for j in (i - 1, i) if 0 <= j < len(speeds)]
    best = min(near, key=lambda p: abs(p[0] - t), default=None)
    return best[1] if best is not None and abs(best[0] - t) <= 3.0 else None


def _jump(a: tuple[float, Car], b: tuple[float, Car], speeds: list[tuple[float, float]]) -> bool:
    """Whether the car moved more between two rows than its own and the own speed explain (or nothing vouches)."""
    dt = b[0] - a[0]
    own = _own_speed(speeds, b[0])
    if dt > WINDOW_S or own is None:
        return True
    return abs(b[1][2] - a[1][2]) > (own + abs(a[1][4]) + abs(b[1][4])) * dt + JUMP_M


def _track(rows: Rows, car_id: Any, t0: float, t1: float) -> list[tuple[float, Car]]:
    out = []
    for t, cars in rows[bisect_left(rows, t0, key=_time):bisect_right(rows, t1, key=_time)]:
        for c in cars:
            if str(c[0]) == str(car_id):
                out.append((t, c))
                break
    return out


def is_turner(rows: Rows, crosses: list[tuple[float, Any]], speeds: list[tuple[float, float]], t_hit: Any,
              only_id: Any = None) -> bool:
    """Whether a car near the own car at the time ``t_hit`` of the hit turned round (see the module doc).

    ``rows`` are the log's ``tr_car`` rows, ``crosses`` its ``cross`` events (ge_t, id), ``speeds`` its telemetry
    (ge_t, own speed); ``only_id`` limits the candidates to one car (a meeting's own car).
    """
    if not isinstance(t_hit, (int, float)) or isinstance(t_hit, bool):
        return False
    i = bisect_right(rows, t_hit + AFTER_S, key=_time) - 1
    if i < 0 or rows[i][0] < t_hit - NEAR_ROW_S:
        return False
    for car in rows[i][1]:
        if abs(car[2]) >= NEAR_S_M or abs(car[3]) >= NEAR_D_M:
            continue
        if only_id is not None and str(car[0]) != str(only_id):
            continue
        if _turned(rows, crosses, speeds, car[0], t_hit):
            return True
    return False


def _turned(rows: Rows, crosses: list[tuple[float, Any]], speeds: list[tuple[float, float]], car_id: Any,
            t_hit: float) -> bool:
    track = _track(rows, car_id, t_hit - 2 * WINDOW_S, t_hit + AFTER_S)
    pairs = list(zip(track, track[1:]))
    for a, b in pairs:  # a change of direction inside the window
        if (b[0] >= t_hit - WINDOW_S and a[1][1] in TURN_DIRS and b[1][1] in TURN_DIRS and a[1][1] != b[1][1]
                and not _jump(a, b, speeds)):
            return True
    for t_cross in (t for t, cid in crosses if str(cid) == str(car_id) and t_hit - WINDOW_S <= t <= t_hit + AFTER_S):
        later = [(a, b) for a, b in pairs if b[0] >= t_cross and "off" not in (a[1][1], b[1][1])]
        if not any(_jump(a, b, speeds) for a, b in later):
            return True
    return False
