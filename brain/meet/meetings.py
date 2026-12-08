"""Meeting rows to one record per meeting, with the labels.

A meeting is logged as several ``dec`` rows (one per change of act or reason) that all carry the same outcome
columns of its ``meet_sample``. The features are those of the FIRST decision row: what a model would see when it
has to choose, before the act's own effect. ``act`` is that row's act; ``decision`` is what the car really did
(drive / slow / stop / standoff_pass / reverse), because the act changes during 2/3 of the meetings.

Labels (only what the rows support):

- ``contact``: the logged flag. For AI rows it is ``gap_min <= 0`` (the two body quads overlap) unless the damage
  rise ``dmg`` reached the vehicle's threshold, which makes it true. Quads can touch without any damage.
- ``hard``: ``dmg >= HIT_DAMAGE`` (the vehicle's own damage rise in the meeting, mod ``VEH.HIT_DAMAGE``). Any
  damage counts, also a kerb or a wall: it is an upper bound of "hit the oncoming car", the quad flag a doubtful one.
- ``lost``: the row's ``lost`` (q109: s lost against the speed at first sight, slowing included) when the log has
  it, else ``wait_s``, seconds the own car stood (speed below the standstill threshold), capped at ``LOST_CAP_S``.
  Older rows have no speed profile, only ``v_min`` and ``dur``.
- ``hit`` (q109): the row's ``hit``, a damage rise while the bodies were within 0.3 m of THAT car; ``hard`` uses it
  when the log has it (else ``dmg >= HIT_DAMAGE``).
- ``turner`` (q119): the first row's ``turner``: the own car hit a traffic car that turned round on the road, which
  is unforeseeable, so ``contact``, ``hit`` and ``hard`` are None (no label) for it.
- ``drawn`` (q109): data mode's meeting draw, ``rule`` / ``slow`` / ``go`` (``nudge``: the older margin draw), None
  without one; ``rule_act``: the most cautious act the rules would have chosen in the meeting (stop / slow / go).
"""

from __future__ import annotations

import json
import math
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from brain.learn.train import version

Row = dict[str, Any]
HIT_DAMAGE = 50.0   # vown.lua VEH.HIT_DAMAGE (= VEH.MEET_DMG)
LOST_CAP_S = 30.0   # one crash is priced at 30 s; a longer stand-off is one outlier, not a different scale
X_NAMES = ["v", "onc_v", "d", "hw", "own_w", "onc_w", "strip", "holds", "cap", "capGap", "room", "need",
           "standing", "oncStill", "k_fgap", "k_nmeet", "k_fastv"]  # schema FEATURES[("meet", 1)]
ACTS = ("go", "slow", "stop")


@dataclass(frozen=True)
class Meeting:
    source: str
    key: tuple
    session: str
    mod: str | None
    car: str | None
    act: str | None            # the first decision row's act
    acts: tuple[str, ...]      # the acts in order (consecutive repeats with another reason kept)
    decision: str | None       # what the car did, from the meeting's outcome
    x: dict[str, float | None]
    explore: bool              # a data-mode draw was made for this meeting
    drawn: str | None          # the drawn act (see above)
    rule_act: str | None
    hit: bool | None
    contact: bool | None
    hard: bool | None
    lost: float | None
    gap_min: float | None
    v_min: float | None
    dmg: float | None
    why: str | None
    turner: bool = False       # q119: a traffic car that turned round was hit: no hit / contact / hard label


def load_rows(path: Path) -> list[Row]:
    rows = []
    with path.open(encoding="utf-8") as file:
        for i, line in enumerate(file, 1):
            if not line.strip():
                continue
            try:
                row = json.loads(line)
            except ValueError as exc:
                raise ValueError(f"{path}:{i}: {exc}") from exc
            if isinstance(row, dict) and row.get("kind") == "meet":
                rows.append(row)
    return rows


def _num(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        return None
    return float(value)


def meetings(rows: list[Row], sources: tuple[str, ...] = ("ai_meet",),
             min_mod: tuple[int, ...] | None = None) -> list[Meeting]:
    """One Meeting per (file, run, did); meetings without any outcome (no ``decision``) are dropped."""
    groups: dict[tuple, list[Row]] = defaultdict(list)
    for row in rows:
        if row.get("kind") != "meet" or row.get("source") not in sources or row.get("fv") != 1:
            continue
        if min_mod is not None and ((v := version(row.get("mod"))) is None or v < min_mod):
            continue
        groups[(row.get("source"), row.get("file"), row.get("run_id") or row.get("watch"), row.get("did"))].append(row)
    out = []
    for key, group in groups.items():
        group.sort(key=lambda r: (_num(r.get("seq")) or 0.0, _num(r.get("t")) or 0.0))
        first = group[0]
        if not isinstance(first.get("decision"), str) or not isinstance(first.get("x"), list):
            continue
        x = {name: _num(value) for name, value in zip(X_NAMES, first["x"])}
        dmg, wait = _num(first.get("dmg")), _num(first.get("wait_s"))
        lost = _num(first.get("lost"))
        hit = first.get("hit") if isinstance(first.get("hit"), bool) else None
        explore = first.get("explore")
        rule_act = first.get("rule") if first.get("rule") in ACTS else None
        drawn = (explore.get("act") or "nudge") if isinstance(explore, dict) and explore else (
            "rule" if explore is False and rule_act is not None else None)
        contact = first.get("contact") if isinstance(first.get("contact"), bool) else None
        turner = first.get("turner") is True
        if turner:  # unforeseeable: the models are not punished for it
            hit = contact = None
        out.append(Meeting(
            source=key[0], key=key, session=first.get("session") or "", mod=first.get("mod"), car=first.get("car"),
            act=first.get("act"), acts=tuple(r.get("act") for r in group), decision=first["decision"], x=x,
            explore=bool(explore), drawn=drawn, rule_act=rule_act, hit=hit, contact=contact,
            hard=None if turner else hit if hit is not None else None if dmg is None else dmg >= HIT_DAMAGE,
            lost=min(lost, LOST_CAP_S) if lost is not None else None if wait is None else min(wait, LOST_CAP_S),
            gap_min=_num(first.get("gap_min")),
            v_min=_num(first.get("v_min")), dmg=dmg, why=first.get("why"), turner=turner))
    out.sort(key=lambda m: (m.session, str(m.key)))
    return out
