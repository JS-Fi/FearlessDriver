"""Confirmed faults only: known windows and explicit pre-fix diagnostics."""

from __future__ import annotations

from collections import defaultdict
from typing import Any

from brain.acceptance.log import _opt_num

from .reader import RawLog
from .recover import left_out as window_fault

# No decision diagnostic in the existing logs identifies q129's probe budget.
# "horizon" describes the plan's reach, and "rebuild" can have other causes.
Q129_REASONS: dict[str, str] = {}


def _q129_fault(decisions: list[dict[str, Any]], outcome: dict[str, Any], mod: str | None) -> str | None:
    if not Q129_REASONS or mod is None:
        return None
    version = mod.split(".")
    if len(version) != 3 or not all(part.isascii() and part.isdecimal() for part in version):
        return None
    if tuple(map(int, version)) >= (0, 4, 22):
        return None
    for rec in (*decisions, outcome):
        x = rec.get("x")
        speed = _opt_num(x.get("v") if isinstance(x, dict) else rec.get("v"))
        reason = rec.get("out_why", rec.get("why"))
        if speed is not None and speed > 30 and isinstance(reason, str) and reason in Q129_REASONS:
            return Q129_REASONS[reason]
    return None


def pass_faults(log: RawLog, outcomes: dict[tuple[Any, Any], dict[str, Any]]) -> dict[tuple[Any, Any], str]:
    """Classify a pass from its first decision through its outcome (or last decision if unclosed)."""
    episodes: dict[tuple[Any, Any], list[dict[str, Any]]] = defaultdict(list)
    for dec, _ in log.decs:
        if dec.get("kind") == "pass":
            episodes[dec.get("run_id"), dec["did"]].append(dec)

    faults: dict[tuple[Any, Any], str] = {}
    for key, decisions in episodes.items():
        outcome = outcomes.get(key, {})
        times = [t for dec in decisions if (t := _opt_num(dec.get("ge_t"))) is not None]
        reason = None
        if times:
            start = min(times)
            if (end := _opt_num(outcome.get("ge_t"))) is not None:
                times.append(end)
            reason = window_fault(log.name, start, max(times))
        reason = reason or _q129_fault(decisions, outcome, log.mod_version)
        if reason is not None:
            faults[key] = reason
    return faults
