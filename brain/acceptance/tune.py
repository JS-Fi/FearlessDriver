"""Self-tuning report: the ``tune`` events of the game logs, per parameter.

Usage (repo root): ``python3 -m brain.acceptance.tune data/pc/logs --all``
(``--since`` from a time stamp on, ``--json`` as one JSON object).

The ``tune`` events (GE: fearless_tunestore and the own run's start):
``what`` start (the values in force at an own run's start: ``applied``,
``tuned``), change (a tuned value moved: name, old, new, why, n),
reset (the menu's Forget tuning), invalid (a broken tune.json). Per
parameter the report lists the start value (the first start event's tuned
value, else the first change's old), every change and the end value. The
events carry no run id (a change belongs to the game session), so the files
are read in time order as one stream.
"""

from __future__ import annotations

import argparse
import json
import sys
from math import isfinite
from pathlib import Path
from typing import Any

from .__main__ import select


def _num(x: Any) -> float | None:
    return float(x) if isinstance(x, (int, float)) and not isinstance(x, bool) and isfinite(x) else None


def tune_events(files: list[Path]) -> list[dict[str, Any]]:
    """The ``tune`` events of the files in order, each with its file name; bad lines are skipped."""
    out: list[dict[str, Any]] = []
    for f in files:
        with f.open(encoding="utf-8", errors="replace") as fh:
            for line in fh:
                if '"tune"' not in line:  # cheap pre-filter: samples are the bulk of a log
                    continue
                try:
                    rec = json.loads(line)
                except (ValueError, RecursionError):
                    continue
                if isinstance(rec, dict) and rec.get("event") == "tune":
                    rec["file"] = f.name
                    out.append(rec)
    return out


def report_files(files: list[Path]) -> dict[str, Any]:
    """{params: {name: {start, end, tuned_end, changes: [...]}}, starts, resets, invalid}."""
    params: dict[str, dict[str, Any]] = {}
    starts = resets = invalid = 0

    def entry(name: str) -> dict[str, Any]:
        return params.setdefault(name, {"start": None, "end": None, "changes": []})

    for e in tune_events(files):
        what = e.get("what")
        if what == "start":
            starts += 1
            tuned = e.get("tuned") if isinstance(e.get("tuned"), dict) else {}
            applied = e.get("applied") if isinstance(e.get("applied"), dict) else {}
            for name in sorted(set(tuned) | set(applied)):
                p = entry(name)
                v = _num(tuned.get(name))
                if p["start"] is None:
                    p["start"] = v
                p["end"] = v if v is not None else p["end"]
                p["applied_end"] = _num(applied.get(name))
        elif what == "change" and isinstance(e.get("name"), str):
            p = entry(e["name"])
            old, new = _num(e.get("old")), _num(e.get("new"))
            if p["start"] is None:
                p["start"] = old
            p["end"] = new if new is not None else p["end"]
            p["changes"].append({"file": e["file"], "t": _num(e.get("ge_t")), "kind": e.get("kind"), "old": old,
                                 "new": new, "why": e.get("why"), "n": e.get("n"), "q": _num(e.get("q"))})
        elif what == "reset":
            resets += 1
            for p in params.values():
                p["changes"].append({"file": e["file"], "t": _num(e.get("ge_t")), "kind": "reset", "old": p["end"],
                                     "new": None, "why": "reset", "n": None, "q": None})
                p["end"] = None
        elif what == "invalid":
            invalid += 1
    return {"params": params, "starts": starts, "resets": resets, "invalid": invalid}


def _fmt(v: float | None) -> str:
    return "-" if v is None else f"{v:g}"


def render(rep: dict[str, Any]) -> str:
    lines = [f"tune: {rep['starts']} run starts, {rep['resets']} resets, {rep['invalid']} invalid files"]
    if not rep["params"]:
        lines.append("no tune events (needs 0.4.12 with the tuning store)")
    for name in sorted(rep["params"]):
        p = rep["params"][name]
        moved = [c for c in p["changes"] if c["kind"] != "reset"]
        lines.append(f"{name}: start {_fmt(p['start'])}, end {_fmt(p['end'])}, {len(moved)} changes")
        for c in p["changes"]:
            extra = f", n={c['n']}" if c["n"] is not None else ""
            extra += f", q={_fmt(c['q'])}" if c["q"] is not None else ""
            lines.append(f"  {c['file']} t={_fmt(c['t'])} {c['kind']}: {_fmt(c['old'])} -> {_fmt(c['new'])} "
                         f"({c['why']}{extra})")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python3 -m brain.acceptance.tune", description=__doc__.splitlines()[0])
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
    print(json.dumps(rep, sort_keys=True) if args.json else render(rep))
    return 0


if __name__ == "__main__":
    sys.exit(main())
