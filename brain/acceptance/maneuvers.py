"""Summarize lateral maneuver events from BeamNG JSONL logs."""

from __future__ import annotations

import argparse
from collections import defaultdict
from pathlib import Path

from .__main__ import select
from .log import _opt_num, read_records
from .score import _pct

KINDS = ("lane_entry", "pass_out", "pass_back", "evade", "line_other")


def _fmt(value: float | None, digits: int = 2) -> str:
    return "-" if value is None else f"{value:.{digits}f}"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", nargs="+", type=Path, help="JSONL log files or directories")
    args = parser.parse_args(argv)
    for path in args.paths:
        if not path.exists():
            parser.error(f"not found: {path}")

    peaks = defaultdict(list)
    worst = []
    files = dict.fromkeys(path.resolve() for path in select(args.paths, every=True, since=None))
    for path in files:
        for row in read_records(path):
            kind = row.get("kind")
            if row.get("event") != "maneuver" or kind not in KINDS:
                continue
            peak = _opt_num(row.get("lat_peak"))
            ge_t = _opt_num(row.get("ge_t"))
            if peak is None or peak < 0 or ge_t is None:
                continue
            peaks[kind].append(peak)
            why = row.get("why")
            worst.append((peak, path.name, ge_t, kind, why if isinstance(why, str) else "-",
                          _opt_num(row.get("ttc0")), _opt_num(row.get("aim_jump"))))

    if not peaks:
        print("No lateral maneuver events found.")
        return 0
    print("kind | count | p50 (m/s²) | p90 (m/s²) | max (m/s²)")
    for kind in KINDS:
        if values := peaks.get(kind):
            print(f"{kind} | {len(values)} | {_pct(values, 0.5):.2f} | {_pct(values, 0.9):.2f} | {max(values):.2f}")
    print("\nWorst maneuvers by lateral acceleration")
    print("file | ge_t (s) | kind | why | ttc0 (s) | aim_jump (m) | lat_peak (m/s²)")
    for peak, name, ge_t, kind, why, ttc, jump in sorted(worst, key=lambda row: -row[0])[:10]:
        print(f"{name} | {_fmt(ge_t, 3)} | {kind} | {why} | {_fmt(ttc)} | {_fmt(jump)} | {peak:.2f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
