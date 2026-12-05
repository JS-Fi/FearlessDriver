"""Compare observed and entry-predicted bend speeds by car and surface."""

from __future__ import annotations

import argparse
import json
import sys
from collections import defaultdict
from math import isfinite
from pathlib import Path
from typing import Any

from .__main__ import select
from .log import _opt_num, read_runs
from .score import _pct, car_of


def _optional_pct(values: list[float], q: float) -> float | None:
    return _pct(values, q) if values else None


def report_files(files: list[Path]) -> list[dict[str, Any]]:
    groups = defaultdict(list)
    keys = ("v_min", "v_pred", "ay_max", "peak_at", "brake_len", "len")
    for path in files:
        for run in read_runs(path):
            car = car_of(run) or "?"
            for event in run.events_of("bend"):
                if event.get("drv") not in (None, "own") or type(event.get("slid")) is not bool:
                    continue
                surf = event.get("surf", "?")
                if not isinstance(surf, str):
                    continue
                values = {key: _opt_num(event.get(key)) for key in keys}
                if any(event.get(key) is not None and value is None for key, value in values.items()):
                    continue
                v_min, v_pred = values["v_min"], values["v_pred"]
                ratio = v_min / v_pred if v_min is not None and v_pred is not None and v_pred > 0 else None
                if ratio is not None and not isfinite(ratio):
                    ratio = None
                groups[car, surf].append((event["slid"], ratio, values))

    rows = []
    for (car, surf), bends in sorted(groups.items()):
        samples = {key: [values[key] for _, _, values in bends if values[key] is not None] for key in keys}
        n_slid = sum(slid for slid, _, _ in bends)
        row = {
            "car": car,
            "surf": surf,
            "n": len(bends),
            "n_slid": n_slid,
            "lower_bound_n": len(bends) - n_slid,
            "ay_med": _optional_pct(samples["ay_max"], 0.5),
            "brake_len_med": _optional_pct(samples["brake_len"], 0.5),
            "len_med": _optional_pct(samples["len"], 0.5),
            "tightening_n": sum(0.5 < peak <= 1 for peak in samples["peak_at"]),
            "opening_n": sum(0 <= peak < 0.5 for peak in samples["peak_at"]),
        }
        for key in ("v_min", "v_pred"):
            row[f"{key}_med"] = _optional_pct(samples[key], 0.5)
            row[f"{key}_p10"] = _optional_pct(samples[key], 0.1)
        for label, slid in (("slid", True), ("lower_bound", False)):
            ratios = [ratio for did_slide, ratio, _ in bends if did_slide == slid and ratio is not None]
            row[f"{label}_ratios"] = ratios
            row[f"{label}_ratio_med"] = _optional_pct(ratios, 0.5)
            row[f"{label}_ratio_p10"] = _optional_pct(ratios, 0.1)
        rows.append(row)
    return rows


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("paths", nargs="+", type=Path, help="log file(s) or folder(s)")
    ap.add_argument("--all", action="store_true", help="every log of a folder, instead of the newest day's")
    ap.add_argument("--json", action="store_true", help="one JSON object per car and surface per line")
    args = ap.parse_args(argv)
    missing = [str(path) for path in args.paths if not path.exists()]
    if missing:
        print(f"not found: {', '.join(missing)}", file=sys.stderr)
        return 2
    rows = report_files(select(args.paths, args.all, None))
    if not rows and not args.json:
        print("no bend events (L4a logs start with 0.4.9)")
    for row in rows:
        if args.json:
            print(json.dumps(row, sort_keys=True))
            continue
        row = {key: "?" if value is None else value for key, value in row.items()}
        print(f"{row['car']} | {row['surf']} | {row['n']} bends | {row['n_slid']} slid | "
              f"{row['lower_bound_n']} lower bound | "
              f"v_min median {row['v_min_med']} p10 {row['v_min_p10']} m/s | "
              f"v_pred median {row['v_pred_med']} p10 {row['v_pred_p10']} m/s | "
              f"slid v_min/v_pred median {row['slid_ratio_med']} p10 {row['slid_ratio_p10']} | "
              f"lower bound v_min/v_pred median {row['lower_bound_ratio_med']} "
              f"p10 {row['lower_bound_ratio_p10']} | "
              f"braking length median {row['brake_len_med']} m | arc length median {row['len_med']} m | "
              f"ay_max median {row['ay_med']} m/s² | "
              f"{row['tightening_n']} tightening | {row['opening_n']} opening")
    return 0


if __name__ == "__main__":
    sys.exit(main())
