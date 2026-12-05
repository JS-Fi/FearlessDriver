"""Compare frame cost by log, driver and Lua VM."""

from __future__ import annotations

import argparse
from collections import defaultdict
from pathlib import Path
from statistics import median

from .__main__ import select
from .log import _opt_num, read_records


def _count(value: object) -> int:
    number = _opt_num(value)
    return int(number) if number is not None and number > 0 else 0


def _report(path: Path) -> bool:
    groups = defaultdict(list)
    seen = set()
    for row in read_records(path):
        driver, side = row.get("driver"), row.get("side")
        if (row.get("event") != "cost" or not isinstance(driver, str)
                or side not in ("ge", "veh") or not _count(row.get("frames"))):
            continue
        # The writer can retry a partially written batch.
        ge_frame = _opt_num(row.get("ge_frame"))
        if ge_frame is not None:
            key = (side, driver, ge_frame, _opt_num(row.get("vframe")))
            if key in seen:
                continue
            seen.add(key)
        groups[driver, side].append(row)

    for (driver, side), rows in sorted(groups.items()):
        frames = sum(_count(row["frames"]) for row in rows)
        timed = sum(_count(row.get("timed_frames", row["frames"])) for row in rows)
        fps = [value for row in rows if (value := _opt_num(row.get("fps"))) is not None and value > 0]
        totals = defaultdict(float)
        peaks = defaultdict(float)
        for row in rows:
            sections = row.get("sections")
            if not isinstance(sections, dict):
                continue
            for name, section in sections.items():
                if not isinstance(section, dict):
                    continue
                total = _opt_num(section.get("total_ms"))
                peak = _opt_num(section.get("max_ms"))
                if total is not None and peak is not None and total >= 0 and peak >= 0:
                    totals[name] += total
                    peaks[name] = max(peaks[name], peak)

        print(f"\n{path.name} | {driver} | {side} | {frames} frames in {len(rows)} windows")
        fps_text = f"{median(fps):.2f}" if fps else "-"
        shares = [f"{100 * sum(_count(row.get(field)) for row in rows) / timed:.2f}%" if timed else "-"
                  for field in ("over_33_ms", "over_66_ms")]
        print(f"Median window FPS {fps_text} | Frames >33 ms {shares[0]} | Frames >66 ms {shares[1]}")
        if totals:
            print("section | mean ms/frame | max frame ms")
            for name in sorted(totals, key=lambda name: (-totals[name], name)):
                print(f"{name} | {totals[name] / frames:.2f} | {peaks[name]:.2f}")
    return bool(groups)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", nargs="+", type=Path, help="JSONL log files or directories")
    args = parser.parse_args(argv)
    for path in args.paths:
        if not path.exists():
            parser.error(f"not found: {path}")

    found = False
    for path in dict.fromkeys(path.resolve() for path in select(args.paths, every=True, since=None)):
        found = _report(path) or found
    if not found:
        print("No cost events found.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
