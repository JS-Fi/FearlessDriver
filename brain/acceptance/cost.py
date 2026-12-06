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


SPIKE_FIELDS = (("over_8_ms", ">8 ms"), ("over_16_ms", ">16 ms"), ("over_33_ms", ">33 ms"))
WORST_SHOWN = 5


def _worst_frames(rows: list[dict]) -> list[tuple[float, dict, dict]]:
    """The windows' worst frames (the cost row's worst_frame), worst first."""
    found = []
    for row in rows:
        worst = row.get("worst_frame")
        total = _opt_num(worst.get("ms")) if isinstance(worst, dict) else None
        if total is not None and total >= 0:
            found.append((total, worst, row))
    found.sort(key=lambda item: -item[0])
    return found[:WORST_SHOWN]


def _worst_line(total: float, worst: dict, row: dict) -> str:
    interval = _opt_num(worst.get("dt_ms"))
    hot = worst.get("sections")
    parts = []
    if isinstance(hot, dict):
        pairs = [(name, _opt_num(ms)) for name, ms in hot.items()]
        parts = [f"{name} {ms:.1f}" for name, ms in sorted((p for p in pairs if p[1] is not None),
                                                            key=lambda p: (-p[1], p[0]))]
    tag = worst.get("tag")
    at = _opt_num(row.get("ge_t"))
    return " | ".join([f"{total:.1f}", f"{interval:.0f}" if interval is not None else "-",
                       tag if isinstance(tag, str) and tag else "-", ", ".join(parts) or "-",
                       f"{at:.0f}" if at is not None else "-"])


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
        spikes = defaultdict(lambda: defaultdict(int))
        seconds = 0.0
        newer = False  # rows that count over 16/33 ms and log the worst frame
        for row in rows:
            row_fps, row_timed = _opt_num(row.get("fps")), _count(row.get("timed_frames", row["frames"]))
            if row_fps is not None and row_fps > 0:
                seconds += row_timed / row_fps
            newer = newer or isinstance(row.get("worst_frame"), dict)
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
                for field, _ in SPIKE_FIELDS:
                    count = _count(section.get(field))
                    spikes[name][field] += count
                    newer = newer or (field != "over_8_ms" and field in section)

        print(f"\n{path.name} | {driver} | {side} | {frames} frames in {len(rows)} windows")
        fps_text = f"{median(fps):.2f}" if fps else "-"
        shares = [f"{100 * sum(_count(row.get(field)) for row in rows) / timed:.2f}%" if timed else "-"
                  for field in ("over_33_ms", "over_66_ms")]
        print(f"Median window FPS {fps_text} | Frames >33 ms {shares[0]} | Frames >66 ms {shares[1]}")
        if totals:
            print("section | mean ms/frame | max frame ms")
            for name in sorted(totals, key=lambda name: (-totals[name], name)):
                print(f"{name} | {totals[name] / frames:.2f} | {peaks[name]:.2f}")
            _print_spikes(spikes, seconds / 60, newer)
        worst = _worst_frames(rows)
        if worst:
            print("worst frames (own cost): frame ms | frame interval ms | situation | sections >4 ms | window s")
            for total, frame, row in worst:
                print(_worst_line(total, frame, row))
    return bool(groups)


def _print_spikes(spikes: dict, minutes: float, newer: bool) -> None:
    """Frames per minute in which one section alone took over 8/16/33 ms.

    Old logs have no over-16/33 counts: those columns stay blank."""
    shown = [name for name, counts in spikes.items() if any(counts.values())]
    if not shown or minutes <= 0:
        return
    shown.sort(key=lambda name: (-spikes[name]["over_16_ms"], -spikes[name]["over_8_ms"], name))
    print("section | " + " | ".join(f"{label}/min" for _, label in SPIKE_FIELDS))
    for name in shown:
        cells = [f"{spikes[name][field] / minutes:.2f}" if newer or field == "over_8_ms" else "-"
                 for field, _ in SPIKE_FIELDS]
        print(f"{name} | " + " | ".join(cells))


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
