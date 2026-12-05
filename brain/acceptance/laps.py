"""Compare repeat drives to the same BeamNG.Earth destination."""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
from datetime import datetime, timedelta
from math import asin, cos, radians, sin, sqrt
from pathlib import Path
from statistics import median
from typing import Any

from .__main__ import select
from .log import _opt_num, read_records, stamp
from .overtakes import analyse as analyse_overtakes

Point = tuple[float, float]


def _point(row: dict[str, Any], prefix: str) -> Point | None:
    lat, lon = (_opt_num(row.get(f"{prefix}_{axis}")) for axis in ("lat", "lon"))
    if lat is not None and lon is not None and abs(lat) <= 90 and abs(lon) <= 180:
        return lat, lon
    return None


def _distance(a: Point, b: Point) -> float:
    lat1, lat2 = radians(a[0]), radians(b[0])
    h = sin((lat2 - lat1) / 2)**2 + cos(lat1) * cos(lat2) * sin(radians(b[1] - a[1]) / 2)**2
    return 2 * 6_371_000 * asin(sqrt(min(1.0, h)))


def _remaining(value: Any) -> float | None:
    n = _opt_num(value)
    return n if n is not None and n >= 0 else None


def _driver(row: dict[str, Any]) -> str | None:
    if row.get("ge_state") == "manual" or row.get("drv") == "manual":
        return "manual"
    if row.get("drv") == "own":
        return "own"
    if row.get("drv") in ("game", "ai", "profile"):
        return "ai"
    return None


@dataclass
class Lap:
    file: Path
    start_t: float
    start_time: datetime | None
    start: Point
    destination: Point
    name: str
    remaining: float | None
    end_t: float
    drivers: set[str] = field(default_factory=set)
    distances: list[tuple[float, float]] = field(default_factory=list)
    speed_sum: float = 0.0
    speed_count: int = 0
    passes: int = 0
    stops: list[str] = field(default_factory=list)

    @property
    def duration(self) -> float:
        return self.end_t - self.start_t

    @property
    def mean_speed(self) -> float | None:
        return self.speed_sum / self.speed_count if self.speed_count else None

    @property
    def minimum_remaining(self) -> float | None:
        readings = [m for _, m in self.distances]
        if self.remaining is not None:
            readings.append(self.remaining)
        return min(readings, default=None)

    @property
    def progress(self) -> float | None:
        best = self.minimum_remaining
        return self.remaining - best if self.remaining is not None and best is not None else None

    @property
    def completed(self) -> bool | None:
        best = self.minimum_remaining
        return best < 50 if best is not None else None

    def time_to(self, progress: float) -> float | None:
        """Interpolate the first crossing of a progress threshold."""
        if self.remaining is None:
            return None
        if progress <= 0:
            return 0.0
        previous_t, previous_m = self.start_t, 0.0
        for t, remaining in self.distances:
            m = self.remaining - remaining
            if m >= progress:
                ratio = (progress - previous_m) / (m - previous_m)
                return previous_t - self.start_t + ratio * (t - previous_t)
            previous_t, previous_m = t, m
        return None


def read_laps(path: Path) -> list[Lap]:
    laps: list[Lap] = []
    shadow_laps: dict[tuple[str, float], Lap] = {}
    lap = None
    vehicle = None
    first_t = None
    try:
        file_time = datetime.strptime(stamp(path.name), "%Y%m%d_%H%M%S")
    except ValueError:
        file_time = None

    for row in read_records(path):
        if row.get("type") == "header":
            vehicle = row.get("veh_id")
            continue
        if row.get("stale") or (vehicle is not None and row.get("veh_id") not in (None, vehicle)):
            continue
        t = _opt_num(row.get("ge_t"))
        if t is None:
            continue
        if first_t is None:
            first_t = t
        event = row.get("event")
        if lap is not None:
            lap.end_t = max(lap.end_t, t)
        if event == "route":
            why = row.get("why")
            dest = _point(row, "dest")
            remaining = _remaining(row.get("remaining"))
            same_dest = lap is not None and dest is not None and _distance(lap.destination, dest) <= 150
            start = _point(row, "start")
            if why == "reset":
                lap = None
            if (start is not None and dest is not None
                    and (why in ("first", "dest", "reset") or (why == "run" and not same_dest))):
                name = row.get("dest_name")
                try:
                    wall_time = file_time + timedelta(seconds=t - first_t) if file_time else None
                except OverflowError:
                    wall_time = None
                lap = Lap(path, t, wall_time, start, dest, name if isinstance(name, str) else "", remaining, t)
                laps.append(lap)
            elif why == "run" and lap is not None and same_dest and remaining is not None:
                lap.distances.append((lap.end_t, remaining))
        if lap is not None:
            if event == "stopped":
                reason = row.get("reason")
                lap.stops.append(reason if isinstance(reason, str) and reason else "unknown")
            if (event == "reset" or (event == "stopped" and row.get("reason") == "reset")
                    or (event == "w_stop" and row.get("why") == "reset")):
                lap = None
                continue
            if (driver := _driver(row)) is not None:
                lap.drivers.add(driver)
            if event in ("path", "w_path"):
                remaining = _remaining(row.get("goal_dist"))
                if remaining is not None:
                    lap.distances.append((lap.end_t, remaining))
            elif event == "pass" and row.get("phase") in (None, "done"):
                lap.passes += 1
            elif event == "w_pass":
                watch, car_t = row.get("watch"), _opt_num(row.get("t"))
                if isinstance(watch, str) and car_t is not None:
                    shadow_laps[watch, car_t] = lap
            elif event is None:
                speed = _remaining(row.get("speed"))
                if speed is not None:
                    lap.speed_sum += speed
                    lap.speed_count += 1
    if shadow_laps:
        for overtake in analyse_overtakes(path).overtakes:
            lap = shadow_laps.get((overtake.watch, overtake.t_cross))
            if lap is not None:
                lap.passes += 1
    return laps


def group_laps(laps: list[Lap]) -> list[list[Lap]]:
    """Use each group's first lap as its geographic reference."""
    groups: list[list[Lap]] = []
    for lap in sorted(laps, key=lambda x: (x.start_time or datetime.max, str(x.file), x.start_t)):
        for group in groups:
            first = group[0]
            if _distance(first.destination, lap.destination) <= 150 and _distance(first.start, lap.start) <= 300:
                group.append(lap)
                break
        else:
            groups.append([lap])
    return groups


def comparison(laps: list[Lap]) -> tuple[float, float, float, int] | None:
    measured = [(lap, m) for lap in laps if (m := lap.progress) is not None and m > 0]
    if len(measured) < 2:
        return None
    distance = min(m for _, m in measured)
    times = [t for lap, _ in measured if (t := lap.time_to(distance)) is not None]
    return (distance, min(times), median(times), len(times)) if len(times) == len(measured) else None


def _fmt(value: float | None) -> str:
    return "?" if value is None else f"{value:.1f}"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", nargs="+", type=Path, help="JSONL log files or directories")
    args = parser.parse_args(argv)
    for path in args.paths:
        if not path.exists():
            parser.error(f"not found: {path}")
    files = dict.fromkeys(path.resolve() for path in select(args.paths, every=True, since=None))
    groups = group_laps([lap for path in files for lap in read_laps(path)])
    if not groups:
        print("No Earth route laps found.")
    for i, laps in enumerate(groups, 1):
        first = laps[0]
        lat, lon = first.destination
        print(f"Route {i}  {first.name} ({lat:.6f}, {lon:.6f})")
        print("File | Start time | Drivers | Duration (s) | Progress (m) | Mean speed (m/s) | Passes | Stops | Completed")
        for lap in laps:
            start = str(lap.start_time) if lap.start_time else f"GE {lap.start_t:.3f} s"
            completed = {None: "?", True: "yes", False: "no"}[lap.completed]
            drivers = "+".join(sorted(lap.drivers)) or "-"
            stops = ", ".join(lap.stops) or "-"
            print(f"{lap.file.name} | {start} | {drivers} | {_fmt(lap.duration)} | {_fmt(lap.progress)} | "
                  f"{_fmt(lap.mean_speed)} | {lap.passes} | {stops} | {completed}")
        common = comparison(laps)
        if common is not None:
            distance, best, middle, count = common
            print(f"Common progress {distance:.1f} m | best {best:.1f} s | median {middle:.1f} s ({count}/{len(laps)} laps)")
        else:
            print("Common progress comparison unavailable.")
        print()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
