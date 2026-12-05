"""Repeat route reports from synthetic Earth JSONL logs."""

import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from brain.acceptance.laps import comparison, group_laps, main, read_laps


def event(ge_t, name, **fields):
    return {"ge_t": ge_t, "event": name, **fields}


def route(t, **fields):
    return event(t, "route", **{
        "dest_lat": 60.01, "dest_lon": 24.0, "dest_name": "Hill",
        "start_lat": 60.0, "start_lon": 24.0, "remaining": 500, "why": "first", **fields,
    })


def write(path: Path, rows) -> Path:
    path.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")
    return path


def test_repeat_laps_use_geographic_coordinates_and_common_progress(tmp_path, capsys):
    first = write(tmp_path / "earth_20261205_120000.jsonl", [
        {"type": "header", "veh_id": 1},
        route(100, why="first", ge_state="manual"),
        route(100, why="run", ge_state="starting", drv="own"),
        {"ge_t": 101, "speed": 10, "x": 4, "y": 2},
        event(104, "path", goal_dist=400),
        event(105, "pass", phase="start"),
        event(106, "pass", phase="done"),
        {"ge_t": 107, "speed": 30},
        event(108, "path", goal_dist=300),
        event(109, "stopped", reason="reset", stale=True),
        event(110, "stopped", reason="reset"),
        route(111, why="reset", ge_state="manual", drv="own", x=10_004, y=-9_998, start_lat=60.001,
              dest_lat=60.0105),
        event(116, "w_path", goal_dist=350),
        event(121, "w_path", goal_dist=30),
        event(123, "w_stop", why="reset"),
        {"ge_t": 125, "speed": 10},
    ])
    other = write(tmp_path / "earth_20261205_130000.jsonl", [
        route(300, why="run", ge_state="starting", drv="game", start_lat=60.003),
        event(308, "path", goal_dist=50),
        {"ge_t": 310, "speed": 20},
    ])
    laps = read_laps(first)
    groups = group_laps(read_laps(other) + laps)
    assert groups == [laps, read_laps(other)]
    own, manual = laps
    assert (own.drivers, own.duration, own.progress, own.mean_speed, own.passes) == ({"manual", "own"}, 10, 200, 20, 1)
    assert own.stops == ["reset"]
    assert own.completed is False
    assert (manual.drivers, manual.duration, manual.progress, manual.completed) == ({"manual"}, 12, 470, True)
    assert (groups[1][0].drivers, groups[1][0].duration, groups[1][0].completed) == ({"ai"}, 10, False)
    assert comparison(laps) == (200, 5.78125, 6.890625, 2)

    assert main([str(other), str(tmp_path)]) == 0
    output = capsys.readouterr().out
    assert output.count(" | manual+own | ") == 1
    assert "2026-12-05 12:00:11 | manual" in output
    assert "Common progress 200.0 m | best 5.8 s | median 6.9 s (2/2 laps)" in output


def test_run_refreshes_remaining_only_for_the_same_destination(tmp_path):
    path = write(tmp_path / "laps.jsonl", [
        route(0),
        event(4, "path", goal_dist=400),
        route(10, why="run", dest_lat=60.011, remaining=150),
        event(15, "path", goal_dist=160),
        route(20, why="run", dest_lat=60.02, remaining=5),
        route(30, why="reset", dest_lat=60.02, remaining=700),
        event(34, "stopped", veh_id=2, reason="unloaded"),
        route(40, why="dest", dest_lat=60.02, remaining=600),
    ])
    laps = read_laps(path)
    assert [lap.duration for lap in laps] == [20, 10, 10, 0]
    assert [lap.progress for lap in laps] == [350, 0, 0, 0]
    assert [lap.completed for lap in laps] == [False, True, False, False]
    assert laps[0].distances == [(4, 400), (10, 150), (15, 160)]
    assert laps[2].stops == ["unloaded"]


def test_takeover_and_ai_restart_stay_in_the_same_lap(tmp_path, capsys):
    path = write(tmp_path / "laps.jsonl", [
        route(100, why="run", ge_state="starting", drv="game"),
        event(102, "path", goal_dist=400, ge_state="driving", drv="game"),
        event(103, "stopped", reason="takeover"),
        event(104, "w_pass", t=1, watch="w-1", across=1, verdict="pass",
              lead={"id": "car1", "v": 10}, ge_state="manual", drv="game"),
        event(105, "w_tr_car", t=2, watch="w-1", cars=[{"id": "car1", "s": -8, "class": "behind"}]),
        event(106, "w_stop", t=3, watch="w-1", why="run"),
        route(107, why="run", start_lat=60.003, remaining=200, ge_state="starting", drv="game"),
        event(110, "path", goal_dist=30, ge_state="driving", drv="game"),
    ])
    lap, = read_laps(path)
    assert lap.drivers == {"ai", "manual"}
    assert lap.stops == ["takeover"]
    assert (lap.duration, lap.progress, lap.passes, lap.completed) == (10, 470, 1, True)
    # Pass a direct file path because this synthetic filename has no timestamp.
    assert main([str(path)]) == 0
    assert " | ai+manual | 10.0 | 470.0 | ? | 1 | takeover | yes" in capsys.readouterr().out


def test_shadow_pass_requires_an_actual_overtake(tmp_path):
    def verdict(t, lead, across):
        return event(t + 100, "w_pass", t=t, watch="w-1", across=across, verdict="pass",
                     lead={"id": lead, "v": 10})

    path = write(tmp_path / "laps.jsonl", [
        route(100, ge_state="manual"),
        verdict(1, "car1", 1),
        verdict(2, "car1", -1),
        event(103, "w_tr_car", t=3, watch="w-1", cars=[{"id": "car1", "s": -8, "class": "behind"}]),
        verdict(4, "car2", 1),
        event(105, "w_stop", t=5, watch="w-1", why="reset"),
        route(105, why="reset"),
    ])
    assert [lap.passes for lap in read_laps(path)] == [1, 0]


class _Capture:
    """Minimal stand-in for pytest's capsys: captures stdout until closed."""

    def __init__(self):
        self.buf = io.StringIO()
        self._cm = contextlib.redirect_stdout(self.buf)
        self._cm.__enter__()

    def readouterr(self):
        out = self.buf.getvalue()
        self.buf.seek(0)
        self.buf.truncate()
        return SimpleNamespace(out=out)

    def close(self):
        self._cm.__exit__(None, None, None)


class LapsTest(unittest.TestCase):
    """Runs the module's test functions under unittest (the project's runner)."""

    def _run(self, fn, capture=False):
        with tempfile.TemporaryDirectory() as d:
            if not capture:
                fn(Path(d))
                return
            cap = _Capture()
            try:
                fn(Path(d), cap)
            finally:
                cap.close()

    def test_repeat_laps(self):
        self._run(test_repeat_laps_use_geographic_coordinates_and_common_progress, capture=True)

    def test_run_refreshes_remaining(self):
        self._run(test_run_refreshes_remaining_only_for_the_same_destination)

    def test_takeover_same_lap(self):
        self._run(test_takeover_and_ai_restart_stay_in_the_same_lap, capture=True)

    def test_shadow_pass(self):
        self._run(test_shadow_pass_requires_an_actual_overtake)


if __name__ == "__main__":
    unittest.main()
