"""Lateral maneuver reports from synthetic JSONL logs."""

import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest

from brain.acceptance.maneuvers import main


def write_log(path, rows):
    path.write_text("invalid JSON\n" + "".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")
    return path


def maneuver(t, peak, **fields):
    return {"event": "maneuver", "ge_t": t, "lat_peak": peak,
            "kind": "lane_entry", "why": "oncoming", **fields}


class ManeuverReportTests(unittest.TestCase):
    def report(self, *paths):
        stdout = io.StringIO()
        with contextlib.redirect_stdout(stdout):
            self.assertEqual(main([str(path) for path in paths]), 0)
        return stdout.getvalue()

    def test_summarizes_each_kind_and_reports_the_ten_worst_across_files(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            first = write_log(folder / "first.jsonl", [maneuver(i, i) for i in range(1, 12)])
            write_log(folder / "second.jsonl", [maneuver(12, 12, kind="pass_back", why="gap",
                                                        ttc0=4.5, aim_jump=1.2)])
            output = self.report(folder, first)
        self.assertIn("lane_entry | 11 | 6.00 | 10.00 | 11.00", output)
        self.assertIn("pass_back | 1 | 12.00 | 12.00 | 12.00", output)
        worst = output.splitlines()[-10:]
        self.assertEqual(worst[0], "second.jsonl | 12.000 | pass_back | gap | 4.50 | 1.20 | 12.00")
        self.assertEqual(worst[-1], "first.jsonl | 3.000 | lane_entry | oncoming | - | - | 3.00")
        self.assertEqual([float(row.split(" | ")[-1]) for row in worst], list(range(12, 2, -1)))

    def test_skips_legacy_profiling_and_invalid_events(self):
        with tempfile.TemporaryDirectory() as directory:
            path = write_log(Path(directory) / "old.jsonl", [
                {"event": "maneuver", "move": "m3", "ge_t": 1},
                maneuver(2, float("nan")),
                maneuver(3, -1),
                maneuver(None, 3),
                maneuver(4, 25, event="sample"),
            ])
            self.assertEqual(self.report(path), "No lateral maneuver events found.\n")
