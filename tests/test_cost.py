"""Cost reports from synthetic JSONL logs."""

import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest

from brain.acceptance.cost import main


def cost(driver, side, ge_frame, frames, fps, slow, very_slow, **sections):
    return {"event": "cost", "driver": driver, "side": side, "ge_frame": ge_frame,
            "frames": frames, "fps": fps, "over_33_ms": slow, "over_66_ms": very_slow,
            "sections": {name: {"total_ms": total, "max_ms": peak}
                         for name, (total, peak) in sections.items()}}


class CostReportTests(unittest.TestCase):
    def test_summarizes_each_file_driver_and_side_with_frame_weighted_costs(self):
        own = cost("own", "veh", 100, 100, 45, 20, 2, drive=(300, 11), probe=(220, 14))
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            path = folder / "first.jsonl"
            rows = [
                own,
                own,  # retried batch
                cost("own", "veh", 110, 10, 15, 5, 3, probe=(10, 3)),
                cost("own", "ge", 110, 10, 20, 4, 1, log_write=(20, 9)),
                cost("manual", "veh", 120, 10, 70, 0, 0, frame=(1, 0.2)),
                {"event": "cost", "driver": "manual", "side": "veh", "frames": 0},
            ]
            path.write_text("invalid JSON\n" + "".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")
            (folder / "second.jsonl").write_text(json.dumps(cost("game AI", "ge", 100, 10, 55, 1, 0)),
                                                encoding="utf-8")
            stdout = io.StringIO()
            with contextlib.redirect_stdout(stdout):
                self.assertEqual(main([str(folder), str(path)]), 0)

        output = stdout.getvalue()
        self.assertIn("first.jsonl | own | veh | 110 frames in 2 windows", output)
        self.assertIn("Median window FPS 30.00 | Frames >33 ms 22.73% | Frames >66 ms 4.55%", output)
        self.assertIn("drive | 2.73 | 11.00\nprobe | 2.09 | 14.00", output)
        self.assertIn("first.jsonl | own | ge | 10 frames in 1 windows", output)
        self.assertIn("log_write | 2.00 | 9.00", output)
        self.assertIn("first.jsonl | manual | veh | 10 frames in 1 windows", output)
        self.assertIn("Median window FPS 70.00", output)
        self.assertIn("second.jsonl | game AI | ge | 10 frames in 1 windows", output)
