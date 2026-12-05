"""Self-tuning report from synthetic game log records."""

import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path

from brain.acceptance.tune import main, report_files, render
from tests.test_score import ev, header, write


def tune(t, what, **fields):
    """A tune event as fearless_tunestore logs it (no run id)."""
    return {"event": "tune", "ge_t": t, "ge_frame": int(t * 60), "what": what, **fields}


def change(t, name, old, new, why="bolder_ok", **f):
    return tune(t, "change", kind="stair", name=name, key="*", old=old, new=new, why=why, n=3, **f)


RECS = [
    header("0.4.12"),
    ev(0, "ai_start_sent"),
    tune(1, "start", drv="own", applied={"stand_wait_s": 3.0, "standoff_s": 2.0, "meet_free_gap": 0.6},
         tuned={"stand_wait_s": 3.0, "standoff_s": 2.0, "meet_free_gap": 0.6}),
    ev(2, "stand_sample", outcome="done"),
    change(5, "stand_wait_s", 3.0, 2.75),
    change(9, "stand_wait_s", 2.75, 2.0, why="contact"),
    tune(12, "change", kind="track", name="meet_free_gap", key="*", old=0.6, new=0.65, why="track", n=6, q=0.9),
    tune(20, "start", drv="own", applied={"stand_wait_s": 2.0, "standoff_s": 2.0, "meet_free_gap": 0.6},
         tuned={"stand_wait_s": 2.0, "standoff_s": 2.0, "meet_free_gap": 0.65}),
]


class TuneReportTest(unittest.TestCase):
    def report(self, recs):
        with tempfile.TemporaryDirectory() as folder:
            return report_files([write(folder, recs)])

    def test_params_start_changes_end(self):
        rep = self.report(RECS)
        self.assertEqual(rep["starts"], 2)
        wait = rep["params"]["stand_wait_s"]
        self.assertEqual((wait["start"], wait["end"]), (3.0, 2.0))
        self.assertEqual([(c["old"], c["new"], c["why"]) for c in wait["changes"]],
                         [(3.0, 2.75, "bolder_ok"), (2.75, 2.0, "contact")])
        gap = rep["params"]["meet_free_gap"]
        self.assertEqual((gap["start"], gap["end"], len(gap["changes"])), (0.6, 0.65, 1))
        self.assertEqual(gap["changes"][0]["q"], 0.9)
        self.assertEqual(rep["params"]["standoff_s"]["changes"], [])

    def test_reset_and_invalid_and_bad_lines(self):
        recs = [header("0.4.12"), tune(1, "invalid", why="parse"), change(2, "standoff_s", 2.0, 1.8),
                tune(3, "reset", ok=True)]
        with tempfile.TemporaryDirectory() as folder:
            path = write(folder, recs)
            with path.open("a", encoding="utf-8") as fh:
                fh.write('{"event":"tune", broken\n"tune" but not json\n')
            rep = report_files([path])
        self.assertEqual((rep["resets"], rep["invalid"]), (1, 1))
        p = rep["params"]["standoff_s"]
        self.assertEqual(p["start"], 2.0)
        self.assertIsNone(p["end"])
        self.assertEqual([c["kind"] for c in p["changes"]], ["stair", "reset"])

    def test_no_tune_events(self):
        rep = self.report([header("0.4.11"), ev(1, "ai_start_sent")])
        self.assertEqual(rep["params"], {})
        self.assertIn("no tune events", render(rep))

    def test_main_prints_text_and_json(self):
        with tempfile.TemporaryDirectory() as folder:
            path = write(folder, RECS)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(main([str(path)]), 0)
            self.assertIn("stand_wait_s: start 3, end 2, 2 changes", out.getvalue())
            self.assertIn("meet_free_gap: start 0.6, end 0.65, 1 changes", out.getvalue())
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(main([str(path), "--json"]), 0)
            self.assertEqual(json.loads(out.getvalue())["starts"], 2)

    def test_missing_path(self):
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            self.assertEqual(main([str(Path("/nonexistent/fd-logs"))]), 2)


if __name__ == "__main__":
    unittest.main()
