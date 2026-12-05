"""Bend report from synthetic game log records."""

import contextlib
import io
import json
import tempfile
import unittest

from brain.acceptance.bends import main, report_files
from tests.test_score import KEY, ev, header, write


def bend(t, **fields):
    return ev(t, "bend", **{"surf": "ASPHALT", "slid": False, "v_pred": 20,
                          "v_min": 20, "ay_max": 4, **fields})


class BendsTest(unittest.TestCase):
    def test_groups_by_car_and_entry_surface_with_raw_ratios(self):
        records = [
            header(), ev(0, "profile", key=KEY),
            bend(1, v_min=16, ay_max=3, peak_at=0.8, brake_len=4, len=25),
            bend(2, v_min=18, v_pred=15, ay_max=5, peak_at=0.2, slid=True, brake_len=0, len=20),
            bend(3, v_min=24, v_pred=24, ay_max=7, peak_at=0.5, slid=True, brake_len=8, len=30),
            bend(4, surf="DIRT_DUSTY", v_min=10),
        ]
        other = [dict(header(), jbeam="pickup"), bend(1)]
        with tempfile.TemporaryDirectory() as folder:
            paths = [write(folder, records), write(folder, other, "second.jsonl")]
            rows = {(row["car"], row["surf"]): row for row in report_files(paths)}
        self.assertEqual(len(rows), 3)
        asphalt = rows[KEY, "ASPHALT"]
        self.assertEqual((asphalt["n"], asphalt["n_slid"], asphalt["lower_bound_n"]), (3, 2, 1))
        self.assertEqual(asphalt["v_min_med"], 18)
        self.assertAlmostEqual(asphalt["v_min_p10"], 16.4)
        self.assertEqual(asphalt["v_pred_med"], 20)
        self.assertAlmostEqual(asphalt["v_pred_p10"], 16)
        self.assertEqual(asphalt["brake_len_med"], 4)
        self.assertEqual(asphalt["len_med"], 25)
        self.assertEqual(asphalt["ay_med"], 5)
        self.assertEqual(asphalt["slid_ratios"], [1.2, 1])
        self.assertAlmostEqual(asphalt["slid_ratio_med"], 1.1)
        self.assertAlmostEqual(asphalt["slid_ratio_p10"], 1.02)
        self.assertEqual(asphalt["lower_bound_ratios"], [0.8])
        self.assertEqual(asphalt["lower_bound_ratio_med"], 0.8)
        self.assertEqual(asphalt["lower_bound_ratio_p10"], 0.8)
        self.assertNotIn("ratio_med", asphalt)
        self.assertEqual((asphalt["tightening_n"], asphalt["opening_n"]), (1, 1))
        self.assertEqual(rows[KEY, "DIRT_DUSTY"]["lower_bound_ratios"], [0.5])
        self.assertEqual(rows["pickup", "ASPHALT"]["lower_bound_ratios"], [1.0])

    def test_skips_malformed_records_and_keeps_bends_with_unknown_prediction(self):
        records = [
            header(), bend(1, slid="false"), bend(2, surf=[]), bend(3, v_min=True),
            bend(4, ay_max=10**400), bend(5, drv="profile"), bend("bad"),
            ev(6, "opp", slid=True),
            ev(7, "bend", slid=False), bend(8, v_pred=0, slid=True),
            bend(9, brake_len=[]), bend(10, len="unknown"),
        ]
        with tempfile.TemporaryDirectory() as folder:
            path = write(folder, records)
            with path.open("a", encoding="utf-8") as log:
                log.write("broken JSON\n[]\n")
            rows = {row["surf"]: row for row in report_files([path])}
        self.assertEqual(set(rows), {"ASPHALT", "?"})
        self.assertEqual(rows["?"]["lower_bound_n"], 1)
        self.assertEqual(rows["ASPHALT"]["n_slid"], 1)
        self.assertEqual(rows["ASPHALT"]["v_pred_med"], 0)
        for row in rows.values():
            self.assertIsNone(row["brake_len_med"])
            self.assertIsNone(row["len_med"])
            for label in ("slid", "lower_bound"):
                self.assertEqual(row[f"{label}_ratios"], [])
                self.assertIsNone(row[f"{label}_ratio_med"])
                self.assertIsNone(row[f"{label}_ratio_p10"])

    def test_cli_selects_latest_day_or_all_and_labels_lower_bounds(self):
        with tempfile.TemporaryDirectory() as folder:
            write(folder, [header(), bend(1)], "session_20261129_120000.jsonl")
            latest = write(folder, [header(), bend(1, slid=True)], "session_20261130_120000.jsonl")
            for paths, count in (([folder], 1), ([str(latest)], 1), ([folder, "--all"], 2)):
                with self.subTest(paths=paths), contextlib.redirect_stdout(io.StringIO()) as out:
                    self.assertEqual(main([*paths, "--json"]), 0)
                    self.assertEqual(json.loads(out.getvalue())["n"], count)
            with contextlib.redirect_stdout(io.StringIO()) as out:
                self.assertEqual(main([folder, "--all"]), 0)
            self.assertIn("1 lower bound", out.getvalue())
        self.assertIn("lower bound v_min/v_pred median 1.0", out.getvalue())
        self.assertIn("slid v_min/v_pred median 1.0", out.getvalue())


if __name__ == "__main__":
    unittest.main()
