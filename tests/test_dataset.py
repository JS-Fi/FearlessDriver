"""brain.dataset: the training-table builder on synthetic logs."""

from __future__ import annotations

import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path
from typing import Any

from brain.acceptance.overtakes import analyse, clean_counts
from brain.dataset.__main__ import main
from brain.dataset.build import assign_split, build
from brain.dataset.schema import FEATURES
from tests.test_overtakes import synthetic

CAR = "sbr|vehicles/sbr/Test.pc|abcd1234"
PASS = FEATURES[("pass", 1)]
MEET = FEATURES[("meet", 1)]
NAME = "beamng_earth_20261204_120000.jsonl"


def header() -> dict[str, Any]:
    return {"type": "header", "jbeam": "sbr", "mod_version": "0.4.13"}


def profile(run: str = "r1", key: str = CAR) -> dict[str, Any]:
    return {"event": "profile", "run_id": run, "ge_t": 1.0, "key": key}


def dec(did: str, seq: int, act: str, x: dict[str, Any], run: str = "r1", kind: str = "pass", **kw: Any) -> dict[str, Any]:
    return {"event": "dec", "run_id": run, "ge_t": 10.0 + seq, "dv": 1, "kind": kind, "fv": 1, "did": did,
            "seq": seq, "tgt": "9", "gen": 1, "act": act, "why": "sight", "x": x, **kw}


def dec_out(did: str, run: str = "r1", **kw: Any) -> dict[str, Any]:
    return {"event": "dec_out", "run_id": run, "ge_t": 30.0, "did": did, "res": "done", "t_wait": 2.5,
            "t_man": 6.0, "gap": 1.2, "onc_t": 14.0, "dmg": 0.0, "why": None, **kw}


def sample(did: str, run: str = "r1", **kw: Any) -> dict[str, Any]:
    return {"event": "meet_sample", "run_id": run, "ge_t": 50.0, "did": did, "id": 7, "decision": "stop",
            "v_min": 0.5, "contact": False, "gap_min": 1.5, "holds": False, "dmg": 0.0, "dur": 4.0,
            "wait_s": 1.0, "bind": "gap", **kw}


def wx(ge_t: float, on: int = 1, **kw: Any) -> dict[str, Any]:
    return {"event": "wx", "run_id": False, "ge_t": ge_t, "on": on, "why": "change", **kw}


def write(d: str, recs: list[dict[str, Any] | str], name: str = NAME, tail: str = "\n") -> Path:
    p = Path(d) / name
    p.write_text("\n".join(r if isinstance(r, str) else json.dumps(r) for r in recs) + tail, encoding="utf-8")
    return p


class DatasetTest(unittest.TestCase):
    def rows(self, recs: list[dict[str, Any] | str], tail: str = "\n") -> tuple[list[dict[str, Any]], dict[str, Any]]:
        with tempfile.TemporaryDirectory() as d:
            return build([write(d, recs, tail=tail)])

    def test_pass_wait_then_start_share_outcome(self) -> None:
        rows, man = self.rows([header(), profile(),
                               dec("p1", 1, "wait", {"v": 20.0, "vL": 10.0}),
                               dec("p1", 2, "start", {"v": 21.0, "vL": 10.0, "gapMode": 0}),
                               dec_out("p1")])
        self.assertEqual([r["source"] for r in rows], ["ai_pass", "ai_pass"])
        self.assertEqual([r["act"] for r in rows], ["wait", "start"])
        self.assertEqual({(r["res"], r["t_wait"], r["t_man"], r["gap"], r["onc_t"]) for r in rows},
                         {("done", 2.5, 6.0, 1.2, 14.0)})
        self.assertEqual(rows[0]["car"], CAR)
        self.assertEqual(rows[0]["session"], "20261204_120000")
        self.assertEqual(man["counts"]["by_res"], {"done": 2})
        self.assertNotIn("no_outcome", man["rejects"])
        self.assertEqual(len({r["row_id"] for r in rows}), 2)

    def test_missing_feature_is_none_zero_stays_zero(self) -> None:
        rows, _ = self.rows([header(), dec("p1", 1, "start", {"v": 0, "gapMode": 0, "okB": 1})])
        x = dict(zip(PASS, rows[0]["x"]))
        self.assertEqual(x["v"], 0)
        self.assertIsNotNone(x["v"])
        self.assertEqual(x["gapMode"], 0)
        self.assertEqual(x["okB"], 1)
        self.assertIsNone(x["vL"])
        self.assertEqual(len(rows[0]["x"]), len(PASS))

    def test_bad_and_extra_features_counted(self) -> None:
        rows, man = self.rows([header(), dec("p1", 1, "start", {"v": "fast", "vL": True, "wat": 3.0})])
        x = dict(zip(PASS, rows[0]["x"]))
        self.assertIsNone(x["v"])
        self.assertIsNone(x["vL"])
        self.assertEqual(man["rejects"]["bad_feature"], 2)
        self.assertEqual(man["rejects"]["extra_feature:wat"], 1)

    def test_unknown_versions_rejected_with_reason(self) -> None:
        bad_fv = dec("p2", 1, "start", {"v": 1.0})
        bad_fv["fv"] = 2
        bad_dv = dec("p3", 1, "start", {"v": 1.0})
        bad_dv["dv"] = 9
        rows, man = self.rows([header(), bad_fv, bad_dv, dec_out("p2"), dec_out("p3")])
        self.assertEqual(rows, [])
        self.assertEqual(man["rejects"], {"unknown_dv": 1, "unknown_fv": 1})  # their outcomes are not orphans

    def test_orphan_outcome_and_missing_outcome(self) -> None:
        rows, man = self.rows([header(), dec("p1", 1, "wait", {"v": 1.0}), dec("p1", 2, "wait", {"v": 2.0}),
                               dec_out("p9")])
        self.assertEqual([r["res"] for r in rows], [None, None])
        self.assertEqual(man["rejects"], {"no_outcome": 1, "orphan_outcome": 1})  # once per did, not per row

    def test_meet_row_gets_sample_outcome_and_needless(self) -> None:
        rows, man = self.rows([header(), profile(),
                               dec("m1", 1, "stop", {"v": 8.0, "hold": 1}, kind="meet", why="narrow_stop"),
                               sample("m1"), dec("m2", 1, "go", {"v": 9.0}, kind="meet", why="free")])
        a, b = rows
        self.assertEqual(a["source"], "ai_meet")
        self.assertEqual((a["decision"], a["v_min"], a["contact"], a["gap_min"], a["bind"]),
                         ("stop", 0.5, False, 1.5, "gap"))
        self.assertEqual(a["needless"], "gap")  # stopped (v_min < 5 m/s), no contact, gap_min >= 0.8
        self.assertEqual(len(a["x"]), len(MEET))
        self.assertIsNone(b["decision"])
        self.assertEqual(man["rejects"]["no_outcome"], 1)
        self.assertEqual(man["rejects"]["extra_feature:hold"], 1)
        self.assertEqual(man["counts"]["needless"], {"gap": 1})

    def test_meet_needless_fits_uses_drop_record(self) -> None:
        fits = {"event": "meet", "run_id": "r1", "ge_t": 49.0, "phase": "drop", "reason": "fits", "id": 7}
        rows, _ = self.rows([header(), dec("m1", 1, "stop", {"v": 8.0}, kind="meet"), fits,
                             sample("m1", gap_min=0.1, holds=True)])
        self.assertEqual(rows[0]["needless"], "fits")

    def test_bad_json_and_truncated_tail_counted(self) -> None:
        rows, man = self.rows([header(), "{not json", dec("p1", 1, "start", {"v": 1.0}),
                               '{"event": "dec_out", "run_id": "r1", "did": "p1", "res": "do'], tail="")
        self.assertEqual(len(rows), 1)
        self.assertEqual(man["rejects"], {"bad_json": 1, "no_outcome": 1, "truncated_tail": 1})

    def test_no_did_counted(self) -> None:
        d = dec("p1", 1, "start", {"v": 1.0})
        del d["did"]
        out = dec_out("p1")
        del out["did"]
        rows, man = self.rows([header(), d, out])
        self.assertEqual(rows, [])
        self.assertEqual(man["rejects"], {"no_did": 2})

    def test_same_did_in_two_runs_stays_separate(self) -> None:
        rows, _ = self.rows([header(), profile("r1", CAR), profile("r2", "sbr|vehicles/sbr/Other.pc|ffff0000"),
                             dec("p1", 1, "start", {"v": 1.0}, run="r1"), dec("p1", 1, "start", {"v": 2.0}, run="r2"),
                             dec_out("p1", run="r1", res="done"), dec_out("p1", run="r2", res="abort")])
        self.assertEqual([(r["run_id"], r["res"], r["car"].split("|")[1].split("/")[-1]) for r in rows],
                         [("r1", "done", "Test.pc"), ("r2", "abort", "Other.pc")])
        self.assertEqual(len({r["row_id"] for r in rows}), 2)

    def test_car_falls_back_to_any_profile_key_then_header(self) -> None:
        rows, _ = self.rows([header(), dec("p1", 1, "start", {"v": 1.0}), profile("r9")])
        self.assertEqual(rows[0]["car"], CAR)  # the profile of another run, seen later: any key in the file
        rows, _ = self.rows([header(), dec("p1", 1, "start", {"v": 1.0})])
        self.assertEqual(rows[0]["car"], "sbr")

    def test_build_twice_is_byte_identical(self) -> None:
        recs = [header(), profile(), dec("p1", 1, "start", {"v": 1.0}), dec_out("p1")] + synthetic()[1:]
        with tempfile.TemporaryDirectory() as d, tempfile.TemporaryDirectory() as o1, tempfile.TemporaryDirectory() as o2:
            p = write(d, recs)
            for out in (o1, o2):
                with contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(main([str(p), "--out", out]), 0)
            for name in ("rows.jsonl", "manifest.json"):
                self.assertEqual((Path(o1) / name).read_bytes(), (Path(o2) / name).read_bytes())
            self.assertTrue((Path(o1) / "rows.jsonl").read_text().strip())

    def test_split_never_puts_a_group_in_both(self) -> None:
        rows = [{"session": f"s{i % 7}", "car": f"c{i % 2}"} for i in range(60)]
        assign_split(rows, 0.2)
        groups = {(r["session"], r["car"]): set() for r in rows}
        for r in rows:
            groups[(r["session"], r["car"])].add(r["split"])
        self.assertTrue(all(len(s) == 1 for s in groups.values()))
        n_val = sum(1 for s in groups.values() if s == {"val"})
        self.assertEqual(n_val, -(-len(groups) // 5))  # ceil(0.2 * n)
        one = [{"session": "s", "car": "c"}]
        assign_split(one, 0.2)
        self.assertEqual(one[0]["split"], "train")

    def test_hand_rows_from_shadow(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            p = write(d, [header(), profile("r1")] + synthetic()[1:])
            rows, man = build([p])
            res = analyse(p)
            clean, _ = clean_counts(res.overtakes)
        hp = [r for r in rows if r["source"] == "hand_pass"]
        hs = [r for r in rows if r["source"] == "hand_skip"]
        self.assertEqual(len(hp), 1)
        self.assertEqual((hp[0]["tgt"], hp[0]["act"], hp[0]["ai_verdict"], hp[0]["fsrc"]), ("car1", "start", "sight", "w_pass"))
        self.assertTrue(hp[0]["clean"])
        self.assertTrue(hp[0]["too_cautious"])  # clean pass the AI refused ("sight")
        x = dict(zip(PASS, hp[0]["x"]))
        self.assertEqual((x["v"], x["sight"], x["need"], x["needSpawn"]), (20.0, 80.0, 120.0, 150.0))
        self.assertIsNone(x["marginA"])
        self.assertEqual([(r["tgt"], r["act"], r["ai_verdict"]) for r in hs], [("car2", "wait", "pass")])
        self.assertEqual(man["counts"]["hand_pass"]["clean"], clean)  # matches the overtakes report
        self.assertEqual(man["counts"]["too_cautious"], 1)

    def test_wx_columns_follow_the_latest_wx_in_file_order(self) -> None:
        rows, _ = self.rows([header(), profile(),
                             dec("p1", 1, "wait", {"v": 1.0}),  # before any wx: missing
                             wx(5.0, rain=0.2, snow=0.0, tempC=7.5, code=61),
                             dec("p1", 2, "start", {"v": 2.0}),
                             wx(20.0, rain=0.6, snow=0.1, tempC=-1.5, code=71),
                             dec("m1", 1, "stop", {"v": 8.0}, kind="meet"),
                             wx(40.0, on=0),
                             dec("m2", 1, "go", {"v": 9.0}, kind="meet")])
        cols = [(r["wx_on"], r["wx_rain"], r["wx_snow"], r["wx_tempC"], r["wx_code"]) for r in rows]
        self.assertEqual(cols, [(None, None, None, None, None), (1, 0.2, 0.0, 7.5, 61), (1, 0.6, 0.1, -1.5, 71),
                                (0, None, None, None, None)])

    def test_wx_columns_missing_without_wx_events(self) -> None:
        rows, _ = self.rows([header(), dec("p1", 1, "start", {"v": 1.0})])
        self.assertEqual([k for k in rows[0] if k.startswith("wx_")],
                         ["wx_on", "wx_rain", "wx_snow", "wx_tempC", "wx_code"])
        self.assertTrue(all(rows[0][k] is None for k in rows[0] if k.startswith("wx_")))

    def test_wx_columns_on_hand_rows_by_ge_t(self) -> None:
        recs = synthetic()
        recs.insert(2, wx(0.5, rain=0.1, code=3))  # before car1's verdicts (ge_t 10..14)
        recs.insert(30, wx(40.05, rain=0.9, code=65))  # just before car2's verdict at ge_t 40.1
        with tempfile.TemporaryDirectory() as d:
            rows, _ = build([write(d, recs)])
        hp = [r for r in rows if r["source"] == "hand_pass"][0]
        hs = [r for r in rows if r["source"] == "hand_skip"][0]
        self.assertEqual((hp["wx_on"], hp["wx_rain"], hp["wx_code"]), (1, 0.1, 3))
        self.assertEqual((hs["wx_on"], hs["wx_rain"], hs["wx_code"]), (1, 0.9, 65))

    def test_hand_pass_taken_by_ai_verdict_is_not_too_cautious(self) -> None:
        recs = synthetic()
        for r in recs:
            if r.get("event") == "w_pass" and r.get("lead", {}).get("id") == "car1":
                r["verdict"] = "pass"
        with tempfile.TemporaryDirectory() as d:
            rows, man = build([write(d, recs)])
        hp = [r for r in rows if r["source"] == "hand_pass"][0]
        self.assertFalse(hp["too_cautious"])
        self.assertEqual(man["counts"]["too_cautious"], 0)

    def test_cli_no_write_prints_report(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            p = write(d, [header(), dec("p1", 1, "start", {"v": 1.0}), dec_out("p1")])
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(main([str(p), "--no-write", "--out", str(Path(d) / "x")]), 0)
            self.assertFalse((Path(d) / "x").exists())
        self.assertIn("ai_pass 1", out.getvalue())
        self.assertIn("res: done 1", out.getvalue())


if __name__ == "__main__":
    unittest.main()
