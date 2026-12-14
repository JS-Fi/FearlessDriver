"""brain.dataset: the training-table builder on synthetic logs."""

from __future__ import annotations

import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path
from typing import Any
from unittest.mock import patch

from brain.acceptance.overtakes import analyse, clean_counts
from brain.dataset.__main__ import main
from brain.dataset import hand
from brain.dataset.build import assign_split, build, report
from brain.dataset.reader import read_log
from brain.dataset.schema import FEATURES, ROW_KEYS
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


def w_meet(did: str = "m1", watch: str = "w1", **kw: Any) -> dict[str, Any]:
    return {"event": "w_meet", "run_id": False, "ge_t": 60.0, "t": 55.5, "watch": watch, "id": 970, "did": did,
            "hw": 2.6, "own_w": 1.9, "onc_w": 1.8, "v0": 20.0, "onc_v0": 15.0, "d0": 210.0, "decision": "slow",
            "contact": False, "gap_min": 0.6, "gap_c": 0.7, "dmg": 0.0, "contact_dmg": False, "holds": True,
            "own_off": 0.9, "onc_off": 1.1, "v_min": 9.5, "wait_s": 0.0, "outcome": "passed", "dur": 12.0, **kw}


def wx(ge_t: float, on: int = 1, **kw: Any) -> dict[str, Any]:
    return {"event": "wx", "run_id": False, "ge_t": ge_t, "on": on, "why": "change", **kw}


def recover(ge_t: Any, phase: str, **kw: Any) -> dict[str, Any]:
    return {"event": "data_recover", "run_id": False, "ge_t": ge_t, "phase": phase, "why": "stopped", "retries": 1, **kw}


def mark(ge_t: Any, value: str = "good", drv: str = "player", **kw: Any) -> dict[str, Any]:
    return {"event": "mark", "run_id": False, "ge_t": ge_t, "value": value, "drv": drv, "state": "manual", **kw}


def write(d: str, recs: list[dict[str, Any] | str], name: str = NAME, tail: str = "\n") -> Path:
    p = Path(d) / name
    p.write_text("\n".join(r if isinstance(r, str) else json.dumps(r) for r in recs) + tail, encoding="utf-8")
    return p


class DatasetTest(unittest.TestCase):
    def rows(self, recs: list[dict[str, Any] | str], tail: str = "\n") -> tuple[list[dict[str, Any]], dict[str, Any]]:
        with tempfile.TemporaryDirectory() as d:
            return build([write(d, recs, tail=tail)])

    def test_explore_column_preserves_policy_and_missing_values(self) -> None:
        passing = {"k": 0.65, "u": 0.11}
        meeting = {"act": "go", "p": 0.33, "m": 10, "u": 0.51}
        rows, manifest = self.rows([header(),
                                    dec("p1", 1, "start", {}, explore=passing, pm="try"),
                                    dec("m1", 1, "slow", {}, kind="meet", explore=meeting),
                                    dec("p2", 1, "wait", {}, explore=False),
                                    dec("p3", 1, "wait", {})])
        self.assertEqual([row["explore"] for row in rows], [passing, meeting, False, None])
        self.assertEqual([row["pm"] for row in rows], ["try", None, None, None])
        self.assertEqual(manifest["builder_version"], 17)
        self.assertEqual([row["t"] for row in rows], [11.0, 11.0, 11.0, 11.0])
        self.assertEqual({row["mod"] for row in rows}, {"0.4.13"})

    def test_pass_flex_preserves_each_draw_and_counts_started_outcomes(self) -> None:
        refused = {"want": 60, "p": 1 / 6, "fit": [10, 35, 60], "got": 60}
        fallback = {"want": 60, "p": 1 / 6, "fit": [10], "got": 10}
        rule = {"p": 0.5, "fit": [10, 35], "got": 35}
        rows, man = self.rows([header(),
                               dec("p1", 1, "wait", {}, flex=refused),
                               dec("p1", 2, "start", {}, flex=fallback),
                               dec_out("p1", flex=fallback),
                               dec("p2", 1, "wait", {}, flex=rule),
                               dec("p3", 1, "wait", {})])
        self.assertEqual([row["flex"] for row in rows], [refused, fallback, rule, None])
        self.assertEqual(man["counts"]["by_flex_res"], {"10|done": 1})
        self.assertIn("ai pass flex m|res: 10|done 1", report(man))

    def test_meet_outcome_columns_act1_lost_hit_rule_and_old_rows_none(self) -> None:
        x = {name: 1.0 for name in MEET}
        rows, _ = self.rows([header(), profile(),
                             dec("m1", 1, "go", x, kind="meet"), dec("m2", 1, "go", x, kind="meet"),
                             sample("m1", act1="go", lost=2.35, hit=True, rule="stop"), sample("m2")])
        got = [{k: r[k] for k in ("act1", "lost", "hit", "rule")} for r in rows]
        self.assertEqual(got[0], {"act1": "go", "lost": 2.35, "hit": True, "rule": "stop"})
        self.assertEqual(got[1], {"act1": None, "lost": None, "hit": None, "rule": None})

    def test_pass_wait_then_start_share_outcome(self) -> None:
        rows, man = self.rows([header(), profile(),
                               dec("p1", 1, "wait", {"v": 20.0, "vL": 10.0}),
                               dec("p1", 2, "start", {"v": 21.0, "vL": 10.0, "gapMode": 0}),
                               dec_out("p1")])
        self.assertEqual([r["source"] for r in rows], ["ai_pass", "ai_pass"])
        self.assertEqual([r["act"] for r in rows], ["wait", "start"])
        self.assertEqual([r["t"] for r in rows], [11.0, 12.0])
        self.assertEqual({(r["res"], r["t_wait"], r["t_man"], r["gap"], r["onc_t"]) for r in rows},
                         {("done", 2.5, 6.0, 1.2, 14.0)})
        self.assertEqual(rows[0]["car"], CAR)
        self.assertEqual(rows[0]["session"], "20261204_120000")
        self.assertEqual(man["counts"]["by_res"], {"done": 2})
        self.assertNotIn("no_outcome", man["rejects"])
        self.assertEqual(len({r["row_id"] for r in rows}), 2)

    def test_optional_pass_columns_use_the_decision_and_its_outcome(self) -> None:
        opt = {"side": "left", "k": 1.0, "src": "draw", "p": 0.5}
        rows, _ = self.rows([header(), dec("p1", 1, "wait", {}, opt=opt, arm="draw", cand=[opt], dvDec=0),
                             dec("p1", 2, "start", {}), dec("old", 1, "wait", {}),
                             dec_out("p1", side="left", gapS_min=0.6, tail_pred=3.0, dv0=10, dvDec=99)])
        columns = ("opt", "arm", "cand", "side", "gapS_min", "tail_pred", "dv0", "dvDec", "fault")
        self.assertEqual([list(r) for r in rows], [ROW_KEYS] * 3)
        self.assertEqual([tuple(r[k] for k in columns) for r in rows], [
            (opt, "draw", [opt], "left", 0.6, 3.0, 10, 0, None),
            (None, None, None, "left", 0.6, 3.0, 10, None, None),
            (None,) * len(columns),
        ])

    def test_level_column_is_the_decisions_level_or_none_for_an_old_log(self) -> None:
        rows, _ = self.rows([header(), dec("p1", 1, "wait", {}, level=120), dec("p1", 2, "start", {}, level=120),
                             dec("old", 1, "wait", {}), dec_out("p1")])
        self.assertEqual([list(r) for r in rows], [ROW_KEYS] * 3)
        self.assertEqual([r["level"] for r in rows], [120, 120, None])

    def test_a_0_4_23_log_gives_one_encounter_row_and_the_outcome_columns(self) -> None:
        # the shape the mod writes: dec rows with arm / mid / opt / cand, dec_out with the new measurements, then enc
        opt = {"side": "far", "k": 0.8, "tail": 0.5, "gapS": 0, "runT": 1.5, "src": "champ", "p": 1}
        x = {"v": 20, "vL": 15, "mode": "oncoming"}
        recs = [dict(header(), mod_version="0.4.23"), profile(),
                dec("p1", 1, "wait", x, arm="champ", mid="m7", opt=opt, cand=["far"], dvDec=4.0),
                dec("p1", 2, "start", x, arm="champ", mid="m7", opt=opt, cand=["far"], dvDec=5.0),
                dec_out("p1", side="far", gapS_min=0.9, tail_pred=2.5, dv0=6.5, dvDec=5.0),
                {"event": "enc", "run_id": "r1", "ge_t": 31.0, "arm": "champ", "mid": "m7", "opt": opt, "t0": 10.0,
                 "t1": 30.0, "end": "passed", "behind": 4.5, "starts": 1, "aborts": 0, "crash": False, "near": False}]
        encs: list[dict[str, Any]] = []
        with tempfile.TemporaryDirectory() as d:
            rows, man = build([write(d, recs)], encounters=encs)
        self.assertEqual((man["enc_rows"], man["enc_rejected"]), (1, 0))
        self.assertEqual(len(encs), 1)
        e = encs[0]
        self.assertEqual((e["run_id"], e["car"], e["mod"], e["arm"], e["mid"], e["opt"], e["end"]),
                         ("r1", CAR, "0.4.23", "champ", "m7", opt, "passed"))
        self.assertEqual((e["t0"], e["t1"], e["behind"], e["starts"], e["aborts"], e["crash"], e["near"]),
                         (10.0, 30.0, 4.5, 1, 0, False, False))
        self.assertEqual([(r["arm"], r["opt"], r["cand"], r["side"], r["gapS_min"], r["tail_pred"], r["dv0"], r["dvDec"])
                          for r in rows],
                         [("champ", opt, ["far"], "far", 0.9, 2.5, 6.5, dv) for dv in (4.0, 5.0)])

    def test_missing_feature_is_none_zero_stays_zero(self) -> None:
        rows, _ = self.rows([header(), dec("p1", 1, "start", {"v": 0, "gapMode": 0, "okB": 1})])
        x = dict(zip(PASS, rows[0]["x"]))
        self.assertEqual(x["v"], 0)
        self.assertIsNotNone(x["v"])
        self.assertEqual(x["gapMode"], 0)
        self.assertEqual(x["okB"], 1)
        self.assertIsNone(x["vL"])
        self.assertEqual(len(rows[0]["x"]), len(PASS))

    def test_pass_v2_appends_abilities_and_keeps_v1_rows(self) -> None:
        rows, manifest = self.rows([header(),
                                    dec("p1", 1, "wait", {"v": 20}),
                                    dec("p1", 2, "start", {"v": 21, "aAcc": 3.25, "aBrk": 6.75, "aLat": 8}, fv=2),
                                    dec("p2", 1, "wait", {"v": 12, "aAcc": 0}, fv=2),
                                    dec_out("p1"), dec_out("p2")])
        self.assertEqual([r["fv"] for r in rows], [1, 2, 2])
        self.assertEqual(len(rows[0]["x"]), len(PASS))
        self.assertEqual(rows[1]["x"][-3:], [3.25, 6.75, 8])
        self.assertEqual(rows[2]["x"][-3:], [0, None, None])
        self.assertEqual([r["res"] for r in rows], ["done", "done", "done"])
        self.assertEqual(manifest["features"]["pass:2"], PASS + ["aAcc", "aBrk", "aLat"])
        self.assertEqual(manifest["rejects"], {})

    def test_bad_and_extra_features_counted(self) -> None:
        rows, man = self.rows([header(), dec("p1", 1, "start", {"v": "fast", "vL": True, "wat": 3.0})])
        x = dict(zip(PASS, rows[0]["x"]))
        self.assertIsNone(x["v"])
        self.assertIsNone(x["vL"])
        self.assertEqual(man["rejects"]["bad_feature"], 2)
        self.assertEqual(man["rejects"]["extra_feature:wat"], 1)

    def test_unknown_versions_rejected_with_reason(self) -> None:
        bad_fv = dec("p2", 1, "start", {"v": 1.0})
        bad_fv["fv"] = 3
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

    def test_crash_knobs_kept_per_run_without_changing_the_rows(self) -> None:
        knobs = {"event": "crash_knobs", "run_id": "r1", "ge_t": 2.0, "why": "start", "min_gap": 4, "stand_wait_s": 3.0}
        base = [header(), profile(), dec("p1", 1, "start", {"v": 1.0}), dec_out("p1")]
        with tempfile.TemporaryDirectory() as d:
            raw = read_log(write(d, base[:2] + [knobs] + base[2:]))
            rows_with, _ = build([write(d, base[:2] + [knobs] + base[2:], name="a.jsonl")])
            rows_without, _ = build([write(d, base, name="a2.jsonl")])
        self.assertEqual(raw.knobs, {"r1": knobs})
        self.assertEqual(len(rows_with), len(rows_without))
        self.assertEqual([r["x"] if "x" in r else r for r in rows_with], [r["x"] if "x" in r else r for r in rows_without])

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
            for name in ("rows.jsonl", "enc.jsonl", "manifest.json"):
                self.assertEqual((Path(o1) / name).read_bytes(), (Path(o2) / name).read_bytes())
            self.assertTrue((Path(o1) / "rows.jsonl").read_text().strip())
            self.assertEqual((Path(o1) / "enc.jsonl").read_bytes(), b"")

    def test_encounters_validate_and_sort_into_the_contract_file(self) -> None:
        enc = {"event": "enc", "run_id": "r1", "t0": 400, "t1": 420, "arm": "rule", "mid": None, "opt": None,
               "end": "gone", "behind": 0, "starts": 0, "aborts": 0, "crash": False, "near": True}
        opt = {"side": "left", "src": "champ"}
        champ = dict(enc, arm="champ", mid="model", opt=opt, end="passed", starts=1, behind=10, onc_min=0.8, ttc_min="bad")
        invalid = [dict(enc, run_id={}), dict(enc, t1=399), dict(enc, starts=True), dict(enc, aborts=1.5),
                   dict(enc, opt=[]), dict(enc, opt={"p": float("nan")}), dict(enc, arm="other"),
                   dict(enc, crash=1), dict(enc, end="other"), dict(enc, behind=-1), dict(enc, mid=1)]
        fault_window = dict(enc, t0=370, t1=403)
        with tempfile.TemporaryDirectory() as d:
            late = write(d, [header(), dict(enc, t0=405)], name="beamng_earth_20261208_120000.jsonl")
            early = write(d, [header(), profile("r2", "other"), dict(champ, run_id="r2"), profile(),
                              dict(enc, t0=412), enc, fault_window, *invalid],
                          name="beamng_earth_20261207_170111.jsonl")
            out = Path(d) / "learn"
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(main([str(late), str(early), "--out", str(out), "--keep-faults"]), 0)
            rows = [json.loads(line) for line in (out / "enc.jsonl").read_text().splitlines()]
            man = json.loads((out / "manifest.json").read_text())

        self.assertEqual((man["enc_rows"], man["enc_rejected"]), (4, len(invalid) + 1))
        keys = "enc_id session file mod run_id car t0 t1 arm mid opt end behind starts aborts crash near gap_min ttc_min a_min onc_min".split()
        self.assertEqual([list(r) for r in rows], [keys] * 4)
        self.assertEqual([(r["session"], r["run_id"], r["t0"]) for r in rows], [
            ("20261207_170111", "r1", 400), ("20261207_170111", "r1", 412),
            ("20261207_170111", "r2", 400), ("20261208_120000", "r1", 405),
        ])
        self.assertEqual(len({r["enc_id"] for r in rows}), 4)
        self.assertEqual((rows[0]["car"], rows[0]["mod"], rows[0]["file"]), (CAR, "0.4.13", early.name))
        self.assertEqual((rows[2]["car"], rows[2]["mid"], rows[2]["opt"]), ("other", "model", opt))
        # q137c: the encounter surrogates pass through (a non-number becomes None, an absent one stays None)
        self.assertEqual((rows[2]["onc_min"], rows[2]["ttc_min"], rows[2]["a_min"]), (0.8, None, None))

    def test_encounter_fault_window_uses_ge_time_from_ge_t_and_ts(self) -> None:
        # t0 / t1 are the vehicle clock; the 20261207_170111 window 375..399 is GE time
        enc = {"event": "enc", "run_id": "r1", "arm": "rule", "mid": None, "opt": None, "end": "gone", "behind": 0,
               "starts": 0, "aborts": 0, "crash": False, "near": False}
        vehicle_clock_in_window = dict(enc, t0=380, t1=390, ts=390, ge_t=500)  # GE 490..500: kept
        ge_clock_in_window = dict(enc, t0=10, t1=20, ts=20, ge_t=395)  # GE 385..395: left out
        no_ts_defaults_to_t1 = dict(enc, t0=10, t1=20, ge_t=395)  # the same without ts
        no_ge_t_keeps_raw = dict(enc, t0=380, t1=390)  # raw 380..390: left out
        no_ge_t_raw_clear = dict(enc, t0=10, t1=20, ts=20)  # raw 10..20: kept
        encs: list[dict[str, Any]] = []
        with tempfile.TemporaryDirectory() as d:
            p = write(d, [header(), vehicle_clock_in_window, ge_clock_in_window, no_ts_defaults_to_t1,
                          no_ge_t_keeps_raw, no_ge_t_raw_clear], name="beamng_earth_20261207_170111.jsonl")
            _, man = build([p], encounters=encs)
        self.assertEqual((man["enc_rows"], man["enc_rejected"]), (2, 3))
        self.assertEqual([(e["t0"], e["t1"]) for e in encs], [(380, 390), (10, 20)])

    def test_fast_ambiguous_decisions_and_steep_gap_returns_stay(self) -> None:
        rows, man = self.rows([header(), dec("p", 1, "wait", {"v": 45}, why="horizon"),
                               dec("p", 2, "wait", {"v": 44}, why="rebuild"), dec("p", 3, "start", {"v": 47}),
                               dec_out("p", res="back", why="gap", dmg=500)])
        self.assertEqual(len(rows), 3)
        self.assertEqual([r["fault"] for r in rows], [None] * 3)
        self.assertEqual(man["faults"], {})

    def test_direct_diagnostic_requires_speed_and_a_pre_fix_version(self) -> None:
        recs = [dec("slow", 1, "wait", {"v": 30}, why="probe_budget"),
                dec("fast", 1, "wait", {"v": 20}, why="prep"),
                dec("fast", 2, "wait", {"v": 30.01}, why="probe_budget"), dec_out("fast"),
                dec("out", 1, "start", {"v": 45}), dec_out("out", v=45, why="probe_budget")]
        with patch("brain.dataset.faults.Q129_REASONS", {"probe_budget": "q129"}):
            rows, man = self.rows([header(), *recs])
            fixed, fixed_man = self.rows([dict(header(), mod_version="0.4.22"), *recs])
        self.assertEqual([r["did"] for r in rows], ["slow"])
        self.assertEqual(man["faults"], {"q129": 3})
        self.assertNotIn("orphan_outcome", man["rejects"])
        self.assertEqual(len(fixed), 4)
        self.assertEqual(fixed_man["faults"], {})


    def test_split_never_puts_a_group_in_both(self) -> None:
        rows = [{"source": "a", "session": f"s{i % 7}", "car": f"c{i % 2}"} for i in range(60)]
        assign_split(rows, 0.2)
        groups = {(r["session"], r["car"]): set() for r in rows}
        for r in rows:
            groups[(r["session"], r["car"])].add(r["split"])
        self.assertTrue(all(len(s) == 1 for s in groups.values()))
        n_val = sum(1 for r in rows if r["split"] == "val")
        self.assertIn(n_val, (12, 13, 14))  # about 0.2 of the 60 rows (groups of 4-5 rows)
        one = [{"source": "a", "session": "s", "car": "c"}]
        assign_split(one, 0.2)
        self.assertEqual(one[0]["split"], "train")

    def test_split_is_stratified_per_source_and_a_huge_group_stays_in_train(self) -> None:
        # source a: one 300-row group among 9 small ones; source b: ten equal groups; source c: one group only
        rows = [{"source": "a", "session": "big", "car": "c"} for _ in range(300)]
        rows += [{"source": "a", "session": f"s{i}", "car": "c"} for i in range(9) for _ in range(10)]
        rows += [{"source": "b", "session": f"s{i}", "car": "c"} for i in range(10) for _ in range(20)]
        rows += [{"source": "c", "session": "s0", "car": "c"} for _ in range(5)]
        assign_split(rows, 0.2)
        again = [dict(r) for r in rows]
        for r in again:
            r.pop("split")
        assign_split(again, 0.2)
        self.assertEqual([r["split"] for r in rows], [r["split"] for r in again])  # deterministic
        for source, n in (("a", 390), ("b", 200)):
            mine = [r for r in rows if r["source"] == source]
            val = sum(1 for r in mine if r["split"] == "val")
            self.assertGreater(val, 0, source)
            self.assertLessEqual(abs(val - 0.2 * n), 0.1 * n, f"{source}: {val} of {n}")
            by_group: dict[str, set[str]] = {}
            for r in mine:
                by_group.setdefault(r["session"], set()).add(r["split"])
            self.assertTrue(all(len(v) == 1 for v in by_group.values()), source)
        self.assertEqual({r["split"] for r in rows if r["source"] == "a" and r["session"] == "big"}, {"train"})
        self.assertEqual({r["split"] for r in rows if r["source"] == "c"}, {"train"})

    def test_build_split_counts_per_source(self) -> None:
        # three sessions' logs, each with its own meets: every source with >= 2 groups has val rows
        with tempfile.TemporaryDirectory() as d:
            files = []
            for i in range(5):
                recs = [header(), profile()]
                for j in range(4):
                    recs += [dec(f"m{j}", 1, "go", {"v": 8.0}, kind="meet", why="free"), sample(f"m{j}")]
                files.append(write(d, recs, name=f"beamng_earth_20261204_12000{i}.jsonl"))
            rows, man = build(files, 0.2)
        self.assertEqual(man["counts"]["by_source_split"], {"ai_meet|train": 16, "ai_meet|val": 4})

    def test_hand_meet_row_from_w_meet(self) -> None:
        unfinished = w_meet("m2", outcome="lost")
        dup = w_meet("m1")
        rows, man = self.rows([header(), profile(), wx(5.0, rain=0.3, code=61), w_meet(), unfinished, dup])
        hm = [r for r in rows if r["source"] == "hand_meet"]
        self.assertEqual(len(hm), 1)
        r = hm[0]
        self.assertEqual((r["kind"], r["fv"], r["fsrc"], r["tgt"], r["did"], r["watch"]), ("meet", 1, "w_meet", 970, "m1", "w1"))
        self.assertEqual((r["act"], r["why"], r["decision"], r["v_min"], r["contact"], r["gap_min"], r["holds"]),
                         ("slow", "hand", "slow", 9.5, False, 0.6, True))
        self.assertEqual((r["dur"], r["wait_s"], r["dmg"]), (12.0, 0.0, 0.0))
        self.assertEqual(r["car"], CAR)
        self.assertEqual((r["wx_on"], r["wx_rain"], r["wx_code"]), (1, 0.3, 61))
        x = dict(zip(MEET, r["x"]))
        self.assertEqual((x["v"], x["onc_v"], x["d"], x["hw"], x["own_w"], x["onc_w"]), (20.0, 15.0, 210.0, 2.6, 1.9, 1.8))
        # the AI's own knobs, caps and the outcome-only holds are not features of a hand meeting
        self.assertTrue(all(x[k] is None for k in MEET if k not in ("v", "onc_v", "d", "hw", "own_w", "onc_w")))
        self.assertEqual(len(r["x"]), len(MEET))
        self.assertEqual(man["counts"]["by_source"], {"hand_meet": 1})
        self.assertEqual(man["rejects"], {"w_meet_unfinished": 1, "dup_outcome": 1})

    def test_hand_meet_stop_and_contact_dmg(self) -> None:
        rows, _ = self.rows([header(), w_meet("m1", decision="stop", v_min=0.1, wait_s=3.0, gap_min=0.4,
                                              contact=False, contact_dmg=True, dmg=80.0),
                             w_meet("m2", decision="drive", v_min=19.0)])
        a, b = [r for r in rows if r["source"] == "hand_meet"]
        self.assertEqual((a["act"], a["contact"], a["dmg"], a["wait_s"]), ("stop", True, 80.0, 3.0))  # a real contact
        self.assertEqual(b["act"], "go")

    def test_hand_rows_from_shadow(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            p = write(d, [header(), profile("r1")] + synthetic()[1:])
            rows, man = build([p])
            res = analyse(p)
            clean, _ = clean_counts(res.overtakes)
        hp = [r for r in rows if r["source"] == "hand_pass"]
        hs = [r for r in rows if r["source"] == "hand_skip"]
        self.assertEqual(len(hp), 1)
        self.assertEqual({r["mod"] for r in hp + hs}, {"0.4.13"})
        self.assertEqual((hp[0]["tgt"], hp[0]["act"], hp[0]["ai_verdict"], hp[0]["fsrc"]), ("car1", "start", "sight", "w_pass"))
        self.assertTrue(hp[0]["clean"])
        self.assertTrue(hp[0]["too_cautious"])  # clean pass the AI refused ("sight")
        x = dict(zip(PASS, hp[0]["x"]))
        self.assertEqual((x["v"], x["sight"], x["need"], x["needSpawn"]), (20.0, 80.0, 120.0, 150.0))
        self.assertIsNone(x["marginA"])
        self.assertEqual([(r["tgt"], r["act"], r["ai_verdict"]) for r in hs], [("car2", "wait", "pass")])
        self.assertEqual(man["counts"]["hand_pass"]["clean"], clean)  # matches the overtakes report
        self.assertEqual(man["counts"]["too_cautious"], 1)

    def test_hand_rows_get_abilities_from_the_cars_envelope(self) -> None:
        power = {"event": "w_power", "run_id": False, "ge_t": 5.0, "veh_id": 7, "v": [17.5, 22.5], "a": [4.0, 3.0],
                 "n": [9, 9]}
        newer = dict(power, ge_t=11.5, a=[4.0, 2.0])
        other_car = dict(power, ge_t=6.0, veh_id=8, a=[9.0, 9.0])
        extra = {"veh_id": 7, "grip": 1.0, "stopA": 5.0}
        recs = [dict(r, **extra) if r.get("event") == "w_pass" else r for r in synthetic()]
        with tempfile.TemporaryDirectory() as d:
            rows, _ = build([write(d, [header(), profile(), power, other_car, newer] + recs[1:])])
        hp = [r for r in rows if r["source"] == "hand_pass"][0]
        hs = [r for r in rows if r["source"] == "hand_skip"][0]
        self.assertEqual((hp["fv"], hs["fv"]), (2, 2))
        x = dict(zip(FEATURES[("pass", 2)], hp["x"]))
        self.assertEqual(len(hp["x"]), len(FEATURES[("pass", 2)]))
        self.assertEqual((x["v"], x["aAcc"], x["aLat"], x["aBrk"]), (20.0, 3.0, 5.59, 5.0))  # v 20: halfway 4.0 -> 2.0

    def test_hand_rows_without_an_envelope_stay_fv1(self) -> None:
        recs = [dict(r, veh_id=7, grip=1.0, stopA=5.0) if r.get("event") == "w_pass" else r for r in synthetic()]
        with tempfile.TemporaryDirectory() as d:
            rows, _ = build([write(d, [header(), profile()] + recs[1:])])
        hp = [r for r in rows if r["source"] == "hand_pass"]
        self.assertEqual([(r["fv"], len(r["x"])) for r in hp], [(1, len(PASS))])

    def test_abilities_rebuild_the_envelope_the_way_the_ai_reads_it(self) -> None:
        env = hand.envelopes([(1.0, 7, [2.5, 7.5, 12.5], [3.0, 5.0, 4.0]), (9.0, 7, [2.5, 7.5, 12.5], [3.5, 5.5, 4.5])])
        rec = {"ge_t": 5.0, "veh_id": 7, "v": 7.5, "grip": 1.0, "stopA": 9.0}
        self.assertEqual(hand.abilities(rec, env), {"aAcc": 5.0, "aBrk": 5.59, "aLat": 5.59})  # older record
        self.assertEqual(hand.abilities({**rec, "ge_t": 9.5}, env)["aAcc"], 5.5)  # the newest record
        self.assertEqual(hand.abilities({**rec, "grip": 0.5}, env)["aAcc"], 4.66)  # capped by aLat 2.8 / 0.6
        self.assertEqual(hand.abilities({**rec, "v": 20.0}, env)["aAcc"], 2.5)  # constant power above the top bin: 4 * 12.5 / 20
        self.assertIsNone(hand.abilities({**rec, "ge_t": 0.5}, env))  # no record yet
        self.assertIsNone(hand.abilities({**rec, "veh_id": 8}, env))  # another car
        self.assertIsNone(hand.abilities({**rec, "stopA": None}, env))
        self.assertIsNone(hand.abilities({**rec, "grip": None}, env))
        self.assertEqual(hand.abilities({**rec, "v": 1.0}, env)["aAcc"], 3.0)  # inside the lowest bin
        self.assertIsNone(hand.abilities({**rec, "v": 1.0}, hand.envelopes([(1.0, 7, [12.5], [4.0])])))  # no bin there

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

    def test_marks_label_rows_inside_the_20_s_window_and_are_counted(self) -> None:
        # decision times are 10 + seq: seq 1 -> 11 (in the window of the mark at 25: 5..25), 15 -> 25 (edge),
        # 16 -> 26 (after the press), 40 -> 50 (in the window of the bad mark at 60, not of the good one)
        rows, man = self.rows([header(), profile(),
                               dec("p1", 1, "start", {"v": 1.0}), dec("p2", 15, "start", {"v": 1.0}),
                               dec("p3", 16, "start", {"v": 1.0}), dec("p4", 40, "start", {"v": 1.0}),
                               mark(25.0), mark(60.0, "bad", drv="own")])
        self.assertEqual([r["mark"] for r in rows], ["good", "good", None, "bad"])
        self.assertEqual(man["counts"]["marks"], {"bad": 1, "good": 1})
        self.assertEqual(man["counts"]["rows_marked"], {"bad": 1, "good": 2})
        self.assertEqual(man["marks"][0], {"session": "20261204_120000", "t": 25.0, "value": "good", "drv": "player",
                                           "window_start": 5.0, "window_end": 25.0})
        self.assertEqual(man["marks"][1]["drv"], "own")

    def test_rows_around_data_mode_teleports_and_repairs_are_left_out(self) -> None:
        # decision times are 10 + seq; the teleport at 40 covers 37..50 (decisions p3, p4), the repair at 100 covers 97..110 (p6);
        # a plain retry and a give_up move nothing and exclude nothing
        rows, man = self.rows([header(), profile(),
                               dec("p1", 1, "start", {"v": 1.0}), dec("p2", 26, "start", {"v": 1.0}),
                               dec("p3", 27, "start", {"v": 1.0}), dec("p4", 40, "start", {"v": 1.0}),
                               dec("p5", 41, "start", {"v": 1.0}), dec("p6", 90, "start", {"v": 1.0}),
                               recover(40.0, "teleport"), recover(100.0, "repair"), recover(20.0, "retry"),
                               recover(60.0, "give_up")])
        self.assertEqual([r["did"] for r in rows], ["p1", "p2", "p5"])
        self.assertEqual(man["rejects"]["data_recover_window"], 3)

    def test_a_stall_the_recovery_ended_leaves_out_its_approach(self) -> None:
        # owner 13.12.: a steep bridge stops the car (retries at one place, then a teleport there): everything from
        # STALL_BEFORE_S (20 s) before the first retry (at 60) to AFTER_S after the teleport (40..82) is left out
        # (decision times are 10 + seq: "approach" at 45 out, "early" at 35 and "later" at 90 kept); a retry the
        # car drove on from (at 200, no end) and a far teleport (the stall at 300, the teleport 500 m away) leave out nothing extra
        at = {"x": 100.0, "y": 50.0, "damage": 0}
        rows, man = self.rows([header(), profile(),
                               dec("early", 25, "start", {"v": 1.0}), dec("approach", 35, "start", {"v": 1.0}),
                               dec("later", 80, "start", {"v": 1.0}), dec("driven_on", 175, "start", {"v": 1.0}),
                               dec("far", 270, "start", {"v": 1.0}),
                               recover(60.0, "retry", why="obstacle", **at), recover(66.0, "retry", why="obstacle", **at),
                               recover(72.0, "teleport", why="obstacle", **at), recover(72.0, "repair", why="obstacle", **at),
                               recover(200.0, "retry", **at),
                               recover(300.0, "retry", **at), recover(310.0, "teleport", x=600.0, y=50.0, damage=0)])
        self.assertEqual([r["did"] for r in rows], ["early", "later", "driven_on", "far"])
        self.assertEqual(man["rejects"]["data_recover_window"], 1)

    def test_a_stall_the_owner_cancelled_is_left_out_too(self) -> None:
        at = {"x": 100.0, "y": 50.0, "damage": 0}
        rows, _ = self.rows([header(), profile(), dec("approach", 35, "start", {"v": 1.0}),
                             dec("after", 80, "start", {"v": 1.0}),
                             recover(60.0, "retry", why="obstacle", **at), recover(66.0, "cancel", why="owner")])
        self.assertEqual([r["did"] for r in rows], ["after"])

    def test_a_data_recover_without_a_time_is_rejected_not_fatal(self) -> None:
        rows, man = self.rows([header(), profile(), dec("p1", 1, "start", {"v": 1.0}),
                               recover("soon", "teleport")])
        self.assertEqual(len(rows), 1)
        self.assertEqual(man["rejects"]["bad_data_recover"], 1)

    def test_decision_to_outcome_span_overlapping_recovery_is_left_out(self) -> None:
        rows, man = self.rows([header(), profile(),
                               dec("pass", 86, "start", {"v": 1.0}),
                               dec("meet", 86, "stop", {"v": 1.0}, kind="meet"),
                               dec("before", 85, "start", {"v": 1.0}),
                               dec_out("before", ge_t=96.5),
                               recover(100.0, "teleport"),
                               sample("meet", ge_t=105.0), dec_out("pass", ge_t=111.0),
                               dec("after", 102, "start", {"v": 1.0}), dec_out("after", ge_t=115.0)])
        self.assertEqual([r["did"] for r in rows], ["before", "after"])
        self.assertEqual(man["rejects"]["data_recover_window"], 2)
        self.assertNotIn("orphan_outcome", man["rejects"])

    def test_a_pass_whose_crash_caused_the_recovery_is_kept_with_its_hit(self) -> None:
        def tele(ge_t: float, damage: float) -> dict[str, Any]:
            return {"ge_t": ge_t, "t": ge_t - 5, "speed": 20.0, "damage": damage}

        rows, _ = self.rows([header(), profile(), dec("crash", 80, "wait", {"v": 1.0}),
                             dec("crash", 85, "start", {"v": 1.0}), tele(94, 3), tele(96, 3), tele(98, 5183),
                             recover(98.3, "teleport", why="damage"), dec_out("crash", ge_t=98.3, res="end"),
                             tele(99, 0), dec("after", 90, "start", {"v": 1.0}), dec_out("after", ge_t=103.0),
                             dec("stuck", 190, "start", {"v": 1.0}), dec_out("stuck", ge_t=204.0),
                             recover(203.0, "teleport", why="stuck")])
        kept = [(r["did"], r["act"], r["hit"], r["t_out"]) for r in rows]
        self.assertEqual(kept, [("crash", "start", 5180, 98.3)])  # (its wait row is left out as before)

    def test_marks_stay_in_their_own_session(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            a = write(d, [header(), dec("p1", 1, "start", {"v": 1.0}), mark(25.0)], name=NAME)
            b = write(d, [header(), dec("p1", 1, "start", {"v": 1.0})], name="beamng_earth_20261204_130000.jsonl")
            rows, man = build([a, b])
        self.assertEqual({r["session"]: r["mark"] for r in rows}, {"20261204_120000": "good", "20261204_130000": None})
        self.assertEqual(man["counts"]["marks"], {"good": 1})

    def test_marks_label_hand_rows_by_ge_t_and_bad_marks_are_rejected(self) -> None:
        recs = synthetic()
        recs.append(mark(15.0, "bad"))  # car1's verdicts are at ge_t 10..14
        recs.append(mark("soon"))  # no numeric time
        recs.append(mark(16.0, "great"))  # no such value
        with tempfile.TemporaryDirectory() as d:
            rows, man = build([write(d, recs)])
        hp = [r for r in rows if r["source"] == "hand_pass"][0]
        hs = [r for r in rows if r["source"] == "hand_skip"][0]
        self.assertEqual((hp["mark"], hs["mark"]), ("bad", None))  # the skip is at ge_t 40.1
        self.assertEqual(man["rejects"]["bad_mark"], 2)
        self.assertEqual(man["counts"]["marks"], {"bad": 1})

    def test_no_marks_leaves_the_column_none_and_the_report_says_none(self) -> None:
        rows, man = self.rows([header(), dec("p1", 1, "start", {"v": 1.0})])
        self.assertIsNone(rows[0]["mark"])
        self.assertEqual((man["counts"]["marks"], man["marks"]), ({}, []))
        self.assertIn("marks: none; rows marked: none", report(man))

    def test_cli_no_write_prints_report(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            p = write(d, [header(), dec("p1", 1, "start", {"v": 1.0}), dec_out("p1")])
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(main([str(p), "--no-write", "--out", str(Path(d) / "x")]), 0)
            self.assertFalse((Path(d) / "x").exists())
        self.assertIn("ai_pass 1", out.getvalue())
        self.assertIn("res: done 1", out.getvalue())


def tele(ge_t: float, damage: float = 0.0, speed: float = 20.0) -> dict[str, Any]:
    return {"ge_t": ge_t, "t": ge_t - 5, "speed": speed, "damage": damage}


def tr_car(ge_t: float, *cars: tuple[Any, str, float]) -> dict[str, Any]:
    """A ``tr_car`` row; a car is (id, dir, s), 2 m to the side at 20 m/s."""
    return {"event": "tr_car", "run_id": "r1", "ge_t": ge_t,
            "cars": [{"id": i, "dir": d, "s": s, "d": -2.0, "v": 20.0, "class": "oncoming"} for i, d, s in cars]}


def cross(ge_t: float, car: Any = 5) -> dict[str, Any]:
    return {"event": "cross", "run_id": "r1", "ge_t": ge_t, "id": car, "phase": "yield", "why": "yield"}


def crash_log(traffic: list[dict[str, Any]], kind: str = "pass", **sample_kw: Any) -> list[dict[str, Any]]:
    """A decision at 11 s, 20 m/s telemetry every second and a damage rise of 3000 at 29.5 s (the outcome at 30 s)."""
    x = {name: 1.0 for name in (PASS if kind == "pass" else MEET)}
    rec = [header(), profile(), dec("c1", 1, "start" if kind == "pass" else "go", x, kind=kind),
           *[tele(float(t), 3000.0 if t >= 30 else 0.0) for t in range(8, 32)], tele(29.5, 3000.0), *traffic]
    return rec + ([dec_out("c1", ge_t=30.0, res="end")] if kind == "pass" else [sample("c1", ge_t=30.0, **sample_kw)])


APPROACH = [tr_car(26.0, (5, "oncoming", 100.0)), tr_car(27.0, (5, "oncoming", 70.0)),
            tr_car(28.0, (5, "oncoming", 40.0)), tr_car(29.0, (5, "oncoming", 20.0))]


class TurnerTest(unittest.TestCase):
    def turner(self, recs: list[dict[str, Any]], name: str = NAME) -> list[Any]:
        with tempfile.TemporaryDirectory() as d:
            rows, man = build([write(d, recs, name=name)])
        self.assertEqual(man["counts"]["turner"], {rows[0]["source"]: 1} if rows and rows[0]["turner"] else {})
        return [r["turner"] for r in rows]

    def test_a_car_that_lay_across_the_road_and_is_hit_is_a_turner(self) -> None:
        self.assertEqual(self.turner(crash_log([cross(24.5), *APPROACH])), [True])

    def test_a_cross_event_of_another_car_or_too_early_is_no_turner(self) -> None:
        self.assertEqual(self.turner(crash_log([cross(24.5, 6), *APPROACH])), [False])
        self.assertEqual(self.turner(crash_log([cross(20.0), *APPROACH])), [False])  # (more than 8 s before the hit)

    def test_a_car_turning_from_same_to_oncoming_is_a_turner(self) -> None:
        traffic = [tr_car(26.0, (5, "same", 100.0)), tr_car(27.0, (5, "oncoming", 70.0)), *APPROACH[2:]]
        self.assertEqual(self.turner(crash_log(traffic)), [True])

    def test_an_ordinary_hit_has_no_turner(self) -> None:
        self.assertEqual(self.turner(crash_log(APPROACH)), [False])

    def test_a_car_far_from_the_hit_does_not_count(self) -> None:
        far = [tr_car(29.0, (5, "oncoming", 90.0))]
        self.assertEqual(self.turner(crash_log([cross(24.5), *APPROACH[:3], *far])), [False])

    def test_a_respawned_id_is_not_a_turner(self) -> None:
        jump = [tr_car(26.0, (5, "same", 400.0)), tr_car(27.0, (5, "oncoming", 70.0)), *APPROACH[2:]]
        self.assertEqual(self.turner(crash_log(jump)), [False])  # (330 m in 1 s at 60 m/s of closing)
        after = [tr_car(26.0, (5, "oncoming", 400.0)), tr_car(27.0, (5, "oncoming", 70.0)), *APPROACH[2:]]
        self.assertEqual(self.turner(crash_log([cross(25.5), *after])), [False])  # (the jump follows the cross event)

    def test_no_hit_no_turner_and_a_meeting_hit_judges_its_own_car(self) -> None:
        quiet = [r for r in crash_log([cross(24.5), *APPROACH]) if r.get("damage") != 3000.0]
        with tempfile.TemporaryDirectory() as d:
            rows, _ = build([write(d, quiet)])
        self.assertEqual([(r["hit"], r["turner"]) for r in rows], [(0.0, None)])
        self.assertEqual(self.turner(crash_log([cross(24.5), *APPROACH], kind="meet", hit=True, id=5)), [True])
        self.assertEqual(self.turner(crash_log([cross(24.5), *APPROACH], kind="meet", hit=True, id=6)), [False])
        self.assertEqual(self.turner(crash_log([cross(24.5), *APPROACH], kind="meet", hit=False, id=5)), [None])

    def test_a_known_window_is_left_out_and_counted(self) -> None:
        x = {name: 1.0 for name in PASS}
        recs = [header(), profile(), dec("in", 365, "start", x, ge_t=380.0), dec_out("in", ge_t=385.0),
                dec("edge", 366, "start", x, ge_t=370.0), dec_out("edge", ge_t=376.0),
                dec("out", 400, "start", x, ge_t=402.0), dec_out("out", ge_t=410.0)]
        with tempfile.TemporaryDirectory() as d:
            rows, man = build([write(d, recs, name="beamng_earth_20261207_170111.jsonl")])
            other, other_man = build([write(d, recs, name="beamng_earth_20261207_170112.jsonl")])
        self.assertEqual([r["did"] for r in rows], ["out"])
        self.assertEqual(man["rejects"]["left_out:owner handed over at 273 km/h"], 2)
        self.assertEqual([r["did"] for r in other], ["in", "edge", "out"])
        self.assertNotIn("left_out:owner handed over at 273 km/h", other_man["rejects"])
        self.assertIn("turner hits (not punished): none", report(man))

    def test_whole_fault_episode_drops_or_is_marked_by_the_cli(self) -> None:
        name = "beamng_earth_20261207_170111.jsonl"
        recs = [header(), dec("p", 1, "wait", {}, ge_t=370), dec("p", 2, "wait", {}, ge_t=383),
                dec("p", 3, "start", {}, ge_t=405), dec_out("p", ge_t=410),
                dec("p", 1, "start", {}, ge_t=405, run="r2"), dec_out("p", run="r2", ge_t=410)]
        reason = "owner handed over at 273 km/h"
        with tempfile.TemporaryDirectory() as d:
            p = write(d, recs, name=name)
            rows, man = build([p])
            out = Path(d) / "learn"
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(main([str(p), "--out", str(out), "--keep-faults"]), 0)
            kept = [json.loads(line) for line in (out / "rows.jsonl").read_text().splitlines()]
            kept_man = json.loads((out / "manifest.json").read_text())
        self.assertEqual([r["run_id"] for r in rows], ["r2"])
        self.assertEqual(man["faults"], {reason: 3})
        self.assertIn(f"faults: {reason} 3", report(man))
        self.assertEqual([r["fault"] for r in kept], [reason, reason, reason, None])
        self.assertEqual(kept_man["faults"], {})


if __name__ == "__main__":
    unittest.main()
