"""Pass value model tests on synthetic rows only."""

from __future__ import annotations

import contextlib
import io
import json
import math
import re
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from brain.dataset.schema import FEATURES, PASS_ABILITIES
from brain.learn.__main__ import main
from brain.learn.features import RAW_NAMES, Scaling, derive, raw_input
from brain.learn.model import CHECK_INPUTS, HEADS, NONPOSITIVE, Head, Model, Verdict, fit_head, prediction
from brain.learn.report import calibration, compare_versions, drive_blockers, readiness, report
from brain.learn.train import MIN_V2, Training, episode_weights, filter_rows, labels, session_folds, train, version

GOLDEN = Path(__file__).with_name("lua") / "fixtures" / "passnet_golden.lua"
GOLDEN_V2 = GOLDEN.with_name("passnet_v2_golden.lua")
X = {"v": 20, "vL": 10, "tPass": 6, "sight": 100, "needSpawn": 90}


def row(**overrides):
    return {"source": "ai_pass", "kind": "pass", "fv": 1, "mod": "0.4.21", "session": "20261207_121200",
            "file": "synthetic.jsonl", "run_id": "r1", "did": "p1", "act": "start", "t": 12,
            "x": [X.get(name) for name in RAW_NAMES], "res": "done", "hit": 0, "why": "sight", **overrides}


def synthetic_rows(sessions=6, repeats=5):
    rows = []
    for session in range(sessions):
        stamp = f"20261207_{session:06d}"
        for repeat in range(repeats):
            for v in (8, 16, 24, 32):
                for duration in (3, 6, 9):
                    x = {**X, "v": v, "vL": 10 + repeat % 2, "tPass": duration, "sight": v * duration * 2,
                         "need": 130, "ids": 1 + repeat % 2, "hw": 3.2, "gapMode": 0}
                    clean = int(v >= 16 and (v < 32 or duration != 6))
                    done = v == 32 or (v < 24 and duration == 6)
                    key = f"{repeat}-{v}-{duration}"
                    shared = {"file": f"{stamp}.jsonl", "session": stamp, "x": x,
                              "res": "done" if done else "back"}
                    rows.append(row(**shared, did=key, act="wait", t=10 + repeat, why="prep"))
                    rows.append(row(**shared, did=f"{key}w", tgt=key, act="wait", t=10 + repeat) | {
                        "res": "gone", "t_out": 14 + v / 2 + repeat})
                    rows.append(row(**shared, did=key, act="start", t=14 + repeat, hit=1000 * (1 - clean), onc_t=1.5))
    return rows


class FeatureTests(unittest.TestCase):
    def test_feature_contract_and_both_clamps(self):
        raw = {"v": 3, "vL": 8, "tPass": 29, "sight": 200, "needSpawn": 0, "need": 80,
               "ids": 9, "hw": 12, "gapMode": 0}
        self.assertEqual(raw_input([raw.get(name) for name in RAW_NAMES]), raw)
        self.assertEqual(derive(raw), (3, 8, -5, 20, 6, 10, 20, 3, 2.5, 0))
        for required in ("v", "vL", "tPass", "sight", "needSpawn"):
            self.assertIsNone(derive({**raw, required: None}))
        z = Scaling((0,) * 10, (1,) * 10, (-2,) * 10, (10,) * 10).transform(derive({**raw, "ids": None}))
        self.assertEqual(z, (3, 4, -2, 4, 0, 4, 4, 3, 2.5, 0))
        self.assertEqual(Scaling((0,) * 10, (1,) * 10, (1,) * 10, (2,) * 10).transform((None,) * 10), (0,) * 10)

    def test_only_oncoming_and_legacy_inputs_get_a_verdict(self):
        x = X | dict.fromkeys(PASS_ABILITIES, 4)
        for mfv in (1, 2):
            legacy = raw_input(x, mfv)
            model = Model(Scaling.fit([], mfv), {name: Head("const", 0) for name in HEADS}, mfv=mfv)
            self.assertIsNotNone(model.predict(legacy))
            for mode in ("oncoming", "near", "lanes"):
                with self.subTest(mfv=mfv, mode=mode):
                    raw = raw_input(x | {"mode": mode}, mfv)
                    self.assertEqual(raw, legacy | {"mode": mode})
                    if mode == "oncoming":
                        self.assertEqual(derive(raw, mfv), derive(legacy, mfv))
                        self.assertEqual(model.predict(raw), model.predict(legacy))
                    else:
                        self.assertIsNone(derive(raw, mfv))
                        self.assertIsNone(model.predict(raw))

    def test_inference_heads_and_strict_verdict(self):
        self.assertEqual(Head("lin", 2, (0.5,) * 10).raw((1,) * 10), 7)
        self.assertAlmostEqual(Head("mlp", 2, ((1,) * 10,), (3,), (1,)).raw((0,) * 10), 2 + 3 * math.tanh(1))
        self.assertEqual(prediction("wait", -3), 0)
        self.assertEqual(prediction("wait", 10), math.exp(5) - 1)
        self.assertEqual(prediction("near", 100), prediction("near", 30))
        self.assertEqual(prediction("done", -100), prediction("done", -30))
        self.assertFalse(Verdict(0, 0, 1, 0).go)
        self.assertTrue(Verdict(0, 0, 1, 1).go)
        self.assertIsNone(Model(Scaling.fit([]), {name: Head("const", 0) for name in HEADS}).predict({}))


class TrainingTests(unittest.TestCase):
    def test_v1_row_trains_in_v2_with_zero_standardised_abilities(self):
        names = FEATURES[("pass", 2)]
        raw = {**X, "aAcc": 4.25, "aBrk": 7.5, "aLat": 8.75}
        old = row()
        new = row(fv=2, x=[raw.get(name) for name in names], did="p2")
        higher = row(fv=2, did="p3", x=raw | {name: raw[name] + 2 for name in PASS_ABILITIES})
        rows = [old, new, higher]
        self.assertEqual(filter_rows(rows), rows)
        result = train(rows, mfv=2)
        scaling = result.model.scaling
        self.assertEqual(result.stats["done"].rows, 3)
        self.assertEqual(scaling.mean[-3:], (5.25, 8.5, 9.75))
        self.assertEqual(scaling.transform(derive(raw_input(old["x"], old["fv"]), 2))[-3:], (0, 0, 0))
        self.assertEqual(scaling.transform(derive(raw_input({**raw, "aAcc": None}, 2), 2))[-3:], (0, -1, -1))
        self.assertEqual(derive(raw_input(raw, 1), 2)[-3:], (None, None, None))

    def test_auto_version_counts_distinct_usable_v2_ai_starts_with_outcomes(self):
        x = X | dict.fromkeys(PASS_ABILITIES, 4)
        starts = [row(fv=2, did=f"p{i}", x=x) for i in range(MIN_V2)]
        excluded = [starts[0], row(fv=2, did="no_out", x=x, res=None),
                    row(fv=2, did="no_lat", x=x | {"aLat": None}),
                    row(fv=2, did="no_sight", x=x | {"sight": None}),
                    row(fv=2, did="waiting", x=x, act="wait")]
        self.assertEqual(train(starts[:-1] + excluded).model.mfv, 1)
        self.assertEqual(train(starts).model.mfv, 2)
        self.assertEqual(train(starts, mfv=1).model.mfv, 1)

    def test_labels(self):
        hand = {"source": "hand_pass", "side": "far", "standing": False}
        rows = [row(t=10, act="wait", x=[]), row(t=13, act="wait"), row(t=14, act="wait", why="prep"),
                row(t=18, onc_t=1.0, hit=501), row(did="p2", res="back", hit=None),
                row(did="p3", res="abort", hit=None, onc_t=0.999), row(did="p4", res="abort", hit=500),
                row(did="p5", res="end", hit=5180), row(did="p6", tgt="cut", act="wait", res="end"),
                row(**hand, crash="damage"), row(**hand, crash=None), row(**hand | {"side": "near"}, crash="reset"),
                row(**hand | {"standing": True}, crash="reset"), row(source="hand_skip")]
        self.assertEqual(labels(rows), [
            {"wait": 8}, {"wait": 5}, {}, {"crash": 1, "near": 0, "done": 1},
            {"done": 0}, {"near": 1, "done": 0}, {"crash": 0, "done": 0}, {"crash": 1}, {},
            {"crash": 1}, {"crash": 0}, {}, {}, {},
        ])

    def test_a_turner_hit_gives_no_crash_label_and_no_failed_pass(self):
        rows = [row(did="a", res="end", hit=5180, turner=True), row(did="b", res="back", hit=5180, turner=True),
                row(did="c", res="done", hit=5180, turner=True), row(did="d", res="end", hit=5180, turner=False),
                row(did="e", res="end", hit=5180, turner=None)]
        self.assertEqual(labels(rows), [{}, {}, {"done": 1, "near": 0}, {"crash": 1}, {"crash": 1}])
        self.assertEqual(labels([row(res="back", hit=5180, turner=True)]), [{}])  # (a failed pass, no crash: nothing is learned)
        self.assertEqual(labels([row(res="back", hit=5180)]), [{"crash": 1, "done": 0}])

    def test_wait_lasts_until_the_lead_is_really_passed(self):
        def wait(did, t, res, t_out, tgt="lead"):
            return row(did=did, t=t, act="wait", res=res, t_out=t_out, tgt=tgt)

        def waits(*rows):
            return [label["wait"] if "wait" in label else None for label in labels(list(rows))[:len(rows) - 1]]

        start, other = row(did="p3", t=27, t_out=33, tgt="lead"), row(did="q", tgt="other")
        chain = [wait("p1", 10, "back", 17), wait("p2", 18, "abort", 21), wait("p3", 22, "done", 33)]
        self.assertEqual(waits(*chain, start), [17, 9, 5])  # all to the start of the pass that was done
        # the lead lost after a given up pass, the run's end, no outcome: the wait's end is not known
        self.assertEqual(waits(wait("p1", 10, "back", 11), chain[2], start), [None, 5])
        self.assertEqual(waits(wait("p1", 10, "back", 17), wait("p2", 18, "end", 27), other), [None, None])
        self.assertEqual(waits(wait("p1", 10, "back", 17), wait("p2", 18, None, None), other), [None, None])
        self.assertEqual(waits(wait("p1", 10, "back", 17), wait("p2", 18, "gone", 20), other), [10, 2])

    def test_wait_chain_does_not_cross_a_level_change(self):
        def wait(did, t, res, t_out, level=None):
            return row(did=did, t=t, act="wait", res=res, t_out=t_out, tgt="lead", level=level)

        def waits(*rows):
            return [label["wait"] if "wait" in label else None for label in labels(list(rows))[:len(rows) - 1]]

        start = row(did="p3", t=27, t_out=33, tgt="lead", level=130)
        chain = [wait("p1", 10, "gone", 17, 100), wait("p2", 18, "back", 21, 130), wait("p3", 22, "done", 33, 130)]
        # the 100 % wait ends with its own row, not at the 130 % start (it was closed "gone" at the change)
        self.assertEqual(waits(*chain, start), [7, 9, 5])
        self.assertEqual(waits(wait("p1", 10, "back", 17, 100), *chain[1:], start), [None, 9, 5])
        # without a level (an old log) the chain is one, as before
        old = [wait("p1", 10, "back", 17), wait("p2", 18, "abort", 21), wait("p3", 22, "done", 33)]
        self.assertEqual(waits(*old, row(did="p3", t=27, t_out=33, tgt="lead")), [17, 9, 5])

    def test_calibration_of_perfectly_calibrated_input_has_no_error(self):
        # 10 rows per bin at the bin's centre, with exactly that share positive
        centres = (0.1, 0.3, 0.5, 0.7, 0.9)
        p = [c for c in centres for _ in range(10)]
        y = [1.0 if i < round(c * 10) else 0.0 for c in centres for i in range(10)]
        result = calibration(p, y)
        self.assertAlmostEqual(result.ece, 0, places=12)
        self.assertEqual([b.n for b in result.bins], [10] * 5)
        for b, c in zip(result.bins, centres):
            self.assertAlmostEqual(b.mean_p, c)
            self.assertAlmostEqual(b.rate, c)
        self.assertAlmostEqual(result.brier, sum((a - b) ** 2 for a, b in zip(p, y)) / len(y))

    def test_calibration_of_a_skewed_input_gives_the_expected_error(self):
        # always predicting 0.9 and 0.1 while the outcomes are the opposite: error 0.9 in both occupied bins
        p, y = [0.9] * 4 + [0.1] * 4, [0.0] * 4 + [1.0] * 4
        result = calibration(p, y)
        self.assertAlmostEqual(result.ece, 0.9)
        self.assertAlmostEqual(result.brier, 0.81)
        self.assertEqual([b.n for b in result.bins], [4, 0, 0, 0, 4])
        self.assertIsNone(result.bins[2].mean_p)
        self.assertIsNone(result.bins[2].rate)
        self.assertAlmostEqual(result.bins[4].rate, 0.0)

    def test_calibration_weights_and_edges(self):
        # a probability of exactly 1 falls in the last bin; 0.2 in the second
        result = calibration([1.0, 0.2], [1.0, 0.0])
        self.assertEqual([b.n for b in result.bins], [0, 1, 0, 0, 1])
        # weights: the first row counts three times as much as the second, both in one bin
        weighted = calibration([0.5, 0.5], [1.0, 0.0], [3.0, 1.0])
        self.assertAlmostEqual(weighted.bins[2].rate, 0.75)
        self.assertAlmostEqual(weighted.ece, 0.25)
        self.assertAlmostEqual(weighted.brier, 0.25)
        empty = calibration([], [])
        self.assertIsNone(empty.brier)
        self.assertIsNone(empty.ece)

    def test_episode_weight_and_const_fallback(self):
        first, second = ("a", "r", "p"), ("b", "r", "p")
        self.assertEqual(episode_weights([first, second, first]), [0.5, 1, 0.5])
        waits = [row(act="wait", t=12, res="gone", t_out=20)] * 110
        waits += [row(file="other", act="wait", t=12, res="gone", t_out=12)]
        result = train(waits + [row(did="s", tgt="s"), row(did="s", tgt="s"),
                                row(did="s", tgt="s", file="other", hit=1000)])
        self.assertEqual(result.stats["wait"].kind, "const")
        self.assertAlmostEqual(result.model.predict(X).wait, 2, places=12)  # no held-out sessions to validate a shift
        self.assertAlmostEqual(result.model.predict(X).crash, 0.5)

    def test_wait_shift_must_improve_held_out_log_scale_error(self):
        for durations, prediction_seconds, fold_seconds in (
            ((0, 8, 0, 8), 2, (2, 2, 2, 2)),
            ((0, 8, 8, 8), 6, (8, 8, 4, 4)),
        ):
            with self.subTest(durations=durations):
                rows = [row(act="wait", t=12, res="gone", t_out=12 + seconds,
                            session=f"session-{i // 2}", file=f"file-{i}") for i, seconds in enumerate(durations)]
                result = train(rows)
                self.assertAlmostEqual(result.model.predict(X).wait, prediction_seconds)
                for i, expected in enumerate(fold_seconds):
                    self.assertAlmostEqual(result.verdicts[i].wait, expected)
                loss = sum((math.log1p(y) - math.log1p(guess)) ** 2
                           for y, guess in zip(durations, fold_seconds)) / len(rows)
                self.assertAlmostEqual(result.stats["wait"].loss, loss)

    def test_versions_and_filters(self):
        self.assertLess(version("0.4.9"), version("0.4.21"))
        self.assertEqual(version("0.4.21.0"), version("0.4.21"))
        self.assertIsNone(version("unversioned"))
        rows = [row(mod="0.4.9"), row(mod="0.4.21"), row(mod=None), row(mod="0.5.0"),
                row(source="hand_pass", mod="0.4.9"), row(source="hand_skip", mod="0.4.9"),
                row(source="hand_pass", mod="0.4.9", session="20261206_123000"), row(kind="meet")]
        self.assertEqual(filter_rows(rows, "20261207_0000", version("0.4.21")), [rows[1], rows[3]])
        self.assertEqual(filter_rows(rows, "20261207_0000", version("0.4.21"), True), [rows[1], rows[3], rows[4]])

    def test_session_folds_and_verdicts_hold_out_entire_session(self):
        rows = [row(session=f"session-{i}", file=f"file-{i}-{j}", hit=1000 * (i == 0)) for i in range(10) for j in range(2)]
        folds = session_folds(rows)
        self.assertEqual(set(folds.values()), set(range(5)))
        self.assertEqual(folds, session_folds(list(reversed(rows))))
        result = train(rows)
        for i, current in enumerate(rows):
            fit = [r for r in rows if folds[r["session"]] != folds[current["session"]]]
            self.assertAlmostEqual(result.verdicts[i].crash, (sum(r["hit"] > 500 for r in fit) + 1) / (len(fit) + 2))
        self.assertNotEqual(result.verdicts[0].crash, result.model.predict(X).crash)

    def test_projection_for_both_safety_heads(self):
        points = [(tuple(sign if i in NONPOSITIVE else 0 for i in range(10)), float(sign == 1), 1.0)
                  for _ in range(40) for sign in (-1, 1)]
        for name in ("crash", "near"):
            self.assertEqual(fit_head(name, "lin", points).w, (0,) * 10)
            descending = [(z, 1 - y, weight) for z, y, weight in points]
            head = fit_head(name, "lin", descending)
            self.assertTrue(all(head.w[i] < 0 for i in NONPOSITIVE))
            with self.assertRaises(ValueError):
                fit_head(name, "mlp", points)

    def test_golden_export_is_deterministic_and_pins_predictions(self):
        rows = synthetic_rows()
        result = train(rows)
        kinds = {name: head.kind for name, head in result.model.heads.items()}
        self.assertEqual(kinds["crash"], "lin")
        self.assertEqual(kinds["done"], "mlp")
        exported = result.model.lua()
        self.assertEqual(exported, train(rows).model.lua())
        self.assert_export_checks(exported, GOLDEN)

    def assert_export_checks(self, exported, fixture):
        pattern = r"\{x = (\{[^}]+\}), crash = (\S+), near = (\S+), done = (\S+), wait = (\S+), go = (true|false)"
        expected = re.findall(pattern, fixture.read_text(encoding="utf-8"))
        actual = re.findall(pattern, exported)
        self.assertEqual(len(expected), len(CHECK_INPUTS))
        self.assertEqual(len(actual), len(expected))
        for (x, *values, go), (golden_x, *targets, golden_go) in zip(actual, expected):
            self.assertEqual((x, go), (golden_x, golden_go))
            for name, value, target in zip(HEADS, values, targets):
                self.assertTrue(math.isclose(float(value), float(target), rel_tol=0, abs_tol=1e-9), name)

    def test_v2_export_matches_lua_fixture(self):
        exported = v2_fixture_model().lua()
        self.assertIn("mfv = 2", exported)
        self.assert_export_checks(exported, GOLDEN_V2)


def v2_fixture_model():
    points = []
    for i in range(1, 10):
        features = derive(X | {"aAcc": 2 + i / 2, "aBrk": 4 + i, "aLat": 3 + i}, 2)
        points.append((features, 1.0))
    scaling = Scaling.fit(points, 2)
    examples = [(scaling.transform(f), float(i > 4), w) for i, (f, w) in enumerate(points)]
    heads = {name: fit_head(name, kind, examples, mfv=2)
             for name, kind in zip(HEADS, ("lin", "const", "mlp", "lin"))}
    return Model(scaling, heads, 2)


class ReportTests(unittest.TestCase):
    def test_v2_comparison_uses_common_held_out_starts_and_blocks_worse_results(self):
        rows = [row(session="s1"), row(session="s2"), row(session="s3")]
        go, wait = Verdict(0, 0, 1, 10), Verdict(0, 0, 1, 0)
        targets = [{"done": 1, "crash": 0}, {"done": 0, "crash": 1}, {"done": 1, "crash": 0}]
        v1 = Training(train([], 1).model, {}, {0: go, 1: wait, 2: go}, targets)
        v2 = Training(train([], 2).model, {}, {0: wait, 1: go}, targets)
        output, reasons = compare_versions(rows, v1, v2)
        self.assertIn("2 common AI starts across 2 sessions", output)
        self.assertIn("worse held-out", reasons[0])
        tied = Training(v2.model, {}, {0: go, 1: wait}, targets)
        self.assertEqual(compare_versions(rows, v1, tied)[1], [])

    def test_v2_cli_exports_without_drive_when_baseline_is_unproven(self):
        x = X | dict.fromkeys(PASS_ABILITIES, 4)
        with tempfile.TemporaryDirectory() as tmp:
            source, out = Path(tmp) / "rows.jsonl", Path(tmp) / "weights.lua"
            source.write_text(json.dumps(row(fv=2, x=x)) + "\n", encoding="utf-8")
            output, errors = io.StringIO(), io.StringIO()
            with mock.patch("brain.learn.__main__.drive_blockers", return_value=[]), \
                    contextlib.redirect_stdout(output), contextlib.redirect_stderr(errors):
                self.assertEqual(main([str(source), "--export", str(out), "--force", "--drive", "--mfv", "2"]), 0)
            self.assertIn("fv 2 coverage, AI starts: 1/1", output.getvalue())
            self.assertIn("fv 2 coverage, hand passes: 0/0", output.getvalue())
            self.assertIn("insufficient held-out", errors.getvalue())
            weights = out.read_text(encoding="utf-8")
            self.assertIn("mfv = 2", weights)
            self.assertNotIn("drive = true", weights)

    def test_empty_report_and_cli_export_gate(self):
        self.assertIn("ready for shadow: no", report([], train([])))
        with tempfile.TemporaryDirectory() as tmp:
            source, out = Path(tmp) / "rows.jsonl", Path(tmp) / "weights.lua"
            source.write_text(json.dumps(row(mod="0.4.9")) + "\n", encoding="utf-8")
            output = io.StringIO()
            args = [str(source), "--export", str(out)]
            with contextlib.redirect_stdout(output), contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(main(args), 0)
                self.assertFalse(out.exists())
                self.assertEqual(main(args + ["--force"]), 0)
            self.assertTrue(out.read_text(encoding="utf-8").startswith("return {"))
            self.assertIn("0/150 AI starts", output.getvalue())

    def test_ready_report_and_export(self):
        rows = [row(session=f"s{i % 4}", file=f"f{i % 4}", did=f"p{i}",
                    res="done" if i < 130 else "back") for i in range(150)]
        rows += [row(source="hand_pass", clean=True, session="s1"), row(source="hand_skip", session="s2")]
        self.assertEqual(readiness(rows), [])
        output = report(rows, train(rows))
        self.assertIn("ready for shadow: yes", output)
        self.assertIn("clean hand passes: go 0, wait 1", output)
        self.assertIn("hand_skip: go 0, wait 1", output)
        self.assertIn("mean realised cost 0.4 s (150 known)", output)
        with tempfile.TemporaryDirectory() as tmp:
            source, out = Path(tmp) / "rows.jsonl", Path(tmp) / "weights.lua"
            source.write_text("".join(json.dumps(current) + "\n" for current in rows), encoding="utf-8")
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(main([str(source), "--export", str(out)]), 0)
            self.assertTrue(out.is_file())

    def test_drive_needs_readiness_and_better_go_starts(self):
        def case(go_done, wait_done, count=80, crash=0.0):
            rows, verdicts, targets = [], {}, []
            for i in range(2 * count):
                go = i < count
                done = i % count < (go_done if go else wait_done)
                rows.append(row(session=f"s{i % 4}", did=f"p{i}", res="done" if done else "back"))
                verdicts[i] = Verdict(0, 0, 1, 10 if go else 0)
                targets.append({"done": float(done), "crash": crash if go else 0.0})
            return drive_blockers(rows, Training(None, {}, verdicts, targets))

        self.assertEqual(case(70, 50), [])
        self.assertEqual(len(case(50, 50)), 2)
        self.assertIn("cost of go starts", case(70, 50, crash=1.0)[0])
        self.assertIn("20/150 AI starts", case(9, 1, count=10)[0])
        self.assertIn("no known outcomes of wait starts", drive_blockers(
            [row()], Training(None, {}, {0: Verdict(0, 0, 1, 10)}, [{"done": 1.0, "crash": 0.0}])))

    def test_drive_export(self):
        rows = synthetic_rows()
        with tempfile.TemporaryDirectory() as tmp:
            source, out = Path(tmp) / "rows.jsonl", Path(tmp) / "weights.lua"
            source.write_text("".join(json.dumps({**r, "x": [r["x"].get(n) for n in RAW_NAMES]}) + "\n"
                                      for r in rows), encoding="utf-8")
            args = [str(source), "--export", str(out), "--drive"]
            for blockers, drives in (([], True), (["reason"], False)):
                errors = io.StringIO()
                with mock.patch("brain.learn.__main__.drive_blockers", return_value=blockers), \
                        contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(errors):
                    self.assertEqual(main(args), 0)
                self.assertEqual("\n  drive = true,\n" in out.read_text(encoding="utf-8"), drives)
                self.assertEqual("Exported without drive: reason" in errors.getvalue(), not drives)


if __name__ == "__main__":
    unittest.main()
