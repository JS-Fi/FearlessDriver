"""Model feature version 3 (the pass's option as features): inputs, fitting, export, the trainer's switch."""

from __future__ import annotations

import hashlib
import math
import re
import unittest
from dataclasses import replace

from brain.dataset.schema import FEATURES, PASS_ABILITIES
from brain.learn import luatable
from brain.learn.features import K_UNKNOWN, MODEL_FEATURES, Scaling, derive, raw_input, row_input
from brain.learn.model import CHECK_INPUTS_V3, HEADS, Head, Model, fit_head
from brain.learn.report import switch_line
from brain.learn.train import MIN_OPT, opening_counts, train
from tests.test_learn import X, row, synthetic_rows, v2_fixture_model

SIGHTED = X | {"need": 80, "ids": 2, "hw": 3, "gapMode": 1} | dict.fromkeys(PASS_ABILITIES, 4)
K_OFF = MODEL_FEATURES[3].index("kOff")
WIDE = Scaling((0,) * 16, (1,) * 16, (-4,) * 16, (4,) * 16)


def hand_model(**heads: Head) -> Model:
    """An mfv 3 model with fixed heads: a go with a tiny cost unless a head says otherwise."""
    base = {"crash": Head("const", -8), "near": Head("const", -8), "done": Head("const", 4),
            "wait": Head("const", math.log(11))}
    return Model(WIDE, base | heads, 3)


def draw(knob: str, k: float | None, i: int, **extra) -> dict:
    """An AI decision row of a drawn encounter (its own lead per i)."""
    opt = {"side": "far", "k": k, "src": "draw", "p": 0.1, "knob": knob} | extra
    return row(fv=2, did=f"d{knob}{k}{i}", tgt=f"lead{knob}{k}{i}", gen=1, opt=opt, arm="draw")


class DeriveTests(unittest.TestCase):
    def test_mfv_1_and_2_are_unchanged(self):
        for mfv, extra in ((1, ()), (2, (4, 4, 4))):
            base = derive(SIGHTED, mfv)
            self.assertEqual(len(base), 10 + len(extra))
            self.assertEqual(base[10:], extra)
            self.assertEqual(derive(SIGHTED | {"mode": "oncoming", "k": 0.6}, mfv), base)
            for mode in ("near", "lanes"):
                self.assertIsNone(derive(SIGHTED | {"mode": mode}, mfv))
            self.assertIsNone(derive({"v": 20, "vL": 10, "tPass": 6}, mfv))
            self.assertIsNone(derive(SIGHTED | {"needSpawn": None}, mfv))

    def test_parity_table_for_every_mode_and_k(self):
        base = derive(SIGHTED, 2)
        near_base = base[:6] + (None, None, None) + base[9:]
        cases = [  # (extra raw keys, mode flags near / lanes, kOff)
            ({}, (0, 0, 0)), ({"mode": "oncoming"}, (0, 0, 0)),
            ({"k": 0.8}, (0, 0, 0.2)), ({"mode": "oncoming", "k": 0.6}, (0, 0, 0.4)),
            ({"k": 1.0}, (0, 0, 0)), ({"k": 0}, (0, 0, 0)), ({"k": 1.2}, (0, 0, 0)), ({"k": -0.5}, (0, 0, 0)),
            ({"k": K_UNKNOWN}, (0, 0, None)), ({"mode": "oncoming", "k": K_UNKNOWN}, (0, 0, None)),
        ]
        for extra, flags in cases:
            with self.subTest(extra=extra):
                got = derive(SIGHTED | extra, 3)
                self.assertEqual(got[:13], base)
                self.assertEqual(len(got), 16)
                self.assertEqual(got[13:15], flags[:2])
                if flags[2] is None:
                    self.assertIsNone(got[15])
                else:
                    self.assertAlmostEqual(got[15], flags[2])
        for mode, flags in (("near", (1, 0)), ("lanes", (0, 1))):
            for extra in ({}, {"k": 0.8}, {"k": 0.6}):
                with self.subTest(mode=mode, extra=extra):
                    # the sight terms are None whether or not the x carries a sight; k never counts here
                    self.assertEqual(derive(SIGHTED | {"mode": mode} | extra, 3), near_base + flags + (0.0,))
            minimal = derive({"v": 20, "vL": 10, "tPass": 6, "mode": mode}, 3)
            self.assertEqual(minimal, (20, 10, 10, 6, None, None, None, None, None, None, None, None, None) + flags + (0.0,))
        self.assertIsNone(derive({"v": 20, "vL": 10, "mode": "near"}, 3))
        self.assertIsNone(derive(SIGHTED | {"mode": "sideways"}, 3))
        self.assertIsNone(derive({"v": 20, "vL": 10, "tPass": 6, "sight": 100, "mode": "oncoming"}, 3))

    def test_raw_input_keeps_k_and_mode(self):
        self.assertEqual(raw_input({**X, "mode": "near", "k": 0.8, "k2": 1}), X | {"mode": "near", "k": 0.8})
        self.assertNotIn("k", raw_input({**X, "k": "x"}))

    def test_training_rows_k_and_mode(self):
        base = row(fv=2, x=[SIGHTED.get(name) for name in FEATURES[("pass", 2)]])
        cases = [
            ({"opt": {"side": "far", "k": 0.8}}, {"mode": "oncoming", "k": 0.8}),
            ({"opt": {"side": "far", "k": None}, "pm": "go", "explore": {"k": 0.7}}, {"mode": "oncoming"}),
            ({"opt": {"side": "near", "k": None}}, {"mode": "near"}),
            ({"opt": {"side": "lanes"}}, {"mode": "lanes"}),
            ({"explore": {"k": 0.7}, "pm": "go"}, {"k": 0.7}),
            ({"explore": {}, "pm": "go"}, {}),
            ({"pm": "go"}, {"k": 0.6}),
            ({"pm": "rule"}, {}),
            ({}, {}),
            ({"source": "hand_pass", "pm": "go"}, {"k": K_UNKNOWN}),
            ({"source": "hand_skip", "opt": {"k": 0.8}}, {"k": K_UNKNOWN}),
        ]
        plain = raw_input(base["x"], 2)
        for extra, expected in cases:
            with self.subTest(extra=extra):
                r = base | extra
                self.assertEqual(row_input(r, 3), plain | expected)
                self.assertEqual(row_input(r, 2), plain)  # mfv 1 / 2 read x only
                self.assertEqual(row_input(r, 1), plain)

    def test_a_k_in_the_rows_x_is_not_the_passs(self):
        # (q131 D review) x as a dictionary may carry a k: mfv 3 takes opt.k / explore.k / pm / unknown only
        base = row(fv=2, x=dict(SIGHTED) | {"k": 0.3})
        plain = {key: value for key, value in raw_input(base["x"], 2).items() if key != "k"}
        for extra, expected in (({"pm": "rule"}, {}), ({"opt": {"side": "far", "k": 0.8}}, {"mode": "oncoming", "k": 0.8}),
                                ({"pm": "go"}, {"k": 0.6}), ({"source": "hand_pass"}, {"k": K_UNKNOWN})):
            with self.subTest(extra=extra):
                self.assertEqual(row_input(base | extra, 3), plain | expected)
        self.assertEqual(raw_input(base["x"], 2)["k"], 0.3)  # mfv 1 / 2 keep reading x as before
        self.assertNotIn("k", row_input(base, 3))


class FitTests(unittest.TestCase):
    def points(self):
        # crash happens exactly when kOff is LOW: an unconstrained weight on kOff would go negative
        return [((0.0,) * K_OFF + (sign,), float(sign == -1), 1.0) for _ in range(40) for sign in (-1, 1)]

    def test_kOff_weight_is_never_negative_for_crash_and_near(self):
        points = self.points()
        for name in ("crash", "near"):
            head = fit_head(name, "lin", points, mfv=3)
            self.assertEqual(head.w[K_OFF], 0.0)
            self.assertTrue(all(w == 0.0 for w in head.w[:K_OFF]))
            self.assertGreaterEqual(min(head.w[K_OFF], 0.0), 0.0)
            # (the same data is also fitted the other way round: a weight that wants to be positive stays positive)
            flipped = fit_head(name, "lin", [(z, 1 - y, w) for z, y, w in points], mfv=3)
            self.assertGreater(flipped.w[K_OFF], 0.1)
        # not a constraint of the other heads, and mfv 3's older sign constraints still hold
        self.assertLess(fit_head("done", "lin", points, mfv=3).w[K_OFF], -0.1)
        sight = MODEL_FEATURES[3].index("sightT")
        up = [((0.0,) * sight + (sign,) + (0.0,) * (15 - sight), float(sign == 1), 1.0)
              for _ in range(40) for sign in (-1, 1)]
        self.assertEqual(fit_head("crash", "lin", up, mfv=3).w[sight], 0.0)

    def test_the_wait_head_ignores_the_option_inputs(self):
        # (q131 D review G4) wait is long exactly when kOff / near / lanes are high: an unconstrained fit would learn it
        rows = []
        for i in range(120):
            z = [0.0] * 16
            z[13], z[14], z[15] = float(i % 2), float(i % 3 == 0), float(i % 5 == 0)
            z[3] = float(i % 4) / 2
            rows.append((tuple(z), math.log1p(2 + 30 * z[15] + 20 * z[13] + 10 * z[14] + z[3]), 1.0))
        lin = fit_head("wait", "lin", rows, mfv=3)
        self.assertEqual(lin.w[13:], (0.0, 0.0, 0.0))
        self.assertNotEqual(lin.w[3], 0.0)
        mlp = fit_head("wait", "mlp", rows, mfv=3)
        for unit in mlp.w:
            self.assertEqual(unit[13:], (0.0, 0.0, 0.0))
        self.assertTrue(any(unit[3] != 0.0 for unit in mlp.w))
        other = fit_head("done", "lin", [(z, float(z[15] > 0), w) for z, _, w in rows], mfv=3)
        self.assertNotEqual(other.w[15], 0.0)  # only the wait head

    def test_l2_shrinks_mfv_3_weights_only(self):
        def points(inputs):
            return [((float(i % 3 - 1),) + (0.0,) * (inputs - 1), float(i % 3 == 2), 1.0) for i in range(120)]
        shrunk = fit_head("done", "lin", points(16), mfv=3).w[0]
        free = fit_head("done", "lin", points(13), mfv=2).w[0]
        self.assertGreater(shrunk, 0)
        self.assertGreater(free, shrunk)

    def test_mlp_heads_are_unconstrained_and_fit(self):
        z = ((0.0,) * K_OFF + (1.0,),) * 20 + ((0.0,) * 16,) * 20
        head = fit_head("done", "mlp", [(v, float(i < 20), 1.0) for i, v in enumerate(z)], mfv=3)
        self.assertEqual(len(head.w[0]), 16)


class ExportTests(unittest.TestCase):
    def test_mfv_1_and_2_exports_are_byte_identical_to_before(self):
        # ids and text hashes measured on the commit before mfv 3 existed
        self.assertEqual(re.search(r'id = "(\w+)"', v2_fixture_model().lua()).group(1), "500d620589b1")
        one = train(synthetic_rows()).model
        two = train(synthetic_rows(), 2).model
        self.assertEqual((one.mfv, two.mfv), (1, 2))
        self.assertEqual(re.search(r'id = "(\w+)"', one.lua()).group(1), "4f0830c87dc3")
        self.assertEqual(re.search(r'id = "(\w+)"', two.lua()).group(1), "74ea3a1842bb")
        self.assertEqual(hashlib.sha256(one.lua().encode()).hexdigest()[:16], "c384d8b917a855f8")
        self.assertEqual(hashlib.sha256(two.lua().encode()).hexdigest()[:16], "8c6136fa19ff55ee")

    def test_mfv_3_export_has_16_inputs_and_the_option_checks(self):
        model = train(synthetic_rows(), 3).model
        self.assertEqual(model.mfv, 3)
        text = model.lua(drive=True)
        self.assertEqual(text, train(synthetic_rows(), 3).model.lua(drive=True))
        table = luatable.parse(text)
        self.assertEqual(table["mfv"], 3)
        self.assertEqual([len(table[key]) for key in ("mean", "sd", "lo", "hi")], [16] * 4)
        self.assertEqual(len(table["heads"]["crash"]["w"]), 16)
        self.assertEqual(len(table["check"]), len(CHECK_INPUTS_V3))
        xs = [c["x"] for c in table["check"]]
        self.assertEqual({x.get("mode") for x in xs}, {None, "oncoming", "near", "lanes"})
        self.assertEqual({x.get("k") for x in xs if x.get("mode") != "near"}, {None, 1.0, 0.8, 0.6})
        self.assertTrue(any("k" in x for x in xs if x.get("mode") == "near"))  # a stray k is part of the probe
        self.assertTrue(any("sight" in x for x in xs if x.get("mode") == "near"))
        self.assertTrue(any(set(x) == {"v", "vL", "tPass", "mode"} for x in xs))
        for check in table["check"]:
            verdict = model.predict(check["x"])
            for name in HEADS:
                self.assertEqual(check[name], getattr(verdict, name))
            self.assertEqual(check["go"], verdict.go)
        self.assertEqual(table["id"], re.search(r'id = "(\w+)"', text).group(1))
        self.assertNotEqual(table["id"], train(synthetic_rows(), 2).model.lua().split('"')[1])


class ChooseTests(unittest.TestCase):
    def cands(self, *specs):
        return [{"x": SIGHTED, "side": side, "k": k} for side, k in specs]

    def test_choose_takes_the_cheapest_going_candidate(self):
        # bolder is cheaper here (crash weight on kOff negative: a hand-made head, not a fitted one)
        w = (0.0,) * K_OFF + (-4.0,)
        model = hand_model(crash=Head("lin", -6, w))
        i, verdicts = model.choose(self.cands(("far", None), ("far", 0.8), ("far", 0.6)))
        self.assertEqual(i, 2)
        self.assertEqual(len(verdicts), 3)
        self.assertLess(verdicts[2].go_cost, verdicts[1].go_cost)
        self.assertLess(verdicts[1].go_cost, verdicts[0].go_cost)

    def test_ties_go_to_the_default_and_the_side_maps_to_the_mode(self):
        model = hand_model()
        same = self.cands(("far", None), ("far", None), ("far", None))
        self.assertEqual(model.choose(same)[0], 0)
        self.assertEqual(model.choose(list(reversed(same)))[0], 0)
        # a difference below 1e-9 is a tie; one above wins
        near = Head("lin", -8, (0.0,) * 13 + (1e-10, 0.0, 0.0))
        self.assertEqual(hand_model(crash=near).choose(self.cands(("far", None), ("near", None)))[0], 0)
        better = Head("lin", -8, (0.0,) * 13 + (-1.0, 0.0, 0.0))
        i, verdicts = hand_model(crash=better).choose(self.cands(("far", None), ("near", None)))
        self.assertEqual(i, 1)
        self.assertEqual(verdicts[1], replace(hand_model(crash=better).predict(SIGHTED | {"mode": "near"}),
                                              shared_w=verdicts[0].W))
        self.assertEqual(replace(verdicts[0], shared_w=None),
                         hand_model(crash=better).predict(SIGHTED | {"mode": "oncoming"}))

    def test_candidate_x_is_copied_and_its_own_mode_and_k_are_replaced(self):
        model = hand_model(crash=Head("lin", -6, (0.0,) * K_OFF + (1.0,)))
        cand = {"x": SIGHTED | {"mode": "near", "k": 0.1}, "side": "far", "k": None}
        before = dict(cand["x"])
        _, verdicts = model.choose([cand])
        self.assertEqual(replace(verdicts[0], shared_w=None), model.predict(SIGHTED | {"mode": "oncoming"}))
        self.assertEqual(cand["x"], before)

    def test_none_goes_and_a_default_that_does_not_go_yields(self):
        stop = hand_model(wait=Head("const", 0.0))  # a wait of 0 s: nothing is worth the risk
        self.assertEqual(stop.choose(self.cands(("far", None), ("far", 0.8)))[0], None)
        # far (the default) is too dangerous here, near is safe
        near_only = hand_model(crash=Head("lin", 2, (0.0,) * 13 + (-10.0, 0.0, 0.0)), wait=Head("const", math.log(4)))
        i, verdicts = near_only.choose(self.cands(("far", None), ("near", None)))
        self.assertFalse(verdicts[0].go)
        self.assertTrue(verdicts[1].go)
        self.assertEqual(i, 1)
        self.assertIsNone(hand_model().choose([{"x": {"v": 20}, "side": "far", "k": None}])[0])

    def test_the_wait_is_the_situations_not_the_options(self):
        # a head whose wait falls with kOff: the k candidates' own W is lower, their cost lower only through it
        model = hand_model(wait=Head("lin", math.log(11), (0.0,) * K_OFF + (-4.0,)))
        cands = self.cands(("far", None), ("far", 0.8), ("far", 0.6))
        own = [model.predict(SIGHTED | {"mode": "oncoming"} | ({"k": c["k"]} if c["k"] else {})) for c in cands]
        self.assertLess(own[1].go_cost, own[0].go_cost - 1e-3)  # judged on its own wait it would win
        i, verdicts = model.choose(cands)
        self.assertEqual(i, 0)
        self.assertEqual({v.W for v in verdicts}, {own[0].W})
        self.assertAlmostEqual(verdicts[0].go_cost, verdicts[1].go_cost)
        # a candidate's go is judged against the default's W as well
        tight = hand_model(wait=Head("lin", math.log(1.05), (0.0,) * K_OFF + (4.0,)), done=Head("const", -4))
        _, verdicts = tight.choose(self.cands(("far", None), ("far", 0.6)))
        self.assertEqual(verdicts[1].W, verdicts[0].W)

    def test_a_default_without_a_verdict_chooses_nothing(self):
        model = hand_model()
        bare = {"x": {"v": 20}, "side": "far", "k": None}
        i, verdicts = model.choose([bare, {"x": SIGHTED, "side": "far", "k": None}])
        self.assertIsNone(i)
        self.assertIsNone(verdicts[0])
        self.assertIsNone(model.choose([])[0])

    def test_only_mfv_3_chooses(self):
        with self.assertRaises(ValueError):
            Model(Scaling.fit([]), {name: Head("const", 0) for name in HEADS}, 2).choose([])


class LuaFixtureTests(unittest.TestCase):
    def test_the_mfv_3_lua_fixtures_are_current(self):
        # regenerate with: python3 -m tests.passnet_v3_fixture
        from tests import passnet_v3_fixture as fixture
        self.assertEqual(fixture.GOLDEN.read_text(encoding="utf-8"), fixture.golden_model().lua())
        self.assertEqual(fixture.CHOOSE.read_text(encoding="utf-8"), fixture.choose_text())
        kinds = {i for name, case in fixture.cases() for i in [fixture.models()[name].choose(case)[0]]}
        self.assertEqual(kinds, {None, 0, 1, 2})


class SwitchTests(unittest.TestCase):
    def rows(self, flips, high, low, **extra):
        rows = [draw("side", None, i, **extra) for i in range(flips)]
        rows += [draw("k", 0.8, i, **extra) for i in range(high)]
        rows += [draw("k", 0.4, i, **extra) for i in range(low)]
        return rows

    def test_40_encounters_for_each_value_switch_to_mfv_3_and_39_do_not(self):
        self.assertEqual(MIN_OPT, 40)
        enough = self.rows(40, 40, 40)
        self.assertEqual(opening_counts(enough), {"k high": 40, "k low": 40, "side flip": 40})
        result = train(enough)
        self.assertEqual((result.model.mfv, result.openings["side flip"]), (3, 40))
        for short in ((39, 40, 40), (40, 39, 40), (40, 40, 39)):
            with self.subTest(short=short):
                result = train(self.rows(*short))
                self.assertNotEqual(result.model.mfv, 3)
                self.assertEqual(sorted(result.openings.values()), sorted(short))
        self.assertEqual(train(enough, mfv=2).model.mfv, 2)

    def test_what_does_not_count(self):
        rows = self.rows(40, 40, 40)
        # several rows of one encounter count once; a void flip, another src, a hand row and a continuous k do not
        rows += [dict(r, did=r["did"] + "b") for r in rows]
        self.assertEqual(sum(opening_counts(rows).values()), 120)
        short = self.rows(39, 40, 40)
        noise = [draw("side", None, 99, void=True), draw("side", None, 98, src="champ"),
                 draw("k", None, 97), draw("k", 0.8, 96, src="rule"), dict(draw("side", None, 95), source="hand_pass")]
        self.assertEqual(opening_counts(short + noise)["side flip"], 39)
        self.assertEqual(opening_counts(short + noise)["k high"], 40)
        self.assertNotEqual(train(short + noise).model.mfv, 3)

    def test_a_void_row_with_a_reason_is_skipped_and_a_redrawn_k_row_counts(self):
        # (q153) the side flip's void rows carry voidWhy next to void: still skipped; a flip infeasible in its first
        # round is drawn again as the k knob, its later rows count as k high / k low
        reasons = ("redraw", "no_far", "no_near", "lanes", "lost")
        void = [draw("side", None, 200 + i, void=True, voidWhy=why) for i, why in enumerate(reasons)]
        void += [draw("k", 0.8, 210, void=True, voidWhy="redraw")]
        self.assertEqual(opening_counts(void), {"k high": 0, "k low": 0, "side flip": 0})
        redrawn = [draw("k", 0.8, 220), draw("k", 0.6, 221)]
        self.assertEqual(opening_counts(void + redrawn), {"k high": 1, "k low": 1, "side flip": 0})

    def test_k_draws_of_every_level_count_by_bin(self):
        # (q148) the level system draws k from {kMax - 0.05, kMin + 0.10}: 0.8 / 0.6 at 110 %, 0.77 / 0.55 at 120 %,
        # 0.65 / 0.40 at 150 %. The upper slot (>= 0.625) is "k high", the lower slot "k low", at every level.
        for k, name in ((0.77, "k high"), (0.8, "k high"), (0.65, "k high"), (0.73, "k high"), (0.40, "k low"),
                        (0.50, "k low"), (0.55, "k low"), (0.6, "k low")):
            with self.subTest(k=k):
                counts = opening_counts([draw("k", k, 1)])
                expected = {"k high": 0, "k low": 0, "side flip": 0}
                if name:
                    expected[name] = 1
                self.assertEqual(counts, expected)
        rows = [draw("k", k, i) for i, k in enumerate((0.77, 0.55, 0.65, 0.40, 0.8, 0.6))]
        self.assertEqual(opening_counts(rows), {"k high": 3, "k low": 3, "side flip": 0})

    def test_k_counts_only_on_the_k_knobs_far_rows(self):
        # (q131 D review G5) a lanes / side / tail row that carries a k along is no k high / low encounter
        rows = self.rows(40, 40, 40)
        stray = [draw("side", 0.8, 80), draw("tail", 0.6, 81), draw("k", 0.8, 82, side="lanes"),
                 draw("k", 0.6, 83, side="near"), draw("lanes", 0.8, 84)]
        stray[4]["opt"]["side"] = "lanes"
        counts = opening_counts(self.rows(0, 39, 39) + stray)
        self.assertEqual(counts["k high"], 39)
        self.assertEqual(counts["k low"], 39)
        self.assertEqual(counts["side flip"], 1)  # only the side row (it is a flip draw)
        self.assertNotEqual(train(self.rows(40, 39, 39) + stray).model.mfv, 3)
        self.assertEqual(opening_counts(rows), {"k high": 40, "k low": 40, "side flip": 40})

    def test_the_report_says_which_version_and_the_counts(self):
        result = train(self.rows(39, 40, 40))
        text = switch_line(result)
        self.assertIn("k high 40", text)
        self.assertIn("k low 40", text)
        self.assertIn("side flip 39", text)
        self.assertIn(f"trained as mfv {result.model.mfv}", text)

    def test_mfv_3_trains_on_all_modes_and_hand_rows(self):
        rows = synthetic_rows(sessions=4, repeats=3)
        for i, r in enumerate(rows):
            r["opt"] = {"side": ("far", "near", "lanes")[i % 3], "k": (None, 0.8, 0.6)[i % 3 - 1], "src": "champ"}
        near = [r for r in rows if r["opt"]["side"] != "far"]
        result = train(rows, 3)
        self.assertEqual(result.model.mfv, 3)
        self.assertGreater(len(near), 0)
        self.assertTrue(result.verdicts)
        hand = {"source": "hand_pass", "side": "far", "standing": False, "crash": None, "session": rows[0]["session"],
                "file": "hand", "fv": 2, "x": rows[0]["x"], "kind": "pass", "mod": "0.4.21"}
        self.assertEqual(train(rows + [hand], 3).model.mfv, 3)


if __name__ == "__main__":
    unittest.main()
