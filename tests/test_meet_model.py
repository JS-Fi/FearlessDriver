"""Meeting dataset check and outcome model tests on synthetic rows only."""

from __future__ import annotations

import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path

from brain.meet.__main__ import main
from brain.meet.meetings import X_NAMES, meetings
from brain.meet.model import act_accuracy, auc, cross_validate, features, make_predictor, mae
from brain.meet.report import group, report

X = {"v": 12.0, "onc_v": 8.0, "d": 80.0, "hw": 2.5, "own_w": 2.0, "onc_w": 2.0}


def row(did="m1", seq=1, act="slow", session="20261207_000001", mod="0.4.20", **overrides):
    x = {**X, "strip": 0, "standing": 0, "oncStill": 0, **overrides.pop("x", {})}
    base = {"source": "ai_meet", "kind": "meet", "fv": 1, "file": f"{session}.jsonl", "run_id": "r1", "did": did,
            "seq": seq, "t": 10.0 + seq, "session": session, "mod": mod, "car": "car", "act": act, "why": "free",
            "x": [x.get(name) for name in X_NAMES], "explore": None, "decision": "slow", "v_min": 5.0,
            "contact": False, "gap_min": 0.6, "dmg": 0.0, "wait_s": 0.0}
    return {**base, **overrides}


def synthetic(sessions=8, per_session=12):
    """Wait time grows with the oncoming speed; a contact happens only to stop meetings on a narrow road."""
    rows = []
    for s in range(sessions):
        stamp = f"20261207_{s:06d}"
        for i in range(per_session):
            onc_v = 2.0 + i
            act = ("go", "slow", "stop")[i % 3]
            narrow = i % 4 == 0
            rows.append(row(did=f"m{i}", session=stamp, act=act, x={"onc_v": onc_v, "hw": 1.9 if narrow else 3.0},
                            wait_s=onc_v / 2, contact=narrow and act == "stop", gap_min=0.0 if narrow else 0.7,
                            dmg=100.0 if narrow and act == "stop" else 0.0))
    return rows


class MeetingTests(unittest.TestCase):
    def test_one_meeting_per_did_with_first_row_features_and_outcome_labels(self):
        rows = [row(seq=2, act="stop", x={"v": 1.0}), row(seq=1, act="go"),
                row(did="m2", act="stop", wait_s=50.0, dmg=60.0, contact=True, gap_min=0.0),
                row(did="m3", decision=None), row(did="m4", source="hand_meet")]
        found = meetings(rows)
        self.assertEqual([m.key[3] for m in found], ["m1", "m2"])  # (m3 has no outcome, m4 is a hand row)
        first = found[0]
        self.assertEqual((first.act, first.acts, first.x["v"]), ("go", ("go", "stop"), 12.0))
        self.assertEqual((found[1].lost, found[1].hard, found[1].contact), (30.0, True, True))  # wait capped at 30 s
        self.assertEqual(len(meetings(rows, ("hand_meet",))), 1)

    def test_a_turner_meeting_has_no_hit_contact_or_hard_label(self):
        rows = [row(did="a", turner=True, contact=True, hit=True, dmg=500.0, gap_min=0.0),
                row(did="b", turner=False, contact=True, hit=True, dmg=500.0, gap_min=0.0),
                row(did="c", turner=None, contact=True, hit=True, dmg=500.0, gap_min=0.0)]
        a, b, c = meetings(rows)
        self.assertEqual((a.turner, a.contact, a.hit, a.hard, a.dmg, a.gap_min), (True, None, None, None, 500.0, 0.0))
        self.assertEqual([(m.turner, m.contact, m.hit, m.hard) for m in (b, c)], [(False, True, True, True)] * 2)
        self.assertIn("contact (logged flag): 98 meetings", report(meetings(rows + synthetic()), []))  # (the turner is no label)

    def test_min_mod_filters_old_rules(self):
        rows = [row(did="a", mod="0.4.14"), row(did="b", mod="0.4.19"), row(did="c", mod="0.4.20")]
        self.assertEqual([m.key[3] for m in meetings(rows, min_mod=(0, 4, 19))], ["b", "c"])
        self.assertEqual([group(m) for m in meetings(rows)], ["old (<=0.4.14)", "new (>=0.4.19)", "new (>=0.4.19)"])

    def test_act_draw_lost_and_hit_columns_are_used_when_present(self):
        old = meetings([row(did="a", wait_s=3.0, dmg=80.0)])[0]
        self.assertEqual((old.lost, old.hard, old.drawn, old.rule_act), (3.0, True, None, None))
        new = meetings([row(did="b", wait_s=3.0, dmg=80.0, lost=1.5, hit=False, rule="stop",
                            explore={"act": "go", "p": 0.33, "m": 10, "u": 0.5}),
                        row(did="c", explore=False, rule="slow", lost=50.0)])
        self.assertEqual((new[0].lost, new[0].hard, new[0].drawn, new[0].rule_act), (1.5, False, "go", "stop"))
        self.assertEqual((new[1].drawn, new[1].lost), ("rule", 30.0))  # (a drawn "rule" is explore false + a rule act)

    def test_explore_flag_and_missing_features(self):
        found = meetings([row(explore={"m": 0.2, "u": 0.1}, x={"hw": None})])[0]
        self.assertTrue(found.explore)
        self.assertIsNone(features(found))  # no road width: no feature vector, the models fall back to the mean


class ModelTests(unittest.TestCase):
    def test_features_exclude_what_the_act_itself_sets(self):
        f = features(meetings([row(x={"room": 1.0, "need": 2.0, "cap": 8.0, "holds": 1})])[0])
        self.assertEqual(len(f), 11)
        self.assertAlmostEqual(f[3], 80 / 20)    # time to close
        self.assertAlmostEqual(f[4], 1.0)         # 2 * 2.5 - 2 - 2

    def test_time_lost_model_beats_the_constant_on_held_out_sessions(self):
        found = meetings(synthetic())
        lost = lambda m: m.lost  # noqa: E731
        preds = cross_validate(found, lost, False)
        y = [m.lost for m in found]
        self.assertLess(mae(preds["x"], y), 0.6 * mae(preds["const"], y))

    def test_contact_model_ranks_the_narrow_stops_above_the_rest(self):
        found = meetings(synthetic())
        label = lambda m: float(m.contact)  # noqa: E731
        preds = cross_validate(found, label, True)
        y = [label(m) for m in found]
        self.assertGreater(auc(preds["x_act"], y), 0.9)
        self.assertGreater(auc(preds["act"], y), 0.5)

    def test_act_baseline_is_shrunk_to_the_mean(self):
        found = meetings(synthetic())
        predict = make_predictor("act", found, lambda m: float(m.contact), True)
        self.assertGreater(predict(next(m for m in found if m.act == "stop")),
                           predict(next(m for m in found if m.act == "go")))
        self.assertAlmostEqual(predict(next(m for m in found if m.act == "go")), 0.0, delta=0.1)

    def test_act_is_not_predictable_from_x_when_it_is_assigned_round_robin(self):
        accuracy, majority = act_accuracy(meetings(synthetic()))
        self.assertLess(accuracy, majority + 0.25)


class ReportTests(unittest.TestCase):
    def test_report_and_cli_run_on_a_rows_file(self):
        rows = synthetic() + [row(did="h1", source="hand_meet", session="20261207_000009", act="go", contact=True,
                                  gap_min=9.0, dmg=900.0, decision="drive", run_id=None, watch="w1")]
        text = report(meetings(rows), meetings(rows, ("hand_meet",)))
        rows.append(row(did="d1", explore={"act": "slow", "p": 0.33, "m": 10, "u": 0.2}, rule="stop", hit=True))
        text = report(meetings(rows), meetings(rows, ("hand_meet",)))
        for needle in ("Meetings per mod version", "Is `contact` trustworthy?", "Verdict: NOT enough",
                       "with a centre gap > 1 m", "Outcomes per drawn act"):
            self.assertIn(needle, text)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "rows.jsonl"
            path.write_text("\n".join(json.dumps(r) for r in rows) + "\n", encoding="utf-8")
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(main([str(path), "--mod", "0.4.19"]), 0)
            self.assertIn("Verdict", out.getvalue())
            with contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(main([str(path.with_name("missing.jsonl"))]), 2)


if __name__ == "__main__":
    unittest.main()
