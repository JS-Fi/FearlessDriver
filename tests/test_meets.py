"""Meeting report from synthetic game log records."""

import contextlib
import io
import json
import tempfile
import unittest

from brain.acceptance.meets import main, report_files
from tests.test_score import KEY, ev, header, write

WATCH = "w-1"


def meet(t, **fields):
    base = {"id": 7, "hw": 2.5, "probed_w": 4.6, "strip": 0.3, "own_w": 1.9, "onc_w": 2.0, "v0": 14.0,
            "onc_v0": 12.0, "d0": 60.0, "rcl": 0.0, "decision": "slow", "contact": False, "gap_min": 0.6,
            "v_min": 6.0, "wait_s": 0.0, "standoff_s": 0.0, "stop_room": 20.0, "stop_need": 15.0,
            "outcome": "passed", "dur": 4.0}
    return ev(t, "meet_sample", **{**base, **fields})


def frame(t, speed, damage=0.0):
    return {"state": "manual", "ge_t": t + 100, "t": t, "dt": 0.5, "speed": speed, "damage": damage,
            "pos": [0, 0, 0], "drv": "player"}


def tr_car(t, s, d_onc, d_own=1.5, wid=2.0, own=None):
    return {"event": "w_tr_car", "run_id": False, "t": t, "ge_t": t + 100, "watch": WATCH,
            "own": {"d": d_own, "s": 0.0, "hw": 2.8, **(own or {})},
            "cars": [{"id": 42, "s": s, "d": d_onc, "hw": 2.8, "v": 15.0, "dir": "oncoming",
                      "class": "oncoming", "wid": wid},
                     {"id": 43, "s": 30.0, "d": 1.6, "hw": 2.8, "v": 15.0, "dir": "same", "class": "lead"}]}


def hand_log(speeds, damage_at=None, own_wid=None):
    own = {"wid": own_wid} if own_wid is not None else {}
    recs = [{"type": "header", "level": "beamng_earth", "jbeam": "vivace", "mod_version": "0.4.10"}]
    for i, v in enumerate(speeds):
        t = 10.0 + 0.5 * i
        recs.append(frame(t, v, 1000.0 if damage_at is not None and t >= damage_at else 0.0))
    # the oncoming car 20 m ahead at t = 18, 10 m behind at t = 19: the pass at t = 18 + 2/3
    recs += [tr_car(17.0, 45.0, -1.4, own=own), tr_car(18.0, 20.0, -1.5, own=own), tr_car(19.0, -10.0, -1.5, own=own)]
    return recs


class MeetsTest(unittest.TestCase):
    def report(self, recs):
        with tempfile.TemporaryDirectory() as folder:
            return report_files([write(folder, recs)])

    def test_ai_samples_parsed_and_scored(self):
        rep = self.report([
            header("0.4.10"), ev(0, "profile", key=KEY),
            meet(1),
            meet(2, decision="stop", wait_s=4.0, gap_min=0.4, v_min=0.0),
            meet(3, decision="standoff_pass", standoff_s=6.0, wait_s=2.0, contact=True, gap_min=0.1),
        ])
        ai = [m for m in rep["meetings"] if m["source"] == "ai"]
        self.assertEqual(len(ai), 3)
        self.assertEqual(ai[0]["car"], KEY)
        self.assertEqual(ai[0]["road_w"], 5.0)
        self.assertEqual([m["cost"] for m in ai], [0.0, 4.0, 38.0])
        self.assertEqual([m["stopped"] for m in ai], [False, True, True])
        s = rep["summary"]["ai"]
        self.assertEqual((s["n"], s["contacts"], s["stops"], s["standoff_s"], s["clean"]), (3, 1, 2, 6.0, 2))
        self.assertEqual((s["gap_p50"], s["v_min_p50"]), (0.5, 3.0))
        self.assertAlmostEqual(s["gap_p10"], 0.42)
        self.assertEqual(rep["summary"]["hand"]["n"], 0)

    def needless(self, *records):
        rep = self.report([header("0.4.12"), ev(0, "profile", key=KEY), *records])
        return rep["summary"]["ai"]

    def test_needless_stop_by_gap(self):
        s = self.needless(meet(10, decision="stop", v_min=0.0, gap_min=0.8, holds=False))
        self.assertEqual(s["needless_stops"], 1)
        case = s["needless_cases"][0]
        self.assertEqual((case["id"], case["reason"], case["ge_t"]), (7, "gap", 10))

    def test_needless_stop_by_holds_and_fits_for_the_same_id(self):
        fits = ev(8, "meet", phase="drop", reason="fits", id=7)
        s = self.needless(fits, meet(10, decision="slow", v_min=2.0, gap_min=0.5, holds=True, dur=4.0))
        self.assertEqual((s["needless_stops"], s["needless_cases"][0]["reason"]), (1, "fits"))
        both = self.needless(fits, meet(10, decision="stop", v_min=0.0, gap_min=1.5, holds=True, dur=4.0))
        self.assertEqual(both["needless_cases"][0]["reason"], "gap+fits")

    def test_not_needless_with_contact_fast_or_without_a_reason(self):
        s = self.needless(
            meet(10, decision="stop", v_min=0.0, gap_min=1.5, contact=True),                # contact
            meet(20, decision="stop", v_min=5.0, gap_min=1.5),                              # not slow enough
            meet(30, decision="drive", v_min=1.0, gap_min=1.5),                             # no stop decision
            meet(40, decision="stop", v_min=0.0, gap_min=0.79, holds=False),                # gap too tight
            ev(48, "meet", phase="drop", reason="fits", id=7),
            meet(50, decision="stop", v_min=0.0, gap_min=0.3, holds=False))                 # fits, but no holds
        self.assertEqual(s["needless_stops"], 0)

    def test_fits_of_another_id_or_another_time_does_not_count(self):
        other_id = ev(8, "meet", phase="drop", reason="fits", id=99)
        too_early = ev(1, "meet", phase="drop", reason="fits", id=7)
        not_fits = ev(8, "meet", phase="drop", reason="narrow", id=7)
        s = self.needless(other_id, too_early, not_fits,
                          meet(10, decision="stop", v_min=0.0, gap_min=0.5, holds=True, dur=4.0))
        self.assertEqual(s["needless_stops"], 0)

    def test_needless_stops_are_listed_in_the_text_report(self):
        with tempfile.TemporaryDirectory() as folder:
            path = write(folder, [header("0.4.12"), ev(0, "profile", key=KEY),
                                  meet(10, decision="stop", v_min=0.0, gap_min=1.2)])
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                main([str(path)])
        text = out.getvalue()
        self.assertIn("needless_stop 1", text)
        self.assertIn("id 7 gap", text)

    def test_missing_and_bad_fields_are_none(self):
        rep = self.report([
            header("0.4.10"),
            ev(1, "meet_sample", id=1),
            meet(2, gap_min="x", v_min=10**400, contact="no", wait_s=None, decision=5),
        ])
        bare, bad = rep["meetings"]
        self.assertIsNone(bare["gap"])
        self.assertIsNone(bare["cost"])
        self.assertIsNone(bare["stopped"])
        self.assertIsNone(bad["gap"])
        self.assertIsNone(bad["v_min"])
        self.assertIsNone(bad["contact"])
        self.assertIsNone(bad["decision"])
        self.assertEqual(bad["cost"], 0.0)
        self.assertEqual(rep["summary"]["ai"]["clean"], 0)

    def test_self_tune_fields_read_and_old_samples_unknown(self):
        new = {"bind": "meet_cap", "bsrc": "narrow", "bcap": 12.0, "holds": True, "gap_min": 0.84, "gap_c": 0.85,
               "own_off": 0.6, "onc_off": 0.24, "dmg": 0.0, "contact_dmg": False, "k_fgap": 0.6, "k_fastv": 30,
               "k_nmeet": 12, "k_stoff": 2}
        recs = [header("0.4.11"), ev(0, "profile", key=KEY), meet(1, **new),
                meet(2, **{**new, "bind": "lead", "bsrc": None, "own_off": 0.2, "contact": False,
                           "contact_dmg": True, "dmg": 120.0}),
                meet(3)]
        rep = self.report(recs)
        a, b, old = rep["meetings"]
        self.assertEqual((a["bind"], a["bsrc"], a["bcap"], a["holds"]), ("meet_cap", "narrow", 12.0, True))
        self.assertEqual((a["gap"], a["gap_c"], a["own_off"], a["onc_off"]), (0.84, 0.85, 0.6, 0.24))
        self.assertEqual(a["knobs"], {"k_fgap": 0.6, "k_fastv": 30, "k_nmeet": 12, "k_stoff": 2})
        self.assertIs(a["contact"], False)
        # the damage rise decides the contact, the geometric one is kept
        self.assertIs(b["contact"], True)
        self.assertIs(b["contact_geo"], False)
        self.assertEqual(b["cost"], 30.0)
        for k in ("bind", "bsrc", "holds", "gap_c", "own_off", "onc_off", "dmg", "contact_geo", "knobs"):
            self.assertIsNone(old[k], k)
        s = rep["summary"]["ai"]
        self.assertEqual(s["binds"], {"lead": 1, "meet_cap/narrow": 1})
        self.assertEqual(s["own_off_p50"], 0.6)   # the clean meetings only (b is a contact)
        with tempfile.TemporaryDirectory() as folder:
            path = write(folder, recs)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(main([str(path)]), 0)
        lines = out.getvalue().splitlines()
        self.assertIn("bind meet_cap/narrow", lines[0])
        self.assertIn("gap 0.84 m (edges; own 0.60 onc 0.24 centre 0.85) holds yes", lines[0])
        self.assertIn("bind ?", lines[2])
        self.assertIn("own ? onc ? centre ?", lines[2])
        self.assertIn("bind lead 1, meet_cap/narrow 1", out.getvalue())

    def test_hand_meeting_from_tracked_car_and_frames(self):
        speeds = [12.0] * 12 + [8.0, 6.0, 7.0, 9.0, 11.0, 12.0, 12.0, 12.0]  # t 10 .. 19.5
        rep = self.report(hand_log(speeds))
        hand = [m for m in rep["meetings"] if m["source"] == "hand"]
        self.assertEqual(len(hand), 1)
        m = hand[0]
        self.assertAlmostEqual(m["gap"], 3.0)
        self.assertEqual(m["gap_kind"], "centre")
        self.assertEqual(m["road_w"], 5.6)
        self.assertEqual((m["onc_w"], m["onc_v"]), (2.0, 15.0))
        self.assertEqual(m["v0"], 12.0)   # the speed 4 s before the pass (t 14.67 -> the frame at 15)
        self.assertEqual(m["v_min"], 6.0)
        self.assertIs(m["stopped"], False)
        self.assertIs(m["contact"], False)
        self.assertEqual(m["cost"], 0.0)
        s = rep["summary"]["hand"]
        self.assertEqual((s["n"], s["clean"], s["gap_p50"], s["v_min_p50"], s["gap_kind"]), (1, 1, 3.0, 6.0, "centre"))

    def test_hand_meeting_with_both_widths_stop_and_contact(self):
        speeds = [5.0] * 6 + [0.0] * 8 + [3.0] * 6  # stands t 13 .. 16.5
        rep = self.report(hand_log(speeds, damage_at=18.5))
        rep2 = self.report(hand_log(speeds, own_wid=1.8))
        m = rep["meetings"][0]
        self.assertIs(m["stopped"], True)
        self.assertEqual(m["wait_s"], 4.0)
        self.assertIs(m["contact"], True)
        self.assertEqual(m["cost"], 34.0)
        self.assertEqual(rep["summary"]["hand"]["clean"], 0)
        e = rep2["meetings"][0]
        self.assertEqual(e["gap_kind"], "edges")
        self.assertAlmostEqual(e["gap"], 3.0 - 1.9)

    def test_no_pass_without_a_bracket_or_across_a_reset(self):
        far = hand_log([10.0] * 20)
        far[-1]["cars"][0]["s"] = 5.0  # still ahead: no pass
        reset = hand_log([10.0] * 20) + [{"event": "w_stop", "run_id": False, "t": 18.5, "ge_t": 118.5}]
        self.assertEqual(self.report(far)["summary"]["hand"]["n"], 0)
        self.assertEqual(self.report(reset)["summary"]["hand"]["n"], 0)

    def test_no_sample_message_and_json(self):
        with tempfile.TemporaryDirectory() as folder:
            path = write(folder, hand_log([12.0] * 20))
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(main([str(path)]), 0)
            text = out.getvalue()
            self.assertIn("no AI meeting samples (needs 0.4.10)", text)
            self.assertIn("hand: 1 meetings", text)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(main([str(path), "--json"]), 0)
            rep = json.loads(out.getvalue())
        self.assertEqual(rep["note"], "no AI meeting samples (needs 0.4.10)")
        self.assertEqual(rep["summary"]["hand"]["n"], 1)
        self.assertEqual(rep["meetings"][0]["source"], "hand")


if __name__ == "__main__":
    unittest.main()
