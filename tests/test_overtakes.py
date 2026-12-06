"""brain.acceptance.overtakes on a small synthetic shadow log."""

from __future__ import annotations

import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path
from typing import Any

from brain.acceptance.overtakes import analyse, main

W = "w-1"


def wpass(t: float, lead: str, verdict: str, across: float = 1.0, **extra: Any) -> dict[str, Any]:
    return {"event": "w_pass", "ge_t": t + 0.1, "run_id": False, "t": t, "watch": W, "v": 20.0,
            "across": across, "lead": {"id": lead, "ds": 30.0, "v": 10.0, "class": "lead"},
            "verdict": verdict, "sight": 80.0, "need": 120.0, "needSpawn": 150.0, **extra}


def trcar(t: float, cars: list[dict[str, Any]]) -> dict[str, Any]:
    return {"event": "w_tr_car", "ge_t": t + 0.1, "run_id": False, "t": t, "watch": W, "cars": cars}


def synthetic() -> list[dict[str, Any]]:
    recs: list[dict[str, Any]] = [{"type": "header", "mod_version": "0.4.4"},
                                  {"event": "w_start", "ge_t": 0.0, "run_id": False, "watch": W},
                                  {"event": "w_skip", "ge_t": 1.0, "run_id": False, "why": "route"}]
    # human overtake of car1: AI said pass once, then "sight" (the paired verdict at t 12)
    recs.append(wpass(10.0, "car1", "pass"))
    for t, vd, ac in [(11.0, "sight", 1.0), (12.0, "sight", 0.5), (13.0, "sight", -0.5), (14.0, "sight", -1.0)]:
        recs.append(wpass(t, "car1", vd, ac, blk={"d": 40.0, "hit": 35.0}, slack=-0.734,
                          oncs=[{"id": "o1", "s": 90.0, "v": 15.0}, {"id": "o2", "s": 140.0, "v": 14.0}]))
    recs.append(trcar(16.0, [{"id": "car1", "s": -8.0, "class": "behind"}]))
    # a chance the player ignored: car2, "pass" for 2.5 s, never overtaken
    for i in range(6):
        recs.append(wpass(40.0 + 0.5 * i, "car2", "pass"))
    recs.append(trcar(45.0, [{"id": "car2", "s": 25.0, "class": "lead"}]))
    recs.append({"event": "w_pause", "ge_t": 50.0, "run_id": False, "watch": W, "why": "window"})
    # car3: a hold-up that never ends with car3 behind: no overtake
    for i in range(5):
        recs.append(wpass(60.0 + i, "car3", "lead" if i % 2 else "fit"))
    recs.append(trcar(66.0, [{"id": "car3", "s": 20.0, "class": "lead"}]))
    recs.append({"event": "w_stop", "ge_t": 80.0, "run_id": False, "watch": W, "why": "off"})
    return recs


def write(d: str, name: str, recs: list[dict[str, Any]]) -> Path:
    p = Path(d) / name
    p.write_text("\n".join(json.dumps(r) for r in recs) + "\n", encoding="utf-8")
    return p


class OvertakesTest(unittest.TestCase):
    def test_detects_overtake_missed_chance_and_pause(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            res = analyse(write(d, "beamng_west_20261128_120000.jsonl", synthetic()))
        self.assertTrue(res.has_shadow)
        self.assertEqual([o.lead for o in res.overtakes], ["car1"])
        o = res.overtakes[0]
        self.assertEqual(o.t_cross, 13.0)
        self.assertEqual(o.pair["verdict"], "sight")
        self.assertEqual(o.pair["_t"], 12.0)
        self.assertEqual(o.first_pass_t, 10.0)
        self.assertEqual([(m.lead, m.t0, m.t1) for m in res.missed], [("car2", 40.0, 42.5)])
        self.assertEqual(sum(res.pauses.values()), 1)
        self.assertEqual(dict(res.skips), {"route": 1})
        self.assertEqual(dict(res.holds), {"sight": 1})

    def test_report_fields(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            p = write(d, "beamng_west_20261128_120000.jsonl", synthetic())
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(main([str(p)]), 0)
        text = out.getvalue()
        self.assertIn("12:00:13 lead=car1", text)
        self.assertIn("verdict=sight", text)
        self.assertIn("oncs=2 (nearest s=90.0 v=15.0)", text)
        self.assertIn("slack=-0.73 ", text)  # the oncoming lane's time slack of the reservation check
        self.assertIn("first_pass=12:00:10 (3.0 s before)", text)
        self.assertIn("12:00:40 lead=car2 lasted 2.5 s", text)
        self.assertIn("1 overtakes: 1 clean, the AI would have tried 0 of them", text)
        self.assertNotIn("car3", text.split("Missed chances")[0])

    def test_report_bold_why(self) -> None:
        recs = synthetic()
        for r in recs:
            if r.get("event") == "w_pass" and r.get("_t", r.get("t")) == 12.0:
                r.update(boldWhy="floor", floor=95.5, hardMin=60.25, boldDiv=20.0)
        with tempfile.TemporaryDirectory() as d:
            p = write(d, "beamng_west_20261128_120000.jsonl", recs)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(main([str(p)]), 0)
        self.assertIn("needSpawn=150.0 boldWhy=floor floor=95.5 hardMin=60.2", out.getvalue())
        self.assertNotIn("boldWhy", self.analyse_and_format(synthetic()))

    def analyse_and_format(self, recs: list[dict[str, Any]]) -> str:
        with tempfile.TemporaryDirectory() as d:
            p = write(d, "beamng_west_20261128_120000.jsonl", recs)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                main([str(p)])
        return out.getvalue()

    def analyse_recs(self, recs: list[dict[str, Any]]):  # noqa: ANN201
        with tempfile.TemporaryDirectory() as d:
            return analyse(write(d, "beamng_west_20261128_120000.jsonl", recs))

    def test_clock_follows_ge_time_across_a_pause(self) -> None:
        """The car clock starts 100 s after the file's first ge_t and stops for 30 s: the
        printed times follow ge_t on both sides of the pause."""
        recs: list[dict[str, Any]] = [{"event": "w_start", "ge_t": 1000.0, "run_id": False, "watch": W}]

        def at(ge: float, rec: dict[str, Any]) -> dict[str, Any]:  # car clock: ge - 1100 before the pause, - 1130 after
            rec["ge_t"] = ge
            rec["t"] = ge - 1100.0 if ge < 1200.0 else ge - 1130.0
            return rec

        for ge, lead in [(1110.0, "car1"), (1260.0, "car2")]:
            for i, (vd, ac) in enumerate([("pass", 1.0), ("sight", 1.0), ("sight", 0.5), ("sight", -0.5), ("sight", -1.0)]):
                recs.append(at(ge + i, wpass(0.0, lead, vd, ac)))
            recs.append(at(ge + 6.0, trcar(0.0, [{"id": lead, "s": -8.0, "class": "behind"}])))
        with tempfile.TemporaryDirectory() as d:
            p = write(d, "beamng_west_20261128_120000.jsonl", recs)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(main([str(p)]), 0)
        text = out.getvalue()
        # crossing at ge 1113 / 1263: 113 s and 263 s after the first ge_t
        self.assertIn("12:01:53 lead=car1", text)
        self.assertIn("12:04:23 lead=car2", text)

    def test_clock_without_ge_t_keeps_car_clock(self) -> None:
        recs = [{k: v for k, v in r.items() if k != "ge_t"} for r in synthetic()]
        with tempfile.TemporaryDirectory() as d:
            p = write(d, "beamng_west_20261128_120000.jsonl", recs)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(main([str(p)]), 0)
        self.assertIn("12:00:13 lead=car1", out.getvalue())

    def test_one_clock_watch_started_late(self) -> None:
        """P5c: the watch began 51 s after the VM. Every car-side record carries the
        vdrive clock as t (the tracker's own clock is tr_t); ge_t is never used as t."""
        recs: list[dict[str, Any]] = [{"event": "w_start", "ge_t": 50.0, "t": 51.0, "run_id": False, "watch": W}]
        for i in range(12):
            t = 60.0 + 0.5 * i
            recs.append(wpass(t, "car1", "pass" if t < 63 else "sight", 1.0 if t < 64.5 else -0.5))
        # a record without t (an old tracker's) is not timed by GE's clock
        recs.append({"event": "w_tr_car", "ge_t": 62.0, "run_id": False, "watch": W,
                     "cars": [{"id": "car1", "s": -5.0}]})
        rec = trcar(66.0, [{"id": "car1", "s": -6.0, "class": "behind"}])
        rec["tr_t"] = 15.0
        recs.append(rec)
        res = self.analyse_recs(recs)
        self.assertEqual(len(res.overtakes), 1)
        o = res.overtakes[0]
        self.assertEqual((o.t_cross, o.t_behind), (64.5, 66.0))
        self.assertEqual(o.pair["_t"], 63.5)
        self.assertEqual(o.first_pass_t, 60.0)

    def test_behind_sighting_closes_one_overtake_last_crossing(self) -> None:
        """P5c: a crossing at t 2 back into the lane, the real overtake at t 17, one
        behind sighting at t 18: one overtake, crossing 17, the verdict at t 16."""
        def recs(times: list[float]) -> list[dict[str, Any]]:
            out = []
            for t in times:
                across = -0.4 if 2.0 <= t < 3.0 or t >= 17.0 else 1.0
                out.append(wpass(t, "car1", "pass" if t < 5 else "sight", across))
            out.append(trcar(18.0, [{"id": "car1", "s": -5.0, "class": "behind"}]))
            return out
        one = [0.5 * i for i in range(36)]                            # 0 .. 17.5, one episode
        two = [0.5 * i for i in range(7)] + [16.0, 16.5, 17.0, 17.5]  # 0 .. 3 and 16 .. 17.5
        for name, times in (("one episode", one), ("two episodes", two)):
            with self.subTest(name):
                res = self.analyse_recs(recs(times))
                self.assertEqual(len(res.overtakes), 1)
                o = res.overtakes[0]
                self.assertEqual((o.t_cross, o.t_behind), (17.0, 18.0))
                self.assertEqual(o.pair["_t"], 16.0)
                self.assertEqual(o.pair["verdict"], "sight")

    def test_missed_run_breaks_at_a_gap_or_a_pause(self) -> None:
        """P5c: two single "pass" verdicts with a w_pause (or only a long gap)
        between are no missed chance; a real 2.5 s run still is."""
        pause = {"event": "w_pause", "ge_t": 30.1, "t": 30.0, "run_id": False, "watch": W, "why": "window"}
        cases = {
            "pause": [wpass(10.0, "car1", "pass"), pause, wpass(60.0, "car1", "pass")],
            "gap": [wpass(10.0, "car1", "pass"), wpass(10.5, "car1", "pass"), wpass(60.0, "car1", "pass"),
                    wpass(60.5, "car1", "pass")],
            "short pause": [wpass(t, "car1", "pass") for t in (0.0, 0.5, 1.0)]
            + [dict(pause, t=1.2, ge_t=1.3)] + [wpass(t, "car1", "pass") for t in (1.5, 2.0, 2.5)],
        }
        for name, recs in cases.items():
            with self.subTest(name):
                self.assertEqual(self.analyse_recs(recs).missed, [])
        real = [wpass(40.0 + 0.5 * i, "car2", "pass") for i in range(6)]
        self.assertEqual([(m.t0, m.t1) for m in self.analyse_recs(real).missed], [(40.0, 42.5)])

    def test_log_without_shadow_records(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            p = write(d, "beamng_west_20261128_130000.jsonl",
                      [{"type": "header"}, {"event": "run_start", "ge_t": 1.0, "run_id": "r1"}])
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(main([str(p)]), 0)
        self.assertIn("no shadow log in this file", out.getvalue())


def tele(t: float, speed: float = 20.0, damage: float = 0.0) -> dict[str, Any]:
    return {"ge_t": t + 0.1, "t": t, "speed": speed, "damage": damage, "state": "manual"}


def passing(lead: str = "car1", t0: float = 10.0, lead_v: float = 10.0, own_d: float = 1.5, lead_d: float = 1.5,
            behind_class: str = "behind", behind_s: float = -8.0, dOwn: list[float] | None = None) -> list[dict[str, Any]]:
    """A human pass of ``lead``: verdicts t0 .. t0+4 (one a second), the dOwn series (default
    1.2, 0.5, -0.5, -1.0, -1.0 = across from t0+2), the lead seen behind at t0+5."""
    dn = dOwn or [1.2, 0.5, -0.5, -1.0, -1.0]
    recs = []
    for i, d in enumerate(dn):
        r = wpass(t0 + i, lead, "sight", across=0.3, dOwn=d)
        r["lead"]["v"] = lead_v
        recs.append(r)
        recs.append(trcar(t0 + i + 0.5, [{"id": lead, "s": 20.0 - 5 * i, "d": lead_d, "class": "lead", "v": lead_v}]))
        recs[-1]["own"] = {"d": own_d}
    rec = trcar(t0 + 5.0, [{"id": lead, "s": behind_s, "d": lead_d, "class": behind_class, "v": lead_v}])
    rec["own"] = {"d": own_d}
    recs.append(rec)
    return recs


class AnalysisFixesTest(unittest.TestCase):
    def run_recs(self, recs: list[dict[str, Any]]):  # noqa: ANN202
        with tempfile.TemporaryDirectory() as d:
            return analyse(write(d, "beamng_west_20261128_120000.jsonl",
                                 [{"event": "w_start", "ge_t": 0.0, "run_id": False, "watch": W}] + recs))

    def test_a_car_of_another_road_leg_is_never_behind(self) -> None:
        self.assertEqual(len(self.run_recs(passing()).overtakes), 1)
        self.assertEqual(self.run_recs(passing(behind_class="off", behind_s=-20.0)).overtakes, [])

    def test_a_reset_ends_the_search_for_a_sighting_behind(self) -> None:
        recs = passing()
        recs.append({"event": "w_stop", "ge_t": 12.6, "t": 12.5, "run_id": False, "watch": W, "why": "reset"})
        recs.sort(key=lambda r: r.get("t", 0.0))
        self.assertEqual(self.run_recs(recs).overtakes, [])
        # a reset after the sighting leaves the overtake, marked as a crash
        late = passing() + [{"event": "w_stop", "ge_t": 16.1, "t": 16.0, "run_id": False, "watch": W, "why": "reset"}]
        res = self.run_recs(late)
        self.assertEqual([o.crash for o in res.overtakes], ["reset"])

    def test_a_sighting_far_behind_or_after_the_lead_left_the_road_is_no_overtake(self) -> None:
        self.assertEqual(self.run_recs(passing(behind_s=-52.0)).overtakes, [])
        recs = passing()
        off = trcar(12.2, [{"id": "car1", "s": -150.0, "d": 40.0, "class": "off"}])
        off["own"] = {"d": 1.5}
        recs.append(off)
        recs.sort(key=lambda r: r.get("t", 0.0))
        self.assertEqual(self.run_recs(recs).overtakes, [])

    def test_the_crossing_is_the_own_car_across_the_divider_not_the_leads_across(self) -> None:
        """The player hugs the centre line: ``across`` < 0 from the start, dOwn < 0 only at t 12."""
        o = self.run_recs(passing(dOwn=[0.4, 0.3, -0.2, -0.8, -1.0]))
        self.assertEqual(o.overtakes[0].t_cross, 12.0)
        # without dOwn (an older log) the lead's across is the fallback
        recs = passing()
        for r in recs:
            r.pop("dOwn", None)
            if r.get("event") == "w_pass":
                r["across"] = -0.5 if r["t"] >= 11.0 else 1.0
        self.assertEqual(self.run_recs(recs).overtakes[0].t_cross, 11.0)

    def test_nearest_oncoming_is_the_closest_not_the_first(self) -> None:
        recs = passing()
        for r in recs:
            if r.get("event") == "w_pass" and r["t"] == 11.0:
                r["oncs"] = [{"id": "o1", "s": 140.0, "v": 14.0}, {"id": "o2", "s": 35.0, "v": 15.0}]
        text = AnalysisFixesTest.report(recs)
        self.assertIn("oncs=2 (nearest s=35.0 v=15.0)", text)

    @staticmethod
    def report(recs: list[dict[str, Any]]) -> str:
        with tempfile.TemporaryDirectory() as d:
            p = write(d, "beamng_west_20261128_120000.jsonl",
                      [{"event": "w_start", "ge_t": 0.0, "run_id": False, "watch": W}] + recs)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                main([str(p)])
        return out.getvalue()

    def test_a_nearside_pass_and_a_standing_lead_are_marked(self) -> None:
        right = self.run_recs(passing(own_d=4.5, lead_d=1.5, dOwn=[3.0, 3.5, 3.8, 4.0, 4.0]))
        self.assertEqual([(o.side, o.clean) for o in right.overtakes], [("near", False)])
        standing = self.run_recs(passing(lead_v=0.0))
        self.assertEqual([(o.standing, o.clean) for o in standing.overtakes], [(True, False)])
        left = self.run_recs(passing())
        self.assertEqual([(o.side, o.standing, o.clean) for o in left.overtakes], [("far", False, True)])
        text = self.report(passing(own_d=4.5, dOwn=[3.0, 3.5, 3.8, 4.0, 4.0]) + passing("car2", 40.0, lead_v=0.0))
        self.assertIn("[nearside]", text)
        self.assertIn("[standing lead]", text)
        self.assertIn("2 overtakes: 0 clean, the AI would have tried 0 of them; 0 crashed, 1 nearside, "
                      "1 of a standing lead", text)

    def test_left_hand_traffic_is_inferred_and_mirrors_the_sides(self) -> None:
        """Own lane at d < 0, oncoming at d > 0 (England): d > 0 is across the divider and the
        nearside is beyond the lead towards more negative d."""
        def lht(recs: list[dict[str, Any]]) -> list[dict[str, Any]]:
            onc = [trcar(t + 0.2, [{"id": f"o{t}", "s": 50.0, "d": 1.6, "dir": "oncoming", "class": "lead"},
                                   {"id": f"s{t}", "s": 80.0, "d": -1.6, "dir": "same", "class": "lead"}])
                   for t in range(5)]
            return onc + recs
        # a normal pass in the oncoming lane: dOwn > 0 is across, the pass is a far one (clean)
        far = self.run_recs(lht(passing(own_d=1.5, lead_d=-1.5, dOwn=[-1.2, -0.5, 0.5, 1.0, 1.0])))
        self.assertEqual([(o.t_cross, o.side, o.clean) for o in far.overtakes], [(12.0, "far", True)])
        # beyond the near edge without crossing: more negative d than the lead by > RIGHT_DIFF_M
        near = self.run_recs(lht(passing(own_d=-4.5, lead_d=-1.5, dOwn=[-3.0, -3.5, -3.8, -4.0, -4.0])))
        self.assertEqual([(o.side, o.clean) for o in near.overtakes], [("near", False)])
        self.assertIn("[nearside]", self.report(lht(passing(own_d=-4.5, lead_d=-1.5,
                                                            dOwn=[-3.0, -3.5, -3.8, -4.0, -4.0]))))
        # without the oncoming-car evidence the same far pass reads as right-hand traffic: not across
        self.assertEqual(self.run_recs(passing(own_d=1.5, lead_d=-1.5, dOwn=[-1.2, -0.5, 0.5, 1.0, 1.0])).overtakes[0].t_cross,
                         10.0)

    def test_crash_from_a_damage_jump(self) -> None:
        recs = passing() + [tele(t / 2, 20.0, 0.0 if t / 2 < 13.0 else 900.0) for t in range(16, 40)]
        self.assertEqual([o.crash for o in self.run_recs(recs).overtakes], ["damage"])
        # the same damage long before the crossing is another event
        old = passing() + [tele(t / 2, 20.0, 0.0 if t / 2 < 3.0 else 900.0) for t in range(0, 40)]
        self.assertEqual([o.crash for o in self.run_recs(old).overtakes], [None])

    def test_crash_from_a_speed_collapse_beside_a_car(self) -> None:
        samples = [tele(14.0, 20.0), tele(14.25, 12.0), tele(14.5, 2.0), tele(15.0, 1.0)]
        self.assertEqual([o.crash for o in self.run_recs(passing() + samples).overtakes], ["collapse"])
        # braking from the same speed with no car within 5 m is no crash
        far = passing(lead_d=12.0)
        self.assertEqual([o.crash for o in self.run_recs(far + samples).overtakes], [None])

    def test_summary_counts_the_clean_overtakes_and_the_ais_tries_among_them(self) -> None:
        recs = passing("car1", 10.0)
        recs += passing("car2", 40.0) + [tele(46.0, 20.0, 0.0), tele(46.5, 20.0, 900.0)]
        for r in passing("car3", 70.0):
            if r.get("event") == "w_pass":
                r["verdict"] = "pass"
            recs.append(r)
        text = self.report(recs)
        self.assertIn("3 overtakes: 2 clean, the AI would have tried 1 of them; 1 crashed, 0 nearside", text)


if __name__ == "__main__":
    unittest.main()
