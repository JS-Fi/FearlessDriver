"""brain.acceptance on small synthetic game logs."""

from __future__ import annotations

import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path
from typing import Any

from brain.acceptance import checks
from brain.acceptance.__main__ import main, select
from brain.acceptance.log import Run, read_runs

RUN = "r_test_1"


def sample(t: float, x: float = 0.0, y: float = 0.0, speed: float = 20.0, thr: float = 0.3, brk: float = 0.0,
           **plan: Any) -> dict[str, Any]:
    return {"ge_t": t, "run_id": RUN, "state": "driving", "speed": speed, "pos": [x, y, 0.0],
            "input": {"throttle": thr, "brake": brk}, "damage": 0, "plan": plan}


def event(name: str, t: float, run_id: str = RUN, **fields: Any) -> dict[str, Any]:
    return {"event": name, "ge_t": t, "run_id": run_id, **fields}


def straight(t0: float, speed: float, length: float = 1000.0, run_id: str = RUN, **plan: Any) -> list[dict]:
    """Samples at 20 Hz driving +x from 0 to ``length`` at ``speed``."""
    out, t, x = [], t0, 0.0
    while x <= length:
        rec = sample(t, x=x, speed=speed, **plan)
        rec["run_id"] = run_id
        out.append(rec)
        t, x = t + 0.05, x + speed * 0.05
    return out


class LogCase(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def write(self, records: list[dict], name: str = "beamng_earth_20261126_120000.jsonl") -> Path:
        path = self.dir / name
        header = {"type": "header", "jbeam": "luxsedan", "mod_version": "0.4.2"}
        path.write_text("\n".join(json.dumps(r) for r in [header, *records]) + "\nnot json\n", encoding="utf-8")
        return path

    def run_of(self, records: list[dict]) -> Run:
        runs = read_runs(self.write(records))
        self.assertEqual(len(runs), 1)
        return runs[0]


class LogTests(LogCase):
    def test_read_groups_by_run_and_skips_bad_lines(self) -> None:
        recs = [sample(1.0), event("line", 1.5, value="full"), sample(2.0)]
        recs.append({**sample(3.0), "run_id": "r_other"})
        runs = read_runs(self.write(recs))
        self.assertEqual([r.run_id for r in runs], [RUN, "r_other"])
        self.assertEqual(len(runs[0].samples), 2)
        self.assertEqual(runs[0].events_of("line")[0]["value"], "full")
        self.assertEqual((runs[0].jbeam, runs[0].mod_version), ("luxsedan", "0.4.2"))


class LineTests(LogCase):
    def test_short_centre_episode_is_a_hop_long_one_is_not(self) -> None:
        run = self.run_of([
            sample(0.0),
            event("line", 10.0, value="centre", why="hw_missing"), event("line", 11.0, value="full"),
            event("line", 20.0, value="centre", why="solve_fail"), event("line", 25.0, value="lane"),
        ])
        r = checks.line_hops(run)
        self.assertEqual(r.centre_episodes, 2)
        self.assertEqual([(t, why) for t, _, why in r.hops], [(10.0, "hw_missing")])
        self.assertFalse(r.ok)
        self.assertIsNone(r.path_jumps)

    def test_no_line_events_is_ok_and_dev_step_is_counted(self) -> None:
        run = self.run_of([sample(0.0, dev=0.1), sample(0.05, dev=1.2), sample(0.1, dev=1.25)])
        r = checks.line_hops(run)
        self.assertTrue(r.ok)
        self.assertEqual(len(r.dev_steps), 1)


class PedalTests(LogCase):
    def following(self, pedal: Any) -> list[dict]:
        out = []
        for i in range(200):  # 10 s at 20 Hz
            t = i * 0.05
            thr, brk = pedal(t)
            out.append(sample(t, x=20 * t, thr=thr, brk=brk, veh_id=7, veh_gap=25.0))
        return out

    def test_swinging_pedals_fail_the_limit(self) -> None:
        # throttle and brake swap every 0.5 s -> ~10 switches per 5 s
        run = self.run_of(self.following(lambda t: (0.5, 0.0) if int(t / 0.5) % 2 == 0 else (0.0, 0.2)))
        r = checks.pedal_switches(run)
        self.assertEqual(r.windows, 1)  # 9.95 s of following: one full 5 s window
        self.assertFalse(r.ok)
        self.assertGreaterEqual(r.worst[0], 9)

    def test_steady_part_throttle_with_lifts_passes(self) -> None:
        # a lift (both pedals off) is not a switch; one brake touch in 10 s is
        run = self.run_of(self.following(lambda t: (0.0, 0.0) if 3 < t < 4 else (0.0, 0.3) if 6 < t < 6.3
                                         else (0.35, 0.0)))
        r = checks.pedal_switches(run)
        self.assertEqual(r.follow_switches, 2)
        self.assertTrue(r.ok)

    def test_no_lead_is_no_verdict(self) -> None:
        run = self.run_of([sample(i * 0.05, x=i) for i in range(200)])
        self.assertIsNone(checks.pedal_switches(run).ok)


class GripTests(LogCase):
    def test_slide_counts_and_a_lateral_drop(self) -> None:
        run = self.run_of([
            sample(0.0, surf="SAND", kl=0.57), sample(30.0, surf="SAND", kl=0.5),
            event("learn_obs", 5.0, what="slide", ctl="ok"), event("learn_obs", 6.0, what="slide", ctl="ok"),
            event("learn_obs", 7.0, what="slide", ctl="cost"),
            event("learn", 7.0, why="slide_cost", dir="lat", surf="SAND", bin=1, old=0.57, new=0.5),
            event("learn", 8.0, why="steady", dir="lat", surf="SAND", bin=2, old=0, new=0.4),
        ])
        r = checks.grip(run)
        self.assertEqual(dict(r.slides), {"ok": 2, "cost": 1})
        self.assertEqual(r.losses["slide_cost/lat"], 1)
        self.assertEqual(r.lateral[("SAND", 1)], (0.57, 0.5, 1))
        self.assertEqual(r.kl["SAND"], (0.57, 0.5))
        self.assertFalse(r.ok)

    def test_controlled_slides_and_a_first_learned_value_pass(self) -> None:
        run = self.run_of([
            sample(0.0), event("learn_obs", 5.0, what="slide", ctl="ok"),
            event("learn", 8.0, why="steady", dir="lat", surf="SAND", bin=2, old=0, new=0.4),
            event("learn", 9.0, why="loss", dir="brake", surf="SAND", bin=2, old=0.5, new=0.45),
        ])
        r = checks.grip(run)
        self.assertTrue(r.ok)
        self.assertEqual(r.losses["loss/brake"], 1)

    def test_slide_lost_needs_a_look(self) -> None:
        run = self.run_of([sample(0.0), event("learn_obs", 5.0, what="slide", ctl="lost")])
        r = checks.grip(run)
        self.assertEqual(r.lost_times, [5.0])
        self.assertFalse(r.ok)


class MeetTests(LogCase):
    def test_long_traffic_wait_and_meet_phases(self) -> None:
        run = self.run_of([
            sample(0.0), sample(80.0),
            event("meet", 9.0, id=5, phase="candidate", reason="road"), event("meet", 9.2, id=5, phase="probe"),
            event("meet", 9.6, id=5, phase="ok"), event("meet", 20.0, id=5, phase="drop", reason="passed"),
            event("lane_slow", 9.5, id=5, skip="across", meetS=30.0, v=12.0),
            event("veh_guard", 9.8, action="brake", id=5, tc=2.5, v=12.0),
            event("veh_guard", 10.0, action="wait", id=5, reason="oncoming"),
            event("veh_guard", 70.0, action="go", id=5, waited=60.0),
        ])
        r = checks.meetings(run)
        self.assertEqual([p for _, p, _ in r.meets[5]], ["candidate", "probe", "ok", "drop"])
        self.assertEqual(r.waits, [(10.0, 60.0, 5, "oncoming", False)])
        self.assertEqual(len(r.guard), 1)
        self.assertEqual(r.lane_slow[0]["skip"], "across")
        self.assertFalse(r.ok)

    def test_short_wait_passes_and_open_wait_runs_to_the_end(self) -> None:
        run = self.run_of([
            sample(0.0), sample(30.0),
            event("veh_guard", 10.0, action="wait", id=5), event("veh_guard", 14.0, action="go", id=5, waited=4.0),
            event("veh_guard", 25.0, action="wait", id=6),
        ])
        r = checks.meetings(run)
        self.assertEqual([(t, s, o) for t, s, _, _, o in r.waits], [(10.0, 4.0, False), (25.0, 5.0, True)])
        self.assertTrue(r.ok)


class TimerTests(LogCase):
    def test_same_road_twice_compares_the_shared_stretch(self) -> None:
        recs = straight(0.0, 10.0, run_id="r_a") + straight(200.0, 20.0, run_id="r_b")
        a, b = read_runs(self.write(recs))
        sh = checks.shared_stretch(a, b)
        self.assertIsNotNone(sh)
        self.assertGreater(sh.length, 950)
        self.assertAlmostEqual(sh.time_a, 2 * sh.time_b, delta=1.0)

    def test_opposite_direction_is_not_shared(self) -> None:
        back = straight(200.0, 20.0, run_id="r_b")
        for r in back:
            r["pos"][0] = 1000.0 - r["pos"][0]
        a, b = read_runs(self.write(straight(0.0, 10.0, run_id="r_a") + back))
        self.assertIsNone(checks.shared_stretch(a, b))


class CommandTests(LogCase):
    def test_folder_reads_the_newest_day_and_reports_every_item(self) -> None:
        self.write(straight(0.0, 10.0, run_id="r_old"), "beamng_earth_20261120_100000.jsonl")
        recs = straight(0.0, 10.0, run_id="r_a") + straight(200.0, 20.0, run_id="r_b")
        recs.append(event("line", 30.0, run_id="r_a", value="centre", why="hw_missing"))
        recs.append(event("line", 31.0, run_id="r_a", value="full"))
        self.write(recs, "beamng_earth_20261126_120000.jsonl")
        self.assertEqual([p.name for p in select([self.dir], False, None)], ["beamng_earth_20261126_120000.jsonl"])
        self.assertEqual(len(select([self.dir], True, None)), 2)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.assertEqual(main([str(self.dir)]), 0)
        text = out.getvalue()
        for head in ("Kohta 1 – linjan hypyt", "Kohta 1 – aikamittari", "Kohta 2", "Kohta 3", "Kohdat 4–6"):
            self.assertIn(head, text)
        self.assertIn("#1  HUOM  1 hyppy", text)
        self.assertIn("#1→#2  OK", text)
        self.assertNotIn("r_old", text)


if __name__ == "__main__":
    unittest.main()
