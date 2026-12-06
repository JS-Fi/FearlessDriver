"""Stop and slowdown episodes from synthetic JSONL logs."""

import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest

from brain.acceptance.episodes import Events, Pt, extract, main, read_log, summary

RUN = "r1"


def drive(profile, lim=None, run=RUN, dmg=None, t_start=100.0, recover=None):
    """20 Hz samples; ``profile`` is a list of (seconds, speed from, speed to) legs."""
    pts, t = [], t_start
    for secs, v0, v1 in profile:
        n = int(secs * 20)
        for k in range(n):
            v = v0 + (v1 - v0) * k / max(n - 1, 1)
            pts.append(Pt(t=t, v=v, dmg=dmg(t) if dmg else 0.0, lim=lim(t) if lim else "none",
                          recover=bool(recover and recover(t)), run=run))
            t += 0.05
    return pts


def ev(t, event, **kw):
    return {"event": event, "ge_t": t, "drv": "own", **kw}


# 6 s at 20 m/s, brake to 2 m/s in 1 s, 4 s crawling, back to 20 m/s in 2 s, 6 s cruising
DIP = [(6, 20, 20), (1, 20, 2), (4, 2, 2), (2, 2, 20), (6, 20, 20)]


class DetectionTests(unittest.TestCase):
    def test_steady_driving_has_no_episode(self):
        self.assertEqual(extract(drive([(20, 20, 20)]), Events([])), [])

    def test_slow_steady_following_and_fast_braking_are_no_episodes(self):
        self.assertEqual(extract(drive([(10, 12, 12), (20, 12, 9)]), Events([])), [])
        self.assertEqual(extract(drive([(5, 30, 30), (2, 30, 22), (5, 22, 22)]), Events([])), [])  # not below 15 m/s

    def test_dip_is_one_episode_with_times_and_lost_seconds(self):
        (e,) = extract(drive(DIP), Events([]))
        self.assertAlmostEqual(e.v_before, 20.0, places=1)
        self.assertAlmostEqual(e.v_min, 2.0, places=1)
        self.assertFalse(e.stopped)
        self.assertEqual(e.outcome, "resumed")
        self.assertAlmostEqual(e.t0, 106.0, delta=0.15)
        self.assertGreater(e.dur, 5.0)
        self.assertLess(e.dur, 8.0)
        self.assertGreater(e.time_lost, 3.5)  # about 4 s at 10 % speed plus the ramps
        self.assertLess(e.time_lost, 6.5)
        self.assertEqual(e.cause, "unknown")

    def test_stop_is_flagged_and_two_dips_are_two_episodes(self):
        stop = [(6, 20, 20), (1, 20, 0), (3, 0, 0), (2, 0, 20), (8, 20, 20)]
        (e,) = extract(drive(stop), Events([]))
        self.assertTrue(e.stopped)
        self.assertEqual(e.v_min, 0.0)
        twice = [(6, 20, 20), (1, 20, 3), (2, 3, 20), (6, 20, 20), (1, 20, 3), (2, 3, 20), (4, 20, 20)]
        self.assertEqual(len(extract(drive(twice), Events([]))), 2)

    def test_standstill_at_the_start_is_not_an_episode(self):
        self.assertEqual(extract(drive([(5, 0, 0), (3, 0, 15), (5, 15, 15)]), Events([])), [])

    def test_gap_in_samples_splits_segments_and_run_change_too(self):
        a = drive([(6, 20, 20), (1, 20, 2), (2, 2, 2)])
        b = drive([(2, 2, 2), (2, 2, 20), (5, 20, 20)], t_start=a[-1].t + 5.0)
        eps = extract(a + b, Events([]))
        self.assertEqual(len(eps), 1)
        self.assertEqual(eps[0].outcome, "run_end")
        c = drive(DIP, run="r2", t_start=a[-1].t + 0.05)
        self.assertEqual(len(extract(a + c, Events([]))), 2)


class OutcomeTests(unittest.TestCase):
    def setUp(self):
        self.pts = drive([(6, 20, 20), (1, 20, 0), (5, 0, 0)])
        self.end = self.pts[-1].t

    def test_takeover(self):
        (e,) = extract(self.pts, Events([ev(self.end + 0.1, "override", itype="brake")]))
        self.assertEqual(e.outcome, "takeover")

    def test_parked_names_the_cause(self):
        (e,) = extract(self.pts, Events([ev(self.end, "parked", reason="turn_room")]))
        self.assertEqual((e.outcome, e.cause, e.evidence, e.detail), ("parked", "turn", "parked", "reason=turn_room"))

    def test_run_end(self):
        (e,) = extract(self.pts, Events([]))
        self.assertEqual(e.outcome, "run_end")


class CauseTests(unittest.TestCase):
    def cause(self, events, lim="none", dmg=None, profile=DIP, recover=None):
        pts = drive(profile, lim=lambda t: lim if 106 <= t <= 111 else "none", dmg=dmg, recover=recover)
        (e,) = extract(pts, Events(events))
        return e.cause, e.evidence, e.detail

    def test_veh_guard_wins_over_the_limiter(self):
        got = self.cause([ev(105.5, "veh_guard", action="wait", reason="crossing", id=7)], lim="vehicle")
        self.assertEqual(got, ("guard", "veh_guard", "action=wait reason=crossing id=7"))

    def test_veh_guard_release_is_no_evidence(self):
        self.assertEqual(self.cause([ev(105.5, "veh_guard", action="release")], lim="curve")[0], "corner")

    def test_event_too_early_is_ignored(self):
        self.assertEqual(self.cause([ev(90.0, "veh_guard", action="brake")])[0], "unknown")

    def test_narrow_and_meet(self):
        self.assertEqual(self.cause([ev(105.8, "narrow_stop", phase="made", why="room")])[0], "narrow")
        self.assertEqual(self.cause([ev(105.8, "dec", kind="meet", act="slow", why="cap_gap")])[0], "meet")
        self.assertEqual(self.cause([ev(105.8, "dec", kind="meet", act="slow", why="cap_narrow")])[0], "narrow")

    def test_pass_wait_versus_lead(self):
        wait = ev(105.0, "dec", kind="pass", act="wait", why="oncoming", tgt=3)
        self.assertEqual(self.cause([wait], lim="vehicle"), ("pass_wait", "dec", "act=wait why=oncoming tgt=3"))
        self.assertEqual(self.cause([ev(105.0, "lead", phase="new", id=3, gap=20)], lim="vehicle")[0], "lead")
        self.assertEqual(self.cause([], lim="vehicle")[0], "lead")

    def test_corner_turn_junction(self):
        self.assertEqual(self.cause([ev(105.0, "corner_wait", phase="wait", id=2)], lim="corner_wait")[0], "corner")
        self.assertEqual(self.cause([], lim="curve")[0], "corner")
        self.assertEqual(self.cause([ev(105.0, "turn", phase="probe", k=0.4)], lim="turn_room")[0], "turn")
        self.assertEqual(self.cause([ev(105.0, "corner", junction=True, r=5)], lim="curve")[0], "junction")
        self.assertEqual(self.cause([ev(105.0, "cross", phase="yield", why="yield", id=4)])[0], "junction")

    def test_evade_and_backoff(self):
        self.assertEqual(self.cause([ev(105.0, "evade", phase="start", src="pass", id="pass:3")])[0], "evade")
        self.assertEqual(self.cause([ev(105.0, "evade", phase="reject")])[0], "unknown")
        self.assertEqual(self.cause([ev(105.0, "backoff", phase="skip", why="no_way")])[0], "backoff")

    def test_damage_is_lost_control_and_beats_other_causes(self):
        got = self.cause([ev(105.5, "veh_guard", action="brake")], dmg=lambda t: 50.0 if t > 106.5 else 0.0)
        self.assertEqual(got[0], "lost_control")

    def test_lost_control_from_stopping_or_parked_reason(self):
        self.assertEqual(self.cause([ev(105.5, "stopping", reason="lost_control")])[0], "lost_control")
        self.assertEqual(self.cause([ev(105.5, "stopping", reason="goal")])[0], "unknown")
        pts = drive([(6, 20, 20), (1, 20, 0), (5, 0, 0)])
        (e,) = extract(pts, Events([ev(pts[-1].t, "parked", reason="lost_control")]))
        self.assertEqual((e.cause, e.outcome), ("lost_control", "parked"))

    def test_recover_is_a_grip_lift_not_lost_control(self):
        lift = lambda t: 106.5 < t < 107.0  # noqa: E731
        self.assertEqual(self.cause([], recover=lift)[:2], ("grip_lift", "recover"))
        self.assertEqual(self.cause([], lim="vehicle", recover=lift)[0], "grip_lift")
        # explicit decisions and geometry rank above it
        self.assertEqual(self.cause([ev(105.5, "veh_guard", action="brake")], recover=lift)[0], "guard")
        self.assertEqual(self.cause([ev(105.5, "evade", phase="start")], recover=lift)[0], "evade")
        self.assertEqual(self.cause([], lim="curve", recover=lift)[0], "corner")

    def test_pass_back_ranks_above_guard(self):
        back = ev(105.0, "pass", phase="back", why="oncoming", gap=12.5, id=3)
        self.assertEqual(self.cause([back], lim="vehicle"), ("pass_back", "pass", "phase=back why=oncoming gap=12.5 id=3"))
        got = self.cause([ev(104.5, "veh_guard", action="brake"), ev(105.0, "dec_out", res="abort", why="validate")])
        self.assertEqual(got, ("pass_back", "dec_out", "res=abort why=validate"))
        self.assertEqual(self.cause([ev(105.0, "pass", phase="skip", why="sight")])[0], "unknown")
        self.assertEqual(self.cause([ev(105.0, "dec_out", res="done")])[0], "unknown")

    def test_damage_alone_starts_an_episode(self):
        pts = drive([(10, 15, 15)], dmg=lambda t: 5.0 if t > 105 else 0.0)
        (e,) = extract(pts, Events([]))
        self.assertEqual((e.cause, e.trigger), ("lost_control", "damage"))
        self.assertAlmostEqual(e.dmg, 5.0)


class CapTests(unittest.TestCase):
    def test_takeover_cuts_the_episode_at_the_override(self):
        pts = drive([(6, 20, 20), (1, 20, 0), (5, 0, 0), (1, 0, 0)])
        t_over = pts[-1].t - 0.7  # the own samples run on a little after the override event
        (e,) = extract(pts, Events([ev(t_over, "override", itype="brake"), ev(pts[-1].t, "takeover_effective")]))
        self.assertEqual(e.outcome, "takeover")
        self.assertAlmostEqual(e.t1, t_over, delta=0.06)
        self.assertLess(e.t1, pts[-1].t - 0.6)

    def test_cap_limits_each_episode_and_shows_the_uncapped_total(self):
        pts = drive([(6, 20, 20), (1, 20, 0), (60, 0, 0)])
        (e,) = extract(pts, Events([]))
        self.assertGreater(e.time_lost, 55)
        self.assertEqual(e.counted(30), 30)
        self.assertEqual(e.counted(0), e.time_lost)
        capped = summary("x", [e], 100.0, cap=30)
        self.assertIn("30 s lost", capped)
        self.assertIn("cap 30 s/episode, uncapped 6", capped)
        self.assertIn("uncapped", summary("x", [e], 100.0, cap=0))
        self.assertNotIn("cap 30", summary("x", [e], 100.0, cap=0))
        self.assertEqual(e.row(30)["time_lost_counted"], 30)


class CliTests(unittest.TestCase):
    def test_reads_log_and_writes_jsonl(self):
        rows = [{"type": "header", "mod_version": "0.4.17"}]
        for p in drive(DIP):
            rows.append({"ge_t": p.t, "speed": p.v, "state": "driving", "drv": "own", "run_id": RUN,
                         "damage": 0, "plan": {"lim": "vehicle"}})
            rows.append({"ge_t": p.t, "speed": 0.0, "state": "manual", "drv": "player", "run_id": RUN})
        rows.append({"name": "veh_guard", "ge_t": 105.9, "action": "brake", "drv": "own", "id": 9})  # old key
        rows.append({"event": "mats", "ge_t": 105.9})
        with tempfile.TemporaryDirectory() as d:
            log = Path(d) / "beamng_earth_20261205_120000.jsonl"
            log.write_text("garbage\n" + "".join(json.dumps(r) + "\n" for r in rows), encoding="utf-8")
            out = Path(d) / "eps.jsonl"
            pts, events = read_log(log)
            self.assertEqual(len(pts), len(drive(DIP)))
            self.assertEqual(len(events.rows), 2)
            stdout = io.StringIO()
            with contextlib.redirect_stdout(stdout):
                self.assertEqual(main([str(log), "--jsonl", str(out)]), 0)
            written = [json.loads(line) for line in out.read_text(encoding="utf-8").splitlines()]
        self.assertIn("1 episodes", stdout.getvalue())
        self.assertIn("guard | 1 | 0 |", stdout.getvalue())
        self.assertEqual(len(written), 1)
        self.assertEqual(written[0]["cause"], "guard")
        self.assertIn("dur", written[0])

    def test_log_without_own_samples(self):
        with tempfile.TemporaryDirectory() as d:
            log = Path(d) / "x.jsonl"
            log.write_text(json.dumps({"ge_t": 1, "speed": 3, "state": "driving", "drv": "player"}), encoding="utf-8")
            stdout = io.StringIO()
            with contextlib.redirect_stdout(stdout):
                self.assertEqual(main([str(log)]), 0)
        self.assertIn("No own-driver samples", stdout.getvalue())


if __name__ == "__main__":
    unittest.main()
