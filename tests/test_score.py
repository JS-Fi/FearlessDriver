"""brain.acceptance.score on small synthetic run logs."""

from __future__ import annotations

import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path
from typing import Any

from brain.acceptance.score import behind_cost, format_row, main, score_files

RID = "r20261130_120000_1_1"
NAME = "beamng_earth_20261130_120000.jsonl"
KEY = "vivace|vehicles/vivace/ardente_S.pc|abc"


def header(version: str = "0.4.8") -> dict[str, Any]:
    return {"type": "header", "level": "beamng_earth", "jbeam": "vivace", "mod_version": version}


def sample(t: float, x: float, speed: float, damage: float = 0.0, goal: float = 500.0,
           plan: dict[str, Any] | None = None, **extra: Any) -> dict[str, Any]:
    rec = {"run_id": RID, "ge_t": t, "t": t, "state": "driving", "speed": speed, "pos": [x, 0.0, 0.0],
           "dist_to_goal": goal, "damage": damage, "input": {"throttle": 0.3, "brake": 0.0},
           "plan": {"surf": "ASPHALT", "veh_wait": 0, "lim": "none", **(plan or {})}}
    rec.update(extra)
    return rec


def ev(t: float, name: str, **f: Any) -> dict[str, Any]:
    return {"run_id": RID, "ge_t": t, "event": name, "drv": "own", **f}


def drive(t0: float, t1: float, x0: float, v: float, dt: float = 0.1, **kw: Any) -> list[dict[str, Any]]:
    out, n = [], int(round((t1 - t0) / dt))
    for i in range(n):
        out.append(sample(t0 + i * dt, x0 + v * i * dt, v, **kw))
    return out


def write(d: str, recs: list[dict[str, Any]], name: str = NAME) -> Path:
    p = Path(d) / name
    p.write_text("\n".join(json.dumps(r) for r in recs) + "\n", encoding="utf-8")
    return p


def score(recs: list[dict[str, Any]]) -> dict[str, Any]:
    with tempfile.TemporaryDirectory() as d:
        rows = score_files([write(d, recs)])
    assert len(rows) == 1, rows
    return rows[0]


class ScoreTest(unittest.TestCase):
    def test_distance_time_surface_car_and_map(self) -> None:
        recs = [header(), ev(0.0, "profile", key=KEY)]
        recs += drive(0.0, 10.0, 0.0, 20.0)
        recs += drive(10.0, 20.0, 200.0, 20.0, plan={"surf": "DIRT_DUSTY"})
        r = score(recs)
        self.assertEqual(r["car"], KEY)
        self.assertEqual(r["map"], "beamng_earth")
        self.assertAlmostEqual(r["km"], 0.4, delta=0.01)
        self.assertAlmostEqual(r["dur_s"], 19.9, delta=0.2)
        self.assertAlmostEqual(r["avg_kmh"], 72.0, delta=1.0)
        self.assertAlmostEqual(r["surf"]["ASPHALT"], 0.5, delta=0.02)
        self.assertEqual(r["start"], "2026-11-30 12:00:00")

    def test_distance_and_timed_signals_use_the_simulation_clock(self) -> None:
        recs = drive(0.0, 10.1, 0.0, 20.0)
        for rec in recs:
            rec["ge_t"] *= 2
            rec["dt"] = 0.1
            rec["plan"].update(veh_id=7, veh_gap=20, veh_vl=15, lim="vehicle")
        # A missing dt falls back to simulation t, including when GE advances twice as fast.
        del recs[-1]["dt"]
        row = score([header()] + recs)
        self.assertEqual((row["dur_s"], row["km"], row["avg_kmh"], row["behind_s"]), (10.0, 0.2, 72.0, 10.0))

    def test_missing_simulation_clock_does_not_fall_back_to_ge_time(self) -> None:
        recs = drive(0.0, 1.0, 0.0, 20.0)
        for rec in recs:
            rec["t"] = "bad"
        row = score([header()] + recs)
        for key in ("dur_s", "km", "avg_kmh", "stuck_s"):
            self.assertIsNone(row[key], key)
        self.assertIn("?km ?s ?km/h", format_row(row))

    def test_malformed_fields_are_ignored_and_later_runs_are_reported(self) -> None:
        bad_id = "r20261330_120000_1_1"
        broken_sample = dict(sample(0.2, 0.0, 0.0, run_id=bad_id, pos=[None, 0],
                                    damage=10**400, plan={"lim": [], "veh_wait": []}), speed=[])
        recs = [dict(header(), jbeam=[], level={}, mod_version=[]),
                sample(0.0, 0.0, 20.0, run_id=bad_id, damage=None), broken_sample,
                ev(0.2, "profile", run_id=bad_id, drv=[], key={}),
                sample(0.4, 8.0, 20.0, run_id=bad_id, damage=None), sample(0.5, 0.0, 15.0)]
        with tempfile.TemporaryDirectory() as d:
            path = write(d, recs, "session.jsonl")
            rows = {r["run_id"]: r for r in score_files([path])}
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(main([str(path)]), 0)
            self.assertIn("== per car (2 runs)", out.getvalue())
        bad = rows[bad_id]
        for key in ("start", "car", "map", "version", "damage", "km", "avg_kmh"):
            self.assertIsNone(bad[key], key)
        self.assertEqual(bad["dur_s"], 0.4)
        self.assertEqual(rows[RID]["start"], "2026-11-30 12:00:00")

    def test_damage_total_and_jumps(self) -> None:
        recs = [header()] + drive(0.0, 2.0, 0.0, 10.0, damage=0.0)
        recs += drive(2.0, 4.0, 20.0, 10.0, damage=100.0)   # a small rise, not a jump
        recs += drive(4.0, 6.0, 40.0, 10.0, damage=2000.0)  # a jump
        r = score(recs)
        self.assertEqual(r["damage"], 2000.0)
        self.assertEqual(r["damage_jumps"], 1)

    def test_damage_unknown_without_the_field(self) -> None:
        recs = [header()] + drive(0.0, 3.0, 0.0, 10.0)
        for rec in recs[1:]:
            del rec["damage"]
        r = score(recs)
        self.assertIsNone(r["damage"])
        self.assertIsNone(r["damage_jumps"])

    def test_pass_outcomes_and_crash(self) -> None:
        recs = [header()]
        recs += drive(0.0, 5.0, 0.0, 20.0, damage=0.0)
        recs += drive(5.0, 30.0, 100.0, 20.0, damage=1000.0)  # a hit at t 5 (during pass 1)
        recs += [ev(1.0, "pass", phase="start", id=1), ev(6.0, "pass", phase="abort", why="sight", id=1),
                 ev(10.0, "pass", phase="start", id=2), ev(15.0, "pass", phase="done", id=2),
                 ev(20.0, "pass", phase="start", id=3), ev(22.0, "pass", phase="back", why="gap", id=3),
                 ev(24.0, "pass", phase="skip", why="sight", id=4)]
        r = score(recs)
        self.assertEqual((r["pass_started"], r["pass_clean"], r["pass_abort"], r["pass_back"], r["pass_crash"]),
                         (3, 1, 1, 1, 1))

    def test_clean_pass_unknown_before_done_was_logged(self) -> None:
        recs = [header("0.4.4")] + drive(0.0, 10.0, 0.0, 20.0)
        recs += [ev(1.0, "pass", phase="start", id=1)]
        r = score(recs)
        self.assertEqual(r["pass_started"], 1)
        self.assertIsNone(r["pass_clean"])

    def test_passes_unknown_without_traffic_observation(self) -> None:
        recs = [header()] + drive(0.0, 3.0, 0.0, 10.0)
        for rec in recs[1:]:
            del rec["plan"]["veh_wait"]
        r = score(recs)
        self.assertIsNone(r["pass_started"])
        self.assertIsNone(r["behind_s"])

    def test_stuck_counts_a_standing_car_but_not_deliberate_waits(self) -> None:
        recs = [header()] + drive(0.0, 5.0, 0.0, 10.0)
        recs += drive(5.0, 15.0, 50.0, 0.0)                                   # stuck: 10 s, minus the 2 s window
        recs += drive(15.0, 20.0, 50.0, 10.0)
        recs += drive(20.0, 30.0, 100.0, 0.0, plan={"veh_wait": 1})            # a traffic wait
        recs += drive(30.0, 40.0, 100.0, 0.0, plan={"lim": "corner_wait"})     # a corner wait
        recs += drive(40.0, 50.0, 100.0, 0.0, plan={"veh_id": 7, "veh_gap": 8.0, "veh_vl": 0.0})  # queue
        recs += drive(50.0, 60.0, 100.0, 0.0, goal=5.0)                       # the route end
        r = score(recs)
        self.assertAlmostEqual(r["stuck_s"], 8.1, delta=0.3)

    def test_time_behind_a_slower_lead(self) -> None:
        recs = [header()] + drive(0.0, 10.0, 0.0, 15.0, plan={"veh_id": 7, "veh_gap": 30.0, "veh_vl": 15.0,
                                                               "lim": "vehicle"})
        recs += drive(10.0, 20.0, 150.0, 25.0, plan={"veh_id": 7, "veh_gap": 120.0, "veh_vl": 15.0,
                                                    "lim": "vehicle"})  # far: not following
        recs += drive(20.0, 30.0, 400.0, 25.0, plan={"veh_id": 8, "veh_gap": 30.0, "veh_vl": 30.0,
                                                    "lim": "curve"})    # a faster lead: free
        r = score(recs)
        self.assertAlmostEqual(r["behind_s"], 10.0, delta=0.2)

    def behind_recs(self, *stretches: float) -> list[dict[str, Any]]:
        """Free driving, then one stretch behind a slower lead per length, each ended by 3 s of free driving."""
        lead = {"veh_id": 7, "veh_gap": 20.0, "veh_vl": 10.0, "lim": "vehicle"}
        recs, t = [header()], 0.0
        for dur in stretches:
            recs += drive(t, t + 3.0, 15.0 * t, 15.0)
            t += 3.0
            recs += drive(t, t + dur, 15.0 * t, 15.0, plan=lead)
            t += dur
        recs += drive(t, t + 3.0, 15.0 * t, 15.0)
        return recs

    def test_behind_cost_two_seconds_free_then_half_a_second_per_second(self) -> None:
        for dur, cost in ((1.5, 0.0), (2.0, 0.0), (6.0, 2.0)):
            r = score(self.behind_recs(dur))
            self.assertAlmostEqual(r["behind_s"], dur, delta=0.15, msg=dur)
            self.assertAlmostEqual(r["behind_cost_s"], cost, delta=0.1, msg=dur)

    def test_behind_cost_is_summed_over_stretches_not_the_total(self) -> None:
        r = score(self.behind_recs(1.5, 6.0, 3.0))   # 0 + 2.0 + 0.5, not 0.5 x (10.5 - 2)
        self.assertAlmostEqual(r["behind_s"], 10.5, delta=0.3)
        self.assertAlmostEqual(r["behind_cost_s"], 2.5, delta=0.2)

    def test_behind_cost_unknown_without_traffic_observation(self) -> None:
        recs = [header()] + drive(0.0, 3.0, 0.0, 10.0)
        for rec in recs[1:]:
            del rec["plan"]["veh_wait"]
        self.assertIsNone(score(recs)["behind_cost_s"])

    def test_behind_cost_helper(self) -> None:
        self.assertEqual(behind_cost([1.5, 2.0, 6.0]), 2.0)
        self.assertEqual(behind_cost([]), 0.0)

    def test_time_behind_unknown_without_lead_speed(self) -> None:
        recs = [header()] + drive(0.0, 5.0, 0.0, 15.0, plan={"veh_id": 7, "veh_gap": 30.0, "lim": "vehicle"})
        self.assertIsNone(score(recs)["behind_s"])

    def test_opp_events(self) -> None:
        recs = [header()] + drive(0.0, 40.0, 0.0, 20.0)
        recs += [ev(1.0, "opp", phase="enter", why="pass", id=1),
                 ev(4.0, "opp", phase="leave", why="pass", id=1, dur=3.0, onc_id=9, onc_d=80.0, onc_v=40.0,
                    onc_t=0.8),
                 ev(10.0, "opp", phase="enter", why="evade"),
                 ev(11.5, "opp", phase="leave", why="evade", dur=1.5),
                 ev(20.0, "opp", phase="enter", why="pass", id=2),
                 ev(24.0, "opp", phase="leave", why="pass", id=2, dur=4.0, onc_id=10, onc_d=200.0, onc_v=40.0,
                    onc_t=1.0),
                 ev(30.0, "opp", phase="enter", why="other"),
                 ev(31.0, "opp", phase="leave", why="other", dur=1.0, onc_id=11, onc_d=30.0, onc_v=30.0,
                    onc_t=0.1, end=True),
                 ev(32.0, "opp", phase="enter", why="other"),
                 ev(33.0, "opp", phase="leave", dur=1.0, onc_t=0.2, nodiv=True)]
        r = score(recs)
        self.assertAlmostEqual(r["opp_s"], 10.5)
        self.assertEqual(r["opp_enters"], {"pass": 2, "evade": 1, "other": 2})
        self.assertEqual((r["onc_n"], r["near_n"]), (2, 1))
        self.assertEqual(r["onc_t_min"], 0.8)
        self.assertEqual(r["onc_t_p10"], 0.82)
        self.assertEqual(r["onc_t_med"], 0.9)
        self.assertIn("near_n 1", format_row(r))
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(main([str(write(d, recs)), "--json"]), 0)
            self.assertEqual(json.loads(out.getvalue())["near_n"], 1)

    def test_opp_open_crossing_makes_time_and_near_misses_unknown(self) -> None:
        recs = [header()] + drive(0.0, 5.0, 0.0, 20.0)
        row = score(recs + [ev(0.0, "opp", phase="on"), ev(1.0, "opp", phase="enter")])
        self.assertIsNone(row["opp_s"])
        self.assertIsNone(row["near_n"])
        row = score(recs + [ev(2.0, "opp", phase="leave", dur=1.0, onc_t=0.5),
                            ev(3.0, "opp", phase="enter", why="pass")])
        self.assertIsNone(row["opp_s"])
        self.assertIsNone(row["near_n"])
        self.assertEqual(row["onc_t_min"], 0.5)

    def test_opp_malformed_fields(self) -> None:
        recs = [header()] + drive(0.0, 5.0, 0.0, 20.0)
        row = score(recs + [ev(0.1, "opp", phase=[]), ev(1.0, "opp", phase="enter", why={}),
                            ev(2.0, "opp", phase="leave", dur=[], onc_t="0.5")])
        self.assertEqual(row["opp_enters"], {"?": 1})
        for key in ("opp_s", "near_n", "onc_t_min"):
            self.assertIsNone(row[key], key)

    def test_opp_unknown_without_events(self) -> None:
        r = score([header()] + drive(0.0, 5.0, 0.0, 20.0))
        for k in ("opp_s", "opp_enters", "onc_n", "near_n", "onc_t_min", "onc_t_p10", "onc_t_med"):
            self.assertIsNone(r[k], k)

    def test_opp_on_marker_without_crossing_is_zero(self) -> None:
        r = score([header()] + drive(0.0, 5.0, 0.0, 20.0) + [ev(0.1, "opp", phase="on")])
        self.assertEqual((r["opp_s"], r["opp_enters"], r["onc_n"], r["near_n"]), (0, {}, 0, 0))
        self.assertIsNone(r["onc_t_min"])

    def test_grip_slides_and_edges(self) -> None:
        recs = [header()] + drive(0.0, 5.0, 0.0, 20.0)
        recs += [ev(1.0, "learn_obs", what="loss"), ev(2.0, "learn_obs", what="loss"),
                 ev(3.0, "learn_obs", what="slide", ctl="ok"), ev(3.5, "learn_obs", what="steady"),
                 ev(4.0, "edge", reason="kerb")]
        r = score(recs)
        self.assertEqual((r["grip_loss"], r["slides"], r["edges"]), (1, 1, 1))  # 1.0 s apart: one episode
        r = score([header()] + drive(0.0, 5.0, 0.0, 20.0))
        self.assertEqual((r["grip_loss"], r["abs_n"], r["slides"], r["edges"]), (None, None, None, None))

    def test_grip_loss_counts_episodes_and_keeps_abs_apart(self) -> None:
        recs = [header()] + drive(0.0, 10.0, 0.0, 20.0)
        recs += [ev(1.0, "learn_obs", what="loss", why="line"), ev(1.5, "learn_obs", what="loss", why="line"),
                 ev(2.0, "learn_obs", what="loss", why="line"),          # one running-wide episode
                 ev(5.0, "learn_obs", what="loss", why="slide_cost"),    # a second episode
                 ev(7.0, "learn_obs", what="loss", why="abs"), ev(7.02, "learn_obs", what="loss", why="abs"),
                 ev(9.0, "learn_obs", what="loss", why="abs")]           # two ABS episodes
        r = score(recs)
        self.assertEqual((r["grip_loss"], r["abs_n"]), (2, 2))

    def test_grip_time_uses_pre_episode_plan_through_recovery(self) -> None:
        recs = [header()] + drive(0.0, 1.0, 0.0, 18.0, plan={"v": 20.0})
        recs += drive(1.0, 3.0, 18.0, 10.0, plan={"v": 10.0})  # plan re-based to actual speed
        recs += drive(3.0, 4.0, 38.0, 19.5, plan={"v": 19.5})  # recovered above 97%
        recs += [ev(1.5, "learn_obs", what="loss", why="slide_cost"),
                 ev(1.0, "learn_obs", what="loss", why="line")]
        r = score(recs)
        self.assertAlmostEqual(r["grip_time_lost"], 1.0, delta=0.05)
        episode, = r["grip_episodes"]
        self.assertEqual((episode["t0"], episode["why"], episode["dur"]), (1.0, "line", 0.5))
        self.assertAlmostEqual(episode["lost_s"], 1.0, delta=0.05)

    def test_grip_time_skips_a_traffic_hold(self) -> None:
        recs = [header()] + drive(0.0, 1.0, 0.0, 18.0, plan={"v": 20.0})
        recs += drive(1.0, 3.0, 18.0, 10.0, plan={"v": 10.0, "lim": "vehicle"})  # held by the car ahead
        recs += drive(3.0, 4.0, 38.0, 19.5, plan={"v": 19.5})
        r = score(recs + [ev(1.0, "learn_obs", what="loss", why="line")])
        self.assertAlmostEqual(r["grip_time_lost"], 0.0)

    def test_classified_slide_cost_uses_the_summary_duration(self) -> None:
        recs = drive(0.0, 1.0, 0.0, 20.0, plan={"v": 20.0})
        recs += drive(1.0, 3.0, 20.0, 10.0, plan={"v": 10.0})
        recs += drive(3.0, 4.0, 40.0, 20.0)
        for rec in recs:
            rec["ge_t"] = 10.0 + 2.0 * rec["t"]
        for ctl, ge_loss, t_loss in (("cost", 16.0, 3.0), ("lost", 13.0, 1.5)):
            with self.subTest(ctl=ctl):
                events = [ev(ge_loss, "learn_obs", what="loss", why=f"slide_{ctl}"),
                          ev(16.0, "learn_obs", what="slide", ctl=ctl, dur=2.0)]
                r = score([header()] + recs + events)
                self.assertEqual((r["grip_loss"], r["slides"], r["grip_time_lost"]), (1, 1, 1.0))
                self.assertEqual(r["grip_episodes"][0]["t0"], t_loss)

    def test_grip_time_without_dip_falls_back_to_actual_speed(self) -> None:
        recs = [header()] + drive(0.0, 5.0, 0.0, 20.0)
        r = score(recs + [ev(1.0, "learn_obs", what="loss", why="line")])
        self.assertAlmostEqual(r["grip_time_lost"], 0.0)
        self.assertAlmostEqual(r["grip_episodes"][0]["lost_s"], 0.0)
        r = score(recs + [ev(1.0, "learn_obs", what="loss", why="abs")])
        self.assertEqual((r["grip_time_lost"], r["grip_episodes"]), (0.0, []))

    def test_grip_time_unknown_without_reference(self) -> None:
        recs = [header()] + drive(0.0, 5.0, 0.0, 20.0)
        r = score(recs + [ev(0.0, "learn_obs", what="loss", why="line")])
        self.assertIsNone(r["grip_time_lost"])
        self.assertIsNone(r["grip_episodes"][0]["lost_s"])

    def test_spins_always_unknown_and_slide25_merges_short_gaps(self) -> None:
        angles = {0.0: 25.0, 1.0: -95.0, 1.25: -100.0, 1.5: 0.0, 1.75: 91.0,
                  2.75: -95.0, 3.0: 90.0, 4.0: -26.0}
        recs = [header()] + [sample(t, 20.0 * t, 20.0, plan={"beta_r": beta})
                              for t, beta in angles.items()]
        r = score(recs)
        self.assertEqual((r["spins"], r["slide25"]), (None, 3))
        r = score([header(), sample(0.0, 0.0, 20.0, plan={"beta_r": 25.0})])
        self.assertEqual((r["spins"], r["slide25"]), (None, 0))
        r = score([header(), sample(0.0, 0.0, 20.0, plan={"beta_r": -90.0})])
        self.assertEqual((r["spins"], r["slide25"]), (None, 1))

    def test_other_drivers_runs_are_skipped_and_cli_prints(self) -> None:
        own = [header(), ev(0.0, "profile", key=KEY)] + drive(0.0, 5.0, 0.0, 20.0)
        other = [dict(r, run_id="r2", drv="ai") if "event" in r else dict(r, run_id="r2")
                 for r in own[1:]]
        with tempfile.TemporaryDirectory() as d:
            write(d, own + other)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(main([d]), 0)
            text = out.getvalue()
            self.assertIn("vivace/ardente_S", text)
            self.assertIn("== per car (1 runs)", text)
            self.assertIn("opp ?s (?)", text)
            self.assertEqual(text.count("lost ?s"), 2)
            self.assertEqual(text.count("spins ? slide25 ?"), 2)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                main([d, "--json"])
            rows = [json.loads(line) for line in out.getvalue().splitlines()]
            self.assertEqual(len(rows), 1)
            for key in ("opp_s", "near_n", "grip_time_lost", "grip_episodes", "spins", "slide25"):
                self.assertIsNone(rows[0][key], key)


if __name__ == "__main__":
    unittest.main()
