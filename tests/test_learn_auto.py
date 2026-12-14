"""Champion / challenger automation tests: synthetic rows and temp dirs only, no real logs, no PC."""

from __future__ import annotations

import contextlib
import io
import json
import random
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

from brain.learn import luatable
from brain.learn.auto import RULES_FILE, Current, Decision, main, render
from brain.learn.features import Scaling
from brain.learn.gate import (MAX_TRIAL_SESSIONS, check_candidate, head_losses, hybrid_model, hybrid_obstacle,
                              model_from_table, split_sessions, tally, trial_verdict)
from brain.learn.model import Head
from brain.learn.registry import Registry, atomic_write, commit_pending, found_model, sha256, write_pending
from brain.learn.train import train

SHIPPED = Path(__file__).resolve().parent.parent / "mod/fearless_driver/lua/common/fearless/passnet_weights.lua"
NAMES = ("v", "vL", "tPass", "sight", "needSpawn", "ids", "hw", "need", "gapMode")


def synthetic_rows(sessions: list[str], per: int = 30, flip: frozenset[str] = frozenset(), seed: int = 5) -> list[dict]:
    """AI starts whose failure depends on the feature values; a session in ``flip`` has the relation inverted."""
    rng = random.Random(seed)
    rows = []
    for session in sessions:
        for i in range(per):
            v = rng.uniform(10, 32)
            lead = rng.uniform(5, 20)
            sight = rng.uniform(40, 400)
            risky = (sight < 150) != (session in flip)
            crash = risky and rng.random() < 0.5
            failed = risky and rng.random() < 0.6
            x = {"v": v, "vL": lead, "tPass": rng.uniform(3, 15), "sight": sight, "needSpawn": 120, "ids": 1,
                 "hw": 3.4, "need": 140, "gapMode": 0}
            rows.append({"source": "ai_pass", "kind": "pass", "fv": 1, "mod": "0.4.22", "session": session,
                         "file": f"{session}.jsonl", "run_id": "r1", "did": f"d{i}", "act": "start", "t": float(i),
                         "x": x, "res": "abort" if failed else "done", "hit": 900.0 if crash else 0.0,
                         "onc_t": 0.5 if risky and rng.random() < 0.3 else 3.0, "why": "sight"})
    return rows


def enc_rows(session: str, chall_id: str | None, champ_arm: str, n: int, champ_behind: float,
             chall_behind: float, chall_crash: bool = False, champ_mid: str | None = None,
             with_chall: bool = True, with_champ: bool = True) -> list[dict]:
    rows = []
    for i in range(n):
        for arm, mid, behind in ((champ_arm, champ_mid, champ_behind), ("chall", chall_id, chall_behind)):
            if (arm == "chall" and not with_chall) or (arm != "chall" and not with_champ):
                continue
            rows.append({"enc_id": f"{session}-{arm}-{i}", "session": session, "arm": arm, "mid": mid,
                         "behind": behind + (i % 3), "starts": 1, "aborts": 0,
                         "crash": chall_crash and arm == "chall" and i % 10 == 0, "near": False})
    return rows


def write_jsonl(path: Path, rows: list[dict]) -> None:
    path.write_text("".join(json.dumps(r) + "\n" for r in rows), encoding="utf-8")


def run(*argv: str) -> int:
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return main(list(argv))


SESSIONS = [f"2026121{d}_1000" for d in range(0, 10)]  # 10 sessions: 8 train, 2 held out
LATE = [f"2026122{d}_1000" for d in range(4)]  # the sessions of a trial, after the data above
ROWS = synthetic_rows(SESSIONS)
TRAINED = train([r for r in ROWS if r["session"] in SESSIONS[:8]])


class LuaTableTests(unittest.TestCase):
    def test_model_lua_round_trips(self) -> None:
        text = TRAINED.model.lua(drive=True)
        table = luatable.parse(text)
        self.assertEqual(table["format"], 1)
        self.assertIs(table["drive"], True)
        self.assertEqual(table["mean"], list(TRAINED.model.scaling.mean))
        self.assertEqual(table["heads"]["crash"]["kind"], TRAINED.model.heads["crash"].kind)
        self.assertEqual(len(table["check"]), 5)
        self.assertEqual(luatable.parse(luatable.write(table)), table)
        self.assertEqual(luatable.write(table), luatable.write(luatable.parse(luatable.write(table))))
        # the scoring model rebuilt from the text predicts what the original does
        rebuilt = model_from_table(table)
        for name, head in TRAINED.model.heads.items():
            z = tuple(0.3 for _ in TRAINED.model.scaling.mean)
            self.assertAlmostEqual(rebuilt.heads[name].raw(z), head.raw(z))

    def test_shipped_file_parses(self) -> None:
        table = luatable.parse(SHIPPED.read_text(encoding="utf-8"))
        self.assertEqual(table["format"], 1)
        self.assertEqual(sorted(table["heads"]), ["crash", "done", "near", "wait"])
        self.assertEqual(luatable.parse(luatable.write(table)), table)

    def test_format_two_round_trips(self) -> None:
        chall = luatable.parse(TRAINED.model.lua(drive=True))
        value = {"format": 2, "champ": luatable.parse(TRAINED.model.lua()), "chall": chall, "open": {"a": [1, 2.5]}}
        self.assertEqual(luatable.parse(luatable.write(value)), value)

    def test_subset_details(self) -> None:
        text = "return { -- c\n a = -1.5e-3, b = {1, 2,}, --[[ block ]] c = \"x\\ty\", d = true, e = {}, f = -3, }"
        self.assertEqual(luatable.parse(text), {"a": -0.0015, "b": [1, 2], "c": "x\ty", "d": True, "e": [], "f": -3})
        for bad in ("return {1, a = 2}", "return {a = }", "return {a = 1", "return {a = 1} x"):
            with self.assertRaises(luatable.LuaError):
                luatable.parse(bad)


class RegistryTests(unittest.TestCase):
    def test_found_model_and_atomic_commit(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            models = Path(tmp) / "learn" / "models"
            text = TRAINED.model.lua(drive=True)
            meta, lua = found_model(text)
            self.assertEqual(meta["sha256"], sha256(text.encode()))
            self.assertEqual((meta["origin"], meta["parent"], meta["train_sessions"]), ("found", None, []))
            pending = Path(tmp) / "x.state.json"
            write_pending(pending, models, {"champion": meta["id"], "challenger": None, "trial": None,
                                            "pc_sha256": meta["sha256"]}, {meta["id"]: {"meta": meta, "lua": lua}})
            commit_pending(pending)
            registry = Registry(models)
            self.assertEqual(registry.find_by_hash(meta["sha256"])["id"], meta["id"])
            self.assertEqual(registry.lua(meta["id"]).encode(), text.encode())
            self.assertEqual(registry.state()["champion"], meta["id"])
            self.assertEqual([p.name for p in models.iterdir() if p.name.endswith(".tmp")], [])
            atomic_write(models / "a.txt", "one")
            atomic_write(models / "a.txt", "two")
            self.assertEqual((models / "a.txt").read_text(), "two")


class GateTests(unittest.TestCase):
    def test_split_keeps_newest_fifth_at_least_two(self) -> None:
        self.assertEqual(split_sessions(["b", "a", "c", "d"]), (["a", "b"], ["c", "d"], "c"))
        train_s, held, cutoff = split_sessions([f"s{i:02d}" for i in range(17)])
        self.assertEqual((len(train_s), len(held), cutoff), (13, 4, "s13"))
        self.assertEqual(split_sessions(["a", "b"])[0], [])

    def test_worse_candidate_is_rejected(self) -> None:
        # the newest two sessions follow the inverted relation; the champion was fitted on exactly that regime
        flip = frozenset(SESSIONS[8:])
        rows = synthetic_rows(SESSIONS, flip=flip)
        champion = train([r for r in rows if r["session"] in flip]).model
        result = check_candidate(rows, champion)
        self.assertFalse(result.accepted)
        self.assertIn("worse than the champion", result.reason)
        self.assertEqual(result.held_sessions, SESSIONS[8:])
        self.assertGreater(result.cand_loss["crash"][0], head_losses(champion, [r for r in rows if r["session"] in flip])
                           ["crash"][0])

    def test_crash_is_inconclusive_without_shared_positives(self) -> None:
        held = [r | {"hit": 0} for r in ROWS if r["session"] in SESSIONS[8:]]
        held.append(held[-1] | {"did": "missing", "hit": 900, "x": {}})
        rows = [r for r in ROWS if r["session"] in SESSIONS[:8]] + held
        champion = replace(TRAINED.model, heads=TRAINED.model.heads | {"crash": Head("const", -12)})
        result = check_candidate(rows, champion)
        self.assertTrue(result.accepted, result.reason)
        self.assertEqual(result.positives["crash"], 0)
        self.assertEqual(result.crash_dropped, 1)
        self.assertEqual(result.cand_loss["crash"][1], 60)
        self.assertGreater(result.cand_loss["crash"][0], 1.05 * result.champ_loss["crash"][0])
        output = render(Decision(True, "test", result.reason, candidate=result), Current("champ", None),
                        rows_total=len(rows), rows_used=len(rows), sessions=len(SESSIONS), enc_rows=0,
                        manifest={}, dry_run=True)
        self.assertIn("| 60 | 0 | 1 | inconclusive |", output)
        self.assertIn("| wait | log-scale squared error |", output)
        self.assertIn("## Calibration", output)
        for name in ("crash", "near", "done"):
            self.assertIn(f"| {name} | candidate |", output)
            self.assertIn(f"| {name} | champion |", output)
        self.assertNotIn("| wait | candidate |", output)
        self.assertEqual(sum(b.n for b in result.calibration["crash"][0].bins), 60)

    def test_a_constant_crash_head_takes_the_fitted_champions_crash_head(self) -> None:
        champion = train([r for r in ROWS if r["session"] in SESSIONS[:6]]).model
        self.assertEqual(champion.heads["crash"].kind, "lin")
        rows = [r | {"hit": 0} for r in ROWS]
        result = check_candidate(rows, champion)
        self.assertTrue(result.accepted, result.reason)
        self.assertEqual(result.transplanted, ("crash",))
        self.assertTrue(result.reason.startswith("hybrid:"))
        hybrid = result.training.model
        self.assertEqual(hybrid.heads["crash"], champion.heads["crash"])
        self.assertEqual(hybrid.scaling, champion.scaling)  # the head reads the champion's standardised inputs
        self.assertNotEqual(hybrid.heads["done"], champion.heads["done"])
        # the exported file carries the champion's crash weights byte for byte
        crash = luatable.parse(hybrid.lua(drive=True))["heads"]["crash"]
        self.assertEqual(crash, luatable.parse(champion.lua())["heads"]["crash"])
        # and the held-out crash score is the champion's own
        self.assertEqual(result.cand_loss["crash"], result.champ_loss["crash"])

    def test_the_champions_better_fitted_crash_head_is_taken_too(self) -> None:
        # the candidate's crash head is fitted, but a champion fitted on the newest sessions is better there
        champion = train(ROWS).model  # has seen the held-out sessions
        rows = ROWS
        plain = train([r for r in rows if r["session"] in SESSIONS[:8]]).model
        held = [r for r in rows if r["session"] in SESSIONS[8:]]
        self.assertLess(head_losses(champion, held)["crash"][0], head_losses(plain, held)["crash"][0])
        result = check_candidate(rows, champion)
        self.assertEqual(result.transplanted, ("crash",))
        self.assertEqual(result.training.model.heads["crash"], champion.heads["crash"])

    def test_an_mfv_one_champion_crash_head_fits_an_mfv_two_model_with_zero_ability_weights(self) -> None:
        champion = TRAINED.model
        self.assertIsNone(hybrid_obstacle(champion, replace(champion, mfv=2)))
        wide = Scaling(*(tuple(getattr(champion.scaling, key)) + (0.0,) * 3 for key in ("mean", "sd", "lo", "hi")))
        trained = replace(champion, scaling=wide, mfv=2)
        hybrid = hybrid_model(champion, trained)
        self.assertEqual(hybrid.heads["crash"].w, champion.heads["crash"].w + (0.0, 0.0, 0.0))
        self.assertEqual(hybrid.heads["crash"].b, champion.heads["crash"].b)

    def test_an_incompatible_mfv_keeps_the_old_refusal(self) -> None:
        rows = [r | {"hit": 0} for r in ROWS]
        champion = replace(TRAINED.model, mfv=2)  # the candidate trains as mfv 1
        self.assertIn("not compatible", hybrid_obstacle(champion, TRAINED.model))
        self.assertIn("not compatible", hybrid_obstacle(replace(champion, mfv=3), replace(champion, mfv=2)))
        result = check_candidate(rows, champion)
        self.assertFalse(result.accepted)
        self.assertEqual(result.transplanted, ())
        self.assertIn("crash head is a constant", result.reason)
        self.assertIn("no hybrid: the champion's model feature version 2", result.reason)

    def test_a_constant_champion_crash_head_is_not_transplanted(self) -> None:
        champion = replace(TRAINED.model, heads=TRAINED.model.heads | {"crash": Head("const", -3.0)})
        self.assertIn("not fitted", hybrid_obstacle(champion, champion))
        result = check_candidate([r | {"hit": 0} for r in ROWS], champion)
        self.assertEqual(result.transplanted, ())
        self.assertTrue(result.accepted, result.reason)
        self.assertEqual(result.training.model.heads["crash"].kind, "const")

    def test_not_enough_data_is_unchanged_with_the_reason(self) -> None:
        few = synthetic_rows(SESSIONS[:4], per=10)
        result = check_candidate(few, None)
        self.assertFalse(result.accepted)
        self.assertIn("not enough training data", result.reason)
        same = check_candidate(ROWS, TRAINED.model, champion_cutoff="99999999_0000")
        self.assertIn("no new closed session", same.reason)

    def test_only_sessions_at_or_after_proven_cutoff_are_held_out(self) -> None:
        sessions = SESSIONS + LATE[:1]
        rows = synthetic_rows(sessions)
        result = check_candidate(rows, TRAINED.model, champion_cutoff=sessions[-2])
        self.assertEqual(result.held_sessions, sessions[-2:])
        self.assertEqual(result.train_sessions, sessions[:-2])
        self.assertEqual(result.cutoff, sessions[-2])
        too_few = check_candidate(rows, TRAINED.model, champion_cutoff=sessions[-1])
        self.assertFalse(too_few.accepted)
        self.assertIn("too few to hold 2 out", too_few.reason)

    def test_verdicts(self) -> None:
        def verdict(champ: float, chall: float, sessions: int, n: int, crash: bool = False):
            rows = []
            for k in range(sessions):
                rows += enc_rows(f"s{k:02d}", "m1", "champ", n, champ, chall, crash)
            return trial_verdict(tally(rows, None, frozenset({"m1"})))

        better = verdict(8.0, 2.0, 4, 60)
        self.assertEqual((better.action, better.n_champ, better.n_chall), ("promote", 240, 240))
        self.assertGreaterEqual(better.p_better, 0.8)
        self.assertEqual(better, verdict(8.0, 2.0, 4, 60))  # fixed seed: reproducible
        # cheaper but crashes more: the crash bound blocks the promotion
        self.assertNotEqual(verdict(8.0, 2.0, 4, 60, crash=True).action, "promote")
        self.assertEqual(verdict(2.0, 8.0, 4, 60).action, "drop")
        short = verdict(8.0, 2.0, 2, 30)
        self.assertEqual(short.action, "continue")
        self.assertIn("not enough data", short.reason)
        # same cost in both arms: no verdict until the session limit
        self.assertEqual(verdict(5.0, 5.0, MAX_TRIAL_SESSIONS - 1, 60).action, "continue")
        self.assertEqual(verdict(5.0, 5.0, MAX_TRIAL_SESSIONS, 60).action, "drop")

    def test_control_is_only_the_champion_arm_with_the_champions_mid(self) -> None:
        rows = [*enc_rows("s1", "m1", "rule", 5, 8.0, 2.0), *enc_rows("s2", "m1", "champ", 5, 8.0, 2.0, champ_mid="x"),
                *enc_rows("s3", "m1", "champ", 5, 8.0, 2.0, champ_mid="c1"), *enc_rows("s4", "m1", "draw", 5, 8.0, 2.0)]
        by_champion = tally(rows, frozenset({"c1"}), frozenset({"m1"}))
        self.assertEqual({s: int(v[0][0]) for s, v in by_champion.items() if v[0][0]}, {"s3": 5})  # rule, draw, other mid: no
        by_rules = tally(rows, None, frozenset({"m1"}))  # the rules drive: a null mid only
        self.assertEqual({s: int(v[0][0]) for s, v in by_rules.items() if v[0][0]}, {})
        null_rows = enc_rows("s5", "m1", "champ", 5, 8.0, 2.0)
        self.assertEqual(tally(null_rows, None, frozenset({"m1"}))["s5"][0][0], 5)
        self.assertNotIn("s5", {s for s, v in tally(null_rows, frozenset({"c1"}), frozenset({"m1"})).items()
                                if v[0][0]})

    def test_one_challenger_session_cannot_promote(self) -> None:
        # Codex's case: 150 control encounters over 3 sessions, 150 challenger encounters all in one session
        rows = [r for k in range(3) for r in enc_rows(f"s{k}", "m1", "champ", 50, 8.0, 2.0, with_chall=False)]
        rows += enc_rows("s0", "m1", "champ", 150, 8.0, 2.0, with_champ=False)
        verdict = trial_verdict(tally(rows, None, frozenset({"m1"})))
        self.assertEqual((verdict.n_champ, verdict.n_chall), (150, 150))
        self.assertEqual(verdict.action, "continue")
        self.assertIn("not enough data", verdict.reason)
        # the same arms spread over 3 sessions each do promote
        spread = [r for k in range(3) for r in enc_rows(f"s{k}", "m1", "champ", 50, 8.0, 2.0)]
        self.assertEqual(trial_verdict(tally(spread, None, frozenset({"m1"}))).action, "promote")

    def test_each_arm_needs_three_sessions(self) -> None:
        rows = enc_rows("s0", "m1", "champ", 150, 8.0, 2.0, with_chall=False)  # control in one session
        rows += [r for k in range(3) for r in enc_rows(f"s{k}", "m1", "champ", 50, 8.0, 2.0, with_champ=False)]
        verdict = trial_verdict(tally(rows, None, frozenset({"m1"})))
        self.assertEqual((verdict.sessions_champ, verdict.sessions_chall), (1, 3))
        self.assertEqual(verdict.action, "continue")

    def test_resamples_missing_an_arm_stay_in_the_denominator(self) -> None:
        # control only in s0-s2, challenger only in s3-s5: a resample of 6 can miss either arm
        rows = [r for k in range(3) for r in enc_rows(f"s{k}", "m1", "champ", 50, 8.0, 2.0, with_chall=False)]
        rows += [r for k in range(3, 6) for r in enc_rows(f"s{k}", "m1", "champ", 50, 8.0, 2.0, with_champ=False)]
        verdict = trial_verdict(tally(rows, None, frozenset({"m1"})))
        self.assertLess(verdict.p_better, 1.0)  # every valid resample is "better", the missing ones are not
        self.assertGreater(verdict.p_better, 0.9)
        self.assertEqual(verdict.p_worse, 0.0)
        self.assertEqual(verdict.crash_upper, 0.0)  # 3 % missing resamples: below the 10 % tail

    def test_only_sessions_with_the_challenger_count_for_the_drop(self) -> None:
        rows = [r for k in range(MAX_TRIAL_SESSIONS + 2) for r in enc_rows(
            f"s{k:02d}", "m1", "champ", 60, 5.0, 5.0, with_chall=k >= MAX_TRIAL_SESSIONS)]
        verdict = trial_verdict(tally(rows, None, frozenset({"m1"})))
        self.assertEqual((verdict.sessions, verdict.trial_sessions), (2, ("s08", "s09")))
        self.assertEqual(verdict.action, "continue")


class AutoTests(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        root = Path(self.tmp.name)
        self.data = root / "data"
        self.data.mkdir()
        self.models = root / "learn" / "models"
        self.out = root / "out.lua"
        self.report = root / "report.md"
        self.current = root / "current.lua"
        write_jsonl(self.data / "rows.jsonl", ROWS)
        (self.data / "manifest.json").write_text(json.dumps({"faults": {"dropped_rows": 3}}))

    def decide(self, *extra: str) -> int:
        return run("decide", "--data", str(self.data), "--current", str(self.current), "--out", str(self.out),
                   "--report", str(self.report), "--models", str(self.models), *extra)

    def pending(self) -> dict:
        return json.loads(Path(str(self.out) + ".state.json").read_text())

    def start_trial(self) -> str:
        """First run with no file on the PC: a challenger against the rules; returns its id."""
        self.assertEqual(self.decide(), 0)
        self.assertEqual(run("commit", str(self.out) + ".state.json"), 0)
        return json.loads((self.models.parent / "state.json").read_text())["challenger"]

    def add_enc(self, rows: list[dict]) -> None:
        write_jsonl(self.data / "enc.jsonl", rows)

    def test_first_candidate_becomes_challenger_against_the_rules(self) -> None:
        self.assertEqual(self.decide(), 0)
        out = luatable.parse(self.out.read_text())
        self.assertEqual(out["format"], 2)
        self.assertNotIn("champ", out)
        self.assertIs(out["chall"]["drive"], True)
        pending = self.pending()
        challenger = pending["state"]["challenger"]
        self.assertEqual(pending["state"]["pc_sha256"], sha256(self.out.read_bytes()))
        self.assertEqual(pending["state"]["trial"]["start_session"], SESSIONS[-1])
        self.assertFalse(self.models.exists())  # decide leaves the registry alone ...
        self.assertEqual(run("commit", str(self.out) + ".state.json"), 0)
        registry = Registry(self.models)  # ... commit installs it
        meta = registry.meta(challenger)
        self.assertEqual((meta["status"], meta["origin"], meta["eval_cutoff"]), ("challenger", "trained", SESSIONS[8]))
        self.assertEqual(meta["train_sessions"], SESSIONS[:8])
        self.assertEqual(registry.state()["challenger"], challenger)
        text = self.report.read_text()
        self.assertIn("rows used", text)
        self.assertIn('"dropped_rows": 3', text)
        self.assertIn("| crash |", text)

    def test_hybrid_challenger_records_its_parentage_and_the_report_says_where_each_head_came_from(self) -> None:
        rows = [r | {"hit": 0} for r in ROWS]
        write_jsonl(self.data / "rows.jsonl", rows)
        champion_lua = train([r for r in ROWS if r["session"] in SESSIONS[:6]]).model.lua(drive=True)
        self.current.write_text(champion_lua)
        self.assertEqual(self.decide(), 0)
        champion_id = sha256(champion_lua)[:12]
        pending = self.pending()
        challenger = pending["state"]["challenger"]
        meta = pending["models"][challenger]["meta"]
        self.assertEqual((meta["origin"], meta["parent"], meta["heads_from"]), ("hybrid", champion_id,
                                                                                {"crash": champion_id}))
        out = luatable.parse(self.out.read_text())
        self.assertEqual(out["chall"]["heads"]["crash"], out["champ"]["heads"]["crash"])
        self.assertIn(f"crash: champion {champion_id}; near/done/wait: new", self.report.read_text())
        self.assertEqual(run("commit", str(self.out) + ".state.json"), 0)
        self.assertEqual(Registry(self.models).meta(challenger)["heads_from"], {"crash": champion_id})

    def test_dry_run_writes_only_the_report(self) -> None:
        self.assertEqual(self.decide("--dry-run"), 0)
        self.assertTrue(self.report.exists())
        self.assertFalse(self.out.exists())
        self.assertFalse(Path(str(self.out) + ".state.json").exists())
        self.assertFalse(self.models.exists())
        self.assertIn("dry run", self.report.read_text())

    def test_hand_swapped_file_becomes_a_found_champion(self) -> None:
        # the champion on the PC was trained on the very same sessions: not worse, so a challenger follows
        text = train([r for r in ROWS if r["session"] in SESSIONS[:8]]).model.lua()  # no drive flag: another file
        self.current.write_text(text)
        self.assertEqual(self.decide(), 0)
        pending = self.pending()
        champion = pending["state"]["champion"]
        found = pending["models"][champion]["meta"]
        self.assertEqual((found["origin"], found["status"], found["parent"], found["train_sessions"]),
                         ("found", "champion", None, []))
        self.assertEqual(found["sha256"], sha256(text.encode()))
        out = luatable.parse(self.out.read_text())
        self.assertEqual(out["format"], 2)
        self.assertEqual(out["champ"], luatable.parse(text))
        self.assertEqual(pending["models"][pending["state"]["challenger"]]["meta"]["parent"], champion)
        self.assertIn("found champion", self.report.read_text())

    def test_clearly_worse_candidate_changes_nothing(self) -> None:
        flip = frozenset(SESSIONS[8:])
        rows = synthetic_rows(SESSIONS, flip=flip)
        write_jsonl(self.data / "rows.jsonl", rows)
        self.current.write_text(train([r for r in rows if r["session"] in flip]).model.lua(drive=True))
        self.assertEqual(self.decide(), 10)
        self.assertFalse(self.out.exists())
        self.assertIn("worse than the champion", self.report.read_text())

    def test_unchanged_run_saves_found_champion_by_hash(self) -> None:
        text = TRAINED.model.lua(drive=True)
        self.current.write_text(text)
        write_jsonl(self.data / "rows.jsonl", [])
        registry = Registry(self.models)
        self.assertEqual(self.decide("--dry-run"), 10)
        self.assertFalse(self.models.exists())
        self.assertEqual(self.decide(), 10)
        self.assertFalse(self.out.exists())
        self.assertFalse(Path(str(self.out) + ".state.json").exists())
        meta = registry.find_by_hash(sha256(text))
        self.assertEqual((meta["status"], meta["origin"], meta["eval_cutoff"]), ("champion", "found", None))
        self.assertEqual(registry.lua(meta["id"]), text)
        self.assertEqual(self.decide(), 10)
        self.assertIn(f"the current file is model {meta['id']}", self.report.read_text())

    def test_missing_rows_is_an_error(self) -> None:
        (self.data / "rows.jsonl").unlink()
        self.assertEqual(self.decide(), 2)

    def test_promote(self) -> None:
        challenger = self.start_trial()
        self.add_enc([r for s in LATE for r in enc_rows(s, challenger, "champ", 60, 8.0, 2.0)])
        self.current.write_bytes(self.out.read_bytes())  # the PC has the deployed file
        old_out = self.out.read_bytes()
        self.assertEqual(self.decide(), 0)
        registry = Registry(self.models)
        # format 1: the challenger alone, byte-identical to its registry file (so its hash is known)
        self.assertEqual(self.out.read_text(), registry.lua(challenger))
        self.assertNotEqual(self.out.read_bytes(), old_out)
        self.assertEqual(luatable.parse(self.out.read_text())["format"], 1)
        self.assertEqual(run("commit", str(self.out) + ".state.json"), 0)
        state = registry.state()
        self.assertEqual((state["champion"], state["challenger"], state["trial"]), (challenger, None, None))
        self.assertEqual(registry.meta(challenger)["status"], "champion")
        self.assertEqual(registry.find_by_hash(sha256(self.out.read_bytes()))["id"], challenger)
        self.assertIn("P(challenger cheaper)", self.report.read_text())

    def test_drop(self) -> None:
        challenger = self.start_trial()
        self.add_enc([r for s in LATE for r in enc_rows(s, challenger, "champ", 60, 2.0, 9.0)])
        self.current.write_bytes(self.out.read_bytes())
        self.assertEqual(self.decide(), 0)
        self.assertEqual(self.out.read_text(), RULES_FILE)  # no champion: back to the rules
        self.assertEqual(run("commit", str(self.out) + ".state.json"), 0)
        registry = Registry(self.models)
        self.assertEqual(registry.meta(challenger)["status"], "dropped")
        self.assertEqual(registry.state()["challenger"], None)

    def test_drop_keeps_a_found_champion(self) -> None:
        text = TRAINED.model.lua()
        self.current.write_text(text)
        self.assertEqual(self.decide(), 0)
        state = self.pending()["state"]
        challenger, champion = state["challenger"], state["champion"]
        self.assertEqual(run("commit", str(self.out) + ".state.json"), 0)
        self.current.write_bytes(self.out.read_bytes())
        self.add_enc([r for s in LATE for r in enc_rows(s, challenger, "champ", 60, 2.0, 9.0, champ_mid=champion)])
        self.assertEqual(self.decide(), 0)
        self.assertEqual(self.out.read_text(), text)  # the champion alone, format 1 as it was
        self.assertEqual(run("commit", str(self.out) + ".state.json"), 0)
        self.assertEqual(Registry(self.models).meta(challenger)["status"], "dropped")

    def test_continue_leaves_everything_alone(self) -> None:
        challenger = self.start_trial()
        self.add_enc(enc_rows("20261220_1000", challenger, "champ", 20, 5.0, 4.0))
        self.current.write_bytes(self.out.read_bytes())
        before = (self.out.read_bytes(), self.models.joinpath("state.json").exists())
        self.assertEqual(self.decide(), 10)
        self.assertEqual(self.out.read_bytes(), before[0])
        self.assertIn("not enough data yet", self.report.read_text())
        self.assertEqual(Registry(self.models).state()["challenger"], challenger)

    def test_sessions_without_the_challenger_do_not_count_toward_the_drop(self) -> None:
        challenger = self.start_trial()
        self.current.write_bytes(self.out.read_bytes())
        later = [f"2026123{d}_1000" for d in range(MAX_TRIAL_SESSIONS)]
        self.add_enc([r for s in later for r in enc_rows(s, challenger, "champ", 20, 5.0, 5.0, with_chall=False)])
        self.assertEqual(self.decide(), 10)  # the car never loaded the challenger: no drop
        self.assertIn("trial continues", self.report.read_text())
        # two sessions with the challenger: the report lists exactly those
        self.add_enc([r for s in later for r in enc_rows(s, challenger, "champ", 20, 5.0, 5.0,
                                                         with_chall=s in later[:2])])
        self.assertEqual(self.decide(), 10)
        self.assertIn(f"Trial (2 sessions: {later[0]}, {later[1]})", self.report.read_text())

    def found_champion_trial(self) -> tuple[str, str, dict, dict]:
        """A trial of a challenger against a found champion; returns (champion id, challenger id, champ, chall)."""
        self.current.write_text(TRAINED.model.lua())
        self.assertEqual(self.decide(), 0)
        state = self.pending()["state"]
        self.assertEqual(run("commit", str(self.out) + ".state.json"), 0)
        parts = luatable.parse(self.out.read_text())
        return state["champion"], state["challenger"], parts["champ"], parts["chall"]

    def current_format_two(self, champ: dict | None, chall: dict | None) -> None:
        value = {"format": 2, **({"champ": champ} if champ else {}), **({"chall": chall} if chall else {})}
        self.current.write_text(luatable.write(value))

    def test_a_champion_with_a_known_id_but_other_weights_is_a_found_champion(self) -> None:
        champion, challenger, champ, chall = self.found_champion_trial()
        tampered = {**champ, "mean": [x + 1.0 for x in champ["mean"]]}
        self.assertEqual(tampered["id"], champ["id"])
        self.current_format_two(tampered, chall)
        self.assertEqual(self.decide("--dry-run"), 10)
        text = self.report.read_text()
        self.assertIn("matches no known model: registered as found", text)
        self.assertNotIn(f"champion: {champion};", text)
        self.assertIn(f"challenger: {challenger}", text)
        self.current_format_two(champ, chall)  # the untouched pair is recognised by its hash
        self.assertEqual(self.decide("--dry-run"), 10)
        self.assertIn(f"champion: {champion}; challenger: {challenger}", self.report.read_text())

    def test_a_challenger_with_a_known_id_but_other_weights_is_ignored(self) -> None:
        champion, challenger, champ, chall = self.found_champion_trial()
        self.current_format_two(champ, {**chall, "mean": [x + 1.0 for x in chall["mean"]]})
        self.decide("--dry-run")
        text = self.report.read_text()
        self.assertIn("the challenger in the current file matches no known model: ignored", text)
        self.assertIn(f"champion: {champion}; challenger: none", text)

    def test_a_challenger_that_is_another_known_model_is_ignored(self) -> None:
        champion, challenger, champ, chall = self.found_champion_trial()
        meta_path = self.models / f"{challenger}.json"
        meta = json.loads(meta_path.read_text())
        meta["status"] = "dropped"  # a known model, but no longer the current challenger
        meta_path.write_text(json.dumps(meta))
        state_path = self.models.parent / "state.json"
        state_path.write_text(json.dumps({**json.loads(state_path.read_text()), "challenger": None, "trial": None,
                                          "pc_sha256": None}))
        self.current_format_two(champ, chall)
        self.decide("--dry-run")
        text = self.report.read_text()
        self.assertIn("not the current challenger: ignored, the file counts as champion only", text)
        self.assertIn(f"champion: {champion}; challenger: none", text)


if __name__ == "__main__":
    unittest.main()
