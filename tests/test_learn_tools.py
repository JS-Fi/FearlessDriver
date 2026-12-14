"""Shell tools tests: deploy_learned.sh and learn_after_drive.sh against a fake PC folder (no network, no local.env)."""

from __future__ import annotations

import hashlib
import os
import shutil
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEPLOY = ROOT / "tools" / "deploy_learned.sh"
LEARN = ROOT / "tools" / "learn_after_drive.sh"
SYNC = ROOT / "tools" / "sync_mod.sh"
MOD = ROOT / "mod" / "fearless_driver" / "lua" / "common" / "fearless"
REL = "mods/unpacked/fearless_driver/lua/common/fearless"

FAKE_AUTO = """\
import os, shutil, sys
args = sys.argv[1:]
with open(os.environ["FAKE_CALLS"], "a") as fh:
    fh.write(" ".join(args) + "\\n")
def opt(name):
    return args[args.index(name) + 1]
if args[0] == "decide":
    with open(opt("--report"), "w") as fh:
        fh.write("report\\n")
    code = int(os.environ.get("FAKE_AUTO_EXIT", "10"))
    if code == 0 and "--dry-run" not in args:
        shutil.copy(os.environ["FAKE_NEXT"], opt("--out"))
        with open(opt("--out") + ".state.json", "w") as fh:
            fh.write("{}\\n")
    sys.exit(code)
sys.exit(0)
"""

FAKE_DATASET = """\
import os, sys
with open(os.environ["FAKE_CALLS"], "a") as fh:
    fh.write("dataset " + " ".join(sys.argv[1:]) + "\\n")
"""


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def snapshot(root: Path) -> dict[str, str]:
    return {str(p.relative_to(root)): sha(p) for p in sorted(root.rglob("*")) if p.is_file()}


class ToolCase(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.tmp = Path(self._tmp.name)
        self.pc = self.tmp / "pc"
        self.data = self.tmp / "data"
        self.logs = self.tmp / "logs"
        self.work = self.tmp / "work"
        for d in (self.data, self.logs, self.work):
            d.mkdir()
        mod = self.pc / REL
        mod.mkdir(parents=True)
        shutil.copy(MOD / "passnet.lua", mod / "passnet.lua")
        shutil.copy(MOD / "passnet_weights.lua", mod / "passnet_weights.lua")
        (mod / "other.lua").write_text("return 1\n")
        self.weights = mod / "passnet_weights.lua"
        self.good = self.work / "good.lua"  # valid for the loader, different bytes from the PC's file
        self.good.write_text(self.weights.read_text() + "-- retrained\n")
        self.env = {**os.environ, "FD_FAKE_PC_DIR": str(self.pc), "FD_DATA_DIR": str(self.data),
                    "FD_LOGS_DIR": str(self.logs), "FAKE_CALLS": str(self.work / "calls.txt")}
        for var in ("FD_TEST_CORRUPT", "FD_FETCH_LOGS", "FD_LEARN_AUTO", "FD_LEARN_DATASET"):
            self.env.pop(var, None)

    def run_tool(self, script: Path, *args: str, **env: str) -> subprocess.CompletedProcess[str]:
        return subprocess.run(["bash", str(script), *args], env={**self.env, **env}, capture_output=True,
                              text=True, timeout=120, check=False)

    def calls(self) -> list[str]:
        path = self.work / "calls.txt"
        return path.read_text().splitlines() if path.exists() else []


class DeployTests(ToolCase):
    def test_deploy_success_changes_only_the_weights_file(self) -> None:
        before = snapshot(self.pc)
        (self.data / "state.json").write_text('{"pc_sha256": "%s"}' % sha(self.weights))
        r = self.run_tool(DEPLOY, str(self.good))
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
        after = snapshot(self.pc)
        changed = {k for k in before.keys() | after.keys() if before.get(k) != after.get(k)}
        self.assertEqual(changed, {f"{REL}/passnet_weights.lua"})
        self.assertEqual(sha(self.weights), sha(self.good))
        self.assertIn(f"sha256 {sha(self.good)}", r.stdout)
        deployed = sorted(p.name for p in (self.data / "deployed").iterdir())
        self.assertEqual(len(deployed), 2)
        self.assertTrue(deployed[1].endswith("_prev.lua"))
        self.assertEqual(sha(self.data / "deployed" / deployed[0]), sha(self.good))
        self.assertEqual(sha(self.data / "deployed" / deployed[1]), before[f"{REL}/passnet_weights.lua"])

    def test_deploy_to_a_pc_without_a_file_and_without_state(self) -> None:
        self.weights.unlink()
        r = self.run_tool(DEPLOY, str(self.good))
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(sha(self.weights), sha(self.good))
        self.assertEqual([p.name for p in (self.data / "deployed").iterdir() if p.name.endswith("_prev.lua")], [])

    def test_hash_mismatch_is_refused(self) -> None:
        before = snapshot(self.pc)
        (self.data / "state.json").write_text('{"pc_sha256": "deadbeef"}')
        r = self.run_tool(DEPLOY, str(self.good))
        self.assertEqual(r.returncode, 3, r.stderr)
        self.assertIn("deadbeef", r.stderr)
        self.assertIn(sha(self.weights), r.stderr)
        self.assertEqual(snapshot(self.pc), before)

    def test_file_the_loader_refuses_exits_6(self) -> None:
        before = snapshot(self.pc)
        bad = self.work / "bad.lua"
        bad.write_text(self.weights.read_text().replace("format = 1", "format = 3", 1))
        r = self.run_tool(DEPLOY, str(bad))
        self.assertEqual(r.returncode, 6, r.stderr)
        self.assertIn("does not load this file", r.stderr)
        self.assertIn("format 3", r.stderr)
        self.assertEqual(snapshot(self.pc), before)

    def test_format_2_trial_file_is_deployed(self) -> None:
        # (q145) a champion + challenger file: the check uses the loader vown uses (passnet.loadFile)
        from brain.learn import luatable
        champ = luatable.parse(self.weights.read_text())
        chall = dict(champ, id="x" + str(champ.get("id", "")))
        trial = self.work / "trial.lua"
        trial.write_text(luatable.write({"format": 2, "champ": champ, "chall": chall}))
        r = self.run_tool(DEPLOY, str(trial))
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(sha(self.weights), sha(trial))

    def test_expect_wins_over_a_stale_state_and_refuses_a_changed_pc_file(self) -> None:
        (self.data / "state.json").write_text('{"pc_sha256": "deadbeef"}')  # e.g. after a rollback
        before = snapshot(self.pc)
        r = self.run_tool(DEPLOY, str(self.good), "--expect", "cafe")
        self.assertEqual(r.returncode, 3, r.stderr)
        self.assertEqual(snapshot(self.pc), before)
        r = self.run_tool(DEPLOY, str(self.good), "--expect", sha(self.weights))
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(sha(self.weights), sha(self.good))

    def test_expect_none_needs_a_pc_without_a_file(self) -> None:
        r = self.run_tool(DEPLOY, str(self.good), "--expect", "none")
        self.assertEqual(r.returncode, 3, r.stderr)
        self.weights.unlink()
        r = self.run_tool(DEPLOY, str(self.good), "--expect", "none")
        self.assertEqual(r.returncode, 0, r.stderr)

    def test_an_empty_table_is_the_rules_and_is_accepted(self) -> None:
        rules = self.work / "rules.lua"
        rules.write_text("return {}\n")
        r = self.run_tool(DEPLOY, str(rules), "--expect", sha(self.weights))
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(sha(self.weights), sha(rules))

    def test_a_corrupt_upload_is_never_renamed_into_place(self) -> None:
        before = snapshot(self.pc)
        r = self.run_tool(DEPLOY, str(self.good), FD_TEST_CORRUPT="1")
        self.assertEqual(r.returncode, 4, r.stderr)
        self.assertIn("did not verify", r.stderr)
        self.assertEqual(snapshot(self.pc), before)  # live file untouched, temp removed
        self.assertEqual([p.name for p in (self.data / "deployed").iterdir()], [])  # no stale rollback copy

    def test_failed_read_back_puts_the_previous_file_back(self) -> None:
        before = snapshot(self.pc)
        r = self.run_tool(DEPLOY, str(self.good), FD_TEST_CORRUPT="after")
        self.assertEqual(r.returncode, 4, r.stderr)
        self.assertIn("previous file restored", r.stderr)
        self.assertEqual(snapshot(self.pc), before)  # restored, no temp file left

    def test_live_file_swapped_before_the_rename_is_not_replaced(self) -> None:
        r = self.run_tool(DEPLOY, str(self.good), FD_TEST_SWAP_LIVE="1")
        self.assertEqual(r.returncode, 3, r.stderr)
        self.assertIn("changed just before the rename", r.stderr)
        self.assertIn("swapped", self.weights.read_text())  # the hand swap stays, it was not overwritten
        self.assertEqual([p.name for p in self.weights.parent.iterdir() if ".tmp" in p.name], [])
        self.assertEqual([p.name for p in (self.data / "deployed").iterdir()], [])

    def test_code_that_is_not_a_plain_data_table_exits_6(self) -> None:
        before = snapshot(self.pc)
        code = self.work / "code.lua"
        code.write_text("os.execute('true')\n" + self.weights.read_text())
        r = self.run_tool(DEPLOY, str(code))
        self.assertEqual(r.returncode, 6, r.stderr)
        self.assertIn("not a plain data table", r.stderr)
        self.assertEqual(snapshot(self.pc), before)

    def test_rollback_restores_the_previous_file(self) -> None:
        original = sha(self.weights)
        self.assertEqual(self.run_tool(DEPLOY, str(self.good)).returncode, 0)
        r = self.run_tool(DEPLOY, "--rollback", "--dry-run")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(sha(self.weights), sha(self.good))  # dry-run changes nothing
        r = self.run_tool(DEPLOY, "--rollback")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(sha(self.weights), original)

    def test_rollback_without_history_fails(self) -> None:
        self.assertEqual(self.run_tool(DEPLOY, "--rollback").returncode, 2)

    def test_dry_run_checks_only(self) -> None:
        before = snapshot(self.pc)
        r = self.run_tool(DEPLOY, str(self.good), "--dry-run")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(snapshot(self.pc), before)
        self.assertFalse((self.data / "deployed").exists() and any((self.data / "deployed").iterdir()))

    def test_lock_held_exits_5_and_a_stale_lock_is_taken_over(self) -> None:
        lock = self.data / ".deploy.lock"
        lock.mkdir()
        holder = subprocess.Popen(["sleep", "60"])
        self.addCleanup(holder.kill)
        (lock / "pid").write_text(str(holder.pid))
        before = snapshot(self.pc)
        self.assertEqual(self.run_tool(DEPLOY, str(self.good)).returncode, 5)
        self.assertEqual(snapshot(self.pc), before)
        holder.kill()
        holder.wait()
        r = self.run_tool(DEPLOY, str(self.good))
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertFalse(lock.exists())


class LearnTests(ToolCase):
    def setUp(self) -> None:
        super().setUp()
        auto = self.work / "fake_auto.py"
        auto.write_text(FAKE_AUTO)
        dataset = self.work / "fake_dataset.py"
        dataset.write_text(FAKE_DATASET)
        self.env["FD_LEARN_AUTO"] = f"{sys.executable} {auto}"
        self.env["FD_LEARN_DATASET"] = f"{sys.executable} {dataset}"
        self.env["FAKE_NEXT"] = str(self.good)

    def log(self, name: str, age: float, text: str = '{"type":"header"}\n{"t":1}\n') -> Path:
        path = self.logs / name
        path.write_text(text)
        stamp = time.time() - age
        os.utime(path, (stamp, stamp))
        return path

    def test_no_new_closed_log_exits_10(self) -> None:
        self.assertEqual(self.run_tool(LEARN, "--dry-run").returncode, 10)  # empty folder
        self.log("a_20261211_100000.jsonl", age=5)  # the newest and recent: still open
        r = self.run_tool(LEARN, "--dry-run")
        self.assertEqual(r.returncode, 10)
        self.assertIn("no new closed log", r.stdout)
        self.assertEqual(self.calls(), [])

    def test_dry_run_with_a_new_closed_log_decides_and_leaves_the_pc_alone(self) -> None:
        self.log("a_20261211_100000.jsonl", age=3600)
        self.log("a_20261211_110000.jsonl", age=5)
        before = snapshot(self.pc)
        r = self.run_tool(LEARN, "--dry-run", FAKE_AUTO_EXIT="0")
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
        calls = self.calls()
        self.assertEqual(len(calls), 2)
        self.assertIn("a_20261211_100000.jsonl", calls[0])
        self.assertNotIn("a_20261211_110000.jsonl", calls[0])
        self.assertTrue(calls[1].startswith("decide --data "))
        self.assertIn("--dry-run", calls[1])
        self.assertEqual(snapshot(self.pc), before)
        self.assertNotIn("a_20261211_100000.jsonl", (self.data / "processed.txt").read_text())
        self.assertFalse((self.data / "deployed").exists())
        r = self.run_tool(LEARN, "--dry-run", FAKE_AUTO_EXIT="10")
        self.assertEqual(r.returncode, 10)

    def test_an_end_event_closes_the_newest_log(self) -> None:
        self.log("a_20261211_110000.jsonl", age=5, text='{"type":"header"}\n{"type":"end"}\n')
        self.assertEqual(self.run_tool(LEARN, "--dry-run", FAKE_AUTO_EXIT="0").returncode, 0)

    def test_real_run_deploys_commits_and_marks_logs_processed(self) -> None:
        self.log("a_20261211_100000.jsonl", age=3600)
        self.log("a_20261211_110000.jsonl", age=5)
        r = self.run_tool(LEARN, FAKE_AUTO_EXIT="0")
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
        self.assertEqual(sha(self.weights), sha(self.good))
        self.assertEqual(sha(self.data / "pc_current.lua"), sha(MOD / "passnet_weights.lua"))
        self.assertTrue(self.calls()[-1].startswith("commit "))
        self.assertTrue((self.data / "processed.txt").read_text().startswith("a_20261211_100000.jsonl "))
        self.assertTrue((self.data / "learn_after_drive.log").exists())
        again = self.run_tool(LEARN, FAKE_AUTO_EXIT="0")
        self.assertEqual(again.returncode, 10, again.stderr)

    def test_a_failed_deploy_leaves_logs_unprocessed(self) -> None:
        self.log("a_20261211_100000.jsonl", age=3600)
        self.log("a_20261211_110000.jsonl", age=5)
        before = snapshot(self.pc)
        r = self.run_tool(LEARN, FAKE_AUTO_EXIT="0", FD_TEST_CORRUPT="1")  # the upload does not verify: deploy exit 4
        self.assertEqual(r.returncode, 4, r.stderr + r.stdout)
        self.assertEqual(snapshot(self.pc), before)
        self.assertEqual((self.data / "processed.txt").read_text(), "")
        self.assertFalse(any(c.startswith("commit") for c in self.calls()))

    def test_a_file_the_pc_code_does_not_load_waits_for_a_code_sync(self) -> None:
        self.log("a_20261211_100000.jsonl", age=3600)
        self.log("a_20261211_110000.jsonl", age=5)
        bad = self.work / "bad.lua"  # a format the PC's code does not load
        bad.write_text(self.weights.read_text().replace("format = 1", "format = 3", 1))
        before = snapshot(self.pc)
        r = self.run_tool(LEARN, FAKE_AUTO_EXIT="0", FAKE_NEXT=str(bad))
        self.assertEqual(r.returncode, 10, r.stderr + r.stdout)
        self.assertEqual(snapshot(self.pc), before)
        note = "waiting for a code sync: the PC's code does not load this file"
        self.assertIn(note, r.stdout)
        self.assertIn(note, (self.data / "learn_after_drive.log").read_text())
        reports = list((self.data / "reports").iterdir())
        self.assertEqual(len(reports), 1)
        self.assertIn(note, reports[0].read_text())
        self.assertTrue((self.data / "processed.txt").read_text().startswith("a_20261211_100000.jsonl "))
        self.assertFalse(any(c.startswith("commit") for c in self.calls()))
        self.assertFalse((self.data / "next_weights.lua.state.json").exists())

    def test_crash_recovery_commits_a_deploy_that_reached_the_pc(self) -> None:
        shutil.copy(self.good, self.data / "next_weights.lua")
        (self.data / "next_weights.lua.state.json").write_text("{}\n")
        shutil.copy(self.good, self.weights)  # the deploy happened, the commit did not
        r = self.run_tool(LEARN)  # no logs: exit 10, but the pending commit runs first
        self.assertEqual(r.returncode, 10, r.stderr + r.stdout)
        self.assertEqual(len(self.calls()), 1)
        self.assertTrue(self.calls()[0].startswith("commit "))
        self.assertFalse((self.data / "next_weights.lua.state.json").exists())

    def test_crash_recovery_drops_a_pending_decision_the_pc_never_got(self) -> None:
        shutil.copy(self.good, self.data / "next_weights.lua")
        (self.data / "next_weights.lua.state.json").write_text("{}\n")
        before = snapshot(self.pc)
        r = self.run_tool(LEARN)  # the PC still has the old file
        self.assertEqual(r.returncode, 10, r.stderr + r.stdout)
        self.assertEqual(self.calls(), [])
        self.assertFalse((self.data / "next_weights.lua.state.json").exists())
        self.assertFalse((self.data / "next_weights.lua").exists())
        self.assertEqual(snapshot(self.pc), before)

    def test_the_newest_log_is_closed_by_a_final_log_stats_line_after_3_minutes(self) -> None:
        stats = '{"type":"header"}\n{"event":"log_stats","n":5}\n'
        self.log("a_20261211_110000.jsonl", age=100, text=stats)  # stats are also written every 60 s while open
        self.assertEqual(self.run_tool(LEARN, "--dry-run", FAKE_AUTO_EXIT="0").returncode, 10)
        self.log("a_20261211_110000.jsonl", age=200, text=stats)
        self.assertEqual(self.run_tool(LEARN, "--dry-run", FAKE_AUTO_EXIT="0").returncode, 0)
        self.log("a_20261211_110000.jsonl", age=200)  # old but the last line is no log_stats: still the newest, open
        self.assertEqual(self.run_tool(LEARN, "--dry-run", FAKE_AUTO_EXIT="0").returncode, 10)

    def test_decide_gets_the_models_folder_beside_the_state(self) -> None:
        self.log("a_20261211_100000.jsonl", age=3600)
        self.log("a_20261211_110000.jsonl", age=5)
        self.run_tool(LEARN, "--dry-run", FAKE_AUTO_EXIT="10")
        decide = [c for c in self.calls() if c.startswith("decide ")][0]
        self.assertIn(f"--models {self.data}/models", decide)


class SyncSeedLockTests(ToolCase):
    """sync_mod.sh with fake ssh/rsync/scp in PATH: only the seed step matters here."""

    def setUp(self) -> None:
        super().setUp()
        bin_dir = self.work / "bin"
        bin_dir.mkdir()
        ssh = bin_dir / "ssh"  # drop "-o X", then the host; run the rest locally
        ssh.write_text('#!/bin/bash\nwhile [ "$1" = "-o" ]; do shift 2; done\nshift\nexec bash -c "$*"\n')
        rsync = bin_dir / "rsync"
        rsync.write_text("#!/bin/bash\nexit 0\n")
        for f in (ssh, rsync):
            f.chmod(0o755)
        self.env["PATH"] = f"{bin_dir}:{self.env['PATH']}"
        self.weights.unlink()

    def test_the_seed_step_takes_the_deploy_lock(self) -> None:
        lock = self.data / ".deploy.lock"
        lock.mkdir()
        holder = subprocess.Popen(["sleep", "60"])
        self.addCleanup(holder.kill)
        (lock / "pid").write_text(str(holder.pid))
        r = self.run_tool(SYNC)
        self.assertEqual(r.returncode, 5, r.stderr)
        self.assertFalse(self.weights.exists())
        holder.kill()
        holder.wait()
        r = self.run_tool(SYNC)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("seeded", r.stdout)
        self.assertTrue(self.weights.exists())
        self.assertFalse(lock.exists())  # released again


if __name__ == "__main__":
    unittest.main()
