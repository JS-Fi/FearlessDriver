# q131 A2: tools/deploy_learned.sh, tools/learn_after_drive.sh, sync exclusion (shell + tests)

**Goal:** the two scripts and the sync exclusion per the contract, tested against a fake PC folder; no real PC contact in
tests.

**Context:** read docs/briefs/q131_model_phase1.md, sections "The learned file on the PC", "tools/learn_after_drive.sh"
and "Package A contracts" (binding). Existing: tools/_common.sh (REPO_ROOT, local.env, SSH_CMD, RSYNC_RSH),
tools/fetch_logs.sh, tools/sync_mod.sh. The PC is Linux (sha256sum, mv, mkdir). Remote learned file:
`$BEAMNG_USER_DIR/mods/unpacked/fearless_driver/lua/common/fearless/passnet_weights.lua`; the PC's loader:
`.../fearless/passnet.lua` (`PN.load(tbl)` returns model or nil, why). Parallel agents own brain/ - do not touch it; the
python step `python3 -m brain.learn.auto` may not exist yet: call it through `${FD_LEARN_AUTO:-python3 -m brain.learn.auto}`.

**Paths:** every data/learn path is under `${FD_DATA_DIR:-$REPO_ROOT/data/learn}` and the logs folder is
`${FD_LOGS_DIR:-$REPO_ROOT/data/pc/logs}`, so tests run in temp dirs and never touch the real data/.

**Work:**
1. `tools/_pc.sh` (sourced): pc_run CMD, pc_get REMOTE LOCAL, pc_put LOCAL REMOTE, pc_dir. With `FD_FAKE_PC_DIR` set,
   BEAMNG_USER_DIR = that folder and the functions act locally (bash -c / cp) and tools/local.env is not required
   (change _common.sh minimally for that). Otherwise ssh / scp with the existing options.
2. `tools/deploy_learned.sh FILE | --rollback [--dry-run]`:
   - one lock for deploy and rollback (mkdir lock in data/learn/.deploy.lock with the pid; a stale lock of a dead pid is
     taken over; else exit 5);
   - fetch the PC's passnet.lua to a temp dir and check FILE with it: luajit ALWAYS as
     `perl -e 'alarm 30; exec @ARGV' luajit check.lua ...` (never bare luajit), PN.load(dofile(FILE)) must return a model;
     a format the PC code refuses -> exit 6 "the PC's code does not load this file (why)";
   - the PC file's sha256 (missing = "none") must equal data/learn/state.json pc_sha256 if that file and key exist (read
     with python3 -c json), else stop exit 3 (a hand-swapped file: report both hashes);
   - keep the PC's current file in data/learn/deployed/<stamp>_prev.lua, put FILE to `.passnet_weights.lua.tmp.<pid>` in the
     same remote dir, atomic `mv -f`, read back sha256; mismatch -> put the previous file back the same way, exit 4;
     success -> data/learn/deployed/<stamp>.lua + print the new sha256;
   - `--rollback`: the newest *_prev.lua through the same checks. `--dry-run`: checks only, no put.
3. `tools/learn_after_drive.sh [--dry-run]`: a lock (data/learn/.learn.lock, as above); closed logs only (a log not
   modified for 10 min and not the newest of its folder; if the logs carry an end event, that also closes it); processed
   logs listed in data/learn/processed.txt (name + size); nothing new -> exit 10 "no new closed log". Real run:
   tools/fetch_logs.sh -> pc_get the learned file to data/learn/pc_current.lua (missing ok) -> `python3 -m brain.dataset`
   on the closed logs (pass the file list) `--out data/learn` -> `$FD_LEARN_AUTO decide --data data/learn --current
   data/learn/pc_current.lua --out data/learn/next_weights.lua --report data/learn/reports/<stamp>.md` -> exit 0:
   deploy_learned.sh next_weights.lua, then `$FD_LEARN_AUTO commit data/learn/next_weights.lua.state.json`; mark logs
   processed only after the whole chain succeeded; one line per run in data/learn/learn_after_drive.log. Exit 0 changed,
   10 unchanged, other = error. --dry-run: no PC contact (no fetch, no deploy, no commit), uses the logs already in
   data/pc/logs and data/learn/pc_current.lua if present, prints the decision.
4. tools/sync_mod.sh: rsync gets `--exclude /lua/common/fearless/passnet_weights.lua` (root-anchored, so --delete also
   leaves it); afterwards, if the PC has no such file, seed it from the repo copy (pc_put). Same edit for
   /private/tmp/claude-501/s/981224159526/scratchpad/sync21.sh if it exists (outside the repo; keep a copy as sync21.sh.bak).
5. tests/test_learn_tools.py (unittest, subprocess): fake PC folder with a passnet.lua copied from the repo and a weights
   file; fake auto command (a small python script in the test's temp dir) for learn_after_drive. Cases: deploy success
   (only passnet_weights.lua changes in the fake PC tree, other files byte-identical), hash mismatch refused (exit 3),
   a file the loader refuses (exit 6), failed read-back rolls back (simulate with an env hook, e.g. FD_TEST_CORRUPT=1
   that corrupts the put copy), --rollback, lock held -> exit 5, learn_after_drive --dry-run with no new log -> 10,
   with a new closed log -> calls decide and nothing on the fake PC changes. Tests must not need tools/local.env.

**Limits:** only tools/ (new: _pc.sh, deploy_learned.sh, learn_after_drive.sh; edits: _common.sh, sync_mod.sh), the
scratchpad sync21.sh, tests/test_learn_tools.py, .gitignore additions for data/learn runtime files if not ignored already
(check `git check-ignore`). No brain/, mod/, docs/. Never contact the real PC (do not run the scripts without
FD_FAKE_PC_DIR). Never run luajit without the perl alarm; at the end `ps -Ao pid,etime,command | grep luajit` must show none
of yours. No commits, no git add. bash 3.2 compatible (macOS /bin/bash), `set -euo pipefail`, shellcheck-clean style.

**Definition of Done:** `python3 -m unittest tests.test_learn_tools` passes; `python3 -m unittest discover -s tests` passes;
final message: files, test count, anything in the contract you had to interpret.

**Size:** about 60 tool calls; if it clearly needs more, stop and report what is left (VIESTIKAPULA).
