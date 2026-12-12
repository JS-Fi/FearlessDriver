# q131 A3: brain.learn.auto (registry, Lua table I/O, candidate check, champion / challenger trial)

**Goal:** `python3 -m brain.learn.auto decide|commit` per the contract, with unit tests; no shell, no PC contact.

**Context:** read docs/briefs/q131_model_phase1.md, sections "Deploy: champion and challenger" and "Package A contracts"
(binding: file names, keys, exit codes, format 1 / 2). Existing code: brain/learn/{train.py, model.py, report.py,
features.py, __main__.py} (train(rows, mfv) -> result with .model; model.lua(drive=...) writes a format 1 table;
report.readiness / drive_blockers). The PC's current file looks like mod/fearless_driver/lua/common/fearless/passnet_weights.lua.
Parallel work you must not touch: brain/dataset/ (another agent adds enc.jsonl rows: keys `enc_id, session, file, mod,
run_id, car, t0, t1, arm, mid, opt, end, behind, starts, aborts, crash, near`) and tools/ (another agent).

**Work (new modules under brain/learn/):**
1. `luatable.py`: parse the Lua subset our model files use (return {..}, nested tables, arrays, strings, numbers incl.
   exponents / negative, true / false, `key = value`, trailing commas, -- comments) into Python, and write Python back
   to Lua text deterministically. Round-trip test: parse(model.lua()) equals the model's data; parse of the shipped
   passnet_weights.lua works; write(format 2 dict) parses back equal.
2. `registry.py`: models dir data/learn/models (`<id>.lua` + `<id>.json`), sha256 of the .lua bytes, find by hash,
   register a "found" model (a hash on the PC that matches nothing known: it becomes the champion with no history),
   state.json read / pending write / atomic commit (write temp in the same dir + os.replace).
3. `gate.py`:
   - candidate check: train on rows of sessions before the eval cutoff (cutoff = the newest 20 % of sessions, at least 2,
     are held out; sessions of a running trial are never training data); per-head log loss of candidate vs champion on the
     held-out rows (crash, near, done; wait as its current loss); reject if crash or done is > 5 % worse; with no champion,
     the existing readiness thresholds decide. Not enough data (readiness blockers or < 1 new closed session since the
     champion's cutoff) -> unchanged with the reason.
   - trial verdict from enc rows of trial sessions (arm champ / chall, the chall arm's mid = the challenger id): cost per
     encounter = behind + 30 crash + 5 near + 3 aborts; bootstrap over sessions (2000 resamples, fixed seed): promote when
     P(mean chall < mean champ) >= 0.8 AND the 90 % upper bound of (crash share chall - champ) <= 0.03, with >= 150
     encounters per arm and >= 3 sessions; drop when P(chall worse) >= 0.9 (same minimum counts) or 8 trial sessions without
     a verdict; else continue. Constants at the top of the module.
4. `auto.py` (+ `python3 -m brain.learn.auto` entry, argparse): `decide --data DIR --current FILE --out FILE --report FILE
   [--models DIR] [--dry-run]` and `commit FILE.state.json`. One transition per run. Outputs: format 1 file when there is
   no challenger (the champion alone; no champion = write nothing, unchanged), format 2 {champ, chall} with a challenger
   (chall drive = true). Exit 0 changed / 10 unchanged / 2 error. The report (markdown): rows used, faults dropped (from
   manifest `faults` if present), the decision and why, per-head log loss table, trial counts and probabilities.
   --dry-run: no file but the report, registry untouched.

**Limits:** only new files brain/learn/{luatable,registry,gate,auto}.py, brain/learn/auto/__main__ if you need a package
(prefer auto.py with `if __name__ == "__main__"` and a `__main__` reachable as `python3 -m brain.learn.auto`), and
tests/test_learn_auto.py. Small additive changes to train.py / report.py only if needed (no behaviour change). No mod/,
tools/, brain/dataset/. Stdlib only. No commits, no git add.

**Requirements:** type hints, deterministic (fixed seeds, sorted keys), English comments, unittest with synthetic rows and
temp dirs (no real logs in tests).

**Definition of Done:** `python3 -m unittest tests.test_learn_auto` and `python3 -m unittest discover -s tests` pass;
tests cover: format 1 / 2 round trip, a hand-swapped (unknown hash) current file becomes a found champion, promote, drop,
continue, rejection of a worse candidate, dry-run writes nothing but the report. Final message: files, test count, any
contract point you had to interpret.

**Size:** about 50 tool calls; if it clearly needs more, stop and report what is left (VIESTIKAPULA).
