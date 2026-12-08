# q96 — pass value model: training pipeline (A, Python) and in-game shadow (B, Lua)

Repo root (main). The customer (7.12.): build the model now, feed it driving data only from the new version's logs.
The model must not copy a driver; it judges OUTCOMES in seconds, so it can get better than the rules and the owner.
Nothing here may change how the car drives. No trained weights are committed.

## Contract (both parts)
Heads, per pass decision: `crash` P(crash | go), `near` P(return with an oncoming gap < 1.0 s | go),
`done` P(completed | go), `wait` = expected REMAINING seconds behind the lead if we wait (>= 0).
Decision, seconds: `W = 0.5 * wait`; `goCost = 30*crash + 5*near + (1-done)*(3+W)`; go iff `goCost < W`.

Raw input = the `x` of a `dec` row as logged (pass fv 1, names in brain/dataset/schema.py). Derived features, this
order (feature version `mfv = 1`); a missing raw value -> the feature is missing:
1 `v` · 2 `vL` · 3 `dv` = v-vL · 4 `tPass` (max 20) · 5 `ids` (max 6) · 6 `hw` (max 10) · 7 `sightT` = sight/max(v,5)
(max 20) · 8 `rSpawn` = sight/max(needSpawn,1) (max 3) · 9 `rNeed` = sight/max(need,1) (max 3) · 10 `gapMode`
(x has no marginA/B for hand rows, so they are not used.) `v`, `vL`, `tPass`, `sight`, `needSpawn` are required:
without one of them there is no verdict (nil / None). Other missing features standardise to 0 (= the mean).
Standardise z = (f-mean)/sd, then clamp to the training range `lo..hi` (of z) and to +-4.

Model table (Lua source `return {...}`, plain numbers with %.17g):
`{format = 1, mfv = 1, id = "<short id>", mean = {10}, sd = {10}, lo = {10}, hi = {10},
 heads = {crash = H, near = H, done = H, wait = H}, check = {{x = {raw names -> number}, crash=, near=, done=, wait=,
 go = true|false}, ... at least 3}}`
H is one of `{kind="const", b=}`, `{kind="lin", b=, w={10}}`, `{kind="mlp", b=, v={h}, c={h}, w={{10} x h}}` with
raw = b + sum v[j]*tanh(c[j] + sum w[j][i]*z[i]), h <= 16. crash/near/done = sigmoid(raw); wait = max(0, exp(raw)-1),
raw clamped to [-30, 30] for sigmoid and [0, 5] for wait.

## Part A — Python, stdlib only (no numpy): package `brain/learn/`
1. `brain/dataset`: add row columns `mod` (the log's mod_version) and, for AI rows, `t` = the dec's ge_t. Raise
   BUILDER_VERSION to 8 with its comment; update the tests that pin it.
2. `features.py` (contract above), `model.py` (heads, predict, verdict, Lua export incl. `check` vectors, gradient
   training: logistic / linear on log(1+s) / small tanh MLP; deterministic seeds), `train.py`, `report.py`, `__main__.py`.
3. Labels. crash: AI starts (dmg > 0 ; None dmg = unknown, skipped) + hand_pass far side, not standing (crash not None).
   done: AI starts with res done (1) / abort / back (0); `end` skipped. near: AI starts with a measured onc_t < 1.0 (1);
   done/back starts without onc_t count as 0. wait: AI `wait` rows, seconds until the lead is
   really passed (the start of the `done` pass) or gone: the episodes about one lead are chained (next decision within
   10 s), a pass given up does not end the wait; a chain cut by the run's end is skipped. (Changed after the first
   smoke run: counting only to the next start made the model wait almost always.) The wait head predicts the mean.
   Weight rows so each episode (file, run_id, did) counts as 1 (many wait rows per episode).
4. Head choice: 5-fold cross-validation by session (never a session in two folds). Fewer than 20 rows of the rarer
   class (wait: fewer than 100 episodes) -> `const` with the smoothed rate (k+1)/(n+2). Otherwise const / lin / mlp(8);
   lin must beat const and mlp must beat lin by >= 1 % of logloss (wait: squared error on log(1+s)), else the simpler.
   Sign constraints for lin by projection: crash and near weights of sightT, rSpawn, rNeed <= 0. An mlp for crash or
   near is not allowed (too few cases, no guaranteed direction).
5. CLI `python3 -m brain.learn <rows.jsonl> [--since 20261207_0000] [--mod 0.4.21] [--hand-all] [--export PATH]`:
   `--since` (session stamp) and `--mod` (minimum version, compared numerically, not as text) filter the rows;
   `--hand-all` keeps the owner's hand_pass rows of every version. The report says per head: rows, positives,
   sessions, chosen kind, CV loss vs const, AUC; then AI starts split by the cross-validated verdict go / wait with
   their done share and mean realised cost (30 crash, 5 near, 3 if not done), and the owner's clean passes and
   hand_skip rows by verdict; then `ready for shadow: yes/no` with reasons (>= 150 AI starts, >= 4 sessions, >= 20
   failed starts). `--export` writes only when ready, or with `--force`.
6. `tests/test_learn.py` with synthetic rows: weights, labels and episode weighting, version compare (0.4.9 < 0.4.21),
   session folds, sign constraint, const fallback, deterministic export, report on an empty set does not crash. Write a
   golden export `tests/lua/fixtures/passnet_golden.lua` from synthetic data with at least one lin and one mlp head
   (a test pins that the code still produces check values equal to it within 1e-9).
Keep training on ~10,000 rows under ~5 minutes in pure Python.

## Part B — Lua
1. `mod/fearless_driver/lua/common/fearless/passnet.lua`: pure module. `M.load(tbl)` validates format, mfv, sizes,
   finiteness, sd > 0, h <= 16, and every `check` vector (1e-6 relative + absolute; `go` equal; at least 3); returns the model or
   nil, why. `M.eval(model, x)` -> {crash, near, done, wait, goCost, W, go} or nil. No globals, no game API.
2. `vown.lua` `VEH.passDecision`: when `fearless/passnet_weights` exists (pcall require, once per VM, off when
   missing or refused), add `m = {id=, go=0|1, c=, n=, d=, w=}` (rounded, probabilities to 3 decimals) to the `dec`
   event, kind pass. Only there (dec rows are logged on change, not every frame); pcall the eval. Log one `passnet`
   event per run start: `{on = 0|1, id, why}`. It must NOT influence any decision. Without the weights file the `dec`
   rows are exactly as before. vown.lua is at Lua's 200 top-level-local limit: helpers go into `VEH.*`.
   Check that `m` survives the vehicle -> GE -> JSONL path (nested tables, as `x` does).
3. Version 0.4.20 -> 0.4.21 in link.lua, log.lua, main.lua and the two tests that pin it (new logs must be told apart).
4. `tests/lua/test_passnet.lua`: load/eval by hand-computed values for const, lin, mlp; each refusal; required and
   optional missing inputs; clamps; the golden fixture when the file exists. Plus a wiring test next to the existing
   pass-decision tests: same drive with and without a (package.loaded) weights table gives the same decisions; `m` present / absent.

## Rules
- English code and comments, no AI attribution. Do not commit. Do not edit HANDOFF.md, PROGRESS.md, README.md.
- Part A touches only brain/, tests/*.py and the golden fixture; part B only mod/ and tests/lua/*.lua.
- Python tests: `python3 -m unittest tests.test_learn tests.test_dataset`. Lua tests ONLY via
  `tools/run_lua_tests.sh <names>`; never bare luajit, never `pkill -f`; not the full suite.
- Do not train on data/pc/logs and do not write trained weights into mod/ (a throwaway smoke run to stdout is fine).
- Budget ~45 commands per part; if it clearly needs more, stop and report what is left.

## Definition of Done
Named tests green; report <= 25 lines: files, test results, deviations from the contract, anything left.
