# Brief: training-set builder `brain/dataset/` (task 5, run kaahari-0413)

**Goal:** a deterministic builder that turns the game's JSONL logs into one flat training table of
overtake and meeting decisions (features, binding limit, decision, outcome, car, session), with a
train/val split by session+car, a manifest and a count report. Python 3 stdlib only.

**Read first:** `docs/nn-research.md` §5 items 3–4 (the `dec`/`dec_out` schema v1 and the builder's
"done when"), `brain/acceptance/overtakes.py` (`analyse`, `Overtake`, `Missed`, `clean_counts`),
`brain/acceptance/meets.py` (`needless_reason`, `_fits_times`), `brain/acceptance/__main__.py`
(`select`), `tests/test_overtakes.py` (synthetic-shadow helpers to reuse), and for the exact Lua
emitters `mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua` `VEH.passDecision`
(~line 11217), `VEH.passDecisionClose` (~11177), `VEH.meetDecision` (~8605), `VEH.meetSampleStep`.

## Log facts (verified)
- One JSON object per line. Events have `"event": <name>`; telemetry lines have no `event`.
- First line: `{"type":"header","jbeam":"sbr","mod_version":"0.4.12","created":"20261204_235607",...}`.
- Car identity: `profile` events carry `key` = `"<jbeam>|<pc path>|<hash>"` (e.g.
  `sbr|vehicles/sbr/SleeperSahko.pc|b9ae1524`). Use the last `profile.key` seen before the row
  (by file order) within the same `run_id`, else any profile key in the file, else header `jbeam`.
- `dec` lines: `event = "dec"`, `kind` = `"pass"` | `"meet"`, `dv` (1), `fv` (1), `did`, `seq`, `tgt`,
  `gen`, `act`, `why`, `x` (dict feature → number; a missing feature is ABSENT, never 0), plus
  `run_id`, `ge_t`, `vframe`.
- `dec_out` (passes only, exactly one per `did`): `did`, `res` (`done|abort|back|gone|end`), `t_wait`,
  `t_man`, `gap`, `onc_t`, `dmg`, `why`.
- Meetings have no `dec_out`: the `meet_sample` line with the same `did` is the outcome
  (`decision`, `v_min`, `contact`, `gap_min`, `holds`, `dmg`, `dur`, `wait_s`, `bind`, `bsrc`, ...).
- `did` is unique only within (file, `run_id`): key = (file name, run_id, did).
- The 5.12. log `data/pc/logs/beamng_earth_20261204_235607.jsonl` (40 MB, mod 0.4.12) has NO `dec`
  lines yet. It does have shadow data (`w_pass`, `w_tr_car`, ...) and 18 `meet_sample` lines without
  `did`. So the AI part is tested with synthetic logs; the real log exercises the shadow part.

## Design (decided — implement this, don't redesign)
Package `brain/dataset/` with `__init__.py`, `__main__.py` (CLI), `schema.py`, `build.py`
(split further only if a file passes ~400 lines).

`schema.py`: `BUILDER_VERSION = 1`, `DV_SUPPORTED = {1}`, ordered feature lists
`FEATURES = {("pass", 1): [...], ("meet", 1): [...]}` exactly in nn-research.md order:
- pass fv1: `v vL gapL ids gapMode dPass tPass sight need needSpawn boldMin div marginA marginB okB tm vt vlat hw`
- meet fv1: `v onc_v d hw own_w onc_w strip holds cap capGap room need standing oncStill k_fgap k_nmeet k_fastv`
A `dec` with an unknown `dv` or (`kind`,`fv`) is rejected with reason `unknown_dv` / `unknown_fv`.
A non-numeric feature value → that feature None + count `bad_feature`. Unknown extra keys in `x` →
ignored but counted `extra_feature:<name>`.

Row = dict with fixed key order (write JSONL with `sort_keys=False`, stable order):
`row_id, source, file, session, run_id, car, did, seq, tgt, gen, kind, fv, act, why, x (list in schema
order, None for missing), label fields..., split`.

Sources:
1. `ai_pass` — one row per `dec` kind pass line. Outcome from its `dec_out`: `res, t_wait, t_man, gap,
   onc_t, dmg, out_why`. No `dec_out` → `res = None`, count `no_outcome` (row kept). A `dec_out` with
   no `dec` → count `orphan_outcome`.
2. `ai_meet` — one row per `dec` kind meet line. Outcome from the `meet_sample` with the same key:
   `decision, v_min, contact, gap_min, holds, dmg, dur, wait_s, bind`, plus `needless` =
   `meets.needless_reason(...)` (use `_fits_times`-equivalent from that file's `meet` drop/"fits"
   records; reuse the function rather than copy if practical). No sample → `no_outcome`.
3. `hand_pass` — every `Overtake` from `overtakes.analyse(path)`: features from its paired `w_pass`
   verdict (`o.pair`), mapped onto pass fv1 names ONLY where the `w_pass` field has the same meaning
   and unit (verify each in `mod/fearless_driver/lua/vehicle/extensions/fearless/vwatch.lua` where
   `w_pass` is built; e.g. `v`, `vL`, `dPass`, `tPass`, `sight`, `need`, `needSpawn`, `div`, `hw`,
   `ids` as a count if it is a list). Unverified → None. Put the mapping table in a module docstring.
   Labels: `act = "start"` (the human passed), `clean = o.clean`, `crash = o.crash`, `side`,
   `standing`, `ai_verdict = o.pair.get("verdict")`, `too_cautious = o.clean and ai_verdict != "pass"`
   (the AI would have refused what the customer passed cleanly). `fsrc = "w_pass"` on every hand row
   (`fsrc = "dec"` on AI rows) so the two feature sources stay distinguishable.
4. `hand_skip` — every `Missed` (AI said pass ≥ 2 s, the human did not): features from `m.rec`, same
   mapping, `act = "wait"`, `ai_verdict = "pass"`.

`row_id` = sha1 of `file|run_id|did|seq` (AI) or `file|watch|lead|t` (hand), first 16 hex chars.

Split: group = `session|car` where `session` = the file's stamp (`brain.acceptance.log.stamp`) — a
file is one game session, AI and hand rows of a session in the same group. Sort groups by
sha1(group); val = the first `ceil(0.2 * n)` groups when n ≥ 2, else all train. Same group never in
both. `--val-frac` CLI option (default 0.2).

Reading robustness: stream line by line; count `bad_json` (unparsable line), `truncated_tail` (the
last line without a trailing newline that fails to parse — count separately, not as bad_json),
`no_did` (dec/dec_out without `did`). Never crash on a bad line.

Output (`--out`, default `data/learn/`; `data/` is git-ignored): `rows.jsonl` and `manifest.json`
= `{builder_version, dv_supported, features (the lists), inputs: [{file, bytes, sha256, mod_version}],
counts: {by source, by source×split, by kind×act, by res, too_cautious, hand clean, needless},
rejects: {reason: n}}`. No wall-clock timestamps anywhere, so two builds of the same input are
byte-identical (test this).

CLI: `python3 -m brain.dataset <paths...> [--all] [--since YYYYMMDD_HHMM] [--out DIR] [--val-frac F]
[--no-write]` — paths/selection through `brain.acceptance.__main__.select` like the other reports;
prints a compact Finnish-free English count report (sources, splits, rejects, too_cautious, hand
clean vs total) to stdout.

## Tests (`tests/test_dataset.py`, unittest like the others)
Synthetic JSONL in a temp dir covering: a pass `did` with two `dec` lines (wait→start) + `dec_out`
done → 2 rows with the same outcome; a missing feature → None in `x` while a 0 stays 0; unknown `fv`
rejected with reason; `dec_out` orphan counted; `dec` without outcome kept with `res None`; a meet
`dec` + `meet_sample` with same did → outcome + `needless`; bad JSON line and truncated tail counted;
two runs in one file with the same `did` stay separate; build twice → identical bytes; split never
puts one group in both; a shadow overtake (reuse `tests/test_overtakes.py` helpers) → a `hand_pass`
row, `too_cautious` true when its paired verdict is not "pass" and it was clean; and the hand clean
count equals `overtakes.clean_counts` on the same file (DoD: counts match the reports).

## Constraints
- Do not modify any Lua file, `brain/acceptance/*` behaviour (importing / small refactor to expose a
  helper is OK if existing tests stay green), or anything outside `brain/dataset/`, `tests/test_dataset.py`.
- English code/comments. No new dependencies. No AI attribution anywhere. Do NOT commit (the senior
  commits after review).
- Don't run the Lua suite. Context budget ~60 tool calls; if it clearly needs more, stop and report
  what is left.

## Definition of Done
- `python3 -m unittest discover -s tests -p 'test_*.py'` all green (was 105 OK before).
- `python3 -m brain.dataset data/pc/logs/beamng_earth_20261204_235607.jsonl --out <scratch dir>` runs
  without error; report its stdout counts (expected: 0 AI rows, ~20 hand_pass of which ~13 clean, some
  hand_skip, ~7 too_cautious-ish — whatever it is, compare to
  `python3 -m brain.acceptance.overtakes data/pc/logs/beamng_earth_20261204_235607.jsonl` summary and
  explain any difference).
- Report back: files created, the w_pass→fv1 mapping you verified (with vwatch.lua line refs), test
  count, the real-log counts, and anything you were unsure about.
