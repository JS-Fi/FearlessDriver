# q109 C: pass flexibility as a logged draw (data mode)

Repo root (main). Plan and principles: docs/briefs/q109_nn.md (package C). Code:
`mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua` (vown below): `VEH.passLong` / `VEH.passLongNo` ~14270,
the pad loop ~13235-13255 (`p.long`, `p.spare`), the rebuilt plan ~13536, `VEH.exploreDraw` / `VEH.passExplore` ~8890,
the pass `dec` row and `pass_sample` (grep). Dataset: `brain/dataset/build.py`, `schema.py`.

## Today
A pass with no oncoming car tracked plans its end PASS_LONG 35 m later when that fits the window (p.long), else the
PASS_SPARE 10 m. The car returns early once clear (VEH.passEarly).

## Task
1. Options FLEX = {10, 35, 60} m. 10 = today's usual line (p.long nil; its spare rule unchanged), 35 and 60 = a long line
   of that length. 35 / 60 are available only where VEH.passLong allows that length (the window check with the length
   itself, the refusal memory, the retry rule). Everything after (sight, ground, acceptance, guard) stays as it is.
2. The draw: data mode only (st.explore), once per lead and generation, its own record and its own rng call, AFTER the
   existing pass draw so that one's values do not change meaning. One half "rule" (today's choice: 35 if it fits, else 10),
   one sixth each 10 / 35 / 60 (VEH.PASS_FLEX_P = 1/2). A drawn length that does not fit: today's rule, logged as such.
   Outside data mode nothing changes, not even one float.
3. Log, also on a decision whose pass never starts (skip / wait / refused rows after the plan exists):
   flex = {want = 10|35|60|nil (rule), p = the draw's probability, fit = the lengths that fit, got = the length used}.
   In the pass `dec` row and the pass outcome sample. Do NOT change x or fv. Keep the rows small.
4. Dataset: a `flex` column (pass-through), BUILDER_VERSION + 1. No model change. A small per-length outcome count in the
   dataset or learn report, if there is a natural place.
5. Tests: the draw's shares with a fixed rng; 60 used when it fits; 60 not fitting -> the rule, logged; no data mode ->
   the same plan as before and no flex field; a refused 60 m line falls back as a 35 m one does (passLongNo);
   the rebuilt plan keeps its own length; a Python test for the column.

## Rules
- vown.lua is at Lua's 200 top-level local limit: helpers and constants into `VEH.*`. English code and comments, "(q109)".
- Tests ONLY via `tools/run_lua_tests.sh <names>`; never a bare `luajit`, never `pkill -f`. Run test_vown_pass,
  test_vown_explore, test_vown_declog (those that exist) and the dataset / learn Python tests. NOT the full suite.
- No commit, no push, no PC sync, no edits to HANDOFF.md / PROGRESS.md / passnet_weights.lua.
- About 40 commands. If it clearly needs more, stop and report what is left.

## Definition of Done
1-5 done, the named tests green. Report (<= 25 lines): changes (file:line), tests and results, anything left.
