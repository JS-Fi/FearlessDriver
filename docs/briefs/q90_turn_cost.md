# q90 — FPS spikes from the `turn` cost section

Repo root (main). Customer decision 6.12.: fix the FPS drops before the steering flutter.

## Evidence
- Log `data/pc/logs/beamtal_20261206_170743_2.jsonl` (map beamtal, mod 7f553c3; wall time = ge_t + 17:07:09). JSONL,
  34 MB — filter with python, never print whole rows. The `cost` rows (every ~10 s) carry fps and per-section ms.
- Own-AI fps median 71, but windows at 21–35 fps around ge_t 554–632 (17:16–17:18): own_tick 16–30 ms/frame, of which
  `turn` 10.8–13.4 ms, plus lane_pass ~9, window_build ~8.4, drive ~9.4, drive_rebuild ~9.1. Good windows: own_tick
  1.5–5 ms. A start-up hitch at ge_t 91–97 (max frame 316–352 ms; materials 6.9 ms, run 37.8 ms) — secondary.
- Earth log `data/pc/logs/beamng_earth_20261206_162928.jsonl` for comparison (worst window 29.6 fps).

## Code
`mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua` ~14471: the `turn` section measures BOTH
`VEH.turnStep(c, k, pr, rebuildWindow)` and `VEH.cornerWaitStep` → `VEH.laneRebuild`, so a window rebuild can be
billed to `turn`. Turn records, probes (fearless_vobstacle groundProbe, swept envelope at VEH.TURN_ENV_STEP 0.25 m),
reprobes when a build's line moves > VEH.TURN_LINE_TOL 0.3 m (log "reprobe"), VEH.TURN_RETRY 0.5 s rebuilds for an
accepted arc not driven yet. Path build in `mod/fearless_driver/lua/common/fearless/path.lua`.

## Task
1. Diagnose from the log (turn rows, reprobe/probe/rebuild events, the per-section ms around ge_t 554–632) and the
   code what makes `turn` cost 10–13 ms/frame there: repeated reprobes (line jitter between builds > 0.3 m), rebuilds
   every TURN_RETRY, many records, an expensive probe (pose count), or laneRebuild billed to turn. Numbers please.
2. Fix the root cause with the smallest change that keeps behaviour: e.g. throttle/cache reprobes for the same
   corner, rate-limit the rebuild loop, cap probe work per frame (spread across frames), or separate the billing if
   it is really laneRebuild (then fix that). Driving decisions must stay the same in the existing tests.
3. A test that pins the fix (e.g. a jittering build line does not reprobe every frame / rebuilds are rate-limited),
   using the existing turn test harness (tests/lua/test_vown_turn.lua etc.).

## Rules
- vown.lua is at Lua's 200 top-level local limit: new helpers/constants into `VEH.*`. English code/comments, "(q90)".
- Tests ONLY via `tools/run_lua_tests.sh <names>` — never bare `luajit`, never `pkill -f`. Run the turn/path suites you
  touch (test_vown_turn test_vown_corner test_path …) — NOT the full suite. Filter output.
- Do not touch datamode.lua, GE main.lua, pass/narrow code. Do not edit HANDOFF.md or PROGRESS.md. Do not commit.
- Budget ~45 commands. If the fix clearly needs much more, stop and report the diagnosis and the plan.

## Definition of Done
Diagnosis with numbers; the fix; a pinning test; touched suites green. Report (≤ 30 lines): diagnosis, changes
(file:line), test, suite results, expected ms saving, anything left (start-up hitch, lane_pass/window_build costs).
