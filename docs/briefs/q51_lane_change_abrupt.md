# Brief: queue 51 — abrupt lane changes (A: logging, B: smoother transitions)

Read HANDOFF.md first (queue item 51 has the analysis). Customer 2026-12-05: lane changes are sometimes needlessly
abrupt. Log analysis (Codex, 5.12.): the hardest lateral moves (7–10 m/s², ~1 g) are NOT `evade` (max 3.1) but
(1) the line mode switch full→lane when an oncoming car is classified (`laneEntry` shortens how long the old line is
kept; vown.lua ~6739, ~2920; common/fearless/line.lua ~628), even with ~4.6 s time-to-meet available, and
(2) `pass/back` (vown.lua ~3407, ~12371: the evade plan is dropped and the return line used at once). On every path
switch `setDrive` (vown.lua ~6554/~6594) replaces the path and pure pursuit (~3649) aims at the new path at once: the
aim point has no rate limit across a path switch.
Worst cases to reproduce mentally: log data/pc/logs/beamng_earth_20261205_111724.jsonl ge_t 393.185 (`line/lane`,
oncoming 27568, 10.1 m/s² at 394.7) and beamng_earth_20261205_095313.jsonl ge_t 433.386 (`pass/back`, steer request
0.011 → 0.230).

## Part A — logging (this run)
One summary event per lateral manoeuvre, emitted by the vehicle side through the existing event path vown uses for
`line`/`pass`/`evade` (find it; GE logs it as a JSONL row). Event name `maneuver`, fields:
- `kind`: `lane_entry` (line mode full/centre → lane), `pass_out`, `pass_back`, `evade`, `line_other` (any other path
  switch whose aim jump ≥ 0.5 m);
- `why` (trigger reason, e.g. oncoming / pass phase / evade reason), `target` (car id if any);
- `t0`, `dur` (s), `v0` (m/s at start);
- `ttc0` (time to meet/contact at the trigger, s, when known; nil otherwise), `dist0` (m to the target at trigger);
- `aim_jump` (m: lateral distance between the old and new aim point at the switch, same car pose);
- `lat_peak` (m/s², peak |lateral acceleration| during the manoeuvre, from the car's own velocity/heading data
  available in vown each frame), `steer_rate_peak` (peak |d steering request / dt|, 1/s).
The manoeuvre ends when the lateral motion settles (|lat acc| < 1 m/s² for 0.5 s) or after 6 s max; a new manoeuvre
closes the open one first. Keep the cost tiny (no allocations per frame beyond a few numbers on a module table).
Also add `maneuver` to the reports where cheap: `brain/acceptance` — a small summary in an existing report is optional;
a new `python3 -m brain.acceptance.maneuvers <logs>` that prints count, p50/p90/max of lat_peak per kind and the 10
worst rows (with file, ge_t, kind, why, ttc0, aim_jump, lat_peak) is required.
Tests: Lua unit tests for the tracker (open/close/peaks/aim_jump/new manoeuvre closes old/6 s cap) in a new
tests/lua/test_maneuver.lua (pure module preferred: put the tracker in mod/fearless_driver/lua/common/fearless/maneuver.lua
and call it from vown), add it to tests/lua/run_tests.lua; Python unittest (unittest.TestCase, NOT pytest fixtures:
the project runs `python3 -m unittest discover -s tests`) tests/test_maneuvers.py.
Verify: `tools/run_lua_tests.sh -j 6 test_maneuver test_vown test_vown_lane test_vown_traffic test_ge_smoke`
(own alarm; never bare luajit) and `python3 -m unittest discover -s tests -q`.

Do NOT change driving behaviour in Part A. Part B (smoother transitions) is a separate later run.

## Rules
vown.lua is near the Lua 5.1 200-locals limit per function scope: keep new state on module tables (VEH/B pattern).
English code/comments, no AI attribution, do not touch HANDOFF.md/PROGRESS.md/README.md, no version bump, no commits
(sandbox). ~40 commands max; if clearly more, stop and report what is left. Report: changed files, tests, doubts.
