# Brief: queue 51 Part C — gentler pass return (and pass out if needed) with the 51B curvature limit

Read HANDOFF.md first (queue item 51C) and docs/briefs/q51b_smooth_transitions.md. Part B is done in 4dd154c: an
oncoming `lane_entry` with ttc0 ≥ `VEH.LANE_ENTRY_TTC` (3 s) clamps the curvature request `kCmd` in driveStep
(vown.lua ~3753) to `VEH.LANE_ENTRY_LAT / v²` (2.45 m/s²) for `min(ttc0 − BLEND_RESERVE, LANE_ENTRY_LIMIT_MAX)`
seconds, set up in `VEH.jumpCheck` (~6271) when `VEH.laneEntryLimitFits` says the bends ahead fit, and ended by
`VEH.aimBlendBlocked`. The older aim-point blend for other switches stays off (`VEH.AIM_BLEND_OTHER = false`):
it delayed the move and the car then caught up harder (lat_peak 4.27 → 5.89 at 60 fps). Customer 2026-12-05: lane
changes are sometimes needlessly abrupt; `pass_back` was among the hardest moves (7–10 m/s²) even with ~4.6 s to
the meeting.

## Part 1 — measure first (no behaviour change)
Use the 51B harness (tests/lua/test_vown_lane.lua ~300–360, the `maneuver` rows' `lat_peak`, `aim_jump`,
`steer_rate_peak`) to build a pass scenario: a slower lead car, an oncoming car far enough for the pass, so that the
run logs `pass_out` (evader commit, vown.lua ~6786) and `pass_back` (setDrive from the pass phase "back", ~12692).
Report lat_peak and aim_jump for both at 45, 60 and 68 fps, plus an urgent return (oncoming close, little time).

## Part 2 — implement for pass_back
Apply the same curvature limit to a `pass_back` switch when there is time: the time to the oncoming meeting car
(ttc0 from `VEH.maneuverTarget` or the pass plan's own oncoming data) ≥ `VEH.LANE_ENTRY_TTC`, the bends ahead fit
(`laneEntryLimitFits`) and the return is not an urgent one (find how the pass planner marks an urgent / "back now"
return, pass.lua ~199 BACK_NOW_A, and never limit that). Duration as in 51B. Safety, re-checked every frame (not only
at the switch): the limit ends at once on `VEH.aimBlendBlocked()`, when the oncoming ttc falls below
`VEH.LANE_ENTRY_TTC − BLEND_RESERVE`, or when a car ahead in the own lane needs the space (the existing lead / guard
signals). Rename the `laneEntry` flag on `st.aimBlend` to something that covers both (keep the log field `blend_t`).

## Part 3 — pass_out only if Part 1 shows it is needed
`aimBlendBlocked` blocks while an evasion record exists (`st.ev.rec`), which covers pass_out. If pass_out's lat_peak
in Part 1 stays ≤ 4 m/s² at all three fps, leave it and say so. Otherwise propose (do not implement) the smallest safe
rule and explain why it cannot cut the clearance to the car being passed (we close in on it while moving out).

## Tests
Lua tests in tests/lua/test_vown_lane.lua (or test_vown_pass.lua): pass_back with ample ttc → limited, lat_peak
lower than the immediate switch at 45/60/68 fps and the return still completes before the meeting; urgent return →
no limit; oncoming ttc drops mid-limit → the limit ends that frame; the 51B tests stay green. Report the numbers.
Verify: `tools/run_lua_tests.sh -j 6 test_vown test_vown_lane test_vown_pass test_vown_evade test_maneuver`
(own alarm; never run bare luajit).

## Rules
vown.lua is near the Lua 5.1 200-locals limit per function scope: new state/functions on VEH / st. English
code/comments, no AI attribution, do not touch HANDOFF.md/PROGRESS.md/README.md, no version bump, no commits (sandbox).
Do not touch the pass planner's decisions or the line choice. ~40 commands max; if clearly more, stop and report what
is left. Report: changed files, Part 1 numbers, tests, doubts.
