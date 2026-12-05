# Brief: queue 51 Part B — smoother lane entry and pass return when there is time

Read HANDOFF.md first (queue item 51) and docs/briefs/q51_lane_change_abrupt.md (Part A, done in 15b4361: the
`maneuver` log row). Customer 2026-12-05: lane changes are sometimes needlessly abrupt. The hardest lateral moves
(7–10 m/s²) are `lane_entry` (line mode full/centre → lane when an oncoming car is classified) and `pass_back`, even
with ~4.6 s to the meeting. Cause: on a path switch `setDrive` (vown.lua ~3967) replaces the path and pure pursuit aims
at the new path at once (`VEH.aimPoint` ~6121 is used in driveStep ~3680: `tp = VEH.aimPoint(st.path, pr, v, active())`).
The aim point has no rate limit across a switch.

## Change (vown.lua; keep state on VEH / st)
1. Aim blend across a path switch. `VEH.jumpCheck` (~6165) already computes `oldAim`, `newAim`, `kind`, `ttc0` at the
   switch. Store there `st.aimBlend = {dx, dy, t0, T}` with (dx, dy) = oldAim − newAim, and in driveStep use
   `tp = newAim + (dx, dy) · w(t)`, w = 1 − smoothstep((t − t0)/T) (re-evaluate newAim each frame as today; only the
   offset decays). No blend (T = 0) for `evade`, for any switch while `active()` (evasion record), on reframe/rebase
   (VEH.reframeWindow), when the old path's aim point is not finite, or when |offset| < 0.3 m.
2. Blend time by available time: `T = clamp(VEH.BLEND_SHARE · ttc0 − VEH.BLEND_RESERVE, 0, VEH.BLEND_MAX)` with
   BLEND_SHARE 0.35, BLEND_RESERVE 0.4 s, BLEND_MAX 1.5 s; ttc0 nil (no target) → BLEND_MAX for `line_other`,
   0.8 s for `lane_entry` / `pass_out` / `pass_back`. So 4.6 s to the meeting → ~1.2 s blend; < 1.15 s → no blend.
3. Safety: the blend ends at once (w = 0) when a new switch happens (a new blend replaces it, offset measured from the
   currently blended aim point, not the raw old one), when an evasion starts, when the car's predicted body gap to the
   meeting car falls below the meet need (use the existing meet/guard signals: if `st.vehBrake` brakes hard or
   `st.narrowStop` is set, end the blend), or when the mode leaves "drive".
4. Log: add `blend_t` (T) to the `maneuver` row (MAN.trackOpen's row) so the next game logs show the effect.
Do not touch the line choice (`VEH.fullLineGate`, `laneEntry` timing) or the pass planner.

## Tests
Lua: a new block in tests/lua/test_vown_lane.lua (or a small new test file added to tests/lua/run_tests.lua):
lane_entry with ttc0 4.6 s → blend T ≈ 1.21 s and the aim offset halves around T/2; ttc0 1.0 → no blend; evade → no
blend; a second switch mid-blend starts from the blended point (no jump); lat_peak in an existing lane-entry scenario
(if the harness reports lateral acceleration) does not exceed the old value. Existing tests must stay green; if one
asserts the old immediate aim, update it and list it in the report with the reason.
Verify: `tools/run_lua_tests.sh -j 6 test_vown test_vown_lane test_vown_pass test_vown_evade test_maneuver`
(own alarm; never bare luajit).

## Rules
vown.lua is near the Lua 5.1 200-locals limit per function scope: new state/functions on VEH / st. English
code/comments, no AI attribution, do not touch HANDOFF.md/PROGRESS.md/README.md, no version bump, no commits (sandbox).
~40 commands max; if clearly more, stop and report what is left. Report: changed files, tests, doubts.
