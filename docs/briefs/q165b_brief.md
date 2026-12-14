# q165b: lane-change leftovers C, D, E, F (senior plan, 2026-12-14)
Background: docs/briefs/q165_lane_change_diag.md (Fix proposal A-F). q165 (ef83b637) landed A + B: every non-urgent lane
change gets the curvature-limit aim blend (VEH.laneLimitOk, VEH.jumpCheck ~vown.lua:7790-7805) with a level-scaled
lateral acceleration `st.aimBlend.lat` = VEH.LANE_ENTRY_LAT (2.45) * level laneShare; driveStep clamps kCmd to
lat / v^2 (vown.lua ~4659). The customer still sees "lane changes are sometimes quite sharp" (0.4.36 drive) and wants
everything to scale to lower levels too. Keep urgent moves (evade, guard, close oncoming, pass_back blocked) quick.

Base: main 96d338bc. Tests ONLY via `tools/run_lua_tests.sh` (own TMPDIR, `-t 3000 -j 4`, module names as args); never a
bare luajit, never `pkill -f`. vown.lua is at the Lua 200-local / 60-upvalue limit: put new helpers on VEH.* and constants
as VEH.* fields. Code, comments and commits in English; comments mark new code `(q165b)`. Stage files by name. No AI
attribution. Do NOT touch pbxproj/Info.plist (none here), the GE side, versions, CHANGELOG, README or HANDOFF.

## Package 1 (agent P1, branch q165b-vown): C jerk limit + E lane->full debounce + F test
Worktree: `git worktree add -B q165b-vown <scratch>/wt165v 96d338bc`

C. Steering slew (lateral jerk) limit inside the curvature-limit blend. Diagnosis: pass_out at 11.6 m/s stepped steering
   +0.06 -> -0.39 in one 0.12 s frame (tracking-error step + 2.5 m aim jump); ay rang -10 -> +6 in 0.7 s (jerk ~50 m/s^3).
   In driveStep, where `st.aimBlend.curvatureLimit` clamps kCmd: also limit the change of kCmd per frame to
   J * dt / v^2 against the previous frame's kCmd (store it every frame, e.g. `st.kCmdPrev`, also outside blends, so the
   FIRST blended frame is limited relative to what the car was doing). J = VEH.LANE_ENTRY_JERK * laneShare, with
   VEH.LANE_ENTRY_JERK = 6 m/s^3 at level 100 (store the scaled value in the blend table next to `lat`, e.g. `jerk`).
   Only while a curvature-limit blend is active; guard v > 1 m/s and finite dt; nothing changes outside blends (evade,
   guard, urgent moves unchanged). Reset kCmdPrev where the drive (re)starts so a stale value never limits a new run.
E. Debounce the lane -> full flip (519.5 case: line lane (sight_gate) -> full ("clear") 0.6 s later -> lane (oncoming)
   1.1 s later: three lateral steps in 1.7 s). In VEH.laneStep (~vown.lua:8668-8706), after the final `mode` is known:
   when the current st.laneMode is "lane", the new mode is "full", and the lane mode began less than
   VEH.LANE_FULL_HOLD = 3 s ago, keep "lane" (record the time the mode became "lane", e.g. `st.laneModeT`). Never hold
   when soloTurn forced "full" (a sharp turn needs it), while evading (rec), or when a pass is active or being started
   (check how st.pass / pass_out builds its line: the debounce must not delay or block a pass start or a pass_out
   move; if it would, exempt it explicitly). full -> lane (safety) is never delayed. Log nothing new unless trivial.
F. Stopped lead far ahead (657.3: stopped car at 205 m, 45 m/s, entry while braking hard): confirm with a unit
   assertion that VEH.laneLimitOk("lane_entry", "stopped", ttc0 ~4.5, ...) gives the blend, i.e. A already covers it.
   No new braking logic.
Tests (add to tests/lua/test_vown_lane.lua or the module that already tests the q165 blend):
 - C: in a blend, a kCmd step request (e.g. 0 -> 0.02 1/m at 12 m/s) moves at most J*dt/v^2 per frame and reaches the
   target over frames; outside a blend the same step is immediate; first blended frame limited vs kCmdPrev; level 30 vs
   150 jerk scales with laneShare.
 - E: lane entered at t, full requested at t+0.6 -> stays lane; at t+3.1 -> full; soloTurn full at t+0.6 -> full;
   full -> lane immediate.
 - F: the stopped-entry assertion above.
Verify (this package): `tools/run_lua_tests.sh -t 3000 -j 4 test_vown_lane test_vown_linejump test_vown_pass
 test_vown_traffic test_vown_cross test_vown_parked test_follow_pump test_guard test_level` -> 0 failures (if one of these
 fails also on base 96d338bc, report it as pre-existing with the base result). Commit on q165b-vown:
 `fix: q165b limit lane-change steering jerk and hold a fresh lane line`.

## Package 2 (agent P2, branch q165b-line): D BOUND_SLOPE floor
Worktree: `git worktree add -B q165b-line <scratch>/wt165l 96d338bc`
File: mod/fearless_driver/lua/common/fearless/line.lua, applyEntry (~line 795-805) and laneSlope (~703).
Problem: laneSlope = max(cap, BOUND_SLOPE) with cap = min(1/6, sqrt(LANE_ALAT*h/(2 v^2))). Above ~20 m/s for h 2-3.5 m
the 1/15 floor beats the LANE_ALAT cap (h=2 at 45 m/s: cap 1/22.5) and the entry asks ~9 m/s^2 instead of 4.
Rule (senior decision; must NOT create new "late" entries = no new braking): let capNF = the cap without the floor.
 - need <= capNF (the deadline leaves room): slope = max(min(BOUND_SLOPE, capNF), need)   (gentler only when capNF < 1/15)
 - otherwise: exactly today's slope and today's e.late (computed against the floored laneSlope).
Keep M.laneSlope's public result unchanged (other code/tests may rely on it); add the unfloored cap as a local helper or
M.laneSlopeSoft. e.change (the q115 lane-change length) path is untouched.
Tests in tests/lua/test_line_lane.lua: (1) h=2, v=45, far deadline -> e.slope ~= sqrt(4*2/(2*45^2)) (< 1/15), not late,
 sLane farther than with 1/15; (2) h=2, v=45, deadline needing 1/16 (> capNF, < 1/15) -> slope and late exactly as before;
 (3) v=15 (capNF >= 1/15) -> unchanged.
Verify: `tools/run_lua_tests.sh -t 3000 -j 4 test_line test_line_lane test_line_track test_line_narrow test_line_room
 test_vown_lane test_vown_linejump test_vown_pass test_vown_traffic` -> 0 failures (pre-existing failures: report with the
 base result). Commit on q165b-line: `fix: q165b keep a fast lane entry within its lateral-acceleration cap`.

## Report (both packages, <= 25 lines)
Root cause in 2-4 lines, the change (file:line), tests added, verify command + pass/fail counts, anything left or any
behaviour that surprised you. ~50 tool calls; at the context watchdog's soft limit return a VIESTIKAPULA (done, exact
next step, files changed, build/test state, open questions). Finally check `ps` for leftover luajit processes of yours.

## Package 2 result (2026-12-14): D DROPPED (senior)
7cef9612 on q165b-line (not merged): the unfloored slope at speed made 5 sim regressions (test_vown_lane d2 meeting cap,
lateral shift CONTACT 674 t 14.12, delayed probe full stop, A log case lat 2.14; test_vown_pass q122 lift 3.9 m/s): all
fast (27-31 m/s) entries beside a meeting, because lanemode.lua:335 slack and vown.lua:2168/3528 budget the entry with the
floored 1/15 slide. A guard "only if it ends before meetS" did not help. Matching those budgets would mean earlier
slow-downs / more full mode (customer: no needless braking). The curvature/jerk limit of A + C bounds the car's real
lateral demand whatever the line geometry, so D is not worth it. Branch kept for reference.
