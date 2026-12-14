# q165c: pass_out steering step at low speed (senior plan, 2026-12-14)
Background: docs/briefs/q165_lane_change_diag.md, case "132.5-138.5 pass_out at 11.6 m/s" (0.4.36 log): pass decided
9 m behind a 14 m/s car; steering +0.057 -> -0.391 in ONE 0.12 s frame (lat_err 0 -> 0.66 m, aim_jump 2.5 m), yaw +0.46,
ay +7.3 m/s^2. The plan itself needed 0.04 m/s^2: the step is the tracker (pursuit to the jumped aim + trackCorrection on
the 0.66 m offset), not the geometry. Since then q165 (A) gives pass_out the curvature cap (VEH.jumpCheck ~vown.lua:7840,
kCmd clamped to lat/v^2 in driveStep ~4662) and q165b (C) added a kCmd jerk limit, but deliberately NOT for pass_out /
pass_back / why=lead (comment ~7845: limiting the whole kCmd lagged the return, raised its lateral peak in test_vown_pass
Q51C at 60/68 fps, and cost tight passes their margin: X-C1 at J 15-25, M4 at 12).
Senior hypothesis to test: limit only the trackCorrection term's per-frame change (control.lua:121, added at vown.lua:4659),
not the pursuit term, so the move out is not delayed but the lat_err step no longer kicks the wheel.

Base: main 636e653f. Worktree:
`git worktree add -B q165c <scratch>/wt165c 636e653f`
Tests ONLY via `tools/run_lua_tests.sh` (own TMPDIR, `-t 3000 -j 4`, module names as args); never a bare luajit, never
`pkill -f`. vown.lua is at the Lua 200-local / 60-upvalue limit: new helpers on VEH.*, constants as VEH.* fields. Code,
comments, commits in English; mark new code `(q165c)`. Stage files by name. No AI attribution. Do NOT touch the GE side,
versions, CHANGELOG, README, HANDOFF, PROGRESS.

## Step 1: measure (root cause on today's code)
Build a sim scenario like the 132.5 case with the existing pass sims (tests/lua/test_vown_pass.lua gapPlatoon / sim.lua):
own car ~11.6 m/s, lead ~14 m/s about 9 m ahead (bumper gap), clear oncoming lane, pass starts. Record per frame over the
first ~1.5 s of pass_out: pursuit kCmd, trackCorrection term, final kCmd, steering, ay, whether st.aimBlend (cap) is on.
Report: the largest one-frame steering change and its split (pursuit vs track), peak |ay|, peak jerk (d ay/dt).
Decision rule:
 - If the track term's one-frame change is < 25 % of the largest kCmd step AND peak |ay| <= 4 m/s^2: no code change; keep the
   scenario as a regression test asserting today's bounds (peak |ay| <= 4.5, largest one-frame |d steer| <= 0.15) and report.
 - Otherwise Step 2.

## Step 2: minimal fix
In driveStep: compute the track term separately, and while a curvature-limit blend is active for kind pass_out or pass_back
(st.aimBlend.curvatureLimit), limit its change per frame to VEH.TRACK_JERK * dt / v^2 against the previous frame's track term
(store st.trackPrev every frame like st.kCmdPrev; reset where st.kCmdPrev is reset). VEH.TRACK_JERK start 6 m/s^3 *
laneShare (level scaled, like LANE_ENTRY_JERK). Pursuit and the cap are unchanged; evade/guard/urgent untouched. If the step is
mostly pursuit (aim jump), say so and STOP after Step 1's report with the numbers (do not limit pursuit: that is what broke
q165b's pass tests).
Tests (test_vown_lane.lua or test_vown_pass.lua): the 132.5-like scenario: largest one-frame |d steer| <= 0.15 and peak |ay|
<= 4.5 m/s^2, and the pass still completes no later than today (+0.2 s); outside a pass blend the track term is unchanged.

## Verify
`tools/run_lua_tests.sh -t 3000 -j 4 test_vown_lane test_vown_linejump test_vown_pass test_vown_pass_near test_vown_traffic
 test_vown_cross test_follow_pump test_guard test_level` -> 0 failures (on a failure, run the same module on base 636e653f and
report whether it is pre-existing). Commit on q165c: `fix: q165c limit the tracking correction's step when a pass moves out`
(or `test: q165c pin the pass_out steering step` if no code change).

## Report (<= 25 lines)
Step 1 numbers (today), decision, the change (file:line), tests added, verify command + pass/fail counts, Q51C/X-C1/M4
printed values before vs after, anything surprising. ~50 tool calls; at the context watchdog's soft limit return a
VIESTIKAPULA (done, exact next step, files changed, test state, open questions). Finally check `ps` for leftover luajit
processes of yours.

## Result (2026-12-14): PARKED (senior), branch q165c 21b71a54 (wip, not merged)
Step 1: the step is the pursuit term (aim jump 1.5-2.9 m); the track term is 0-13 % of it, so a track-only limit is moot.
Root cause found: a pass_out is committed through the evader (evader.lua:1487 sets ev.rec before ctx.commit), so
VEH.aimBlendBlocked() is true and q165's pass_out curvature cap never forms (dead code for pass_out). Sim (11.6 m/s, close
lead 8-10 m/s): peak |ay| 5.9-8.2 m/s^2, jerk 22-47 m/s^3.
Tried: exempt the pass's own evader record (VEH.passOwnRec) -> cap forms, probe peak |ay| 2.71, pass done +0.1-0.8 s.
But test_vown_pass 3 regressions (blind-bend pass, S shoulder queue pass edge -0.84, q156n B contact): need cap >= 6 m/s^2,
which no longer lowers ay. A calm gate (no shoulder/standing/lastResort, no oncoming or meeting ttc >= 8 s) does not
separate them: their sight is blocked, the oncoming car appears after the start. Possible next: gate by the pass's sight
(passPend.by / sight_by bold or blocked) or lead speed; risk of overfitting, so parked for customer drive data.
