# q164d: land the comfort gate fix (H held gate + A2 nil ramp) without regressions

Read first, in full: <repo>/docs/briefs/q164c_brief.md (sections "Round 1 result",
"Round 2 result and decision", "q164d") and <repo>/docs/briefs/q164_comfort_cycle_diag.md.
q164's B piece (VEH.runHold latch) is already on main (q164c). The remaining pieces of commit 843539f1 are:
- H: guard.lua M.comfortOn / COMFORT_HOLD_DV / COMFORT_HOLD_K + the `held` argument of M.comfort, and vown.lua
  VEH.comfortHeld(id) passed to both GD.comfort calls in VEH.leadStep.
- A2: vown.lua VEH.comfortFilter `elseif cv == nil and id ~= nil ...` nil ramp.
- tests/lua/test_follow_pump.lua (q164's own test).

## Package 1 (this agent): setup + item 1 + status of all scenes
Setup (never touch the main checkout):
```
cd <repo>
git worktree add -B q164d <scratch>/wt164d 26362dc9
cd <scratch>/wt164d
git cherry-pick -n 843539f1   # conflicts: keep main's newer code; the B latch in VEH.runHold already exists, keep ONE copy
```
Check the result has exactly H + A2 + test_follow_pump.lua over main (`git diff --cached --stat`, read the diff).

Item 1 (H at standstill, the cross scenes): with H, test_vown_cross "a crossing car stops in the way" (and "at 24 fps")
fail: comfortV stays 1.15-1.4 m/s at standstill behind the stopped crossing car, so VEH.waitStep never raises
TRAFFIC_WAIT. Find exactly how waitStep reads comfortV/comfortF (search vown.lua for waitStep and comfortV) and fix
minimally so that H does not keep a small positive target at or near standstill: e.g. the held gate (comfortOn's
`vL + COMFORT_K (gap - g) < v + COMFORT_HOLD_DV` branch) must not apply when the own speed is near zero, or the held
target is capped to 0 when vL is ~0 and the gap is at/below g*. Pick the smallest change that keeps the q164 intent
(no pedal pumping in test_follow_pump.lua) and explain why in a `(q164d)` comment. Do not change waitStep's own thresholds
unless the comfort side cannot be fixed.

Then run these scenes (the 10 that failed with H+A2 in round 1) and report pass/fail per scene with the failing
assertion line and value:
- test_vown_cross: "a crossing car stops in the way", same "at 24 fps"
- test_vown_parked: "cars parked on both sides ... no room", "a blind bend (a wall on its inside)",
  "the same crest, an oncoming car seen on the way"
- test_vown_pass: "AGE: a later lead's first probe", "0.4.8 G1b"
- test_vown_traffic: "a car stopped in our lane 150 m ahead at 30 m/s" (+ its 24 fps / 68 fps variants, search stoppedCar)
- test_follow_pump (must pass)
Run per module: `TMPDIR=<scratch>/tmp tools/run_lua_tests.sh -t 3000 -j 2 test_vown_cross` (LUA_TEST_ONLY="part|part"
filters by test name if the runner supports it; read tools/run_lua_tests.sh). Do NOT run the full suite in this package.

Commit on q164d when item 1 is in: `fix: q164d ...` (files staged by name, English, imperative, no AI attribution).
Even if other scenes still fail (expected: G1b, blind bend, L scenes, crest, AGE), commit with a WIP-free message like
`fix: q164d re-apply the held comfort gate and nil ramp; no held target at standstill` — the branch is not merged yet.

## Rules
- Lua: vown.lua is at the 200 local / 60 upvalue limit; helpers as VEH.* / M.*. st.rhd == true is LEFT-hand traffic.
  Lateral is right-positive. Code and comments in English.
- Do not touch version numbers, CHANGELOG, README, HANDOFF.md, PROGRESS.md, sync scripts, docs/briefs.
- No push, no merge into main, no history rewrite, do not remove worktrees. Do not loosen test assertions.
- Tests only via tools/run_lua_tests.sh with TMPDIR inside your scratch dir (<scratch>/q164d_tmp).
  Every direct luajit run (single-scene debugging, e.g. scratchpad one.lua pattern from q164c) under
  `perl -e 'alarm shift; exec @ARGV' 200 luajit ...`. Never `pkill -f`. At the end `ps aux | grep [l]uajit` and stop only
  your own leftovers by PID. Pipe output through tail/grep; do not dump whole logs.

## Definition of Done (package 1)
- Branch q164d = main 26362dc9 + H + A2 + test_follow_pump.lua + item 1 fix, committed; sha reported.
- test_follow_pump passes; both cross scenes pass.
- Report: item 1 root cause (3-5 lines) and fix, then a table scene | pass/fail | failing assertion + value.

## Context limit
Sized for ~50 tool calls. If the context guard warns, finish the step and return a VIESTIKAPULA: done, exact next step,
changed files, test state, open questions.

## Package 1 result (2026-12-14)
Branch q164d aab6d705 (worktree scratchpad wt164d): H + A2 + test_follow_pump + `M.COMFORT_HOLD_V = 1` (held gate only
while v >= 1 m/s). follow_pump and cross 60/24/68 fps pass; traffic stoppedCar 24 fps now passes. Still failing:
parked "no room" (:244), parked blind bend (:340 "no pass started" got 1), parked crest (:398 contact 772 t 18.67),
pass AGE (:878 rebuild refusal 602 age 0.72), pass G1b (:4232 "92: no contact" 901 t 16.92), traffic stoppedCar 60/68 (:147).

## Package 2 (agent A, worktree wt164d, branch q164d): item 2, G1b (SAFETY)
test_vown_pass "0.4.8 G1b" variant s802=92: with H/A2 the own car ends in none/stop standing in the oncoming lane
(x about -1.0) and the oncoming car 901 hits it at t 16.92. Find the first divergence vs main 26362dc9 (run the same
scene on a plain main archive copy for the baseline): which pass/evade state commits the car into the oncoming lane, why
it stops there instead of completing or returning to its lane, and which rule should have prevented it (pass abort/return
rules, guard "none"/stop handling, the oncoming check). Fix the planner/guard rule minimally so that the car never comes
to a stop in the oncoming lane while an oncoming car approaches when a return to its own lane or a completion is
possible; comment `(q164d)`. A fix that only makes the car faster/slower so the scene happens to pass is NOT acceptable:
the rule must be right. Add a focused regression assertion if the existing scene does not already pin it. Keep all other
assertions. Verify: test_vown_pass, test_vown_overtake (if it exists), test_guard, test_follow_pump, test_vown_cross pass
or fail exactly as in the Package 1 table (no new failures). Commit `fix: q164d ...`. Report: root cause 3-6 lines, fix,
per-module pass/fail counts, sha. If no correct rule fix is found within ~50 calls, stop and report the diagnosis.

## Package 3 (agent B, read-only diagnosis, own worktree): item 3, blind bend
`git worktree add -B q164d-bend <scratch>/wt164e aab6d705` (debug prints allowed
there, no commits needed). test_vown_parked "a blind bend (a wall on its inside)": with H/A2 a left pass over the
oncoming lane is committed by the bold sight rule at 12 m/s, d=58 m, then rejected "sight" 1.5 s later. Answer:
1. Exact sequence (t, v, state, pass phase, lateral x, oncoming lane occupancy, sight distance vs needed) from the commit
   to the abort and the return; did the car ever enter the oncoming lane beyond what the abort rules allow, and was the
   return clean (no contact, no stop in the oncoming lane)?
2. Why the bold sight rule accepted it at 12 m/s and why the same rule rejects it 1.5 s later (which input changed:
   speed, the sight distance measurement around the wall, the needed distance). Is the commit-time judgement
   inconsistent with the later one (a bug), or is it the expected bold attempt + legal abort?
3. Recommend: (a) fix the rule (which line, what change) or (b) the scene's "no pass started" premise is too strict for
   the bold rule and should assert a clean abort instead. Do not change files outside the worktree; report only.

## Package 3 result (2026-12-14): blind bend = rule bug (a)
VEH.waitedSight (vown.lua ~12816, q125 B) tests `sight >= SIGHT_SHARE (0.35) * needSp` at commit and in reserveStep's
re-check; on a wall bend both sight and needSp shrink ~1:1 with the approach, so the share decays (0.407 at commit,
0.345 1.5 s later) and the pass is always aborted (clean: car never crossed the divider, no stop, but 12 -> 16.3 m/s then
9 m/s^2 braking). Main never commits only because its 4 s sightWait timer expires later (share 0.304 by then).
Fix (senior accepted): require the share at the divider crossing: `sight - dv >= 0.35 (needSp - dv)`, i.e.
`sight >= SIGHT_SHARE * needSp + (1 - SIGHT_SHARE) * max(dv, 0)` with `hm, dv = VEH.RS.boldNeed(iv, ego, prof, style,
{stopA = stopCap()})` moved above the test. Tried in wt164e: blind bend no pass started (:340 passes), crest no-traffic
still passes. New failure exposed: blind bend :351 "TRAFFIC_WAIT > 20 s" got 6.2 s: with H/A2 the car creeps at
0.5-2.5 m/s behind the parked car and TRAFFIC_WAIT is not raised (main waits 24.4 s): item 1 family (COMFORT_HOLD_V 1
only covers v < 1).

## Package 4 (after package 2, worktree wt164d): bend fix + creep wait
1. Apply the package 3 waitedSight change with a `(q164d)` comment.
2. Blind bend :351: find why the car creeps at 0.5-2.5 m/s behind a standing lead with H/A2 instead of standing
   (held gate between 1 and 2.5 m/s? A2 nil ramp climbing from a small target? the comfort target vs the stop profile),
   and fix on the comfort side so a standing lead gives a standing car (TRAFFIC_WAIT as on main), keeping follow_pump.
3. Verify: test_vown_parked, test_vown_cross, test_follow_pump, test_guard, test_vown_pass; no new failures vs the
   Package 1 table + package 2 result. Commit `fix: q164d ...`.

## Package 2 result (2026-12-14): G1b fixed, a160fadd
Root cause: later pass start (H/A2) -> 901 refuses way on (a), way back (b) "alongside", gap return "behind" -> none ->
noneWay "guard" brakes 41 -> 26 m/s in the oncoming lane; past 802 passGapNow returned "clear" (no queue car ahead) and
nothing took the car back -> stopped in the oncoming lane, hit by 901. Fix (vown.lua): (1) passGapNow(T) `onc` flag: past
every passed car, with an oncoming car refusing (a), the return is judged on the rear alone; (2) VEH.passAheadFits +
PASS_AHEAD_MARGIN_T = 0 (physical bound, senior accepted: bold, and the alternative was stopping in the oncoming lane):
noneWay "guard" for an oncoming car becomes "a" while the rear clears the last passed car + passGap + 1.3 s merge before
ttc. Test added in test_vown_pass. 11 pass modules: 411/1 (AGE :878 only, as before).

## Package 4 result (2026-12-14): 0e05ce7c
waitedSight crossing-share rule in; COMFORT_HOLD_V 1 -> 3 m/s (creep under the held gate let the stuck back-off clock run
out; 1.5/2 still fail, 3 is the smallest that works). Blind bend :340/:351 pass. Remaining: parked :244 "no room",
parked :398 crest contact 772 t 18.67, pass :878 AGE, traffic :147 stoppedCar 60/68 fps.

## Scene rule for packages 5-6 (senior, from q164c rule b)
The code is now judged right; a remaining failure is a scene whose premise the smoother braking changed. Change the
SCENE minimally so its intent holds again, never the assertion (no loosened numbers, no removed checks). Every change
gets a `(q164d)` comment saying why. If a scene cannot keep its intent without a code change, or the new behaviour is
unsafe (contact through a real error, a pass over an unseen/occupied lane, a stop in the oncoming lane), STOP and report
it instead of editing the scene.

## Package 5 (agent C, worktree wt164d, branch q164d): parked + pass
1. parked crest + oncoming (:398, contact with 772 by ~4 cm at t 18.67; main clears by ~1 cm): first confirm it is the
   T case (same lines, a few cm, timing-shifted meeting) and not a pass decision that should have been refused. If T,
   give the oncoming car 772 a realistic lane offset (e.g. its lane centre, or a few dm toward its own edge) so a sane
   gap exists in both main and q164d. Report main's and q164d's minimum clearance after the change.
2. parked "cars parked on both sides ... no room" (:244): level 0 legally passes now (q164c round 2: L). Re-block the
   road with a real obstruction so level 0 cannot pass, keeping the scene's intent (no room -> the car parks / ends as
   the assertion wants). Report which line was refused and why after the change.
3. pass AGE (:878, one extra rebuild refusal for 602 at age 0.72): find whether the extra refusal is the intended
   behaviour of the age rule at the shifted timing (T) or a real age-rule miss; if T, adjust the scene's timing input
   (e.g. spawn distance/speed of 602) so the probe happens at the age the test is about.
Verify: test_vown_parked, test_vown_pass, test_follow_pump, test_vown_cross 0 failures. Commit `test: q164d ...`.

## Package 6 (agent D, own worktree wt164f from q164d 0e05ce7c, branch q164d-traffic): traffic stoppedCar 60/68 fps
`git worktree add -B q164d-traffic <scratch>/wt164f 0e05ce7c`.
test_vown_traffic stoppedCar (:147 "never parked behind the car") at 60 and 68 fps (24 fps passes): level 0 legally evades
on the right shoulder (q164c round 1: edge margin +0.09 m). Round 1 found that shifting cars/road width alone either
still evades or also blocks level 3 (ditch E 5.8-5.95: level-3 line from standstill failed edge 7.41 vs 6.94). Find a
re-block that level 0 refuses but the level-3 shoulder pass (crawl over <= 0.5 m) still takes, e.g. a low obstruction or
a narrower shoulder section only where the level-0 line needs it. Keep all assertions, all three fps variants green.
Verify test_vown_traffic 0 failures. Commit `test: q164d ...` on q164d-traffic (the senior cherry-picks it).

## Package 5-6 results (2026-12-14)
883db39b (parked crest: 772 offset 1.75 lane centre, clearance 1.85 m main and q164d; no room: walls beyond |x| 3.7 at
y 120-280 + maxS 45 -> 50, waited 32.8 s; AGE: 602 at 14 m/s). 5ecbb22a (cherry-pick of 2b895937): stoppedCar 60/68/24 fps
start 85 m behind the stopped car (window 80-90 m: fragile, re-block by geometry impossible because the level-3 standstill
line needs more shoulder than level 0's). Both pass on main too.

## Codex review (2026-12-14) and package 7
Accepted: P1 vown ~17362/17315: passAheadFits turns noneWay "guard" into "a" by `wid`, but the early return's `onc` flag
comes from `carA` (validate's), which is nil when the drive profile ends before the planned return: brake released, no
early return, car stays in the oncoming lane. P3 test_follow_pump.lua:39: the final assertion reuses the 22 m/s gap
(2.6 g*) at 40 m/s, where plain 2 g* already covers it: the held gate's speed branch is not tested.
Not fixed (theoretical / conservative side, hobby stance): P2 side-road joiner alongside at the return, P2 passed car
accelerating during passAheadFits (next step re-checks), P3 dv to the rear axle (1.4 m extra sight), P3 crest scene margin.
Package 7 (agent, wt164d): (1) the onc flag for passGapNow true also when noneWay's car `wid` is oncoming (whatever made
the brake release must also open the rear-only return); add a unit assertion for carA nil + wid oncoming. (2) follow_pump:
make the final assertion test the held gate's speed branch (gap between 2 g* and 2.5 g* computed at the asserted speed, or
a gap beyond 2.5 g* where only the `target < v + COMFORT_HOLD_DV` branch keeps it on); confirm it fails with the branch
removed and passes with it. Verify test_vown_pass, test_follow_pump, test_guard. Commit `fix: q164d ...`.
