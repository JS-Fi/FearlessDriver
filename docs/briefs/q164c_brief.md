# q164c: land the q164 pedal-pumping fix without breaking the blocked-road scenes

## Goal
Commit cd0d88b8 (branch q164) fixes throttle/brake pumping behind a slow or standing lead (comfort gate hysteresis,
nil ramp, latched run; read <repo>/docs/briefs/q164_comfort_cycle_diag.md in full first).
It was left out of 0.4.37 because about five existing scenes fail with it. Make it land: q164 on top of main with the whole
Lua suite green.

## Setup (worktree, never touch the main checkout)
```
cd <repo>
git worktree add -B q164c <scratch>/wt164c 00ffa58b
cd <scratch>/wt164c
git cherry-pick cd0d88b8      # resolve conflicts if any, keep main's newer code
```
Work and commit only in that worktree, on branch q164c.

## What is known (q164b, 2026-12-13)
- Known failing scene: tests/lua/test_vown_traffic.lua "a car stopped in our lane 150 m ahead at 30 m/s" (stoppedCar:
  car 301 standing in our lane, car 309 standing beside it in the oncoming lane: the road is meant to be BLOCKED so the
  own car waits, TRAFFIC_WAIT, and only standstill escalation level 3 passes on the shoulder).
- With q164 the car brakes earlier and softer (t=2.2 s: v=18.6, 96 m from 301); the evade planner's first attempt
  (cons=1, n=2, off=4.175) is accepted and committed at t=2.9 s; leadStop then skips 301 (skip[301]="pass"), so the car
  evades both standing cars without waiting. Baseline rejects the same attempt (reason=speed), then "late", then "edge"
  (over by 0.06 m), so it never evades and waits as the scene expects.
- Each q164 piece alone (B latch, A2 nil ramp, held gate) tips the scene; COMFORT_HOLD_K 2.1/2.25 also fail.
- Other failing scenes: find them (step 1).

## Steps
1. Run the full suite on the cherry-pick in the background (see Tests) and list every failing test. Meanwhile debug the
   known scene: one test by name with a runner like
   `perl -e 'alarm shift; exec @ARGV' 200 luajit <scratch>/one.lua test_vown_traffic "150 m ahead"`
   (copy one.lua into your scratch; run it from the worktree root). Debug output via c.send("dbgq", ...), guard st.t with (st.t or 0).
2. Root cause: diff the inputs of the evade "speed" gate (and the "edge" check) at t~2.2-2.9 s between baseline and q164:
   st.prof, comfortV, profile speed at the squeeze, decide_v; vown.lua (search the evade call near the comfort/lead code),
   cons.validate (consistency checks), evader.lua planSolve/commitOrReplan. Answer: why does the same off=4.175 line pass
   the edge check with q164 but fail it (by 0.06 m) in baseline?
3. Decide with this rule (the senior's decision, do not change it):
   a) If an evade input is inconsistent or wrong (e.g. the gate reads a comfort/profile speed that is not the speed the
      car will have at the squeeze, or the edge margin depends on something it should not), fix that input minimally in
      code. The planner must judge the real line.
   b) If the planner is consistent and the line really fits by the normal (level 0) edge/shoulder rules, the evade is
      correct, bold driving (customer: bold passing, flat shoulder passes allowed). Then the scene's premise no longer
      blocks the road: change the scene minimally so the road is blocked again (e.g. the oncoming car 309 a little farther
      out, or a narrower road/shoulder), keeping its intent (trapped -> wait -> level 3 shoulder pass) and all its
      assertions. Add a comment `(q164c)` saying why. Do NOT loosen assertions.
   Same rule for every other failing scene. If a failing scene does not fit a) or b), stop and report it.
4. Keep q164's own test (tests/lua/test_follow_pump.lua) passing; do not weaken q164's fix.
5. Commit on q164c: `fix: q164c ...` (English, imperative, no AI attribution, files staged by name).

## Rules
- Lua: vown.lua is at the 200 local / 60 upvalue limit; helpers as VEH.* / M.*. In vown st.rhd == true is LEFT-hand traffic.
  Lateral is right-positive. Code and comments in English.
- Do not touch pbxproj/Info.plist (none here), sync scripts, version numbers, CHANGELOG, README, HANDOFF.md, PROGRESS.md.
- No push, no merge into main, no history rewrite, do not remove worktrees.

## Tests
- Only via tools/run_lua_tests.sh (never bare luajit for the suite). Use your own TMPDIR inside your scratch dir.
- Single modules: `TMPDIR=<scratch>/tmp tools/run_lua_tests.sh -t 3000 -j 2 test_vown_traffic`
- Full suite in the background (~15 min), on a clean copy:
  `mkdir -p <scratch>/full && git archive HEAD | tar -x -C <scratch>/full` (commit first, or add `git diff | (cd <scratch>/full && patch -p1)`),
  then `cd <scratch>/full && TMPDIR=<scratch>/tmp tools/run_lua_tests.sh -t 3000 -j 4 > <scratch>/full.log 2>&1`
- Every direct luajit run under `perl -e 'alarm shift; exec @ARGV' <s> luajit ...`. Never `pkill -f`. At the end check
  `ps aux | grep [l]uajit` and stop only your own leftovers by PID.
- Pipe test output through tail/grep for FAIL lines; do not dump whole logs.

## Definition of Done
- Branch q164c = main 00ffa58b + cd0d88b8 + your fix, committed.
- Full Lua suite on a clean copy of HEAD: 0 failures (main baseline is 2912/0); report the pass/fail count.
- Report: the root cause of step 2 in 3-6 lines, which rule (a/b) you applied per failing scene and why, the files changed,
  the commit sha.

## Context limit
Sized for ~60 tool calls. If the context guard warns, finish the step and return a VIESTIKAPULA: done, exact next step,
changed files, build/test state, open questions.

## Round 1 result (2026-12-14)
Worktree wt164c, branch q164c = main + cherry-pick 843539f1. Full suite 2905/10 (log scratchpad/full0.log).
stoppedCar scenes (traffic 150 m, 24 fps, 68 fps): the evade speed gate reads the real speed; with q164 the car is
slower at the decision (18.6 vs 21.2 m/s at 93-96 m), so a legal level-0 right-shoulder line (edge margin +0.09 m) passes.
Baseline only "waited" because the pumping kept it too fast until the margin shrank (-0.057 m at ~60 m). Neither rule a)
nor b) fixed it: shifting cars/road width still evades or blocks level 3 too (ditch E 5.8-5.95: level-3 line from
standstill fails edge 7.41 vs 6.94).

## Round 2: diagnose the other 7 failures (read-only, no fix)
For each of: test_vown_cross "a crossing car stops in the way" + "at 24 fps"; test_vown_parked "cars parked on both sides
... no room", "a blind bend (a wall on its inside)", "the same crest, an oncoming car seen on the way"; test_vown_pass
"AGE: a later lead's first probe" and "0.4.8 G1b":
1. Which assertion fails, with the value (from the test output).
2. What the car does differently with q164 (first divergence vs main in time: speed, lead/comfortV, evade/pass decision).
3. Which q164 piece is needed for the failure: disable each one alone (B: the `if r.freed then return false end` latch in
   VEH.runHold; A2: the `elseif cv == nil and id ~= nil ...` nil ramp in VEH.comfortFilter; held: VEH.comfortHeld returns
   nil) and rerun the scene. (Copy scratchpad/q164b_bis.sh pattern; restore the file after each.)
4. Classify: (S) SAFETY: the new behaviour passes/evades without a legal line, over an unseen or occupied oncoming lane,
   with contact, or through "no room"; (L) LEGAL: the planner's own rules accept the new line (bold, like stoppedCar);
   (T) TIMING-only: the assertion depends on a time/frame/event count that the smoother braking shifted.
Report a table: scene | failing assertion | divergence | pieces needed | class | evidence (1-2 lines).

## Round 2 result and decision (2026-12-14, senior)
Pieces: B (runHold latch) alone breaks nothing -> landed alone as q164c (branch q164c-b). H (held 2.5 g* gate) and A2
(nil ramp) each make the car slower at the planner's decisions, which opens speed-dependent gates earlier (squeeze speed,
bold sight, probe padding, waitStep atEnd). Results per scene:
- cross stop 60/24 fps (H): comfortV stays 1.15-1.4 m/s at standstill -> VEH.waitStep never raises TRAFFIC_WAIT. Bug in H.
- parked "no room", traffic stoppedCar x3 (H or A2): legal level-0 shoulder line accepted (L). Scene premise needs a real block.
- parked blind bend (H or A2): a left pass over the oncoming lane accepted by the bold sight rule at 12 m/s, d=58 m, then
  rejected "sight" 1.5 s later (L leaning S: commit-then-abort over an unseen lane).
- parked crest + oncoming (H or A2): contact by 4 cm (main clears by ~1 cm): T, scene too tight.
- pass AGE (A2): one extra rebuild refusal (T).
- pass G1b s802=92 (H or A2): the car stops in the oncoming lane (none/stop, x=-1.0) and the oncoming 901 hits it (S).

## q164d (next, own task): the comfort gate fix A without the regressions
1. H must not hold at/near standstill (comfortV nil or waitStep reads it as waiting): fixes cross.
2. G1b: why does none/stop stand in the oncoming lane instead of returning / clearing? Latent planner bug (S), fix it.
3. Blind bend: should the bold sight rule allow a commit that is aborted on sight 1.5 s later? Check it is a clean abort
   (no oncoming lane occupancy beyond the abort rules); fix if the commit itself is wrong.
4. L scenes (stoppedCar x3, parked no room): re-block the road with a real obstruction that level 0 cannot pass but the
   scene's intent still holds; crest: give the oncoming car a realistic lane offset or margin. AGE: count assertion vs T.
