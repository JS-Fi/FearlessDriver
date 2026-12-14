# q156n: no stop in the oncoming lane when the way out ahead is the earlier one

Read first: <repo>/docs/briefs/q156_none_guard_diag.md (cases 1-3, root cause) and the
"Package 2 result" + "Codex review" sections of <repo>/docs/briefs/q164d_brief.md
(what is already on main: VEH.passGapNow `onc` flag, VEH.passAheadFits with PASS_AHEAD_MARGIN_T = 0).

## State on main (7752e6db)
VEH.passStep's choice "none" branch (mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua ~17360-17420):
way "guard" for an oncoming car becomes "a" only when VEH.passAheadFits says the rear clears the last passed car
(+ passGap) and merges (PASS_GAPNOW_MERGE_T) before the meeting ttc. When it does not fit, the guard brakes at
stopA out in the oncoming lane. With the own car alongside the lead (backTrack why "alongside") or just behind it at
a big speed surplus (why "brake", aNeed > stopA), that braking needs ~4-5 s to fall behind the lead (diag: relative
position 11.8 t - 2.5 t^2), so the car ends standing / crawling in the oncoming lane (cases 2 and 3 of the diag:
lock b at 1.8-7.5 m/s with the oncoming car 0.15-0.6 s away). The way ahead would have left the lane seconds earlier.

## Senior decision (the rule)
When neither way is left and the guard would brake for an ONCOMING car, take the way out of the oncoming lane that
ends EARLIER: on ahead (rear passGap past the last passed car's nose at the speed surplus, then the merge) or back
(braking at stopCap until the own front is minGap behind the lead's rear, then the merge). The guard's stop out there is
a head-on; leaving the lane sooner is never worse. Not for other causes (a crossing car, case 1: not fixable here).
F3 of the diag (stricter bold sight) is NOT wanted (customer: bold).

## Package (this agent, Sonnet): scenes -> baseline -> fix -> verify
Setup (never touch the main checkout):
```
cd <repo>
git worktree add -B q156n <scratch>/wt156n 7752e6db
cd <scratch>/wt156n
```
1. Scenes (tests/lua/test_vown_pass.lua, next to the q164d "G1b s802 92" test ~line 5217; reuse its setup helpers and
   the style of "0.4.8 G1b" ~4180). Own car out past the divider in a committed pass, ~30 m/s, lead in the own lane
   ~18 m/s, an oncoming car that appears (respawned / first seen) after the pass start:
   A (diag case 3, "alongside"): own front ~2 m past the lead's rear, oncoming ttc ~2.9 s.
   B (diag case 2, "brake"): own front ~2-3 m behind the lead's rear (inside minGap: backTrack refuses "brake"),
     oncoming ttc ~2.3 s.
   C (control: back is the earlier way): own ~0.5-1 m/s faster than the lead and its front ~1 m past the lead's rear
     (forward would take far longer than falling back), oncoming ttc ~3 s -> the car must still fall back (no "a").
   Assert for A and B: the car never stands or crawls in the oncoming lane: min speed while |lateral offset from the
   own lane centre| > half a lane >= 0.7 * vL; the own body is back in its lane (|lat| < 0.5 m from the lane centre)
   before the bumper gap to the oncoming car reaches 0; no contact. For C: no `none` way "a" log for that car, and no
   contact. Log the passLog "lock"/"none" lines per scene with io.write like the G1b test does.
2. Baseline: run the new scenes on the unchanged worktree first and record pass/fail + the failing values. If A and B
   already pass on main (q164d covered it), STOP after step 1: commit the scenes only (`test: q156n ...`) and report.
3. Fix (only if A or B fails): in vown.lua
   - refactor VEH.passAheadFits into VEH.passAheadT(plan, pr, v, d, style) returning tAhead (nil when it does not
     apply: gap front car, no passed car, v - vP <= 0.5) and keep VEH.passAheadFits as `tAhead + MARGIN <= ttc`;
   - add VEH.passBackT(plan, pr, v, d, style, a): the time until the own front is minGap behind the rear of the
     passed lead (the car backTrack uses: plan.id via VEH.passCar; its constant speed) braking at a (stopCap()),
     solving p(t) = p0 + (v - vL) t - a t^2 / 2 <= -minGap (own speed never below 0: past t = v / a the own car
     stands), + PASS_GAPNOW_MERGE_T; nil when no lead;
   - in the none branch: `way == "guard"` and the car `wid` oncoming and (passAheadFits OR (tA and tB and tA <= tB))
     -> way "a". Comment `(q156n)` with the diag's cases. Keep both functions as VEH.* (vown.lua is at the 200 local /
     60 upvalue limit).
   - Check that the passGapNow `onc` rear-only return then takes the car back once past the lead (scene A/B must end
     in the lane). If the car goes on but never returns, find why and fix minimally (report it).
   Unit asserts next to the existing passAheadFits ones (grep test_vown_pass.lua and test_vown*.lua for passAheadFits):
   passBackT alongside / behind / standing, and the earlier-way choice.
4. Verify (no new failures): test_vown_pass, test_vown_overtake (if present), test_pass, test_guard, test_follow_pump,
   test_vown_cross, test_vown_parked, test_vown_meet10 (if present), test_vown_integration.
   Run: `TMPDIR=<scratch>/q156n_tmp tools/run_lua_tests.sh -t 3000 -j 4 <modules>`
   (read tools/run_lua_tests.sh for LUA_TEST_ONLY filtering of single scenes). Do NOT run the full suite.
5. Commit on q156n: `fix: q156n leave the oncoming lane by the earlier way when neither way is left` (+ the scenes,
   files staged by name, English, imperative, no AI attribution). Report the sha.

## Rules
- Lua: helpers as VEH.* / M.*; st.rhd == true is LEFT-hand traffic; lateral is right-positive; code/comments English.
- Do not touch version numbers, CHANGELOG, README, HANDOFF.md, PROGRESS.md, sync scripts, docs/briefs.
- No push, no merge into main, no history rewrite, do not remove worktrees. Do not loosen existing assertions.
- Every direct luajit run under `perl -e 'alarm shift; exec @ARGV' 200 luajit ...`. Never `pkill -f`. At the end
  `ps aux | grep [l]uajit` and stop only your own leftovers by PID. Pipe test output through tail/grep.

## Definition of Done
Scenes A, B, C in test_vown_pass; baseline recorded; if the fix was needed: A, B, C pass with it, the verify modules
have no new failures vs the baseline on the same worktree; committed on q156n.
Report: baseline table (scene | main | fixed | key values: min speed in the oncoming lane, gap to the oncoming car at
the lane entry, contact), root cause confirmation (3-5 lines), the diff summary, per-module pass/fail counts, sha.

## Context limit
Sized for ~50-60 tool calls. If the context guard warns, finish the step and return a VIESTIKAPULA: done, exact next
step, changed files, test state, open questions.

## Result (2026-12-14, merged 359396d8, full suite 2925/0)
Round 1 (6c034288): earlier exit (tA <= tB) fixed A (alongside, ttc 2.6: main stood 4.1 s, contact) and B (2.4 m
behind, ttc 2.4: main stood 3.8 s, contact) but was worse than main in an edge window (s0 25, ~35 m/s, ttc 1.8-2.0:
x 0.30 vs main 1.50 at the meeting; main's braking delays the meeting). Round 2 (88ce5b5c): VEH.passSlackFits = fits,
or slack ttc - tA >= tMB - tBrake (VEH.passMeetBrakeT; the guard's exit = the earlier of on-ahead-while-braking and the
way back, the latter only with >= 0.7 vL left). A, B pass, C (control) and the edge scene equal main, parked :576
unchanged (guard). Codex: P2 ttc of another oncoming car mixed with trW's speed -> VEH.oncMeeting (the guard car's own
meeting, passBackMeeting refactored onto it); P3 scenes now require the observed meeting (88e948e6). Not fixed: P2 a
side-road joiner taking the return slot (same class as q164d's P2), P3 scene C does not exercise the 0.7 vL rule.
Open (q156o): back-earlier case (B with s0 11/14, ttc 2.3-3.0): lock b comes ~1.8 s after the none lock but the lateral
return never starts; the car stands at x -2.4 and is hit (main the same).
