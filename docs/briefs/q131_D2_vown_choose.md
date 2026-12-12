# q131 D2: the car drives an mfv 3 model's option choice (side, k)

**Goal:** when the encounter's arm model (champion or challenger, VEH.pmArm) has mfv 3, the car lets it choose among
the default and the open set's single moves whose hard checks hold, via VEH.PN.choose (passnet.lua M.choose, D1b).
mfv 1 / 2 arms, "draw", "rule" and data mode off with an mfv 1 / 2 file: exactly today's code (all existing tests pass
unchanged). Contract: docs/briefs/q131_model_phase1.md -> "Package D contracts" (D2 point); this brief refines it (the
senior's decisions below win where they are more precise).

**Code (vown.lua, read in ranges):** VEH.pmArm / VEH.pmGo / VEH.passModel (~13800-13880), VEH.passRound (~14250-14420:
PS.plan, far0, nearHeld, the flip block, cand, the `all` loop, choose / sightHeld, the passModel call), VEH.passNearAsk,
VEH.optOpen / VEH.OPT_K (~9263). passnet.lua M.choose. Tests: tests/lua/test_vown_passmodel.lua (fake model tables,
the rng), test_vown_options.lua (drive fixture, near scenario), tests/lua/fixtures/passnet_v3_golden.lua.

**Senior's decisions:**
1. `VEH.pmX(p, v, hw)`: the raw x VEH.pmGo builds today (mode, v, vL, tPass, ids, hw, sight, need, needSpawn,
   gapMode, abilities), as a helper; pmGo uses it (byte-identical behaviour).
2. Side (in VEH.passRound, right after the C1 flip block, before `cand` and the `all` loop), only when the lead's arm
   is "champ" / "chall" (VEH.pmArm({id = lead.id})), its model drives with mfv 3, "side" is in VEH.optOpen(), and the
   plan's mode is oncoming or near: the other side's plan (default oncoming -> near: nearHeld, else VEH.passNearAsk as
   the flip does; default near -> far0). If it holds: VEH.PN.choose(model, {{x = pmX(default), side = default's},
   {x = pmX(other), side = other's}}); i == 2 -> plan = other. nearHeld is set when near was asked (so cand lists it).
3. k and go / wait (VEH.passModel, a new branch for an mfv 3 model, e.g. VEH.passModelOpt; mfv 1 / 2 keep today's
   branch): candidates = {default (k nil)} plus, when the plan is oncoming, hold == "sight" and "k" is open, each k of
   VEH.OPT_K whose sight check passes at that scale (set p.pmK = k, valid iff not held(p), restore). Choose:
   - i == nil (none goes): today's "go == false" handling (standing -> pm "rule"; L.held >= PM_HOLD_S -> "spent"; else
     pm "wait", hold "model" with the hold clock), a sight hold stays "sight" with pm "wait".
   - i == 1: pm "go", no pmK; a sight hold stays (the default cannot start against its sight).
   - a k candidate: plan.pmK = k, pm "go", hold nil.
   Near and lanes plans get a verdict in mfv 3 (one candidate) with the same go / wait handling; the group's gap
   returns (all) are not re-chosen in mfv 3.
4. The dec row needs no new fields: opt.k comes from VEH.passSightScale (pmK), cand from plan.cand, src = arm, p = 1.

**Tests (a new tests/lua/test_vown_optchoose.lua, plus the existing ones unchanged):** with hand-made mfv 3 model
tables (const / lin heads chosen so a given candidate wins; or the golden fixture): a sight-held far plan released by
k 0.8 when that is cheapest and going (pmK 0.8 on the dec row, the pass starts); none goes -> hold "model" then
"spent" after PM_HOLD_S; the near side chosen over a clear far plan when cheaper (opt.side "near", cand {"far",
"near"}); ties stay on the default; a challenger arm uses the challenger's model; an mfv 2 champion and the draw /
rule arms behave as before (same plan, rows, rng count).

**Limits:** vown.lua at the 200-locals limit: VEH.* only, no file-level locals. Do not change passnet.lua, the draws,
Python. Lua tests ONLY via `tools/run_lua_tests.sh <names>` (never bare luajit, never `pkill -f`; afterwards no luajit
left). No commits. English, file style, no AI attribution. ~60 tool calls; at a context-limit notice a hand-off.
**Report:** changed functions, tests and counts, anything that did not fit (stop and report instead of redesigning).
