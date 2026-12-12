# q131 C1: the option draws of opening 1 (side + k) in data mode

**Goal:** in data mode (learning) a drawn lead tries one knob of the open set off its default: k 0.8 / 0.6 (instead of
today's continuous k 0.5-0.85) or the other side (far <-> near over the shoulder), and the dec rows log the option,
its draw probability and the sides that held. Every non-drawn lead (rule, champion, challenger, data mode off) drives
exactly as today.

**Read first:** docs/briefs/q131_model_phase1.md -> "Package C contracts" (the contract; follow it exactly) and
"Package B contracts". Code (mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua):
- VEH.exploreDraw (~9263), VEH.passExplore (~9276), VEH.pmRule / VEH.pmArm (~13756-13790), VEH.passModel,
  VEH.passDecision (~13895-13965: opt, cand), VEH.passRound's plan choice (~14199-14232: PS.plan, the near branch),
  VEH.nearClear / VEH.nearPlan (~12781-12825), VEH.passSightScale (~14387).
- GE: mod/fearless_driver/lua/ge/extensions/fearless/main.lua EXPLORE_P (~2296).
- VEH.passnetState().open (B1/B2: passnet.loadFile keeps `open`).
- Tests: tests/lua/test_vown_explore.lua (pins today's draw: k 0.5 + 0.35 * draw, p values), test_declog.lua,
  test_passmodel*.lua / test_vown_pass*.lua (find with `ls tests/lua | grep -i "pass\|explore\|declog"`).

**Do:**
1. Constants VEH.OPT_SUPPORTED, VEH.OPT_OPEN_DEFAULT, a helper VEH.optOpen() (the effective open set) and the new pass
   branch of VEH.exploreDraw per the contract (two rng calls; policy {u, knob, k, flip, p}); VEH.pmRule's lower bound.
2. VEH.pmArm: "draw" iff type(VEH.passExplore(plan.id)) == "table".
3. VEH.passRound: the side flip after today's choice (keep the far plan in its own local before the near branch can
   replace it); plan.optVoid; the cand list for the round carried on the chosen plan (e.g. plan.cand) for passDecision.
   Do not pass explore into VEH.nearPlan. Keep every non-flip path byte-identical (no new rng calls, no extra nearPlan).
4. VEH.passDecision: opt gets knob / void / p from the policy for "draw"; cand from plan.cand (fallback {side} as in B).
5. GE EXPLORE_P 0.25 (and any test pinning 0.2).
6. Tests (extend test_vown_explore.lua or a new tests/lua/test_vown_options.lua): the draw's values and p for open
   {side,k}, {k}, {side}, {} (no draws, those leads go to the model, not rule), a file's open with tail/gapS/runT only;
   exactly two rng calls on a draw (the flex draw after it sees the same sequence); arm "draw" for a near plan of a
   drawn lead; flip default far -> near taken when nearPlan holds, void when it refuses; flip default near -> far taken;
   lanes -> void; cand contents; a rule-arm and a champion-arm round unchanged (same plan, same rows, same rng count as
   before the change). Update the old continuous-k expectations to the discrete values.

**Limits:** vown.lua is at Lua's 200-locals limit: new functions as VEH.*, no new file-level locals. Lua only (plus the
GE constant); no Python changes. Do not touch passnet.lua's format, the meeting draws (VEH.exploreDraw(false)), flex,
tail / gapS / runT (package C2). English code and comments, the file's comment style. No commits (the senior commits).

**Verify:** `tools/run_lua_tests.sh test_vown_explore test_declog <the new test> <pass model tests>` (only this script,
never bare luajit, never pkill -f; ps afterwards: no luajit left). Then `LUA_TEST_ONLY` is not needed for the full
suite: the senior runs it.

**Definition of Done:** the contract's points implemented; the listed tests pass; the touched old tests pass; a short
report: changed functions, the test names, anything in the contract that did not fit the code (stop and report instead
of improvising a different design).

**Context limit:** ~60 tool calls. Read vown.lua in ranges (it is 16 800 lines), never whole. At the context guard's
notice return a hand-off (done, exact next step, files, test state, open questions).
