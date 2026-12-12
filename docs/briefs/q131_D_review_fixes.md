# q131 D review fixes (Codex review of 36ee9a1..4d0c504, 11.12.; the senior's decisions)

Read docs/briefs/q131_model_phase1.md "Package D contracts" and docs/briefs/q131_D2_vown_choose.md first.
Files: brain/learn/{features,model,train}.py, mod/fearless_driver/lua/common/fearless/passnet.lua,
mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua (~16 900 lines, read in ranges, VEH.* only, 200-locals
limit), tests/passnet_v3_fixture.py + tests/lua/fixtures/passnet_v3_*.lua, tests/test_learn_mfv3.py,
tests/lua/test_passnet.lua, tests/lua/test_vown_optchoose.lua.

**G1 (Serious) the generation of a model-chosen probe.** VEH.passRound sets `obs.exploreGen` only when `st.explore or
plan.pmK`, and VEH.passAccept checks the generation under the same condition: with data mode off an unscaled plan an
mfv 3 model chose (VEH.passSide took the other side) carries no tag. Mark such a plan (`plan.pmSide = true` in
passSide when the model's choice decided the side, kept by VEH.pmKeep / the fresh plan like pmK) and add it to both
conditions. Test: a generation change mid-probe of a model-chosen side refuses "lost".

**G2 (Serious) a locked far side that cannot start.** VEH.passSide's stickiness (L.side) keeps "far" while far0
exists, even when the far plan is no longer clear (VEH.nearClear false: an oncoming car known or the sight below the
need) and a usable near plan holds. Rule: the lock "far" holds only while VEH.nearClear(far0); otherwise the model
chooses afresh (and L.side follows the new choice). The lock "near" holds while the near plan holds (as now). Test:
locked far, sight drops below the need with a near plan holding -> a fresh choice (near when the model prefers it).

**G4 (Serious) the wait cost is the situation's, not the option's.** The design says the wait head takes only
pre-choice features. Two parts, Python and Lua in parity:
- M.choose (Lua) and Model.choose (Python): every candidate's goCost and go use the DEFAULT candidate's W
  (W = W_SHARE x wait of cands[1]); a default without a verdict -> nil (no choice). Update the header comments.
- fit_head for mfv 3: the wait head's weights on the option features (near, lanes, kOff) are held at 0 (lin: projected
  to 0 each step; mlp: those input columns' weights 0), so the default's own W does not depend on its option either.
Regenerate the fixtures (`python3 -m tests.passnet_v3_fixture`), keep the parity tests, add a case where a cheaper k
candidate would win only through its own W (must not win now).

**G5 (Serious) opening_counts.** Count k 0.8 / 0.6 only on rows with opt.knob == "k" and opt.side == "far" (src
"draw", not void); the side flip by opt.knob == "side" (not void) as now. Test: a lanes row with opt.k 0.8 does not
count.

**Minor, take:**
- features.row_input (mfv 3): drop any k from x before choosing the source (opt.k / explore.k / pm / unknown).
- VEH.passDecision: put the option's k into the dec row's x (`x.k = opt.k` when opt exists) so `m` (passnetVerdict)
  scores the scaled pass an mfv 3 model judged; the wait-row dedupe key (dec.rowKey) adds the plan's pmK and pm.
- passnet.lua header: `k = "unknown"` is a training-only value (Lua never receives it).

**Not taken (record in q131_model_phase1.md under a "Review D" list with G1-G5 done):** 3 (a champion mfv 2 with an
mfv 3 challenger draws the arm before the flex draw in data mode: the order of two independent uniform draws, no bias);
pmKeep copying pm "go" across a shape change (pre-existing, the pass's own checks still decide).

**Verify:** `python3 -m unittest discover -s tests` (295+ green); `tools/run_lua_tests.sh test_passnet
test_vown_optchoose test_vown_passmodel test_vown_options test_declog test_vown_pass` (only that script: never bare
luajit, never `pkill -f`; afterwards no luajit left). No commits. English, file style, no AI attribution.
~60 tool calls; at a context-limit notice return a hand-off. **Report:** per item the change, test, result; counts.
