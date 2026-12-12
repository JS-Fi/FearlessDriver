# q131 B + C review fixes (Codex review of ffe760a..e1b112f, 11.12.; the senior's decisions)

**Goal:** fix the accepted findings below in mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua (and F4's
Python side), each with a test. Read docs/briefs/q131_model_phase1.md "Package B contracts" and "Package C contracts".
vown.lua is ~16 800 lines and at Lua's 200-locals limit: read in ranges, new helpers as VEH.*, no new file-level locals.

**F1 (Serious) acceptance fresh plan of another mode.** VEH.passAccept (~14553): `samePass` checks
`fresh.mode == plan.mode` only when `rolledWindow`. Make the mode equality part of samePass always (a fresh plan of
another mode, e.g. oncoming -> lanes when the lead reaches a 2+1 stretch, is refused "rebuild" as a rolled window's is).
Test: a fresh plan whose mode differs without a rolled window is refused "rebuild".

**F2 (Serious) the draw is per encounter.** VEH.passDecisionClose (~13675) clears `e.pass` for the lead + gen, so the
next attempt redraws (a new k, a new rule / model split) while format 2's pmArm keeps the old arm. Remove that clear:
the draw policy lives for the lead's track generation (VEH.passExplore redraws only on a new id or gen). Update the
tests that pinned a redraw after an abort / done; add one: after an abort the next attempt has the same policy and arm.

**F3 (Serious) the side flip is sticky.** In VEH.passRound's flip (q131 C1 block, ~14265): the first round where the
flip applies (not void) stores `pol.side` = the side taken ("far" | "near"). Later rounds of the same policy aim at
`pol.side`: near -> ask VEH.passNearAsk (rate-limited as now) and take it if it holds; far -> take far0 if it exists.
If the stored side's plan does not hold this round, the default choice drives and `void = true` for that round (pol.side
is kept). Before any side is stored the C1 rule applies as now. Update the contract text in q131_model_phase1.md
"Package C contracts" (the "No re-choice memory" sentence) to this. Tests: sight oscillating around nearClear with
near holding keeps near every round; the stored side's plan missing -> default side, void, the next round back.

**F4 (Serious) enc times vs GE fault windows.** `enc.t0` / `t1` are the vehicle clock (st.t, zero at run start); the
dataset compares them with GE-time LEFT_OUT windows. Lua: the `enc` record adds `ts = VEH.n2(st.t)` (the vehicle time
it is sent). Python brain/dataset/build.py encounter_rows (~286): when the record has a numeric `ge_t` (the GE log's
stamp, as dec rows have; check brain/dataset/reader.py for the field name) the fault window is
`(ge_t - (ts - t0), ge_t - (ts - t1))` with ts defaulting to t1; without ge_t keep today's (t0, t1). Add the `ts` key
wherever ENC_KEYS / schema need it only if the row keeps it (it may stay out of the row). Python unittest for both.

**F5 (Serious) a run-stopping crash.** VEH.tick (~16465): when `c.crash(r)` returns an action, mark `st.enc.crash =
true` (if st.enc) before returning, so the encounter's summary (sent at the run end) says crash. Test.

**F7 (Serious) a waiting-only encounter has no arm.** In VEH.passDecision, a row without a plan (e.g. skips "horizon")
leaves enc.arm nil and the summary is dropped. When `VEH.passnetState().format == 2` and `dec.enc` has no arm, set
`dec.enc.arm, dec.enc.mid` from `VEH.pmArm({id = id})` (pmArm only reads plan.id; the arm is then kept in pmLead and
the later plan rows use the same one). Outside format 2 unchanged. Test: an encounter of only plan-less wait rows ends
and sends an enc with arm and opt nil.

**F8 (Minor) the wait-row dedupe hides a side change.** VEH.passDecision (~13939): a wait row is skipped when act, why
and flex are the same; add the option's side, void and the cand list to that sameness (keep it cheap: a short key
string stored like dec.rowFlex).

**Not taken now (recorded):** 6 (an abort's return confirmed a frame later loses onc_t on dec_out / enc.near: rare),
9 (dvDec / dv0 frame of st.oppV: small timing error). Note both in q131_model_phase1.md under a short "Review B + C"
list with F1-F8 marked done.

**Verify:** `tools/run_lua_tests.sh <the touched / new tests>` (test_vown_options, test_vown_explore, test_declog,
test_vown_passmodel, test_datamode, the pass / near tests touched) and `python3 -m unittest discover -s tests` (Python,
must stay 276+ green). Only that script for Lua: never bare luajit, never `pkill -f`; afterwards `ps -ax | grep -c
[l]uajit` = 0.

**Limits:** no commits (the senior commits), no other refactors, English code / comments / docs in the file's style,
no AI attribution. ~60 tool calls; at a context-limit notice return a hand-off (done, next step, files, test state).

**Report:** per finding: changed function, test name, result; the Lua and Python counts; anything that did not fit.
