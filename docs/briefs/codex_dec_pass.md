Task (implementation, --fresh): decision log v1, part A (overtakes) in repo <repo>.

Goal: every pass opportunity of the own AI logs its decisions with features and exactly one outcome under one decision id,
per the spec in docs/nn-research.md section 5, item 3, paragraph "Toteutus v1" (read it first; it is the contract:
events `dec` and `dec_out`, fields dv/kind/fv/did/seq/tgt/gen/act/why/x and res/t_wait/t_man/gap/onc_t/dmg/why).

Where (mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua):
- VEH.passLog (~l.11114) is the single sink of "pass" records: phases ready/prep/skip/start/lock/done/abort/back/stand...
- The decision function around l.11600-11720 builds R (sight, need, needSpawn, np, bold, div) and validate/backTrack
  (mA, mB, okB, rejA.t/lat, tmA); its skip record f and st.passPend carry these. VEH.passCommitted (~l.11730) logs "start".
- VEH.passEnd (~l.12216: abort/back with why) and passStep's "done" records (~l.12289, ~l.12511).
- VEH.oppLeave (~l.3142) logs the measured return (onc_t) after a pass's opposite-lane stay.
- The lead/plan: plan.id, plan.ids, plan.vL, plan.dPass, plan.tPass, plan.gap; track generation: look how crossSeen
  is keyed by generation (rg -n "gen" around l.2230-2250) and reuse that accessor.
Design:
- A small helper (in vown.lua next to passLog, or a new common module mod/fearless_driver/lua/common/fearless/declog.lua
  if that keeps vown smaller - your call, keep it pure and unit-testable) with: open(kind, tgt, gen) -> did, a record
  function emitting `dec` only when (act, why) changed or act == "start", and close(did, res, fields) emitting `dec_out`
  exactly once. State in st (per run; a new run resets the counter and any open did is closed with res "end").
- The opportunity's did: per lead id + generation; opened at the first prep/skip/start for it; closed: start ->
  closed at done/abort/back (t_man, gap, why, onc_t when an opp leave falls inside the pass, dmg if a damage value is
  already available in st - do not add new damage sensing); lead changes/disappears without start -> "gone"; run end -> "end".
- Features x: only values already computed at that point (see the list in the doc); absent keys when not computed;
  booleans 0/1; numbers rounded like VEH.n2. No new computation in the frame.
- Do not change any driving decision. Logging only. Keep the existing "pass" records unchanged.
Tests (Lua, tests/lua/): a new tests/lua/test_declog.lua (and/or cases in the existing vown pass tests - look at
tests/lua/test_vown_pass*.lua for the harness that captures c.send) covering: skip->start->done gives dec seq 1..n
and one dec_out res=done with t_wait/t_man; repeated identical skips give one dec; lead gone -> res=gone; run end ->
res=end; missing features absent (not 0); abort -> res=abort with why.
Also ensure the log size test still passes: tests/lua/test_log.lua "size budget".
Run: tools/run_lua_tests.sh -j 4 test_declog test_log <the vown pass test modules you touched>  (it has its own alarm).
Every direct luajit run must be under `perl -e 'alarm 300; exec @ARGV' luajit ...`. Never pkill -f.
Constraints: English code/comments, no AI attribution, no new dependencies, do not commit (the sandbox cannot; the
senior commits). Do not edit README/PROGRESS/HANDOFF/docs. Budget ~40 commands; if clearly more is needed, stop and report
what is left. Report: files changed, the dec/dec_out field names as implemented, tests run and their results.
