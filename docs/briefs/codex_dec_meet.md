Task (implementation, --fresh): decision log v1, part B (meetings) in repo <repo>.

Context: part A (overtakes) is committed (fca6b11): read docs/nn-research.md section 5, item 3, "Toteutus v1" (the
contract), the part A functions VEH.passDecision* in vown.lua (~l.11118-11225) and tests/lua/test_declog.lua. Part A keeps
one open pass decision in st.passDecision; meetings can overlap, so keep a meeting's decision state in its own record r
(r.did, r.seq, r.act, r.why, r.decT) with a separate per-run counter (st.meetDecisionN -> "m1", "m2", ...; st is new per
run, so it resets). A small VEH.meetDecision(c, id, r, k, tr, ...) emitter next to meetSampleStep is fine; send `dec`
with the same top-level fields as part A (dv = 1, kind = "meet", fv = 1, did, seq, tgt, gen, act, why, x). The
transport already maps the `kind` field of "dec" (vdrive.lua send / GE main.lua msgEvent): nothing to change there.

Goal: every narrow meeting with an oncoming car (the record VEH.meetSampleStep opens in st.meetRecs[id], vown.lua
~l.8597) logs `dec` lines with kind "meet" under one did "m<n>", and its existing `meet_sample` line carries the same
`did`. meet_sample is the meeting's outcome: NO `dec_out` for kind "meet" (also not at run end / reset: the open meet
dids close silently; meetSampleFlush already sends run_end samples, which must carry their did).

Design (senior decisions, follow them):
- Open the did when meetSampleStep creates recs[m.id] (tgt = m.id, gen = VEH.trackGen(m.id)); store it in the record
  (r.did). meetSampleSend adds `did = r.did` to the meet_sample fields (nothing else in meet_sample changes).
- Per step, for each open record, the decision state (what the meeting logic chose, not the plan's flickering label):
    act "stop" when st.narrowStop.id == id (why "narrow_stop"), or st.bo.id == id (why "backoff"),
              or st.guardStand.id == id with st.vehBrake set (why "veh_guard");
    act "slow" when st.meetCap.id == id (why = "cap_" .. st.meetCap.src, src nil -> "cap");
    else act "go" (why "free").
  First step of the record always emits seq 1. Later: a new `dec` when act changes; when only why changes, a new
  `dec` only if >= VEH.DEC_WHY_S (new constant, 1 s) since this did's last `dec` (meetCap.src can toggle gap/gap_lo).
- Meet features fv 1 (x), only values already computed in that step, absent when not computed, booleans 0/1, numbers
  rounded like part A: v (own speed), onc_v (track speed), d (m.gap of st.laneMeet when it is this id, else tr.ds),
  hw, own_w, onc_w, strip (0/1, r.strip), holds (0/1, r.holds once set), cap (st.meetCap.v when it is this id),
  capGap (st.meetCap.gap, same condition), room / need (st.narrowStop.room / .need when it is this id),
  standing (0/1, k.speed < VEH.BO.STAND_V), oncStill (0/1, tr.stillFor > 0 when numeric),
  k_fgap, k_nmeet, k_fastv (from r).
- Do not change any driving decision or any existing meet_sample/meet/meet_cap field. Logging only.
Tests (Lua): extend tests/lua/test_declog.lua (and/or the meet sample tests: rg -ln "meet_sample" tests/lua) covering:
a meeting go -> slow -> stop -> passed gives dec seq 1..3 and its meet_sample has the same did; repeated identical
steps give one dec; a why-only toggle within 1 s gives no new dec, after 1 s one; no dec_out for meet (also at
run end / flush, whose meet_sample carries did); absent features are absent (not 0); part A tests unchanged and green.
Log size: tests/lua/test_log.lua "size budget" must still pass.
Run: tools/run_lua_tests.sh -j 4 test_declog test_log <the meet test modules you touched>  (it has its own alarm).
Every direct luajit run must be under `perl -e 'alarm 300; exec @ARGV' luajit ...`. Never pkill -f.
Constraints: English code/comments, no AI attribution, no new dependencies, do not commit (the sandbox cannot; the
senior commits). Do not edit README/PROGRESS/HANDOFF/docs. Budget ~40 commands; if clearly more is needed, stop and report
what is left. Report: files changed, the meet dec fields as implemented, tests run and their results.
