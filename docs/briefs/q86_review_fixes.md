# q86 — fixes from the Codex reviews of q77, q78, q82 (towards 0.4.20)

Repo root. Main file
`mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua` (vown below). Work in the main tree, do NOT commit.

## Rules
- vown.lua is at Lua's 200 top-level local limit: new helpers/constants go into the `VEH.*` table, no new top-level locals.
- Do not touch other features. Comments and identifiers in English, short "(q86)" tag in new comments.
- Tests ONLY via `tools/run_lua_tests.sh <names>` (never a bare `luajit`, never `pkill -f`).
  Relevant suites: `test_vown_pass test_vown_pass_fit test_vown_narrowslow test_vown_lane test_vown_explore test_datamode`.
  Do NOT run the full suite (the senior runs it). Filter output; on failure read only the failing part.
- Budget ~40 commands. If a fix clearly needs much more, stop and report what is left.

## Fixes

1. **q77 gap_front_skip ignores the lane** (vown `VEH.passReturnSkip`, ~13608). A same-direction car ahead of the gap
   front is skipped by longitude only; a slower car ahead of the gap front but in the passing lane (passing side is +d in
   left-hand traffic, see pass.lua `rhd`) is then ignored by the return check. Fix: apply `gap_front_skip` only when the
   car is in the return lane — use `VEH.PS.inLane(plan, <path>, tr, st.t)` (pass.lua:916; see how it is called at vown
   ~12974 for the right path argument). Test in tests/lua/test_vown_pass.lua: a car ahead of the gap front in the
   passing lane is NOT skipped; the existing gap_front_skip tests still pass.
2. **q77 test weakness** (tests/lua/test_vown_pass.lua ~2906): the young_skip test measures `ab.t` from the pass start,
   not from the track's first observation. Make it compare the abort time against the track's first-seen time.
3. **q78 slow pass ends too early** (`VEH.narrowSlowKeep`, ~8119): it ends at `VEH.meetPassed(tr, pr)` (the oncoming
   car's rear past the own FRONT), so the 8 m/s cap and the edge hug drop while the cars are still side by side. Use
   `VEH.meetPassed(tr, pr, true)` (past the own rear) for both calls in narrowSlowKeep. Test in
   test_vown_narrowslow.lua: with the oncoming car's rear between the own front and rear, st.narrowSlow still holds.
4. **q78 slow pass of car A suppresses a stop for car B** (`VEH.narrowStopFor`, ~8188:
   `if not ns and VEH.narrowSlowKeep(pr, d, tracks) then return nil end`). When the live meeting m is another car B
   (queued behind A) that does not fit, no stop for B is decided while A's slow pass lives. Fix: keep calling
   narrowSlowKeep (it maintains state), but return nil only when `m == nil or m.id == sl.id`; otherwise continue the
   normal stop decision for m. Make sure a stop decided for B does not break A's slow pass state handling
   (narrowSlow keeps its own id). Test: A fits (slow pass), B behind A too wide → a narrow stop for B is decided.
5. **q78 kept squeeze / slow pass lose their speed cap on a pick switch** (lane caps, ~3504:
   `sqV` only when `sq.id == m.id`, `slV` only when `sl.id == m.id`). When `sqKeep` keeps the squeeze past standing car A
   (or narrowSlow keeps A) and the meeting m moves to B, A's squeezeV / narrowSlowV cap vanishes and the own car can
   speed up alongside A. Fix: when the kept squeeze/slow car is not m, add its own cap range over that car (its position
   projected on st.path, from the car's start to its far end + VEH.CAP_PAST, same list entry shape as the others) until
   it is passed (meetPassed full). Test: after the pick switch to B, the cap list / target speed alongside A stays at
   squeezeV (or narrowSlowV).
6. **q82 meet sample from a stale meeting** (`VEH.meetSampleStep`, ~9714): it reads st.laneMeet from the previous
   observation before laneStep refreshes it; if the oncoming car respawned under the same id, a record is opened for
   the new generation from the old meeting. Fix: if `m.gen ~= nil and m.gen ~= VEH.trackGen(m.id)`, treat m as nil for
   opening a record (as narrowStopFor does at ~8146). Test in test_vown_explore.lua or test_datamode.lua (wherever
   meetSampleStep is tested): a meeting with a stale gen opens no new record.

## Definition of Done
All six fixes with tests; the relevant suites above green. Report: per fix the change (file:line) and test name, the
suite results, anything left undone. Do not commit.
