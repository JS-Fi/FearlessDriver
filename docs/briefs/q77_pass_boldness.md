# Brief q77: two overtake hesitations from the 0.4.19 game log

Repo root (main). Lua mod; vehicle side
`mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua` (~13.7k lines: grep and read ranges only),
`mod/fearless_driver/lua/common/fearless/reserve.lua`, `traffic.lua`, `pass.lua`.
Customer line: bold driving, crashes acceptable, no needless waiting. Code, comments and test names in English.

## Fix 1 — false `return_car` abort from a respawned car (takeover 2, log ge_t 250.6–254.4)
At vown.lua ~13472-13489 (committed pass rounds before the divider) `VEH.RS.check` (reserve.lua ~359-428)
fails on a same-direction car and the pass ends `passEnd("abort", "return_car")`. In the log the conflicting
car 25734 had just respawned ~200 m ahead (s −202 d −65 → s +197.6 d −1.65 v 14.9), AHEAD of the gap
pass's front car 25845 (s 126, 12.2 m/s) and faster than it: it could never enter the return slot. Its first
track sample (gen > 1, v ≈ 0 / vUnk, traffic.lua ~87, 175-202) was predicted standing, and the own body swept
into it. Rule (same-direction cars only; an oncoming conflict still aborts at once):
- (i) a gap return (`plan.gap`): ignore same-direction cars whose s is beyond the gap's front car — the front
  car bounds the slot.
- (ii) otherwise a young track (respawned: gen > 1 and younger than 1.0 s, or `vUnk` / `velBad`) does not abort
  alone; it aborts once the track is at least ~0.5–1 s old and still conflicts, or at once when the time to
  the conflict is under reaction + 1 s, and never later than the divider (the existing test
  "vown pass: a same-direction car appears in the return gap -> abort return_car", test_vown_pass.lua ~842,
  asserts `crossed == false` and must stay green).
- Check also the full brake (1.0 for ~0.4 s, 28 → 18 m/s) right after the abort: a lead 47 m ahead with
  Δv 11 m/s needs ~3 m/s². If it comes from the same phantom track (or the abort's lead/lane cap), let the
  young-track rule cover it; if not, report what it is and leave it.

## Fix 2 — a gap pass chosen over a group the bold sight allows (takeover 1, ge_t 215–223)
At 215.007 the AI chose a gap pass (platoon 3, front 25845, sight_by "seen"); the ordering at vown.lua
~12405-12431 lets a "seen" gap return beat a bold group. The gap later failed (`passGapNow` "rear",
~12968) → lock choice "none", way stop → `VEH.passNoneCap` braked 44 → 19 m/s, then `gapEaseOn` (~11621)
followed the next car. The customer passed the whole group himself (30 → 50 m/s, sight 230–280, no oncoming).
Change (the cheaper of two options): at ~12413 keep the group when it holds the bold sight and no oncoming
car is tracked (`not plan.oncAny`), instead of only when `passClean`. Keep the 6e protection (a tracked
oncoming car at ~500 m). Expected: the same situation passes the group instead of a gap.
Tests likely affected (test_vown_pass.lua): platoon tests ~2720, 2764, 2945, 2974, 2987, 3075, 3093, 3256,
3302, 3935; the Q68 window test ~464. A test that asserted a gap pass where the bold group now wins may be
updated ONLY if the new outcome is the intended one — explain each such change in the report.

## Requirements
- Add a test per fix (fake-car tests as in tests/lua/test_vown_pass.lua): (1) a respawned same-direction car
  ahead of the gap's front car → no abort, the pass completes; a young track that still conflicts after the
  grace → abort return_car before the divider. (2) the takeover-1 shape: group with bold sight and no oncoming
  → group pass, not gap.
- vown.lua is at Lua's 200 top-level-local limit: new helpers/constants go into the VEH.* table.
- Log the new decisions (e.g. `pass` row field `young_skip` / `gap_front_skip`, a `why` on the group choice).
- Tests only via `tools/run_lua_tests.sh [-j 6] [file names]`; never run luajit directly; never `pkill -f`.
  Run the affected files (test_vown_pass test_vown_pass_fit test_reserve test_traffic) and finally the whole
  suite `tools/run_lua_tests.sh -j 6` (~10 min, expect 2351+ passed, 0 failed).
- Do not commit. Do not touch other files than the ones needed (no docs, no version).
- Budget ~40 commands; if the task clearly needs more, stop and report what is left.

## Report (≤ 40 lines)
Changed files and lines, the rule as implemented, new tests, any changed old test and why, suite TOTAL.
