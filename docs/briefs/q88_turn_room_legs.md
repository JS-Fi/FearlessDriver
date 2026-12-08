# q88 — a junction turn with plenty of room is refused as turn_room "legs"

Repo root (main). Vehicle Lua: `mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua` (turn records, wide arc,
`turn_room` stop; header comment ~5120–5175, "legs" at ~5650–5680), path build in
`mod/fearless_driver/lua/common/fearless/path.lua` (widenTurns, the band, path.turns), probe in fearless_vobstacle.

## Evidence (game test of 0.4.20, 6.12., England = left-hand traffic, own lane d ≈ −1.65)
- Log: `data/pc/logs/beamng_earth_20261206_162928.jsonl` (JSONL, 25 MB — filter with python/jq, never print whole big
  rows). Wall time ≈ 16:29:28 + t, t = ge_t − 566.695.
- **16:43 (t ≈ 834–901, car ≈ (−6767.5, −585.2))**: a T-junction, the car comes up a ~5 m road and turns RIGHT
  (≈ 90°, across the oncoming lane in LHT) onto a wider road. Screenshot (data/pc/screenshots/
  20261206_1643_turn_room_legs.png): the junction mouth is a wide asphalt apron, plenty of room for a normal car, the
  outgoing road is long and wide. The log: `corner` th 92°, r 2.04, hw 2.5, inset 1.6; `turn` at (−6768.58, −580.91);
  `turn_sample` k 0.34 (R ≈ 2.9), chosen_r 2.94, need_r 4.56–5.03, k_max 0.2–0.22, room 0.9, `turn_room = legs`,
  outcome stopped. The car parked as turn_room 4.4 m before the corner, retried 3× with the same result, stood there
  until the owner intervened.
- **16:35 (t ≈ 357–364, ≈ (−4239, −798))** for comparison: a 90° junction (corner r 3.12, hw 2.9) that WAS driven
  (chosen_r 4.22, need_r 4.31, turn_room "close" with gaps +2.28/−1.45/−4.75), but steering began only at the corner
  point at 6.8 m/s and the car crawled; the owner says it should have turned in earlier on the inside line.

## Task
1. Diagnose from the code + log why the 16:43 turn reads "legs" (room 0.9 m) although the outgoing road is long and the
   mouth wide. Suspects: the outgoing leg is measured within the current BUILD/window (it may end shortly after the
   corner, so the leg looks short), the route polyline's junction node (r 2.04) with the narrow road's hw instead of the
   junction mouth's width, or the inset/band using the incoming road's hw on the outgoing side. Say which, with numbers.
2. Fix it so that a 90° junction turn whose real road (the outgoing road's continuation beyond the build, the mouth's
   width) gives the wide arc is driven, not parked. Keep a genuinely short leg (a real dead end / narrow lane) refused.
   Prefer the smallest change at the root cause. If the fix also makes the 16:35 turn start earlier on the inside line
   for free, fine; otherwise do NOT do 16:35 here — just say what would be needed.
3. Tests in tests/lua (find the existing turn-room tests: grep tests/lua for "legs" / turn_room): a T-junction right
   turn (left-hand traffic) where the outgoing road continues beyond the build window → driven, no turn_room park; and
   a really short outgoing leg → still refused. Existing tests stay green, unless one encodes the bug (then explain).

## Rules
- vown.lua is at Lua's 200 top-level local limit: new helpers/constants into `VEH.*`. English code/comments, "(q88)".
- Tests ONLY via `tools/run_lua_tests.sh <names>` — never bare `luajit`, never `pkill -f`. Run the turn-related suites
  you touch (e.g. test_vown_turn*, test_path*) — NOT the full suite (the senior runs it). Filter output.
- Do not touch datamode.lua, main.lua or the pass/narrow code. Do not commit.
- Budget ~45 commands. If the fix clearly needs much more, stop and report the diagnosis and what is left.

## Definition of Done
Diagnosis with numbers; the fix; the two new tests; touched suites green. Report: diagnosis (≤ 10 lines), changes
(file:line), tests, suite results, what 16:35 would need.
