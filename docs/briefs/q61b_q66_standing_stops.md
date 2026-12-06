# Brief: queue 61B + 66 — permanent stops the own AI causes itself

Read HANDOFF.md first (items 61B and 66; 61 is committed just before this). Customer game tests 2026-12-05, mod 0.4.16,
map Earth. The owner wants to leave the car driving alone; each case below stops it for good.

## 61B — standoff on a narrow dirt road in an open flat field (log beamng_earth_20261205_212053.jsonl, ge_t 1529–1584+)
- Road hw 2.5 (DIRT_DUSTY), flat open field on both sides (screenshot: nothing but level ground). Own d 0.8, width 2.23.
- Oncoming 25985 stands 6.9 m ahead at d −1.18 (width 1.97 → its right edge ≈ −0.2, ~0.1 m into our half). Both cars
  wait for each other; the game's own AI cars drive round both of us over the field.
- `evade` for `veh:25985`: plan side R, `shoulder true`, off 0.68 → reject `reason "moved"` with `reasons "Rs:edge"`
  (`edge_s 7.9, edge_lat 4.62, edge_allow 4.41`), 66+ attempts. `backoff skip why "no_way:moved"`.
- "moved" is `fearless/evader` commitOrReplan (~1215): `abs(latSol - latWin) > M.COMMIT_LAT (0.3)` — the solution's
  lateral at the standing car differs from the window's, so it is refused forever while the car stands.
- Wanted: a car standing (or crawling < ~2 m/s) behind/before such a blocker may start its evasion line at the car
  with a steeper ramp (at crawl speed a sharp sidestep is fine), so "moved" cannot lock it; and level, obstacle-free
  ground beside a dirt road counts as shoulder far enough for the sidestep (the edge allowance 4.41 vs the needed
  4.62 here). Find why the allowance is 4.41 (edge probe reach / OUTER_REACH / shoulderMax) and widen it only where the
  ground probe proves the ground flat and clear (no new risk on kerbs, ditches, posts). If the cleanest fix is to let
  the backoff run first (reverse a few metres, then evade), that is acceptable too — say which you chose and why.
- Same family, same session: log beamng_earth_20261205_214819.jsonl ge_t 1827–1902 (narrow road hw 1.8, 75 s standing
  through several meetings: narrow_stop, evade `Rs:edge,Rsq:edge`, backoff `no_way:ditch`). Check whether the same fix
  covers it; if not, report what differs (no code for it unless it is the same mechanism).

## 66 — false `lost_control` stop in a hairpin (log beamng_earth_20261205_214819.jsonl, ge_t 2014–2017.5, car sbr)
- Hairpin on asphalt (corner r 5 m, hws 5.7 → 1.6). At ~6 m/s an oncoming car (25354) appears 6.3 m ahead:
  `line` full → lane (two_way), `maneuver lane_entry` aim_jump 2.2 m, lat_peak 8.2, steer_rate_peak 38, ttc0 1.07,
  blend_t 0. Steering flips −0.19 → +0.7 with full brake, then throttle 0.98 at 3 m/s; yaw −0.48, beta ≤ 3°, no slide.
- At 2016.9 `stopping reason "lost_control"` → `parked reason "stopped"`; the run ends for good.
- vown ~13261 (`VEH.slipLost`) and ~13346–13360 (`VEH.headingLost`). With beta ≤ 3° it is most likely headingLost.
- Wanted:
  a. No lane-mode line jump this late in a slow tight corner: when the switch would move the aim more than ~1 m with
     ttc < ~2 s at low speed, brake on the current line instead (let the meeting logic stop the car) — find where the
     two_way lane switch is decided (`line` event why "traffic") and gate it.
  b. headingLost must not fire when the heading error comes from our own line rebuild / lane switch (e.g. the path
     itself jumped this frame, or the car is below ~5 m/s and not sliding: beta and yaw small).
  c. Recovery instead of parking for good (queue 35, minimal version): after a lost_control / heading stop the car
     stands still, then re-plans from where it is and drives on (a bounded number of times per minute, logged as
     `recover`). Off-road and crash stops keep today's behaviour.

## Tests
Unit tests reproducing each case (fake traffic / window helpers in tests/lua, see test_vown_squeeze_queue.lua,
test_vown_evade.lua, test_vown_standing.lua, test_vown_backoff*, and the lost_control tests: grep `lost_control`):
61B — the standing pair on hw 2.5 with flat ground beside: the car passes within ~DECIDE_HOLD + 2 s, no "moved" loop;
a kerb/ditch beside the road still refuses. 66 — the hairpin geometry: no line jump > 1 m at ttc < 2 s; a heading error
caused by a path jump does not stop the car; a real spin still does; recovery drives on after a false stop.

## Rules
English code/comments in the file's style; no new dependencies; do not touch tools/, README, CHANGELOG, versions,
HANDOFF.md or PROGRESS.md (the senior writes those). Never bare `luajit`: use `tools/run_lua_tests.sh` (targeted names,
then the whole suite `tools/run_lua_tests.sh -j 6`, ~10 min; report pass/fail). Never `pkill -f`. Do not commit.
Budget ~60 commands; do 61B first, then 66. If one of them clearly needs much more, finish the other and report.

## Report
Per item: the cause found, changed functions (file:line), tests added, targeted + whole-suite results, open doubts.
