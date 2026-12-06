# Brief: queue 69–71 — narrow walled roads (Italy, Liguria on Earth), mod 0.4.17

Read HANDOFF.md items 69, 70, 71. Log: `data/pc/logs/beamng_earth_20261205_233519.jsonl` (gitignored; python; events
`event`, `ge_t`). `python3 -m brain.acceptance.episodes <log>` lists slowdowns with causes. The own AI lost 45 % of its
driving time; the owner took over 11 times. Roads hw 2.2–2.3 (4.4–4.6 m), stone walls / verges at both edges.
Owner's decision for standoffs: (1) squeeze past when it physically fits, scraping acceptable; otherwise (2) reverse
along the driven trace to a wider spot and wait there. Owner's general line: bold, crashes acceptable, no needless
waiting.

Owner's note (6.12.): in this Italian area the Earth road network is partly malformed — roads can have big dips or a
wall/solid across or inside the road (map/terrain defects, cf. HANDOFF 56). So: an obstacle that stays solid after
re-measuring may be a real map defect (parking or a reroute is then right); a wall contact may come from such a defect
rather than from the line. Prefer fixes that avoid hitting things at speed and that tell defects apart in the logs
(e.g. an `env` tag), over fixes that assume the map is right.

## 69 Standoff (cases ge_t 2107, 2169, 2190, 2246, 2279, 2329, 2606, 2651, 2678) — do first
Facts (read-only analysis, verify in code):
- Oncoming game-AI car stands ~12 m ahead at d −1.08…−1.13, width 2.02–2.12 (spans ≈ −2.14…−0.02). Own car 2.0 wide.
  With hw 2.2 the own centre at d 1.0–1.2 fits (0–0.2 m to the car and to the wall; total spare 0.28 m); hw 2.3 → 0.55 m.
- `narrow_stop made` need 2.3–2.6 vs room 0–1.4 (VEH.narrowTerms ~7844, narrowStopFor ~7938 need = 2·halfWidth +
  2·meetSpare, narrowSpan ~9453, narrowRoom ~9557). The squeeze release VEH.narrowStill (~8225) needs squeezeRoom ≥
  2·halfWidth + 2·squeezeGap = 2.5 (style.lua:92 squeezeGap 0.25); ten `narrow_stop blocker` notes show room 1.8–2.4
  (8 of 10 would pass at ~2.1; the 1.8/1.86 ones do not physically fit). The bounds in that room are already 0.1–0.3
  below the physical limit (tk / margins).
- After 5 s standing the track's class becomes `parked` (traffic.lua:488 PARK_STILL_S); NARROW_HOLD (~1446) holds only
  {oncoming, stopped}, so the narrow stop is released "gone" and the evader takes over: evade rejects
  `Rs:edge,Rsq:height` (probe.lua:777 |dz| > MAX_DZ 0.25 over SWEPT_PAD 0.3 beyond the body: the wall base, dz 0.25–0.27).
- backoff `no_way:height` is not a rear height check: boDecide (~8845, gate ~8878) skips whenever the evader's last reject
  is not "edge"; boRetry (~8623) returns "edge" only while the narrow stop lives. VEH.BO (~8345): D_MAX 10,
  FACE_NEED 11, D_MIN 2; trace TRACE_N 30 × TRACE_STEP 1 m. boShoulder (~8500) and boRays (~8773) are the real checks.
- No wider spot by `hw` in the 200 m behind (hw flat); a wider spot must come from the edge map's accepted records
  (EDGE.sideLimits) or the probed strip.
Wanted:
a. Standoff squeeze: a standing (or parked, facing us) oncoming car that leaves room ≥ own width + ~0.1 m on our side
   by the hard physical bound (road edge / probed strip, no tracking allowance or comfort margin; walls may be touched)
   → the narrow stop releases and the car creeps past at squeezeV, keeping as far from the other car as the hard bound
   allows. Keep today's behaviour when the room is below that.
b. The narrow stop / standoff must not vanish when the oncoming car's class turns `parked` while it faces us (cos within
   FACING_COS) and stands within the meeting zone: add it to the hold or keep `ns` while the evader keeps rejecting.
c. Reverse when it does not fit: boDecide accepts the evader's `height`/`empty`/`no_gap` rejects like `edge` in a
   standoff (the rear checks stay boShoulder/boRays/rear traffic). The target: the nearest trace point behind whose
   room (edge map / probed strip, else unknown → keep reversing) fits both bodies + 0.3 m, up to ~40 m (raise D_MAX /
   FACE_NEED accordingly and TRACE_N to ≥ 60; check the trace memory cost). Reverse at the existing back-off speed, then
   stand and let the oncoming car pass; then drive on. If no such point within the limit: stand (today).
   Bounded: one reverse per standoff, logged (`backoff phase start why standoff`, target d, room found).

## 71 Obstacle stops (ge_t 2216, 2374, 2711) — second
- The obstacle tracking flickers hit/confirmed/lost; at 2365–2372 it went confirmed 49 m → lost → … → lost 5 m, and the
  car arrived at 10 m/s and hit it (+1.0 damage) before parking. Wanted: a confirmed obstacle's stop is held for a short
  time after `lost` (e.g. until the car has passed its position or ~2 s) when the car is approaching fast; no hold once
  the car is past it.
- `evade reject reason long` (evader.lua ~1364, FINAL) → stop → `park obstacle` (vown ~13777). Wanted: after standing,
  `long` is retried: creep at ≤ 1.5 m/s towards the obstacle until ~1.5 m from its face so the probe can re-measure its
  back; if the hit stays at the same place, stay parked as today. Damage rise during the creep stops it at once.

## 70 Wall contacts in bends (NOT a speed problem — checked by the senior) — third
Two bend contacts made most of the damage: ge_t 2241.4 (+3.1; 10 m/s ≈ 36 km/h, left bend k −0.11 ≈ R 9 m, beta ≤ 6°,
line just switched lane → centre at 2240.9, plan.dev 0.47–0.71 = the path's offset from the raw route) and 2497.7–2499
(+3.3 in small steps; 9.5 → 6.4 m/s, R 12.6–14 m, hw 2.5, lane line dev 0.8, lim curve/passage/turn_room, beta ≤ 5°).
Speeds were moderate and nothing slid, so the car touched a wall while following its own line: the line (or the route
centre / hw it is built on, "node radius, not surveyed") was too close to the real wall in the bend. Find which side was
hit (the car's pose vs the edge map / edge probe records near those s; the `edge` events with side/reason/margin), why
the edge check did not keep the line off it (edge probe reach in a tight bend, the mixed-contact margin, the lane line's
offset on a narrow road), and fix the smallest thing that keeps the body off a wall the probes can see. Report first if
the cause is unclear (no code change on a guess).

## Tests
Unit tests in tests/lua for each: the hw 2.2 standoff with a parked facing car at d −1.1 (width 2.1) → passes within a
few seconds at squeezeV, stays d > 0; room 1.8 → reverses along the trace to a wider spot (fake edge map) and waits,
then drives on when the other car has passed; the obstacle `lost` flicker → no approach at speed into it; `long` →
creeps, re-measures, parks if the face is still there; the bend case → speed capped.

## Rules
English code/comments in the file's style; no new dependencies; do not touch tools/, README, CHANGELOG, versions,
HANDOFF.md or PROGRESS.md. Never bare `luajit` (tools/run_lua_tests.sh, targeted then the whole suite -j 6, ~10 min).
Never `pkill -f`. Do not commit. Budget ~60 commands; 69 first; if more is clearly needed, finish 69 and report.

## Report
Per item: what you changed (file:line), tests, targeted + whole-suite counts, open doubts.
