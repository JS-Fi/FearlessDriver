# q110: on a road, stay on the road (the GPS line cuts across country)

Customer 7.12. (screenshot data/pc/screenshots/20261207_1441_route_off_road.png): the navigation line sometimes differs
wildly from the road. When the car is on a road, it stays on the road.

## Evidence (data/pc/logs/beamng_earth_20261207_143727.jsonl, t = ge_t - 536.3)
- t 130.2: the window is a "line" of 22 points ~15 m apart, along the road the owner later drove by hand. t 130.7: the
  local path becomes `graph`, 2 points: ONE straight leg of 534 m (3 m half width) from the road across the slope. The car
  follows it: damage 4400. After the recovery the same leg again: damage 1323. The owner took over.
- t 170-260 (the screenshot, by hand): the local path starts at the car and jumps 140 m straight to a node of another road:
  the local graph lacks the road under the car.
- Earth's remaining distance fell 829 m from t 166 to 271 while the owner drove about 800 m of that road: Earth's full
  route (beamngEarth_api gpsRoute, OSRM) ran along the real road all the time. Only the local path is wrong.
- Legs over 120 m are in the windows of most Earth logs (many are straight motorways and fine).

## Idea
Earth's full route says WHERE the road goes; the local path gives heights and widths only where it agrees with it. Earth's
polyline is simplified to 4 m, so its line is centred on the sensed road surface (terrain material), which also gives the width.

## Task
### A. `common/fearless/farroute.lua`: `M.repair(route, api, car, opts)` (pure, tests with the fake api)
- route: the local points from the car's place (windowRoute's `out`); car {x, y, ux, uy}. Uses the cached polyline (refresh).
- Only with the car within CAR_TOL 10 m of the polyline, the segment's direction within JOIN_DOT of the car's (the
  progress rule as in `join`: a route passing near itself, BACKTRACK; keep its own progress value if sharing is unsafe).
- A leg is BAD when it is longer than LEG_MIN 40 m and Earth's polyline between the leg's two ends departs from it by more
  than LEG_DEV 8 m. The first point not near the car (> 10 m) counts as a leg from the car. A far end not on the
  polyline (> JOIN_TOL) is BAD too when the polyline has left the leg by LEG_DEV within the leg's length.
- From the first bad leg on: Earth's points (every <= 10 m, interpolated) until the local path is back on the polyline
  (a later local point within 8 m, its next leg good), else to the window's length. Good local points are kept as they are.
- Any doubt (no api, no route, the car off the polyline) returns the route untouched. No bad leg: the same table, so
  every map and route without this fault is unchanged.
### B. `common/fearless/roadline.lua` (new, pure): centre replaced points on the sensed road
- `M.centre(pts, surfaceAt, opts)`: across each replaced point, +-12 m every 0.5 m, the run of paved material nearest to the
  point (prefer continuity with the previous point's run); centre and half width from it. Accepted: half width 1.5-8 m, centre
  <= 8 m from the point, sideways step between neighbours <= 2 m per 10 m after smoothing (median of 3). Rejected points are
  interpolated between accepted neighbours; none accepted: the line as it is, no width.
- Paved: the material name contains "asphalt" or "concrete" (case-insensitive). On a dirt or gravel road nothing matches:
  the polyline itself.
### C. GE wiring, `ge/extensions/fearless/main.lua` windowRoute
- After the local points are built, before snapRoute: repair, then centre (the lookups as in M.materialExtents: share the
  material lookup instead of copying it), heights from core_terrain.getTerrainHeight (0 or missing: left to SNAP.heights).
  Replaced points have no node (wps, edgeA/B, junction, lanes nil), and the arrays stay aligned. snapRoute may still snap.
- Keep the result stable between windows (every 0.5 s): the sections cached by their place on the polyline (s, version, frame).
- Cost: lookups within the first 400 m only, <= 2 ms a window; the rest of the line uncentred.
- src fields, logged with `path` and `ai_start_sent`: route_fix = number of replaced points, fix_at = m from the car to the
  first bad leg, fix_w = points centred. A window dump (win_dump) when route_fix appears or goes.
- main.lua is at Lua's 200-local limit: helpers into `M.*`.
### D. The local path jumps to another road (customer 7.12.: "if it just drove on, the route would come back")
- Same log, I-90, four stops "off_road" from 72-111 km/h in 50 s: ge_t 1264.7 (the path hops to the 2.4 m road 8.4 m aside),
  1283.7 (23 m), 1299.4 (13 m), 1311.5 (15 m). The fourth ended in a crash (3062). The car was on its road each time.
- With Earth's route: the car within CAR_TOL of the polyline, and the local path beginning (first 100 m) more than 6 m
  aside of it on another road, is BAD from its first point, short legs too: Earth's line as in A.
- Without a usable Earth route (GE, `M.routeHold`): a new route starting farther from the car than max(hw, 4) + 2 m, or turning back
  (> 120 deg from the car's heading), while the last sent route still has >= 150 m ahead and the car is on it: the
  last one is sent again, cut at the car, for at most 8 s or until 100 m are left; then the new one as today. Never after a new
  destination (the owner's or data mode's) or a reset. Logged: route_hold = {why, d, t}.
### E. No route to trust at all
- A start or a window with a BAD first leg that can be neither repaired nor held: as today (q101, its own package).

## Tests
- farroute: the 534 m leg beside a curving polyline -> replaced, rejoined; a straight motorway leg of 1800 m -> the same table; the
  first point 140 m away; the car 30 m off the polyline -> untouched; a route that crosses itself; no api; a rebase.
- D: a hop to a parallel road 10 m aside with and without Earth's route; a new destination is taken at once; the hold's end.
- roadline: a curved road 3 m off the polyline centred; a parallel road 15 m away ignored; a gap of 2 sections; a dirt road.
- GE (test_ge_route or test_snap): the window sent to the car follows the road; a map without Earth is byte-identical.

## Rules
- Tests ONLY via `tools/run_lua_tests.sh <names>`: test_farroute, test_roadline (new), test_ge_route, test_snap, test_window,
  test_window_chain, test_ge_smoke. Never a bare `luajit`, never `pkill -f`. NOT the full suite.
- No vehicle-side changes (vown.lua). English code and comments, "(q110)". No commit, push or PC sync; not HANDOFF.md / PROGRESS.md.
- About 50 commands. If it clearly needs more, stop after A + B and report.

## Definition of Done
A-D and the tests, named suites green. Report (<= 25 lines): changes (file:line), results, what is left, weak points.
