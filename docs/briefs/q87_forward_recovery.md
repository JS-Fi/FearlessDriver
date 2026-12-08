# q87 — data mode: recover forward past a broken road

Repo root (main). Customer, game test of 0.4.20 on 6.12. at 16:38: an Earth road was cut (bad generation). The data
mode's recovery teleports the car back (>= BACK_M behind, newest point of its own earlier driving) and starts a run to a
NEW random destination; the new route went through the same break, so the car came back to the same place again and
again until the mode gave up (MAX_RECOVERIES). Customer's decision: when it keeps failing at the same place, move the
car ~200 m FORWARD along its route past the problem and continue the SAME route.

## Files
- `mod/fearless_driver/lua/common/fearless/datamode.lua` — the state machine (pure logic, env of closures).
- `mod/fearless_driver/lua/ge/extensions/fearless/main.lua` — `M.dm.*` env (see `dm.instance()` ~2130: `teleport`,
  `occupied`, `routeBack`, `hasRoute = routePath() ~= nil`, `setDestination`). Look at how `dm.routeBack` and
  `dm.teleport` build and validate a pose; the forward version must reuse that validation (ground found, a road point,
  not occupied by another car, facing the route's direction).
- Tests: `tests/lua/test_datamode.lua` (fake env) and whatever GE test covers `dm.routeBack`/`dm.teleport`
  (grep tests/lua for routeBack).

## Behaviour
1. A recovery (why stuck / park / start failures — NOT damage) whose problem position is within SAME_PLACE_M of an
   earlier recovery's problem position in the current WINDOW_S is a "repeat". New CFG: `FORWARD_M = 200`.
2. On a repeat, and when the run had a route (`hasRoute`), ask the env for a forward pose: `env.routeAhead(pos, FORWARD_M)`
   → a pose on the current route at least FORWARD_M (try FORWARD_M, then +50 m steps up to ~400 m) along the route
   beyond the route point nearest to `pos`, validated like the backward pose. The route must be captured before the run
   is released (release may drop it) — check the order in `D:recover`.
3. If a forward pose is found: log `teleport` with `dir = "forward"` and the distance, teleport (repairs the car), settle
   SETTLE_S, then start a run to the SAME destination as before (not a new random one). Keep the destination in the
   state machine when the run starts so it can be reused.
4. If not (no route, route ends < FORWARD_M ahead → use the destination as goal instead: then pick a new destination as
   today; or no valid point): fall back to today's backward recovery unchanged.
5. Damage recoveries, the first recovery at a place, MAX_RECOVERIES / give-up, owner overrides: unchanged.
6. Backward recoveries log `dir = "back"` too, so the log shows which way each went.

## Rules
- English code/comments; no AI attribution. GE main.lua is at Lua's 200 top-level local limit: new helpers go into
  `M.dm.*`, no new top-level locals. datamode.lua may add locals if it is far from the limit (check).
- Tests ONLY via `tools/run_lua_tests.sh <names>` — never bare `luajit`, never `pkill -f`. Run `test_datamode` and the GE
  tests you touch (and `test_ge_smoke`). Do NOT run the full suite (the senior runs it). Filter output.
- Do not touch vehicle-side driving code. Do not commit.
- Budget ~50 tool calls; if it clearly needs more, stop and report what is left.

## Definition of Done
Tests: (a) second recovery at the same place with a route → forward pose used, `dir = "forward"`, run restarts to the
same destination; (b) first recovery → backward as before; (c) repeat but no forward pose → backward + new destination;
(d) damage repeat → backward; (e) GE `routeAhead` returns a pose ~FORWARD_M along a straight test route and nil past the
route's end. Named suites green. Report: changes (file:line), tests, results, anything left.
