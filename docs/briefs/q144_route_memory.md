# q144 - data mode remembers the route across a backward reset

## Problem (owner, 13.12.)
After a data-mode backward reset the Earth route "jumps". Root cause (logs, no planner involved): the backward
recovery ends with `destination("recovered")` -> `setDestination(nil)` = a RANDOM node 400-4000 m ahead, replacing the
owner's long Earth route (one log: 67 km -> 90 km to the goal after Earth replanned the detour).

## Fix (v2 after the Codex review: the goal, not a rebuilt node list)
The first version (e9d38986) rebuilt the route from its named nodes (`setPath(list)`). Codex found 6 Serious
problems with that (nearest-NODE matching, the heading filter dropping the goal, the 80-node cap letting the planner
re-plan freely, a stale memory, retries copying a random route, Earth's exact end point lost). It is gone. Now:
- Before the release/teleport of a BACKWARD recovery datamode reads the route's GOAL: `env.routeGoal()` = last
  route point (Earth's end point included) {pos, wp, stamp = routeStamp, key = destKey}. Memory `self.keep`.
- After the settle (`D:keepGoal`):
  1. another destination now (`env.destKey()` differs from the remembered key) -> LEAVE IT ALONE, `route_keep kept/changed`;
  2. a route exists: other goal (stamp differs) -> left alone (`kept/other_goal`); same goal and the teleport pose is on
     it (`env.routeOff(pos, KEEP_BEHIND_M)`: distance to the route's SEGMENTS, also up to 70 m behind its first point,
     <= KEEP_MATCH_M 20) -> nothing is touched, no setPath (`kept`, off); same goal but pose off it -> set the goal;
  3. no route (the release dropped it) -> `env.setGoal(pos)` = `core_groundMarkers.setPath(vec3 goal)` (a position
     is accepted, api-notes 4b), `route_keep goal` (reason dropped | off_route); the planner plans from the car
     (30 m back, same road, facing forward) to the same goal;
  4. no goal memory / refused set -> the old random destination, `route_keep fallback` (reason no_route | set_failed).
- Lifetime: `route_back` and other retries of the SAME recovery set the goal again (never the random node; key updated
  after each set); cleared on cancel (owner takeover / menu destination), clearPositions (Earth rebase), arrival,
  give-up, a new recovery, and when the run drives.
- Forward recovery: the fresh `fwdGoal` (the current route's goal) now beats the possibly stale `self.dest`.
- `destination` event `route` = "kept" | "goal" (was true).

## How each Codex Serious is resolved
1 matching by nearest node / bend heading: moot, no node list; the pose test uses route SEGMENTS (`routeOff`).
2 heading filter dropped the goal: moot, the goal is always the original last point.
3 80-node cap: moot, no list. 4 stale memory / rebase: key check + stamp check, clearPositions clears it.
5 route_back retries and stale `self.dest`: retries use the goal; `fwdGoal or self.dest`.
6 Earth's exact end point / overwriting Earth's route: the position goal is the route's real last point; a
  route that is still there is not touched, so Earth's own feed stays the owner.

## Risks
- `setPath(vec3)` after a long Earth route: the game plans over its own navgraph from the car to the nearest road
  to that point; Earth may feed its own window later and override (the aim anyway).
- `endWP` format is assumed (string or {x, y}); without it the key check is skipped and only the stamp check works.
- Earth's window moves, so the stamp changes as the car drives: then the route counts as "another goal" and is left alone.

## Tests (tests/lua/test_datamode.lua)
fake env records every setGoal position: route there + on it (no call), dropped (goal position exactly), off route,
other goal, no memory / refused (random), destination changed, rebase, route_back retry (goal twice, never random),
takeover and arrival; forward recovery prefers the fresh goal. GE: routeGoal/destKey/routeOff/setGoal glue
and the box game (only positions are ever set, the route ends at the original goal).
