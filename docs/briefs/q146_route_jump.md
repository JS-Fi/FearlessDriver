# q146 - data mode: a forward recovery must not leave Earth's route

## Problem (owner, 13.12., follow-up of q144)
After 0.4.31 the route still jumped sometimes. The owner: "if I put the car back on the road myself with vehicle
recovery, and no farther than needed, the route usually does not jump."

## Evidence (log beamng_earth_20261213_114140.jsonl, mod 0.4.31, Earth, goal 60.493 / 26.716)
Backward resets are fine (every one logs `route_keep kept`, remaining stays ~75.2 km). The jump chain:
- ge_t 2486-2492: two `obstacle` retries at (3235.9, 2091.3), remaining 75190.
- 2499.0 `teleport` obstacle, dir **forward**, 192.7 m to (3100.2, 1954.6) (a repeat at the place). `routeAhead` found
  the pose on the route, but the route's last point (Earth's far feed point) has NO node name: `fwdGoal` = nil, and
  `self.dest` was nil too (all earlier recoveries were q144 "kept"), so `fwdDest` = nil.
- 2502.1 `destination recovered` has no `same` field = `setDestination(nil)` = a RANDOM node 400-4000 m away
  (dist_to_goal 2556 -> 1339 m, i.e. a different goal than Earth's feed). The route event still shows the old 75466
  (a poll of the run start, Earth had not reacted yet).
- 2504-2507: the AI follows the random node's route, not Earth's: heading (-0.73,-0.68) -> (0.76,-0.64), a right turn
  of ~100 deg away from the route, hits something at 2507 (damage 8.1), parks at (3114, 1937.5).
- By 2508 the game route is Earth's feed again (dist_to_goal 2792), and at 2512.9 (the `stopped` retry = run start
  poll) Earth's remaining is **88355 (+12.9 km)**: Earth replanned from the car's pose AND heading (the car stands
  off the route facing the other way; `gps.lua` requestRoute sends the compass bearing of the car), a loop.
- 2528.2 second forward teleport (240.7 m): `fwdGoal` nil again, `self.dest` = the random node of 2502 -> `same`
  true: that old random node was set AGAIN as the destination (`route_back` x3), remaining 88100 stays on the detour.
- The same random destination also happened at ge_t 648 (forward, 230.9 m) and passed only by luck (the random node
  happened to lie along the route; dist_to_goal 993 then 107237 at 657, no jump).

## Root cause
q144 made the BACKWARD recovery remember the route's goal, but the FORWARD recovery still passed only
`fwdGoal or self.dest` to `setDestination(keep)`. For an Earth route `fwdGoal` (the last path point's node name) is
nil and `self.dest` is nil or a stale random node, so the first run after the jump was sent to a random node (or
the old one), which turned the car off Earth's route; Earth then replanned from the wrong pose/heading.

Retries (`stopped`/`obstacle`) do NOT replan: `D:retry` only calls `startRun`, no destination is set. Their `route`
`why=run` events are only the poll at run start; they show Earth's value, they do not cause it.

## Fix (datamode.lua `D:recover`)
A forward recovery reads the route's goal like a backward one (`env.routeGoal()` before the release) and sets
`self.keep = {goal, pose}` with `fwdDest = nil`; the same `D:keepGoal` then decides after the settle:
route still there and the pose (from `routeAhead`: on the route) within `KEEP_MATCH_M` -> `route_keep kept` (nothing is
set, Earth's feed owns it); dropped by the release -> the original goal POSITION is set (`route_keep goal`); never a
node name or a random node. Without goal capability or goal memory the old `fwdGoal or self.dest` stays.
`route_keep` events now also appear for forward recoveries.

## Tests (tests/lua/test_datamode.lua)
`datamode q146`: forward keeps the route (no setDestination/setGoal, `route_keep kept`, `fwdDest` nil); forward with a
dropped route sets exactly the goal position and no node. Both fail on 0.4.32.

## Risks
- The remembered goal is the planned path's LAST point (Earth's far feed point, up to ~1.4 km ahead), not the real
  Earth goal; if the route is dropped, Earth's feed retargets over it (as with q144).
- The exact Earth trigger of the replan is not in our log (Earth's `routeVersion` is only seen via route_source).
  The chain above fits `gps.lua`: replan on >120 m off route or backtracking, bearing taken from the car.
