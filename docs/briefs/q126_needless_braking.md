# q126: the owner's five "bad" marks of 7.12. 22:20-22:28 (needless braking and swerving)

Log `beamng_earth_20261207_221929.jsonl` (mod a7aeec2). Viewer: scratchpad/mk.py <log> <t0> <t1> <step>.

| ge_t | What happened | State |
|---|---|---|
| 100-109 | a respawned car read with its old velocity: "oncoming" on a motorway, line to the centre; then a map edge flip (q128): 53 -> 21 m/s | 2d3f123 (first part) |
| 415 | a gap pass of a platoon turned back between two passed cars, no oncoming car | 2d3f123, passStretch for gap passes |
| 433 | back from a pass, lane_slow "late" 40 -> 23 m/s for a car 157 m away | 2d3f123, room counts for 6 s after a pass |
| 491 | brakes for the next lead 230 m ahead before any pass decision | 2d3f123, runHold for a new lead |
| 513 | oncoming car respawned 270 m ahead: a right abort; then lane_slow to 6 m/s behind a lead at 20 | 2d3f123, not under the lead's speed |

Respawned cars (43 of 193 leads first seen over 120 m away): the old velocity for a sample or two, 0 rising to ~9 m/s over
0.6-0.8 s, then 10-26 m/s at once. fearless/traffic SPAWN_*.

# q128 (open): map edge flips at motorway junctions

- ge_t 103.8-106.7: edge_lanes "++" -> "+" (the ramp's edge) -> "++", half-width 4 -> 2.74 -> 3.91, the window's bounds jump
  2.5 m, lat_err 2.3 m, 38 -> 22 m/s. ge main.lua:911 takes the snapped edge's node radii without hysteresis.
- ge_t 257.9-262.9: window rebuilds, the route falls back to kind "line" (snap_why short / start): 56 -> 42 -> 31 m/s.
- q128 diagnosis, ge_t 103.8-106.7 (log beamng_earth_20261207_221929): the path events show the first map edge of the window
  going "++" (one-way, 2 lanes) -> "+" at 104.13 -> "++" again at 106.16 (the car drove straight on, 38 -> 23 m/s over
  those 2 s, so the "+" edge was ~60-100 m long) with way_l/way_r 1 -> 0 / 0 -> 3. The window's points take hw from the
  map node radii and lf/lb from the edge lanes with no memory (main.lua snapRoute / windowRoute), so the bounds jumped 2.4 m
  (bnd_l -1.64 -> 0.75), edge_ok went to 0 and then 87 -> 11 m ahead (a narrow place that stayed put while the car closed
  on it), evade "edge_allow 2.74", and the curve limit braked. Not at the car alone: the narrow edge sat ahead in every
  window, it only became the window's first edge as the car came up to it. The log has no per-point window data (win_dump is
  only written at 107 and 259), so the exact node radii are not recoverable; the fix keys on the lanes/hw pattern seen.
- q128 fix 1: fearless/window bridgeNarrow (called in GE buildWindow before the cut): a run of one-way edges narrower than the
  one after it, shorter than NARROW_MAX = 150 m, preceded by an edge as wide (or by the car), takes the wide lanes and at
  least the narrower neighbour's half width. A narrowing held over more than 150 m, or running to the window's end, a ramp
  that does not rejoin, and any two-way road are untouched.
- q128 diagnosis, ge_t 257.9-262.9 (NOT fixed): map_update at 256.84 and 262.08; the path's map nodes run out ahead of the car
  at 56 m/s (wp_n 4 -> 2 -> 0, hw_n 7 -> 3, window len 790 -> 696 -> 591 -> 501 -> 383 m: the loaded graph ends ~500 m ahead and
  Earth streams the next tiles in 5 s steps). The brake (lim=curve, 56 -> 40 m/s) starts at 258.2 while the window is still
  "snapped" with a 3-point chain, i.e. the window's far part turned into Earth's raw OSRM line (its own geometry, join-shifted)
  and its curvature gave the limit; then the snap fell to "line" (snap_why short at 259.4, start 261.4: findBestRoad of the car gives
  no road agreeing with the route there, MIN_LEN_KEEP 15 m). M.hold does not cover this: it only fires when the new window
  jumps away ("aside" / "back"), and these windows follow the same road. The cure is not small (keep the last snapped chain's
  nodes through a map update/short graph, or a width/lane memory for line windows): left for its own task. Evidence needed
  next: a win_dump per window around a map_update at speed, to see the window's own curvature.
- ge_t 99.7-101.6: a lane change line 2.3-2.6 times too sharp while the route had a diverge kink 60-90 m ahead: 53 -> 46 m/s.
- ge_t 168.4-170.6: three lane picks in 2.2 s (1 -> 2 -> 3 -> back): 39 -> 30 m/s.
- Idea: on a motorway hold the edge, lanes and width the car drives on until the new edge has held for some distance (as
  M.hold does for the route); no new lane pick before the last is done, unless a car is in the way.

Others seen: 362 an oncoming car overtaking in our lane (46 -> 16 m/s; a dodge to the shoulder would do, q120 / q124); 115 a
traffic car swerved round a standing one into our lane (contact, accepted).
