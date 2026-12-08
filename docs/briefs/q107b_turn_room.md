# q107 B: a sharp turn is judged by the ground, not by the route's nodes

Customer 7.12.: "room to turn should be read from what is really sensed on the road (kerbs, anything bad for the car)".
Phase A (the car's real full-lock curvature, docs/briefs/q109_nn.md D) is separate and fixes only about 6 of 92 parks.

## Facts (7 earth logs of 6.-7.12., 92 turn_room parks)
- legs 58, step 23, height 10, band_miss 1. A place costs ~49 s: 2 restarts, a teleport back, 3 more parks, a teleport past.
- **legs**: path.lua cornerOf refuses the wide arc (cNeed = huge) when its tangent length Lk = tan(th/2) / kMax exceeds
  the leg to the next route node, and that leg is HALVED when the node belongs to a neighbouring corner. Pattern at 5 of 7
  places: a 72-87 deg node, then within 3.5-5 m a chain of 10-13 deg nodes every 2-4 m (a connector curve). Half-leg
  1.8-2.7 m against the needed 3.6-4.8 m. Neither the build window nor the real road is short. Never probed.
- **step**: limit 0.10 m between neighbouring samples, found 0.13-0.18 m, on the OUTERMOST swept line (10 of 14 left, 4
  right), 8 at the straight run before the arc. That line is at the road edge + 0.3 m, outside the wheels' path: a
  kerb or verge lip beside the car, which the body does not touch.
- After a standing restart kMax is the default's 0.27: another arc than the one judged before (phase A fixes that).

## Decision (after the Codex critique 7.12.)
Not inside path.build: a wide arc across the node chain would have to keep the probed band, the anchor, the route <-> arc
length maps and the neighbour's own arc consistent while the window slides. Instead a standing car gets its own line:
**the crawl turn**. A stop and a crawl cost ~8 s, today's place costs ~49 s. Driving the wide arc on the approach can come
later (note: cornerClusters already joins 10-13 deg nodes within 8 m / 16 m, so why cornerList still falls back
to the sharpest node must first be checked with the log's geometry).

## Package 1: pure parts (common/fearless only)
- `common/fearless/turnfit.lua` (new, pure): `fit(pose, pts, o)`: pose {x, y, fx, fy} of the rear axle, pts = the line to
  join (the route's own lane from the corner on, with s), o = {kMax, sMin, sMax, step}. Candidates: straight - arc -
  straight from the pose, tangent to the line at a join point, for join points every 1 m from sMin to sMax; heading
  error at the join <= 3 deg, offset <= 0.1 m; the arc's curvature <= kMax (try the widest first, then kMax), the straight
  before it 0-6 m. Also arc only from the pose, and arc - straight - arc (S) when the join is nearly parallel. Returns a
  list ordered by length, at most 6, each {pts = {{x, y, k, s}}, joinS, kMax}. No globals, no game API.
- `common/fearless/probe.lua` sampleSwept: an optional per point body limit (bl / br beside sl / sr, interpolated the same
  way). A step or slope pair counts with today's limits only when at least one of its samples is inside the body limit;
  a sample exactly at the limit is added so that a kerb just outside does not fail a pair that crosses it. no_ground, the height
  limit dzMax and the obstacle scan stay for every line. Option `crawl`: step 0.16 m and a slope limit that allows it.
  Without the new fields everything is as today. failAt gets: off, body limit, the dz row, x, y, kind (along / across).
## Package 2: wiring in vown.lua
- turnStep, where a turn_room stop would end the run (before turnEnd), standing, once per record and place: fit from the
  real pose with the phase A kMax, probe the candidates one at a time with the body's swept envelope (turnEnv: eL / eR +
  the tracking error 0.15 m) and crawl limits, obstacle scanSwept included, traffic clear as turnLaneClear. All refused: today's
  stop ("crawl_no" with the reasons in the log).
- The accepted line is driven through setDrive and today's tracking with a 2.5 m/s cap; the window may renew meanwhile without
  taking the line; vehicle guard and obstacle braking stay on; st.turnStopS is released at the start; the route's line takes over
  when the rear axle is past the join. A time limit (20 s) and a block end it as today's stop. Log: turn "crawl" start / done /
  abort with the length, radius and time.
- The approach's own turn probe (turnLine / turnStep groundProbe) gets the body limit too, normal step limit.
## Tests
The log's geometry at (-1718,-932) or a copy of it (85 deg node, then 10-13 deg nodes every 2-4 m), kMax 0.2, the car stopped
0.3 m aside and 5 deg askew: driven onto the outgoing lane under the cap; a window renewal during the crawl changes
nothing; a 0.14 m kerb: outside the body passes, under the wheels at normal speed is refused, in the crawl passes (along
and across); a wall at the outer front corner, a ditch in the wheel track, a real dead end: the car stays stopped.
