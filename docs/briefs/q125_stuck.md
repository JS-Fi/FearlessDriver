# q125: the AI gets stuck where there is room (customer 7.12. 20:37, "completely stuck although there was room to drive by")

Log beamng_earth_20261207_201806.jsonl (ee1fa40, Covet turbo, manual box, no ABS, data mode). ge_t 1310.8 is about 20:38:50. Bad marks at 928.4 and 1225.3.
From 917 to 1307 the car hardly drove: five recoveries in a row. Three separate faults, in the order to fix:

A. It cannot start uphill on dirt in 2nd gear. 1276-1305: slope about 8 %, gear 2, throttle 0.5-0.94, 780-860 rpm, speed 0 for 30 s; the owner then took over, 1st
   gear and full throttle, and it drove off at once (6.5 m/s in 2.5 s). Same at 1104 (gear 2, 806 rpm, dir z 0.1) inside 1064-1155, though there the planned speed was about 0
   as well: find out what held the plan at 0-1 m/s there (mode "drive", lim "none", line "centre" / "lane", edge_unclear, sight_gate, "window" aim jumps of 8-22 m).
   gear.lua launchGear: LAUNCH_LOOSE 2, learned DIRT_DUSTY 3 (n 15), DIRT 2; launchLearn only moves up on wheelspin. Wanted: uphill start in 1st; a start that
   does not move the car (throttle up, low rpm, no wheelspin, about 1 s) drops a gear at once and teaches the profile a lower launch gear.
B. Behind a standing car on an asphalt two-way road (hw 3.3), 920-1022: the pull-out was refused 200+ times for "sight" (118 m seen, 224 m asked from standstill; the
   ray stops 0.14 m under its target: a crest), then "anchor" from 4.3 m behind it. No oncoming car for most of it; some went by at 983, 1001, 1019. Wanted: after a short wait
   (about 3-5 s) with no oncoming car the car goes, at full acceleration, with the sight it has, if a car at the road's usual speed could still brake or the pass
   is over in time; it may edge out first to see more. Never stand forever behind a standing car with an empty lane beside it. 4 m behind it must still find a way out
   (full lock, or back up a little).
C. The narrow dirt road (map hw 1.8), 1206-1270: it stops for oncoming cars that stop too (24760, then 24950 and 24837 queued), each time it wants to go another one is
   "made" (narrow_stop why room, room 0.14-2.2, need 1.9-2.5), backoff refused (no_way:no_ground). The customer saw room beside the road. Find out how wide the ground really is
   there (edge, mats, probe rows: what was known, what was not used: strip false, rcl "loose") and let the car use level ground beside a narrow road at walking speed
   instead of standing. After about 5 s of mutual standing it must try: edge by at 1-2 m/s on the loose side with the real body gap.

Also 1028-1055: after the recovery the car was put facing a junction turn it could not take (turn kMax 0.25, "parked: stopped" three times). Only report why.

## State 7.12. 21:15: A and B's sight part done (44097b8, f5bfb33). Left:
D. 4.3 m behind a standing car (960-1022): every pull-out rejected "edge" (corner swing 3.91 m against an allowance of 3.8; simulated: 4.5 m behind a car at
   offset 1.2 or 1.65, rejects at s 10.5, lat -4.4 to -4.5 against 3.6; offset 2.0 passes). cons.lua validate, allowance ~905. Decision: BACK UP. After about 3 s of only "edge" /
   "anchor" / "moved" refusals behind a standing car of our direction, with nothing close behind, the car reverses 3-5 m straight (VEH.backoffStep's machinery, today
   for face-offs only) and plans again. When something stands close behind it, full lock at crawl speed within the road's width. No wider allowance on unchecked ground.
C. The narrow dirt road: narrow_stop "made" shows he 1.8 (map half width), rb 0.75, fl true, strip false, cp nil, rcl "loose", room 0.14-2.2 against need 1.9-2.5. The own side's room
   ends at the map's width: loose ground beside it was never accepted as a strip. Continue in VEH.narrowTerms (~8741), narrowSpan, the strip acceptance in edge.lua / matext.lua.
   Decision: level ground proved by the edge probe's rays (no drop, no post), whatever its material, counts at walking speed (2.5 m/s) to 1.5 m beyond the map's edge.
   After about 5 s of mutual standing the car edges by at 1-2 m/s with the real body gap, at least 0.15 m.

## State 7.12. 22:05: D done (branch q122b, back-off "stuck" after 3 s, 5 m straight back). C still open:
Simulated with hw 1.8 and a stopped oncoming car 2 m ahead: cons.validate "edge" (swing 4.39 m against 3.68; shoulderMax from the probe's side range, about hw + 2.1). With a walking-speed
allowance (2.5 m/s, 1.5 m beyond hw) "edge" goes but evader commitOrReplan (~1250) says "moved"; why is not found. In the log also Rs "no_ground": the swept probe met missing or
uneven ground. squeezeHardRoom is capped by the map's hw. Boxed in from behind behind a standing car: no way out yet.
