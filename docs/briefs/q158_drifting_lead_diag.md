# Diagnosis: lead/obstacle track dropped, then speed up (mod 0.4.33 logs; main = 5549981c / 0.4.36)

## Case A  beamng_earth_20261213_172731.jsonl  ge_t 1424-1429  (rear-end, crash 1428.65 at ~24 m/s)
Cars 25134 and 25676 are NOT plain standing leads. tr_car shows both creeping at 0.5-1.9 m/s and drifting
sideways across the road: 25134 d 3.34 -> 2.75 -> 2.40 -> 1.67 -> 0.66 (1424.05 .. 1428.33), ego d -1.2..-2.5, class
"lead" (dir same) until 1428.33, then "crossing" (heading > 35 deg, traffic.lua classOf cs<LEAD_COS).
Timeline (ego v / pedals):
- 1423.17 cross yield to 25676 (tIn 3.78, v 40). 1423.95 brake 0.64 (v 40).
- 1424.05 cross "release" (yield dropped, 25676 left the prediction for a round). 1424.18 lane_entry maneuver, target 25676.
- 1424.25 lead NEW 25134 gap 131, vl 0.13; cross "late" 25676 (tAin 0: too late to stop = no stop); veh_guard brake.
- 1424.48 lead "hold" (clearance 0.86 m), veh_guard release; 1424.42 line full->centre solve_fail, lane_slow solve_fail.
- 1424.90 line value "lane" why traffic id 25134 meet 112 + maneuver line_other aim_jump 2.68; 1424.93 lead GONE (no
  "free"/"meet" hold-release event) -> v 33 -> thr 1.0, v rises 32 -> 34 m/s for 2.4 s with both cars 100 -> 20 m ahead.
- 1427.38 veh_guard brake tc 0.98 (v 34.4) for 25676, brk 1.0; 1427.91 lead NEW 25134 gap 14.45 (v 30);
  1428.33 25134 class -> crossing, lead GONE; 1428.43 lead new gap 0.65; 1428.56 gone; 1428.65 crash (v 24).
Why the track dropped (two independent mechanisms):
1. 1424.93 (and the 100 m-> 20 m blindness): lane pick says "way through".  VEH.laneLeads (vown.lua:3020) asks
   LP.lead (common/fearless/lanepick.lua:367) per car; a car not "beside" the picked lane centre by its CURRENT d
   (lanepick.lua:95 beside, clearTime==0) returns "skip" -> leadStop skip[id]="pass" (guard.lua:933 sk=="pass"
   overrides the P7 hold, vown.lua:1983-2061). Car d from VEH.lanePickCars (vown.lua:2898) is the snapshot d; its
   lateral velocity (0.4 -> 1 m/s toward the own lane, accelerating) and heading are ignored. VEH.laneGuardSkip
   (vown.lua:3038) additionally removes the same cars from the vehicle guard when > LANE_GUARD_T=1.2 s away, so the
   only remaining brake is the guard's curtain at tc ~1 s (1427.38, 40 m at 34 m/s; stop needs ~80 m).
   The line change at 1424.90 (lane line, 2.7 m jump) is just the lane pick's consequence; nothing owned the car.
2. 1428.33: class flip lead -> crossing (cosPsi < cos35 deg). LEADS = {lead, stopped, parked} (guard.lua:~931);
   "crossing" is the cross.lua zone planner's, which saw "late" (tIn 0) = no stop. Class flapping lead<->crossing
   gives gone/new/gone at 1428.33/.43/.56. A slow car in/at the ego corridor is lead for neither.
Why braking never held: with the lead gone nothing is left but (a) cross yield, which flickered (release 1424.05,
then "late"), (b) guard late brake. No memory of "a slow/creeping car was ahead in/near the corridor".
Status in main: the cross flicker (25676) is q157 (69d856d3, 0.4.35, cross.lua GONE_HOLD_S=1, SLOW_V=3; its test
mentions this exact 1424 s drive). The LEAD side (lane skip by snapshot d, guard skip >1.2 s, lead<->crossing class
flip) is unchanged in main: lanepick.lua/guard.lua/traffic.lua diffs since 0.4.33 are unrelated (STILL_V const,
calm-side clause, FOLLOW_T_MAX).

## Case B  beamng_earth_20261213_170757.jsonl  ge_t 157-168  (damage 27k at 167.15, v 20 -> 2 in 0.2 s)
Static scan (vobstacle.lua scan / obstacle.lua M.update): ray hits cluster; "confirmed" needs 2 distinct scan
times in 0.5 s; confirmed cluster in the every-frame range lives only expire=1 s without a hit (M.life, obstacle.lua:
~164; HOLD_S=3 only beyond nearEnd). Corridor = path +- (halfWidth+0.3 m) (vobstacle.lua:80, 345).
Timeline: 157.86 first hit (-660,-927) d 264; 159.55 hit (-664.7,-933.9, z 12.35) lat 0.05 d 190 (hits 1, never
confirmed); 160.84 "lost" (hits 4, cluster (-656.5,-924.9, z 14.24) lat -1.03 d 126); 161.21 another single hit at
(-664.9,-933.7); 161.87 evade reject "long" (obstacle_sample, outcome lost); 163.09 cluster confirmed (-657.4,-924.6) d 49
lat -1.0 -> evade probe; 163.62 evade reject "long" (FINAL: "the stop plan stays", evader.lua:1543); v 26 -> 15 braking
brk 0.8-1.0. 164.455 line full->lane why traffic, maneuver line_other aim_jump 1.42 (path moved right, ego d 1.46);
164.62 obstacle "lost" (hits 4, lat -1.11, d 19.9) and evade probe id 6 reject "unseen" (FINAL) in the same frame;
v 10 (coasting), 165.28 new single hit d 18; 165.45 "lost" again (d 12.9, lat -0.94); 165.53 thr 1.0 (cross yield to
25571, stopped car at d -1.7, ego d +1.8); 165.73 lane_entry maneuver (why traffic); 165.86 cross release + meet
skip "wide" 25571; v 7.5 -> 20 at 166.9; 166.71 hit d 0.58 lat -1.15 (z 11.55); 167.15 crash at (-664.7,-932.8).
Why the track dropped: the clusters in the (-657..-661,-924..-928, z 14.2) group are at lat -0.9..-1.15, i.e. exactly on
the edge of the scanned corridor (0.93+0.3 = 1.23 m) and are probably stopped car 25571 (traffic: class stopped/crossing,
v 0.1-1.5, d -1.7, ego d +1.5..2.3, z matches). After the 164.455 line move to the right the cluster leaves the corridor:
no hits for >1 s => "lost" (legitimate for the car, ~2 m clearance). "unseen" is evader leave() when probe.own==false
(cell map shows nothing at the hit: map untrusted) and is FINAL = the obstacle id is rejected with no stop plan for it.
Why speed rose: lost at 165.45 -> st.obsStopS nil (vown.lua:780/4618 obstacle limit gone) -> throttle; cross yield for
25571 released 165.86; lane_entry only replaces the path. Nothing remembers a lost confirmed cluster.
OPEN / not proven: what the ego hit at (-664.7,-932.8). The crash spot equals three UNCONFIRMED single hits
(159.55, 161.21 at d 190 / 124, lat ~0, z 12.1-12.35 i.e. ~2 m below ego z 14.3, so maybe ground/under-bridge false
hits, maybe a real object; hits only logged for new clusters, near-range hits are absent from the log). ge scans only static
geometry (castRay), so a vehicle/dynamic prop would be invisible to it; 25571 lies ~10 m behind the crash point in world
coordinates. Needs a replay / next log with the contact id (see proposal 3).

## Minimal fixes (describe only)
A1. lane skip: in VEH.lanePickCars (vown.lua:2898) widen car.hw by the car's sideways drift over the change horizon
    (|v_lat| * T, v_lat = tr.vx/vy projected on the lane normal, or d change per s from tr history), and never "skip" a
    car with v < ~3 m/s whose |v_lat| toward the own corridor > 0.2 m/s; same widening in laneGuardSkip (vown.lua:3038,
    LANE_GUARD_T) so the guard still sweeps it from range.
A2. lead class: let guard.leadStop/LEADS include "crossing" cars with speed < ~3 m/s (or hysteresis in traffic.classOf: keep
    "lead" for ~1 s / widen LEAD_DEG when v < 3) so the lead does not flap lead<->crossing next to the corridor.
A3. memory of a lost confirmed obstacle ahead (Case B): when a confirmed static cluster ends as "lost" with d < ~60 m and
    clear sight (no path change/pass owning it), keep a ghost stop for ~2-3 s (or until the car's front is past it by its
    s), so a path move or corridor-edge flicker cannot clear the obstacle limit while the car is still short of it; also
    scan the whole body length beside it (lat band + 0.5 m) while a lane_entry/line_other is in progress.
A4. (diagnostics) log the contact: nearest cluster/track id and distance at the crash event.
Tests (tests/lua, shape of test_vown_cross.lua: newGame + FT.install scripted cars + run(o) with FT.touching):
- A: route with lanes "-+", laneCar-like car in the far lane d=+3.3 creeping toward the own lane at 0.8 m/s, speed 1 m/s
  heading ~25 deg, own car 35 m/s from 400 m: assert no contact and vMax stays < ~25 m/s once car < 150 m (today it
  accelerates and the first guard brake is tc ~1 s). Second: same car flipping heading across 35 deg -> lead id stable.
- B: fake_rays static box at lat -1.0 (corridor edge) 60 m ahead, then force a line_other 1.4 m away; assert obsStopS persists
  (or v does not rise above the stop envelope) until the box is passed.
