# Lane-change sharpness diagnosis (log beamng_earth_20261213_220832.jsonl, level 150, mod 0.4.36)
Scripts/data: an.py, cl.py, tl.py, rows.json (per maneuver), clusters.json (71 merged lateral events).

## Method
93 maneuver rows merged into 71 lateral events (overlap <0.8 s). Per event from state rows (~24 Hz): ay = acc_local[1]
(lateral; vel_local x = forward), excursion = max|ay - median ay in the 1.5 s before|, jerk = max |dAy|/0.2 s, yaw swing,
tracking error (plan.lat_err), steering rate, rear slip beta_r. NB maneuver.lat_peak is a lateral ACCELERATION (m/s^2, 0.1 s diff of
world velocity), not metres; aim_jump (m) is the pursuit-point step at the switch.

## Headline
Median excursion 5.1 m/s^2 (design ceiling LANE_ALAT = 4); 36/71 events >5, 15/71 >8, worst 14.5 m/s^2 (jerk ~50 m/s^3).
Ay REVERSES sign within ~0.7 s (e.g. -10 -> +6): a ringing/overshoot response, not a single smooth arc.
Groups (median excursion / n): lane_entry stopped 12.6/1; lane_entry crossing 6.3/3; pass_out 5.7/19 (max 12.3);
lane_entry sight_gate 5.3/8 (max 13.9); lane_entry oncoming UNBLENDED 5.1/13; lane_entry lead 3.4/17 (max 14.5);
lane_entry oncoming BLENDED (curvature limit on) 2.6/7 (max 5.1)  <- the only kind that is calm.
v>=40: median 3.5; v<40: 5.2 (sharpness is NOT only a high-speed effect; pass_out at 11-23 m/s is among the worst).
Comfortable reference: 3.5 m in >=3 s => half-cosine peak a = (h/2)(pi/T)^2 = 1.9 m/s^2, jerk ~2-3 m/s^3.

## 10 sharpest events (ge_t, kind:why, v, ay excursion, jerk, yaw swing, max |lat_err|, steer rate/s, beta deg, aim_jump)
340.8 lane_entry:lead      46.8  14.5  49 .71 1.05 .54 4.3 .37
519.5 lane_entry:sight_gate+oncoming 32.9 13.9 54 .72 .91 .68 4.4 .75
657.3 lane_entry:stopped   31.5  12.6  47 1.40 1.46 1.75 6.4 1.15
330.7 pass_out:pass_start  49.0  12.3  61 .48 1.43 .74 4.7 .96
145.2 lane_entry:lead      30.5  11.9  36 .64 .54 .71 2.0 .68
450.9 lane_entry:oncoming  45.6  11.9  45 .89 1.86 2.10 7.5 .93  (no blend: urgent / ttc short)
506.5 lane_entry:crossing+lead 57.8 11.8 52 .53 1.74 .44 2.3 1.05
132.5 pass_out:pass_start  23.5  11.4  51 1.16 1.42 8.76 3.5 2.50 (steering step +0.06 -> -0.39 in one 0.12 s frame; log steer_rate_peak 16.4/s)
267.9 lane_entry:lead      45.9  11.1  55 .89 2.71 1.11 6.3 .26
385.3 line_other:window+pass_back:clear 46.1 10.9 33 .47 .38 .40 2.1 .59

## Three timelines (abridged)
### 519.3-525 lane_entry sight_gate -> oncoming, 33-39 m/s (line target flip-flops lane->full->lane in 1.7 s)
519.46 line=lane (sight_gate)  steer .08 ay -2
519.85 steer .134 yaw -.23 ay -4.8 lat_err -.31 bnd_l 0.98
520.04 line=full ('clear')  bound jumps back to 2.01 (target reverses)
520.10 steer .136 yaw -.29 ay -8.2 beta -3.1
520.32 steer .068 yaw -.37 ay -10.2 lat_err -.89 beta -4.2 (steering already unwinding, car still rotating)
520.57 steer -.025 ay -8.1
520.85 steer -.086 yaw +.25 ay +2.8
521.09 steer -.037 yaw +.22 ay +6.3 (overshoot back)
521.14 line=lane again (traffic/oncoming) maneuver closes: aim_jump .75, lat_peak 10.4
521.3+ settles, ay -2..-4 (road curve)
Kind: lane_entry whose target changed three times (lane / full / lane), each flip a new lateral step; no aim blend (blend_t 0).
### 657.1-662.5 lane_entry stopped lead at 205 m, 45 -> 25 m/s braking while steering
657.33 line=lane (traffic, stopped car at 205 m)  braking (lim vehicle)
657.9 steer .20 lat_err -.43 -> 658.16 steer .214 yaw -.25 ay -5.6 lat_err -1.03
658.38 yaw -.33 ay -7.5 lat_err -1.40 (path outran car by 1.4 m)  trk_why slide
658.67 steer -.19 ay -3.7; 659.16 yaw +.32 ay +4.3; 659.38 yaw +.49 ay +8.5 beta +5.6
659.9 yaw -.38 ay -5.2; 660.16 ay -7.2; 660.88 yaw -.24 ay -5.3; 661.15 ay -6.1  (damped ringing ~4 s, 3 sign changes)
Kind: lane_entry (stopped) triggered ~200 m before the car, but the 1.8 m lane shift is executed with the car decelerating hard (slip, ABS-like slide column).
### 132.5-138.5 pass_out at 11.6 m/s (pass decided at 9 m behind a 14 m/s car, 12 retries)
132.42 steer +.057 lat_err 0
132.55 steer -.391 (one frame) lat_err .66  trk_why man
132.71 yaw +.456 ay +7.3; 132.80 yaw .51 ay 6.0
133.2-134.1 steer back +.13, yaw -.3..-.4 ay -3..-6 while v rises 12 -> 19 (power) and lat_err 1.3 -> .2
Plan itself needed a_need = 0.038 m/s^2 (2 m over 40 m): the sharpness is the step in tracking error (path starts 0.66 m beside the car,
aim_jump 2.5 m, trackCorrection + pursuit at 11 m/s), not the geometry.

## Where the profile/duration comes from (code)
- line.lua:217-230, 701-730: lane entry slide, slope <= laneSlope(h,v)=max(min(1/6, sqrt(LANE_ALAT*h/(2v^2))), BOUND_SLOPE=1/15 (line.lua:121))...
  NB the max(cap, BOUND_SLOPE) floor means at v>~20 m/s for h~2-3.5 m the floor (1/15) beats the LANE_ALAT cap (1:26 at 45 m/s) and
  implies >4 m/s^2 (h=2, slope 1/15: k = 2 slope^2/h = 0.0044 -> 9 m/s^2 at 45 m/s). Check: applyEntry clamps slope to [BOUND_SLOPE, laneSlope] (line.lua:~801).
- lanepick.lua:31 ALAT=4 ("4 m in about 2 s"), vown.lua:2938 laneA(v)=min(LP.ALAT, 0.9*limit) (change-planner's lateral accel, grip-based, not level-based).
- vown.lua:7538-7539: LANE_ENTRY_LIMIT_MAX=3 s, LANE_ENTRY_LAT=2.45 m/s^2: aim blend with kCmd cap = 2.45/v^2 (vown.lua:4566-4569),
  set in VEH.jumpCheck (vown.lua:7647-7700) ONLY for (lane_entry & why=="oncoming") or pass_back, and only if not urgent, ttc0>=3 s and
  laneEntryLimitFits (no bend needing >2.45 m/s^2 in the next v*T+lookahead m). Everything else: no blend:
  lane_entry lead explicitly excluded (vown.lua:7673 "leadEntry"), evade excluded (7674), VEH.AIM_BLEND_OTHER=false (7541) disables the
  general blend (BLEND_SHARE .35 / BLEND_MAX 1.5 s) for sight_gate, stopped, crossing, pass_out, line_other.
  Log proof: blend_t>0 only on 8 of 93 maneuvers; those have median excursion 2.6 vs 5.1-14 for the rest.
- The aim blend only limits the pursuit curvature request kCmd; it also cuts trackCorrection (comment at 4566 "so the tracking correction cannot
  catch up abruptly"). Unblended, kCmd = pursuit + trackCorrection(lat_err, course) with TRACK_W .8, TRACK_E_MAX .6 m, TRACK_K_MAX .01 1/m
  (control.lua:97-103): at 11 m/s 0.01 1/m = 1.2 m/s^2... but pursuit to a point 40 m (EVADE_LOOKAHEAD_MAX, control.lua:27) away with a 2.5 m step is large.
- No steering slew limit in vown/control (steer_rate_peak up to 16/s).
- LEVEL: nothing in the lane-change path scales with level. level.lua M.of(L) exposes ceiling, gripShare, accelShare, headway, sightX, explore,
  bendOver; none is read by line.lua LANE_ALAT/BOUND_SLOPE, lanepick ALAT/laneA, VEH.LANE_ENTRY_LAT, LANE_ENTRY_LIMIT_MAX, BLEND_*.
  (gripShare/accelShare enter only the speed profile via VEH.style/calm, vown.lua:738,1783.) Level 150 in this log changes explore/bendOver
  only, so the sharp changes are not "deliberately quicker"; they are level-independent.

## Root cause
1. Only one of ~8 lane-change kinds (lane_entry:oncoming, pass_back; ~8/93 events) gets the 2.45 m/s^2 curvature cap/blend.
   The rest (lead, sight_gate, stopped, crossing, pass_out, line_other, ~85 % of events) jump the target and let the tracker
   (pursuit + trackCorrection) catch up unrestrained: path outruns car (lat_err 1-1.5 m), then the correction overshoots; ay rings between
   -10 and +6 within 0.7 s (jerk ~50 m/s^3, beta 4-7 deg).
2. Path geometry for non-urgent entries is itself designed at LANE_ALAT=4 and BOUND_SLOPE floor can exceed that at speed (see above), and
   sight_gate/traffic entries can flip lane<->full<->lane within ~1.7 s (519.5 case) giving back-to-back lateral steps.
3. Lane entry executed while braking hard (657.3 case) combines lateral and longitudinal demand -> slide.
4. pass_out at low speed: path starts offset from the car (0.66 m step lat_err) + 2.5 m aim jump -> steering step 0.45 in 1 frame.

## Fix proposal (minimal first)
A. Apply the existing curvature-limit blend to all NON-URGENT lane-change kinds: in VEH.jumpCheck replace the
   (lane_entry&oncoming | pass_back) condition by: kind in {lane_entry (why lead/sight_gate/stopped/crossing/oncoming), pass_out, pass_back,
   line_other} and not urgent and not (ttc0 < LANE_ENTRY_TTC) -> aimBlend {curvatureLimit=kind, T}. T = clamp(h / slope-ish, 1.5, 3) s,
   or simply T = duration(h, v) below; keep laneEntryLimitFits as the "bend leaves no room" escape.
B. Replace fixed 2.45 by a level-scaled number: LANE_ENTRY_LAT(L) = 2.45 * f(L) and a min duration
   T_min(h) = pi*sqrt(h/(2*aLane)) (half cosine peak a): h=3.5, a=2.45 -> 2.4 s; a=1.9 -> 2.7 s.
C. Add a lateral JERK/slew limit on kCmd (d kCmd/dt <= J/v^2) in the blend window so a tracking step cannot flip steering by 0.45 in one frame.
D. Fix BOUND_SLOPE floor: laneSlope = min(max(cap, BOUND_SLOPE), ...) must not exceed the LANE_ALAT cap above ~15 m/s unless urgent.
E. Debounce lane<->full line flips: a lane_entry that was just made may not reverse within e.g. 3 s unless urgent (519.5 case).
F. For lane entries with a stopped/slow lead far away (657.3: 205 m), start the entry earlier or delay until braking is done; at least apply A.
Legitimately urgent (must stay quick): evade:obstacle, veh_guard/guard releases, oncoming ttc0 < 3 s (existing `urgent`/ttc test), pass_back with
passBackLimitBlocked, emergency pass_out when gap closing. Keep immediate lane entry for lead ONLY when ttc to lead < ~3-4 s (today it is unconditional: leadEntry).
Level scaling (customer request): non-urgent lane-change lateral accel and min duration should be multipliers of M.of(L):
   aLane(L) = 2.45 * lerp(0.7@30 .. 1.0@100 .. 1.15@150)  (m/s^2, i.e. 1.7 .. 2.45 .. 2.8)
   Tmin = pi*sqrt(h/(2 aLane))  (3.5 m: 3.1 s @30 .. 2.4 s @100 .. 2.2 s @150), jerk cap J(L) similar, urgent kinds unscaled (safety).
   Add to level.lua rows e.g. LANE_A = {{30,0.7},{70,0.85},{100,1.0},{150,1.15}} and expose out.laneAShare; read it where LANE_ENTRY_LAT /
   lanepick ALAT / laneA / LANE_ALAT are used. Nothing scales today.
Test: pure-Lua/luajit simulation (existing vehicle-model sim if any) or replay: feed jumpCheck cases (lane_entry lead/sight_gate/pass_out at 12/30/45 m/s,
   h=2/3.5 m) and assert max |kCmd| v^2 <= LANE_ENTRY_LAT*share, jerk bound, duration >= Tmin; urgent cases (evade, ttc<3) keep no blend.
   Log regression: after change, in a 0.4.37 log median excursion of lane_entry/pass_out clusters <= 3.5 and none > 6 (analysis scripts in
   this dir: cl.py).
