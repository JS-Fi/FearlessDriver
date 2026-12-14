# Diagnosis: steering twitch + brake/throttle pumping, beamng_earth_20261213_220832.jsonl (0.4.36)

Time map: file created 22:08:32 (ge_t 5.2), last write 22:11:29 (ge_t 182.9). 22:11:00 ~ ge_t 154, 22:11:29 ~ ge_t 183.
All numbers from rows with state != manual. Rows ~ every 0.05 s.

## A. Steering twitch (22:11:00-22:11:03, ge_t 154.1-157.5, stop/start at a junction)

Scan (>=3 reversals, range >0.1 within 2 s): only real episode is 151.8-156.9 (worst window 155.2: 16 reversals, range 0.34).
Other hits: 29.1-32.7 = deliberate G0 steering calibration sweep (+-0.9 at v~0; `calibrated` event 31.747; calibStep, vown.lua:4467) - NOT a bug.
174.07-174.97 (v 35 m/s, 3 reversals, range 0.14): small, brake onset `lim=curve`, lat_err jumps -0.196 -> +0.082 -> -0.335 at 175.0-175.12 (edge 'step' event 174.417): minor.
132.5-133.2 (v 11.6): single spike -0.19/-0.17 per row, lateral target jump (bnd_l -0.77 -> 2.13, lat_err 0.0 -> 0.57, a line/path re-window); one-off.
Other file 220116 (0.4.34): one tiny 0.2 s hit at ge_t 7591.7 (v 22). Nothing else.

Junction context at the worst episode: `cross yield` 152.93 / `release` 154.09 (id 49974), `narrow_stop made/released` 150.47/151.995,
`lead new/gone` 145.9/150.36/152.12/152.82, `pass skip why=junction`. Car brakes 23 m/s -> 0 (152-156), restarts 155.3-156, stops again (narrow_stop 50408 made 155.95), restarts 156.5.
No path switch / maneuver / lane_entry in 151-158 (only periodic `path timer`); lat_err stays within +-0.12 m, `dev` constant ~1.05, line=lane. So not a target-point jump.

Table (ge_t, v, steering_input, yaw_rate, k = kCmd 1/m, beta_r deg):
```
154.15 6.1 -0.032 +0.010 k=+0.002 b=-0.2
154.21 5.4 +0.049 -0.017 +0.003 -0.3
154.25 5.0 -0.046 +0.020 +0.012 -1.2
154.31 4.5 +0.034 -0.008 -0.004 +0.6
154.36 4.0 -0.075 +0.044 +0.026 -2.8
154.47 3.1 -0.061 +0.019 +0.035 -3.3
154.57 2.0 -0.074 +0.047 +0.041 -5.4
154.68 2.1 +0.046 -0.026 +0.026 -1.2
154.71 2.2 +0.154 -0.015 +0.006 +0.9
154.76 2.4 +0.074 +0.005 -0.015 +2.9
154.86 2.8 +0.147 -0.041 +0.010 +0.4
154.95 2.7 +0.019 -0.053 -0.002 +1.6
155.06 1.9 +0.076 -0.034 -0.024 +3.7
155.12 1.4 +0.060 -0.011 -0.026 +7.4
155.60 0.7 +0.252 -0.040 +0.045
155.82 1.8 +0.021 -0.006 -0.005
156.31 0.4 +0.181 +0.002 +0.009
156.35 0.1 +0.051 -0.014 +0.003
156.81 1.1 +0.160 -0.012 +0.005
156.85 1.3 +0.025 +0.014 +0.010
```
Amplitude: row-to-row |d steering| 0.05-0.18 (peak-to-peak up to 0.34 around a mean of +0.1), sign flips every 1-2 rows = 10-20 Hz at the log rate (aliasing likely; real frequency may be higher), v 0-6 m/s, lat_err only 0.0-0.1 m.
Speed buckets (mean |d steer| per row, drive mode): v<3: 0.044 (p95 0.135); 3-6: 0.039 (p95 0.109); 6-9: 0.014; 9-15: ~0.008; >15: 0.002-0.005. 10-20x noisier below 6 m/s.
Correlation at v<6, ge_t>150: corr(beta_r, k) = -0.88 (n=72), beta_r range -5.4..+8.3 deg. kCmd is dominated by the rear-axle slip angle, not by path error.

### Code (vown.lua unless noted)
- 1140-1142 `slideWeight`: `betaR = k.u > 0.5 and atan2(lateralAt(k.w,k.r,geo.rear), k.u) or 0` - raw, unfiltered rear-axle slip angle; only gate is u>0.5 m/s. At u 1-5 m/s lateral velocity noise of 0.1-0.3 m/s (brake-pitch, wheel-speed noise, stop/start) gives +-5..8 deg.
- 4552-4558: `kCmd = C.pursuit({..., beta = betaR * C.trackFade(v)}, tp)` (trackFade=1 at low v) and then `kCmd += C.trackCorrection(pr.lat, C.courseError(fx,fy,tx,ty,betaR), v)`: betaR enters twice.
- common/fearless/control.lua:50-67 `M.pursuit`: beta clamped +-4 deg (PURSUIT_BETA_MAX) rotates the heading; look-ahead `lookahead(v)=clamp(0.6v+4, 6, ...)` (control.lua:29-30) = 6 m at v<3.3. 2*sin(0.07)/6.5 = +-0.021 1/m from beta alone.
- control.lua:111-121 `trackCorrection`: psi term `-2*zeta*w/vv*psi`, vv=max(v,TRACK_V_MIN=6), psi clamp 0.1 rad (courseError includes +betaR, control.lua:129-132), result clamp +-TRACK_K_MAX 0.01.
- control.lua:182-196 `M.steer`: `ff = kCmd/G`, G = G0/(1+K v^2), G0~0.17-0.18: +-0.02 1/m -> +-0.12 steering; feedback fb=0 below 3 m/s so nothing damps it. Rate limit is in the game input layer (electrics.steering_input after rate limit), not in vown.

Root cause hypothesis: at crawl speeds the (unfiltered, noisy) rear-axle slip angle betaR feeds pursuit's heading rotation and trackCorrection's course error with gain that is large relative to the tiny real path error (lat_err 0.05 m); with a 6 m look-ahead that is a +-0.02 1/m kCmd ripple -> +-0.1..0.15 steering, sign flipping every sample. The car brakes/restarts at the junction yield (cross yield/release, narrow_stop) so it spends 4-5 s in exactly this regime (v 0-6 m/s), which is the visible wheel twitching.

Minimal fix (describe only): (1) gate/fade betaR by speed: `beta = betaR * clamp((v-3)/3, 0, 1)` for both the pursuit beta and the courseError term (or zero them below ~4 m/s; the slip-angle comp. only matters in bends at speed); and/or (2) low-pass betaR (tau ~0.15-0.3 s) in slideWeight; (3) optional: limit steer slew at v<6 m/s in vown after C.steer. Fix 1 is a 1-3 line change, no behaviour change above 6 m/s.
Test idea: tests/lua harness for common/fearless/control.lua (pursuit/trackCorrection/steer): feed a straight path with lat err 0.05 m and alternating betaR +-5 deg at v = 2 m/s over 60 samples, assert max |d steer| per sample < 0.03 and sign-flip count < 4; plus regression that at v >= 12 m/s kCmd is unchanged. In a vown-level fake-car test (existing fake-car harness): stop-and-go profile 0 -> 6 m/s with injected lateral-velocity noise 0.2 m/s, assert steering ripple below the bound.

## B. Throttle/brake pumping near the end of the minute

Brake on/off transition scan (>=4 transitions of brake>0.3 in 2 s): 44.7-50.2, 77-79, 84-87, 93-95, 112-115, 147-155, **162.8-164.7 (22:11:08-10)**, 175.9 (small). Pumping is common in the file.
Worst at the end of the minute: ge_t 163.8-165.3 (v 30 -> 23.7 m/s), then 176-181 (v 34.7 -> 5.7 -> full throttle).

Table 162.7-165.3 (v m/s, thr, brk, lim = the profile's active limiter, v_t = profile speed target, acc = lon accel):
```
162.71 30.5 0.00 0.03 none  30.93 -1.5
162.81 30.4 0.00 0.09 none  30.52 -1.5   EV meet skip wide id50509; line two_way; meet_cap gap .52 cap 25.25
163.05 30.0 0.00 0.13  EV dec slow cap_gap (meet)
163.15 29.7 0.00 0.25
163.26 29.3 0.00 0.10   EV meet_cap narrow gap .55 cap 27.0
163.35 29.1 0.00 0.11   EV meet_cap gap .32 cap 13.19
163.61 28.6 0.00 0.01
163.71 28.5 0.00 0.09
163.80 28.3 0.38 0.00   EV meet probe need ; meet_cap gap .34 cap 14.5
163.85 28.2 0.10 0.00
163.92 28.3 0.00 0.05   EV meet drop fits
164.03 28.3 0.00 0.09   EV meet probe need
164.14 28.0 0.48 0.00   EV meet drop fits ; meet_cap gap .50 cap 23.98
164.21 28.0 0.63 0.00   acc +0.4
164.26 28.1 0.00 0.40 lane 27.84  EV meet probe need ; meet_cap gap .31 cap 12.51  acc +3.7
164.37 27.6 0.00 0.38 lane          EV meet drop fits   acc -8.0
164.46 27.1 0.00 0.41 lane 26.99   EV meet probe need
164.54 26.6 0.00 0.44 lane 26.08   acc -6.4
164.60 26.2 0.00 0.43 lane 25.89   EV meet drop fits
164.66 25.8 0.00 0.40 lane          EV meet probe need; meet_cap gap .52 cap 25.38
164.72 25.5 0.77 0.00 none 25.73   acc -5.2
164.76 25.6 0.75 0.00 none         EV meet drop fits ; meet_cap gap .31 cap 12.58
164.81 25.7 0.00 0.47 lane 25.15   acc +2.5
164.90 25.2 0.00 0.46 lane 24.97   acc -9.3
165.06 24.2 0.00 0.33 lane
165.10 23.9 0.00 0.28 none
165.18 23.7 0.85 0.00 none          EV meet_cap gap .43 cap 19.65 ; 165.197 maneuver lane_entry (oncoming 50509)
165.26 23.8 0.76 0.00 none
```
Pattern: oncoming car 50509, narrow road meeting. Steering is calm (-0.05..0) throughout, so the jerk is purely longitudinal: brake 0.4-0.48 <-> throttle 0.5-0.85, period ~0.45-0.58 s, longitudinal accel swinging +3.7 .. -9.3 m/s^2, 8 `meet probe(need)`/`meet drop(fits)` pairs in 1.3 s (every ~0.11 s), and meet_cap flipping between gap 0.31-0.34 (cap 12.5-14.5 m/s) and gap 0.50-0.52 (cap 24-25 m/s) while v ~ 25-28. A cap of 12.5 m/s while driving 28 m/s means a hard brake; the cap of 25 means release + full throttle (thr 0.77-0.85 from a 0.0 base: ffT/ffB feed-forward from profile).

End of the minute 176.0-181.5 (second pumping): 176.01 v=34.7 brk 1.0 `lim=curve` (v_t 28.6, line event `traffic`, meet skip wide) -> 176.2 narrow_stop made (dec stop) -> 176.46-176.64 released throttle 0.26-0.68 -> 177.05 brk .11 -> 177.40 brk .88 `lim=curve` v_t 27.96 (stop_cap heat 177.78) -> 178.19 thr .08-.28 -> 178.35 brk 1.0 (meet probe past/ok 178.23/178.35, narrow_stop still held) down to 11 m/s -> 179.416 narrow_stop released `fits` -> `lane_slow late` 179.54 -> v_t 7 .. 3 (lim=lane) brk .2-.4 -> 180.52 lim=none, v_t 6, **throttle 1.0 from 5.9 m/s** (+10 m/s^2) -> 182.9 v=23. Speed 34.7 -> 5.7 -> 23 in 6.5 s: stop-and-go jerk from narrow_stop 'room' made/released + curve cap toggling (`lim` curve/none/curve at 176.0, 176.26, 177.40, 177.96).

### Code path that alternates
- vown.lua:11739-11757 (`VEH.meetStep`): a meeting record is created when the road's own room fails (`room >= 2*halfWidth + 2*meetSpare` returns without a record, line ~11742) and dropped ("fits", `VEH.meetDrop(c,"fits")`, line 11754) with the SAME threshold on the next observation when the record has no strip yet. No hysteresis/min-lifetime: room hovers at the threshold (the oncoming car's inner bound changes every step with tr.d / closing speed, meetEnv at 11611) -> create/drop every ~0.1 s (events `meet probe need` / `meet drop fits`). Each probe also resets `ml.sig` -> path/window rebuild (VEH.laneKey) -> st.path.dev at the meeting changes.
- vown.lua:4319-4365 `meetBodyGap` reads the line deviation from st.path over the meeting range (`devAtS`), 4023-4025 `laneCapsStep`: `gapB = meetGapFor(...)`, `heldGap = meetGapHeld(...)`, `gapCap = VEH.meetCapV(heldGap, sty, nm)`; 4214 `meetCapV` maps gap linearly 2*narrowSpare..meetFreeGap -> narrowV..meetFastV (0.31 -> 12.5 m/s, 0.5 -> 25 m/s: ~65 m/s per metre of gap, so a 0.2 m gap flip = 12 m/s cap flip). 4247 `meetGapHeld` holds only the RELAX direction for MEET_GAP_HOLD_S = 0.3 s (tighten immediate): that sets the ~0.45-0.55 s period instead of removing the loop (tighten at once whenever the rebuilt path puts the gap back to 0.31).
- Cap becomes `lim=lane` in the speed profile (laneCapsStep ends with `st.profDirty = true`, 4180-4183 -> rebuildProfile): v_t drops 28 -> 25.9 over 1 s under the cap (profile braking at the stop decel) and releases to full-throttle feed-forward when the cap flips, because brake and throttle come from the profile's aFF (4600+: `aFF = VEH.smoothFF(...)`) and v_t is re-planned from scratch with `reb`.
- `narrow_stop` (vown.lua ~9170-9192, 9450-9485) has STRIP_HYST for release ("fits") but is made at once when room fails: stop-made/stop-released flapping at 176.2/179.4 produces the second jerk.
Root cause hypothesis: threshold toggling with no hysteresis in meetStep (create vs drop at the same room value) which in turn flips the built path/gap, and meetCapV's steep gap->cap mapping converts a ~0.2 m gap flip into a 12 m/s cap flip; MEET_GAP_HOLD_S only slows, not stops, the cycle. The `curve` limiter toggling (lim curve/none) at 176-178 is an additional contributor (cause not investigated: bendBind / steering-demand cap 0.4.19, vown.lua ~4366).

Minimal fix (describe only): (1) in meetStep give the record a drop hysteresis: drop "fits" only if room >= need + margin (e.g. +0.3 m) for >= 0.5 s continuous (same pattern as STRIP_HYST / meetGapHeld), and do not re-create within MEET_REPROBE after a drop; (2) in laneCapsStep make the meeting cap non-rising while the same meeting (id+gen) is live except after sustained 0.3 s AND rate-limit the cap's change (e.g. <= 3 m/s per s up, instant down) so a gap flip cannot swing the target 12 m/s; (3) rate-limit throttle<->brake sign change in the speed controller (minimum 0.3 s coast between brake and throttle unless emergency).
Test idea: tests/lua harness around fearless/meet + vown.meetStep with a mocked oncoming track whose room oscillates +-0.05 m around the threshold at 10 Hz: assert <= 1 probe/drop event per 2 s and meetCap v monotonic non-flipping; add a laneCapsStep test feeding gap 0.31/0.5 alternating every 0.1 s: assert cap stays below its tight value (or changes <= 3 m/s/s). Replay check: re-simulate the log's tr.d / m.gap sequence ge_t 163.8-165.3 via the existing replay tool if present.
