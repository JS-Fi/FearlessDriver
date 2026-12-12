# q138 - gravel night, 11-12.12.2026 (mod 0.4.24, Earth map)

Logs: `data/pc/logs/beamng_earth_20261212_000419.jsonl` (car "pessima", has ABS) and `..._002243.jsonl` (car "etki", no ABS). All times are `ge_t` (GE clock, shared by both logs). Tags: [M] measured in the log, [C] read from code. Parsing scripts lived in the session scratchpad only.

## 1. Overview

| | pessima (000419) | etki (002243) |
|---|---|---|
| ge_t span | 126.2 - 1225.9 (1100 s) | 1226.0 - 2343.1 (1117 s) |
| Own AI driving | 155.6 - 1032.9 (877 s) + 1099.2 - 1176.7 (77 s) | 1228.9 - 1727.7, 1772.9 - 1844.4, 1847.5 - 2335.1 (~1066 s driving state incl. recoveries) |
| Distance (own AI, from pos) | 12.1 km | 16.5 km |
| Driver | own AI (drv "own"); the owner drove by hand the rest (manual) and took over at 1032.9 (steering key) and 1176.7 (brake) | own AI; 2 owner resets/recoveries, takeover by brake at 2335.1 |
| Surface (plan.surf) | DIRT_DUSTY 868 s, ASPHALT 2.6 s (start) | DIRT_DUSTY 822 s, ASPHALT 234 s (from ~2100), GRASS/DIRT < 1 s |
| Speed on gravel | mean 14.0, p90 22.5, max 35.9 m/s | mean 12.1, p90 23.0, max 37.0 m/s |
| Speed on asphalt | - | mean 27.8, p90 46.4, max 56.5 m/s |
| Aggression | 1.0 (events only show the owner nudging 0.9 <-> 1.0 at 293.8-308.4) | none logged |
| Damage field | 0 throughout | max 0.224 (not usable as a crash signal) |
| Style / intent | no style field anywhere in the log; "rally style" is listed as missing in `docs/acceptance-tests.md:199`. etki's "rally intent" is therefore not visible in the driving. | same |

Gravel material seen by the GE `mats` lookups: DIRT_DUSTY_LOOSE (1884 of 1893 / 1586 of 2125 lookups); asphalt in etki is ASPHALT_OLD.

Important log artefact: the sim was paused (vehicle `t` frozen, GE clock running) at 126.8-155.6, 180.2-188.6, **256.6-304.0**, 993.1-1018.7, 1056.5-1097.7, 1180.6-1225.6 (`cost` events with max_frame_ms 8-47 s). These are not crashes or lock-ups.

## 2. Owner's bad marks

Only one `mark`: **bad at 293.779**, pos (1013.3, 1459.6), speed 11.39. It was made during the pause 256.6-304.0 (the car sat frozen at (1010.9, 1452.7), v 11.4, 7 m away from the mark). So the owner paused the game and marked what he had just seen, ~245-257 [M]:

- 245.5-246.3: closing on lead 25523 (vl 0 -> stopped, gap 19 m); `veh_guard` brake at d 1.18, v 12.3 (245.71), speed 12.1 -> 5.3 in 1.5 s.
- 246.3-249.1: pass attempt p5/p6: `evade` plan, then `reject lead_braking` (246.57), start (247.41), `pass_out` maneuver (steer rate peak 21.8), `back` (249.05) - the pass was abandoned after about 2.8 s, v 5.1-5.7, `lane_slow late` (249.16).
- 255.8-256.5: v 11.6 behind lead 25523 (vL 10.9, gap 8.2 m): `pass prep`, `dec need 205 m / sight 134-137 m`, `evade reject rebuild` (256.15). The car then sat in `lim=vehicle`, the pass was re-rejected 7 times between 304.0 and 308 (`rebuild` x3, `late (L:speed)` x2, `oncoming`) before the lead was lost.
- The owner also nudged aggression 1.0 -> 0.9 at 293.78 (same instant as the mark) and back to 1.0 at 305.5, i.e. he found the driver too cautious, not too wild.

Most likely meaning of the mark: "stuck behind a slow car and braking/dithering, not passing, not bold" (hypothesis, no direct label). The takeovers at 1032.9 and 1176.7 follow 5 s and 10 s of driving at 10-16 m/s behind a lead (lim vehicle, 1032.9 after a veh_guard brake sequence 1022.5-1024.3 with v 14 -> 4); 2335.1 is at 48 m/s on asphalt.

## 3. Crashes, off-road, slides

- No crash: `enc` crash=false for all 26 / 37 encounters; one `near` (675.65, behind 8.2 m, passed). No `off_road`/`crash` stops.
- Stops: 3 x `stopping reason=lost_control` at **1739.9, 1749.6, 1758.5** (etki, ~3 s after each restart, see problem 4); 2 x `ai_refused off_route` (1768.9, 1770.9); 2 x `data_recover why=stuck` teleports (1727.7 and 1844.4, 34.7 m back).
- Gravel slides are small. Slip angle beta > 6 deg at v > 5: one episode on gravel in pessima (434.0, beta 7, 0.2 s) and none in etki; beta > 10 deg only on asphalt (2104.0-2104.7 beta 14, ay 6.5; 2299.0 beta 11). Largest `bend` slides: 353.8 (ay 7.7, beta 5.2, v_entry 27.7), 1972 (ay 7.35, beta 7.8, v_entry 34.2). `learn_obs slide`: 2 (pessima) and 4 gravel + 2 asphalt (etki).
- Share of moving gravel time with |ay| > 2.5 / 3.5 / 5 m/s2: pessima 5.4 / 1.8 / 0.2 %, etki 7.3 / 3.3 / 0.9 % [M]. The "rally" driving style (controlled slides) does not occur at all.
- `tcs` events: 70 / 34, e.g. 207.0 (slipMax 10.5, v 31.3 -> 16.3 during the 203-208 emergency stop).

## 4. Grip learning

Lateral grip (what rally speed in bends would depend on) hardly learns [M]:

| | pessima gravel | etki gravel | etki asphalt |
|---|---|---|---|
| lat `learn_obs` steady | 2 (827 v10.2 a 1.53; 962 v12.0 a 1.31) | 3 (1915, 1926, 1956; a 1.4-2.3, atLimit only 1956) | 1 (2273 v43 a 3.9, probe) |
| lat slide / slide_credit | 2 / 2 (354 v25.7 a0 6.25; 947 v5.7) | 4 / 4 (1285 v27 a0 8.9; 1560; 1886; 1974 v33.8 a0 11.9) | 2 slide |
| lat loss | 2 (752 est 0.57 -> 0.456; 863) | 1 (1282) | 1 (2299 slide_lost, est 0.57 -> 0.456) |
| lat est at end | 0.456 (never above the 0.57 prior) | 0.57 (never changed) | 0.456 |

- The plan's lateral limit stays at the prior: `lat_lim` in the 20 `bend` events is 1.9-2.7 m/s2 on gravel (0.4 * mu * g, mu 0.57-0.70 -> mu*g 5.6-6.9). The car physically held 5.6-9.0 m/s2 (peak ay 7.83 at 353, 9.0 at 1939, 8.6 at 1971) and slides with a0 6-12 m/s2. The plan uses ~35-40 % of the gravel grip [M].
- Why it stays: `learn_skip` seconds (summed): pessima no_demand 232, unsteady 232, combined 146, slope 76, shift 53, abs 40, tcs 34; etki no_demand 344, unsteady 170, slow 146, combined 143, slope 81, shift 76 [M]. `no_demand` = the plan did not ask near the limit (ratio < `L.DEMAND_RATIO` 0.9, learn.lua:79, 947-950), so nothing is ever learnt at the limit; the probe search needs a full-confidence lateral bin (grip.lua:28-38, `G.PROBE_STEP 0.10`), confidence rises only +0.1 per at-limit steady period (`G.C_STEP`) and the slide credit only raises c (grip.lua:753-760) - none of it produced an est rise [C+M]. It is a chicken-and-egg problem: low limit -> no demand -> no evidence -> low limit.
- Brake side converges badly, in pessima: 67 `learn_obs brake loss why=abs` cut the brake est x0.8 each time (0.626 -> 0.501 at 558, 0.501 -> 0.401 at 582, 0.676 -> 0.541 -> 0.498 -> 0.398 at 884-934); steady observations lift it again (0.401 -> 0.66 at 660, 0.456 -> 0.676 at 716). Net: est random-walks 0.38-0.73 for 15 minutes (b1/b2). Each ABS loss pair has aPlan 1.6-2.8 and a0 up to 8.4 m/s2, so the car brakes at 2-2.8 m/s2 planned while ABS delivers 5-8 [M]. etki has no ABS (`stop_cap no_abs` 2.5 m/s2 at 1231.3, 1738.2 etc.) and logs only 3 abs losses; its gravel brake est steady_free went 0.19 -> 0.64 and accel est rose 0.46 -> 0.89 (1280 -> 1962), so longitudinal learning works there. Code: learn.lua:516 (abs -> loss), grip.lua `LOSS_CUT 0.8` / `LOSS_MIN_SHARE`.
- `profile saved` at 193.97 and later; no collapse of est below `K_FLOOR 0.15`.

## 5. Speed planning on gravel

- Time share by limiter (own, DIRT_DUSTY): pessima none 660 s (v 13.6, thr 0.46, brake 5 % of time), vehicle 107 s (v 14.9), lane 58 s, curve 43 s; etki none 548 s (v 11.3), vehicle 245 s (v 13.3), lane 15, curve 13 [M]. 12 % / 23 % of gravel time (27 % incl. asphalt in etki) is spent following a slower car at 10.6-11.8 m/s.
- Throttle on `lim=none` at 10-15 m/s is only 0.37 (pessima) and 0.32 (etki): the car cruises at 10-15 m/s although nothing logged binds it. 85 % of that time the throttle is < 0.9. Reach/radar or the curve profile ahead probably limit it (`vmaxName reach` in vown.lua:843 is folded into "none" by `meetBind`, vown.lua:10934), so the plan field `lim` cannot tell. Not resolved here.
- Braking episodes (brake > 0.3 for > 0.3 s): 67 / 61. Main causes: `veh_guard brake` (alone or with lane_slow) about 39 / 19, `vehicle` (lead following, no guard event) 11 / 18, `curve` 9 / 4, `lane_slow late` 7 (etki), `lane` 4 / 4. Largest: 203.1 v 32.4 -> 6.1 in 5.4 s (bmax 1.0, veh_guard + lane_slow late), 224.2 v 35.9 -> 14.3 (bmax 1.0), 557.9 v 22.8 -> 11.3, 944.4 v 12.6 -> 2.2, 1022.6 v 13.9 -> 3.9, 321.9 v 14.0 -> 4.5; etki 1957.4 v 22.1 -> 7.8, 1282.2 v 27.7 -> 15.6.
- Bend entry overshoot (v_entry vs `v_plan_min`, same bend): 353.8 27.7 vs 19.9 (v_min 20.9, ay 7.7, slid); 769.7 18.0 vs 9.2 (v_min 14.4); 864 21.8 vs 8.6 (v_min 19.1, slid, loss); 1378 11.6 vs 8.9 (ay 5.64); 1972 34.2 vs 26.9 (v_min 31.7, ay 7.35, slid). The plan speed was never reached in these 5 of 20 bends; these are short tight bends (len 6-19 m) found late (`brake_len` 0-17 m). The other 15 bends are met at 0-3 m/s over plan and are fine.
- Braking without a logged cause: the 11 / 18 `vehicle|-` episodes are lead following (normal). Several `veh_guard brake` episodes at v 9-14 against cars at lateral d 0.5-1.2 (245.71 d 1.18, 1022.54 d 0.5, tc 2.4) cost 5-10 m/s each; whether those cars were really in the way is not established here.

## 6. Passing and meeting

- Passing works: `dec_out done` 13 (pessima) / 18 (etki), all dmg 0, t_man 6.7-21 s; `enc` crash false everywhere, 1 near. Aborted/returned: pessima back 11 + abort 2; etki back 11 + abort 9 (oncoming 3, validate 3, no_exit 3).
- Churn: `evade phase=reject` 147 / 221, mostly `rebuild` 42 / 56, `oncoming` 34 / 41, `late` 18 / 17, `validate` 15 / 18, `moved` 10 / 14. `pass phase=skip` 501 / 496 (near_speed 140 / 134, sight 122 / 70, near_drift 68 / 69, rebuild 45 / 71, model 41 / 52, oncoming 35 / 45). `dec` flips between `prep` and `oncoming` ten times a second (1650.0-1651.3).
- Requirement: `dec x.need` 205-540 m free road for a 10.9 m/s lead at v 8-12 (237.9: need 455 vs sight 442; 255.76: need 205 vs sight 134), i.e. the pass is started only on very long visible straights ("boldMin" 36-44 m).
- Meeting oncoming cars: `meet` skip "wide" 63 / 36 (the road is judged wide enough, no cap), probes 10 / 14, `lane_slow why=late` 19 / 22. The result is a late brake: 203.08 `veh_guard brake` at d -1.23 (lateral clearance negative, bhi -1.07 blo -1.67), tc 2.75 s, v 32.4; repeated at 203.5, 204.2, 204.7, 205.5 (tc 2.5 -> 1.7) - five brake/release cycles on the way down to 6 m/s, then `lane_slow late` (207.9, vcap 3.2). Same pattern at 224.2 (v 35.9). `narrow_stop slow` x5 (305.5, 311.7, 677.8, 851.5, 864.2), `meet rejected height` x3.
- Standstill deadlock behind a parked car (etki): car 25395 vl 0 ("veh_guard wait reason parked" 1667.8 and 1787.9), evade `reject empty` (empty_s 14.01, repeated 1666.9, 1677.2, 1687.5, 1697.8, 1708.0, 1718.3) and `reject edge` x6 (1790-1844). Standstill 1668-1727 (71 s) and 1788-1849 (61 s); 129 s = 12 % of etki's driven time (pessima: 5 s). Each ended by the `data_recover stuck` teleport (dec_out `end`, t_wait 67.6 s at 1727.7 and 70.0 s at 1844.4).

## 7. Top problems, ranked by impact

1. **Gravel is driven far under its grip and the grip estimate cannot learn upwards (lateral).** Plan 2.1-2.7 m/s2 vs 5.6-9.0 measured; |ay| > 3.5 only 1.8-3.3 % of the time; lat est never above the 0.57 prior in 15 min x 2 cars; no_demand 232 / 344 s. Directly opposes the "rally / bold" intent. Code: `fearless/learn.lua:79, 947-950` (DEMAND_RATIO/no_demand), `fearless/grip.lua:28-38, 104-107, 753-760` (probe search needs full c, credit only raises c, `F_BASE 0.70 * K0 0.57`), `vown.lua:932-937` (curveBrake/aLat). Suggested: allow the search from the first loose-surface observation or credit (raise est directly on a credit/steady at limit), and a loose-surface prior > 0.57 with a bold style; add a rally style/intent field to the log.
2. **Late, hard emergency braking for oncoming traffic on narrow gravel.** 32-36 m/s into an oncoming car, negative lateral clearance, brake to 6-14 m/s with five brake/release cycles (203.1-208.5, 224.2); `lane_slow late` fires only once the guard has already braked; `meet skip wide` removes the cap. About 39 / 19 veh_guard-related brake episodes per car, the hardest ones at 203-208, 224 and etki 1957, 2296. Code: `vown.lua:2477` (veh_guard brake), `vown.lua:3940-3960` (lane_slow, vcap), meet cap decision `VEH.meetBind`/`laneCapsStep` (vown.lua:10915), `meet` reason "wide" in the meet decision. Suggested: cap speed for an oncoming car at the first sight on roads with hw < ~3.2 m regardless of "wide"; make the guard's brake continuous (no release in between).
3. **Following slow traffic instead of passing (what the owner marked bad at 293.8).** lim=vehicle 12 % / 27 % of the time at 10.6-11.8 m/s, passes need 205-540 m of free sight, 147 / 221 `evade reject`s (rebuild/oncoming/late), `dec` chatter 10 Hz, passes take 6.7-21 s (t_man). Code: `dec`/`pass` decision (`dec x.need`, `boldMin`), `evader.lua` reject reasons (rebuild/late/oncoming), `pass skip near_speed` / `sight`. Suggested: debounce `rebuild`/`oncoming` rejects (hysteresis), shorten `need` for slow leads (vL 10.9), keep `lane_slow` from re-capping a car that is already pass-committed.
4. **Standstill deadlock behind parked traffic plus unstable restarts.** 71 s + 61 s at standstill (12 % of etki's run), evade rejects `empty` (empty_s 14.01 constant) and `edge`; recovery teleports the car 34.7 m back and the AI immediately aborts three times with `lost_control` (1739.9, 1749.6, 1758.5; v 2.8, steer -1.0 full lock, dev -1.3, `lane_entry` aim_jump 2.59) and then twice `ai_refused off_route` (1768.9, 1770.9): about 105 s lost in total. Code: `evader.lua:777-789` (empty solve), `vown.lua:16580` (`slipLost` -> lost_control; note the comment at 16668 about junctions and full lock), `ge/extensions/fearless/main.lua` (`data_recover`). Suggested: let the evader pass a car with vl 0 after N s with a bolder (shoulder) option; after a recovery teleport, start straight on the route heading and skip the lane-entry maneuver.
5. **Short tight bends are entered 6-13 m/s above plan; brake est is damaged by normal ABS activity.** 5 of 20 bends over plan (353.8, 769.7, 864, 1378, 1972; three slid, ay 7-7.7), and 67 ABS "losses" in pessima keep the brake est random-walking between 0.38 and 0.73 while the planned brake is 2-2.8 vs 5-8 m/s2 real. Code: `vown.lua:932-937, 3588-3654` (profile/bend log), `learn.lua:516, 871` (abs -> loss), `grip.lua LOSS_CUT/LOSS_MIN_SHARE`. Suggested: do not treat ABS on a loose surface as a loss unless the car under-decelerated; look further ahead for bends with len < 20 m.

Not covered: why throttle is only 0.3-0.4 on `lim=none` at 10-15 m/s (reach/profile limit not visible in the plan field `lim`), asphalt behaviour of etki beyond the 2299 slide_lost.

## 8. Fix applied (branch q138-gravel-grip)

- Lateral: a slide credit carries the raw onset reading (`a0`, `t0`) and `aEvidence`, the smaller of `a0` and the median absolute lateral acceleration over the preceding 0.25 s through the onset. The lateral est moves toward `0.9 * aEvidence / (mu * g)` by at most 20 % per observation, capped at `K_MAX`. This works on a bin without data and with c at the credit cap. The est raise accepts an unknown `v_loss` and any `lim_share`. Confidence still requires a measured deficit within the cost threshold and enough time at the curve limit. The five unknown deficits in the night logs coincide with a traffic-limited plan or a plan speed below 3 m/s during the slide or its recovery tail. A slide born in a scaled bend logs `noRaise = "bend_over"`.
- ABS: an activation on loose ground can raise brake est for the own AI when the car has ABS, brake input is positive, and the same dominant-load material spans the full 0.2 s deceleration measurement. The observation qualifies once the episode ends without another loss sign. A conflicting sign or mixed measurement goes through the ordinary loss path, as do paved braking, game AI and the lock limiter. The existing light-braking gate still applies.
