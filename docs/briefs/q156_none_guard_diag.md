# pass_out diagnosis (log beamng_earth_20261213_204036_2.jsonl, read-only)

Timelines (non-state events + v every 0.2 s): tl1.txt (3855-3861), tl2.txt (5036.5-5045), tl3.txt (4684-4694); script tl.py.

## 1. Key correction: "maneuver pass_out" is a CLOSE summary, not a start
VEH.jumpCheck (vown.lua:7703) opens a row with MAN.trackOpen(t0=now); MAN.trackOpen/trackClose (common/fearless/maneuver.lua:116-130)
RETURN THE PREVIOUS row (with dur set) and that is what gets logged. So a "maneuver kind=pass_out" line is logged when the
next setDrive/maneuverClose happens; its t0/dur say when it started:
 - case 1: row t0=771.184, dur 3.01, logged ge_t 3858.984 -> started 3855.97 = the pass "start" (evade phase=start, dec p65, ge_t 3855.972).
 - case 2: dur 2.706, logged 5040.935 -> started 5038.22 (pass start, why=bold, dec p50).
 - why pass_out was closed 0.3-0.5 s after lock none: the evade "unprojected/keep" window rebuild (3858.667 / 5040.935) re-set the drive path (setDrive, vown.lua:4858).
 No second pass/plan started. ps.plan stays the same id (49974 / 50408 / 50516) through the whole sequence.

## 2. Sequences
Case 1 (3855.97 -> crash 3859.58): pass start (sight seen 543 >= need 429, group of 2: 49974 v15.7 + 50502 v4.5 and falling,
 83 m ahead, 1.7 m left lane). opp enter 3856.92. v 19->29.4. 50502 decelerates 9.7 -> 4.5 -> 0.85 -> 3.7 m/s then turns across the oncoming lane
 (tr_car 3859.15: class crossing, d -0.18, s 12 m). 3858.707 lock choice=none whyB=alongside (49974 abeam), carA=50502; way=guard; veh_guard brake tc 0.87.
 Brake pedal 1.0 -> wheels lock (ws 16 vs v 29) -> pedal drops to 0.05 for ~0.3 s (3858.82-3859.13) -> only 29.6 -> 27 m/s; crash 3859.585 at ~24 m/s (cross event: late, sIn 47 m, needs 84 m at stopA 4.9).
Case 2 (5038.22 -> 5044.5): pass start why=bold (sight 165 vs need 366). opp enter 5039.1. 5040.433 lock none whyB=brake (aNeed > stopA 5.7), gapWhy=behind,
 carA=50516 (oncoming, ttc 2.28), way=guard, v 29.8. Brake 5 s down to 7.5 m/s while own is alongside / ahead of lead 50408 (17.6 m/s) -> back only at 5044.263 (lock b hard, ttc 0.15, v 7.55 vs vL 17.56, oncGap 1.9 m, oncClear=false); low-speed contact (damage 873).
Case 3 (pass of 50516 from ~4684; 4687.687 lock none whyB=alongside carA=50408 oncoming ttc 2.88, v 30.4, bold sight 162 vs need 625) -> guard brake to a stop in the oncoming lane;
 4692.749 lock b at v 1.76 vs vL 18.64, ttc 0.63, oncClear=false. No crash.

## 3. Root cause
All three are the same state: choice "none" (way a blocked, way b blocked) -> way "guard" -> full stop braking at stopA IN THE ONCOMING LANE.
 - way a (continue + return ahead): refused by carA (cases 2,3: an untracked-at-start oncoming car appears at ttc 2.3-2.9 s after a bold start (boldFree only covers tracked cars, VEH.passBold vown.lua:~1650; passes were bold: sight 162-165 vs need 366-625); case 1: the 2nd car of the group slowed to ~0 and turned across).
 - way b (back behind the lead): PS.backTrack (common/fearless/pass.lua:1353) refuses with why="alongside" when g0=(lead.s-hl-minGap)-front <= 0 (line 1374; cases 1,3) or why="brake" when aNeed=(v0-vL)^2/(2 g0) > stopA (line 1388; case 2). Both are early returns BEFORE the opts.now/opts.hard fallbacks (line 1438+), and the vown "hard" retry (vown.lua:17128-17135) additionally needs `behind` (line ~16959: pr.s+front <= leadRear-minGap).
 - Guard braking at 5-6 m/s^2 from 30 m/s vs lead 18 needs ~5 s until own is >= minGap behind the lead's rear again (relative position 11.8t-2.5t^2 only goes negative after ~4.7 s). Lock b therefore comes at v 1.8-7.5 m/s with the oncoming car 0.15-0.6 s away.
 - passGapNow (forward return into the gap ahead of the lead, vown.lua:16110, used at 17114) refused (gapWhy alongside / behind): with the oncoming car in the sweep there is no hard variant for the forward return (only backTrack has opts.hard).
 - No re-entry cooldown exists / is needed: the pass is never re-started; after the pass ends (passEnd "back") a normal new pass decision (dec p51/p52, "wait") is made, which is separate.
Current main (5549981c): q132b (passReturnNowPrefer, vown.lua:16601) only acts when okB is true; q132c only the lost-return after choice b; q103 phase B is level<100 (calm side), runs were level 150. None of them touches the alongside/brake refusals or the none->guard path. Same behaviour expected. (Case 1's crossing car is not fixable by pass logic.)

## 4. Minimal fix ideas (not implemented)
 F1 (targeted): in VEH.passStep choice=="none" branch (vown.lua ~17120), when not `behind` (alongside/ahead) and oncoming ttc >= ~1.2 s, try a hard forward return into the gap ahead of the lead: passGapNowT with an `opts.hard` that ignores the oncoming-lane sweep conflict (mirror of 0.4.8 A F2 for backTrack), requiring only own rear ahead of the lead's front + ~2 m. Head-on stop in the oncoming lane is worse than a tight cut-in.
 F2 (cheap fallback): in backTrack, do not early-return "brake"/"alongside" when opts.hard/opts.now; when alongside under urgent oncoming, set a speed cap at vL-1..-2 m/s (drop back) instead of a stop at stopA, so lock b arrives while v ~ vL.
 F3 (prevention, bold starts only): require the bold start's sight >= tPass_remaining_to_alongside * (v + vOncAssumed) (case 2/3: 165 m sight vs ~3.6 s pass at ~45 m/s closing = 160 m: zero margin).
Test: tests/lua/test_vown_integration.lua / test_vown_meet10.lua style (ge_drive + fake_traffic + fake_car): own 30 m/s out in the oncoming lane, lead 18 m/s in own lane with own front 2 m past its rear, fake oncoming car spawned (hidden at pass start) 100 m ahead at 20 m/s; assert st.pass.noneWay ~= "guard" persists < 1.5 s, own car back in lane (|lat| < 0.5) before bumper gap to the oncoming car < 0, min speed at lock >= 0.7 vL. Unit level: test_pass.lua backCase (line 854) already covers backTrack alongside/brake refusals; add a hard/now-with-alongside case.
