# Throttle/brake pumping, log beamng_earth_20261213_220832, ge_t 200-204, 220-224, 640-644

Tables: win_200.txt, win_220.txt, win_640.txt (same dir; columns t speed thr brk | plan.v lim ffT ffB mT mB coast veh_gap veh_vl | ax ay steer k gear rpm).
No dedicated cap/target field other than plan.v + plan.lim (+ ffT/ffB); plan.curv ~0, steering ~0: curves play no part.

## 1. Finding: the TARGET itself flips, the pedal controller is not the cause
In all three windows the car closes on a slow/stopped lead (veh_vl 1..15 m/s, veh_gap 40..150 m, own speed 15..32 m/s).
plan.v alternates frame by frame between two regimes (10 Hz, 0.1-0.3 s each):
- lim=vehicle: plan.v 6-14 m/s UNDER speed (e.g. 222.33: v=14.6, speed 22.2) -> ffB 0.5-0.75 -> brake.
- lim=none:    plan.v = speed+0.1..0.3 (e.g. 222.24: 22.21 @ 22.0) with ap (accel) 4.6-5 -> ffT 0.8-1.0 -> full throttle.
Speed falls steadily on average (22 -> 15 in 2 s) but the pedals swap 0.8 <-> 0.7 every ~0.25 s; ax swings +4..-12 m/s^2.
Pedal output == ffT/ffB 1:1 (throttle=ffT, brake=ffB), so the controller faithfully follows a flapping plan.

## 2. Controller (not the problem)
common/fearless/control.lua longitudinal (~l.239-315) already has a coast band (aCoast=0.4 m/s^2, brakeOn hysteresis BRAKE_ON)
and an unwind; plan.coast=0.4 is present. It cannot help: aCmd jumps by 10 m/s^2 when the plan v jumps by 8 m/s.

## 3. Root causes (two threshold limit cycles in lead following, both with no hysteresis)
A) windows 220 and 640 (lead standing/slow, vL < COMFORT_ENTRY_VL=3 or just above):
 common/fearless/guard.lua M.comfort (l.1042-1068): `if not finite(gap) or gap >= 2*g then return nil, g end`, else cv = vL + COMFORT_K*(gap-g).
 g = f(OWN speed v): minGap + v*(REACT+obsDelay) + v^2/(2a) + followSlack*v. At v=22, a=8.4: g~46, 2g~92.
 So nil (no comfort target = free acceleration, "none") for gap>=2g, but at gap just under 2g the target jumps to vL+0.3*g ~ 14.6 (i.e. ~8 m/s below speed): a discontinuity.
 Feedback: brake -> v drops -> g drops -> gap>=2g again -> cv=nil -> throttle -> v rises -> g rises -> gap<2g -> brake ...
 Checked on the log: computed gap/(2g) is ~0.93-1.07 in both lim classes in windows 220/640, i.e. the car rides exactly on the 2g edge (gap 91-93 at v 22: none at 93.1, vehicle at 91.0).
 vown.lua VEH.leadStep (l.1944-1960) sets st.comfortV (+profDirty) at once on nil<->value; VEH.comfortFilter (l.2171-2177) smooths only RISES of a non-nil cv, nil and falls pass at once (design from 0.4.2 9d). COMFORT_MOVE=0.25 only suppresses small changes.
B) window 200 (lead moving ~14-15 m/s, closing 12 m/s, gap 77->38, not nil by the 2g gate: gap/2g ~0.65):
 VEH.runHold (vown.lua l.1797-1827) "the run": pass wanted -> cv=nil (keep speed, accelerate) while
 `hold = dv>=3 and gap-keep > dv^2/(2a)+max(6,tRun*dv) and not (wall < v*RUN_WALL_T)`. Each frame re-evaluated; r.freed is set when hold goes false but hold is NOT latched.
 hold false -> comfort braking (lim vehicle) -> dv and v fall -> hold true again next observation -> throttle. 'wall' (= leadS - s - v^2/(2cs)) vs v*1.0 is the likely trigger
 (my proxy X = gap+vL^2/20-v^2/(2*stopA)-v: none mean 6.5 vs vehicle 4.8 m, overlapping ranges, so consistent but not proven; exact leadS margin not logged). Pass events at 200-204 are "skip/reject (lead_braking, shoulder, oncoming)" retries = pass wanted but never executed, so the run stays armed.

## 4. Minimal fixes
A) hysteresis on the 2g gate: in M.comfort take a 'held' argument (or in leadStep keep cv) : gate = held and 2.5*g or 2*g, held = st.comfortV ~= nil. Better/also smooth the nil edge: when previous cv non-nil and new cv nil, ramp the target up (COMFORT_RISE) instead of dropping it (comfortFilter treats nil as "pass at once": treat nil as +inf rise at COMFORT_RISE).
B) latch runHold: if r.freed for this id/gen return false (reset only on new id/gen or when the lead is gone); and use wall < v*RUN_WALL_T*1.3 to leave but not to re-enter.
C) (optional safety net) rate limit plan.v/ffB<->ffT sign flips in vown profile consumer: min dwell 0.5 s after a throttle<->brake switch unless hard stop obsHard.

## 5. Test idea (tests/lua; see test_guard.lua, test_control.lua, sim.lua, fake_traffic.lua)
- Unit: GD.comfort(gap, v, vL=1.2, a=8.4, style) sweep gap 85..100 at v=22 -> assert continuity (|cv(gap-eps)-cv(gap+eps)| small) or that, with held=true, cv stays non-nil for gap<2.5g (currently nil at 2g edge -> fails).
- Closed loop with sim.lua + fake_traffic: standing lead at 150 m, own car 30 m/s, plan lim "vehicle"/none; count sign changes of (throttle>0.05)->(brake>0.05) over 4 s windows after the first braking; assert <=2 (currently ~10+). Variant with lead at 14 m/s and a wanted-but-blocked pass (st.passWant=id) for runHold latch.

## q164b findings (2026-12-13)
- The lead is not lost in the comfort code. With q164 the car brakes earlier and more smoothly (t=2.2 s: v=18.6, 96 m
  from car 301), and the evade planner's first attempt (cons=1, n=2, off=4.175) is accepted and committed at t=2.9 s.
  `leadStop` then skips 301 (`skip[301]="pass"`), so lead/leadS/comfortV go nil and the car evades both standing cars.
- Baseline 5549981c rejects the same attempt (`reason=speed`), then `late`, then `edge` (over by 0.06 m), so it never evades.
- Each q164 piece (B, A2, held) alone tips the scene; only all three off passes. COMFORT_HOLD_K 2.1/2.25 also fail.
- Next: diff the inputs of the evade "speed" gate at t~2.2 s (st.prof, comfortV, profile speed at the squeeze, decide_v;
  vown.lua ~2095-2110, cons.validate ~885-948, evader.lua planSolve/commitOrReplan). Decide whether the comfort target
  may influence the evade decision; if the planner is right, the five scenes need a premise that blocks the evade.
- Tooling: scratchpad one.lua runs one test by name filter (~20 s); debug via c.send("dbgq", ...), guard st.t with (st.t or 0).
