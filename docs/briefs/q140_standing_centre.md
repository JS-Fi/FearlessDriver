# q140: car 24662 in the road centre, 0.4.29 drive (crash at 236.19 and a 57 s stall 257-314)

Log: `data/pc/logs/beamng_earth_20261213_012516.jsonl`. Both failures involve the same AI car 24662 at about (2061.8, -4365.2),
after a crossroads on a gravel road (hw 3.1, 6.2 m wide).

## What the log shows (the brief's premise was half wrong)

**24662 is not a standing car in part A.** It is the same car that stands there in part B, but it got there by driving at the
own car:

- 224.3: track `lead` at 13 m/s (a fresh track, spawn-speed guess), 225.4 `stopped` (v 0.3), 225.9 `lead new` gap 317 (vl 0.04).
  At that moment the lead stop was not due: at 31 m/s a comfort stop from a standing lead starts about 200 m out. The standing
  case itself (330 m) is covered by test_vown_standing (a).
- 226.58 `pass prep` oncoming + `evade probe pass:24662` (the pass planner owns it, so the lead stop and the parked probe skip it),
  227.26 `evade reject L:step`.
- 227.1: the track turns around: class `stopped`/`same` -> `oncoming`/`oncoming` (v 2.3, d 1.28 in the own lane, own d 1.2). The lead is
  gone (`lead gone` 227.149): an oncoming-class car is no lead. From here it drives at the own car, v 2 -> 4 -> 12 m/s.
- The world positions confirm it: at 235.0 the car is 28.7 m ahead on the path while the own car is 12 m from the crash spot,
  and the next second they hit with a closing speed of about 25 m/s (own 13 m/s, car 12 m/s, reported v 12.56). The path-`s`
  differences of tr_car are on re-anchored windows and not a speed measure, the reported `v` and the positions are.
- `cross` flapping (yield 229.84 / release 230.08, yield 231.49 / release 231.58): the car's class changes every second with the route
  windows (`crossing` d 5.4, `off` d 6.6, `oncoming` d 3.2, 1.3), the crossing plan sees it only while it is `crossing` and drops
  it at once when it is `off` or `oncoming`. 24754 (crossing, 1.7-2.2 m/s) is a creeping car beside it.
- 232.26 `meet skip wide` (own 3.1, need 2.8): the meeting planner decides "narrow" from the road's width alone
  (fearless/lanemode narrowAt), never from the oncoming car's lateral position. 24662 is at d +1.3..+1.6, the own line at d +1.2:
  both in the right lane, a head-on lane conflict that a 6.2 m road is "wide" for.
- 232.375 `veh_guard brake` (tc 2.9 s, d 1.29): the first and only reaction, at a closing speed of about 37 m/s, from 31 m/s: the
  car was hit at 7.7 m/s (damage 16762).

So A is **not** a missing comfort stop for a standing car in the own path: for the 1.2 s it stood, nothing was due, and the
class change took it out of the lead stop. The failure is the head-on lane conflict with an oncoming-class car in the own lane
on a "wide" road, which only the guard (tc 2.9 s) answers.

Not fixed (needs an owner decision, see proposal).

### Proposal for A

An oncoming-class car (moving, not parked/stopped) whose lateral band overlaps the own line's band (own half width + margin, the
car's width) over the stretch where they meet, is a **head-on conflict**, whatever the road's width:
1. `meet skip wide` is not taken for it (lanemode `narrowAt` also asks the lateral overlap at the meeting point from the track's d and
   half width against the own line);
2. it becomes a lead-like stop target at its position while it overlaps (comfort stop from the sight range, as for a standing
   car), released when its d leaves the band (it settles in its own lane);
3. hysteresis: a lead that turned `oncoming` within the last 3 s while it was in the corridor keeps its stop for that time.
Question for the owner: is braking for an oncoming car in the own lane (it will most likely correct itself after a second or two)
wanted at the cost of unnecessary slowing when AI cars drift over the centre line? The 0.4.29 case was a car turning around in a
junction and driving at the own car in its lane for 5 s.

## B: 57 s stall behind the same car, `evade_escalate` was late and lost again

The brief says no `evade_escalate` event came. It did: level 1 at 280.63 and level 2 at 287.62, not at 258 + 2 + 8 = 268 and
258 + 2 + 15 = 275 (the own car stood still from 258; `t 8.01, still 10.01` means the clock started at 270.62, not 258.5).
After 287.6 the level was gone again: the shoulder rejects at 300.5 and 312.5 show the unchanged allowance (edge_allow 5.72, as
at level 0/1: 5.71 at 272.9 and 283.1), and no new rise was logged (a reset restarts the 10 s).

Cause (vown.lua `VEH.escalate`, before q140): the clock `st.esc.since` was part of a record that was created by the probe's
call and reset whenever the call was missing for ESCALATE_GAP (1.5 s) or the obstacle id changed. Both happen all the time
while the car stands: the pass planner and the parked probe hand the car over to each other. A pending pass plan's cars are skipped
by the probe (`VEH.parkProbe`, `own[tid]`), `lead gone`/`new`, `dec p1..p6`, `pass skip busy/fit/standing` repeat every 4-8 s (267.5,
297.1, 301.2, 309.2, 313.2), at 267.47 the probe even decided the car beyond (24754, d 39.5) for 0.2 s. Each of these made
`st.obstacle` empty or another car for more than 1.5 s or changed `obs.id`, and the clock restarted.

Fix (this branch):
- `VEH.escMotion(k)` runs every frame (not from the probe): the own standing clock. Movement (> STILL_V, rolling back, sliding)
  drops `st.esc`.
- `VEH.escalate` no longer resets on a lapse of calls or on an obstacle change. The clock `e.seen` starts at the first report of a
  near (`VEH.ESCALATE_NEAR` 25 m) standing blocker and is dropped by own movement or by the blocker moving; the held time is still
  min(own clock, blocker stillFor) - stuckWait, so a blocker that began to stand late (or another car) still limits the level.
  A blocker beyond 25 m (the 24754 turn) is no blocker waited behind: no level, no reset. The q134b review guards (flipOk,
  flip_divider, esc_reset) are untouched.
- `VEH.ESCALATE_GAP` is removed.

Tests: tests/lua/test_vown_escalate.lua ("escalate q140: a lapse ..." and the reworked reset test).

### Would level 2's +0.4 m shoulder have been enough here? No.

At 288.15 (level 2 active since 287.6) the reasons were `Rs:empty, Ls:edge, Rsq:edge, Lsq:height`:
- `Lsq` (left shoulder, squeeze): earlier `edge` (-5.83..-5.94 against 5.71..5.72); with +0.4 the edge check passes, the ground probe
  then refuses it: `height_dz -0.3` at s 8.5 (a 0.3 m drop on the left shoulder; `backoff no_way:ditch/height`).
- `Rsq` (right): the info shows lat 5.89 against an allowance of 5.55, which already includes the 0.4 (level 2 plan): 0.34 m short
  after the extra.
- `Ls`, `Rs` (no squeeze): `edge`/`empty`: the corridor between the car's right face and the right edge is 3.74-3.96 against 3.96-4.12 needed.
The road beside the car is 2.0 m (hw 3.1, car 2.12 wide in the centre, d 0.35), the own car needs 2.8: the stall is a true squeeze
that the left ditch and the narrow right shoulder refuse. Level 2 does not solve this case, level 3 (crawl over a low obstacle)
is for static obstacles and not for a car. The stall ended by `data_recover stuck` at 314.2 (teleport 250 m forward).
Not done: nothing else (an owner decision would be e.g. to allow a crawl past a wreck at the shoulder's ditch edge).

## Left out

- The escalation stays for `src == "traffic"` obstacles only (parked/standing car probes). A pass plan's standing-car decisions
  (`src == "pass"`) are not escalated: they have their own reservation/flip logic (flip_divider) and no such decision ran in B.
