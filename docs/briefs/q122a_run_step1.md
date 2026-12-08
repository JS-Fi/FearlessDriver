# q122 step A: hold the speed up to a slower car, and start the pass from the run

Wish: docs/briefs/q122_run_up.md. This is the first implementation package. Two-way roads (motorway lanes are q115's).

## Diagnosis (log 183105, ge_t 3900-5170, commit 83eede4, 21 approaches with closing > 5 m/s at > 60 m)
- 19 of 21 lifted, median 131 m / 7.4 s before the lead with 18 m/s surplus. 14 of the 19: guard.comfort's target and its 4 m/s^2 entry ramp
  (VEH.comfortFilter, rebuildProfile). leadStop was never the first to bind (only inside about 40 m). By the formula q117 moves the lift to about
  45-50 m at 13 m/s surplus, but still about 185 m at 30 m/s. Not tried in game.
- 25 starts: median gap 27 m, surplus 1.3 m/s. Pass plans did form at 60-190 m from 23-48 m/s (31 "prep" rows), yet the start came only after the
  car had settled. Why is not in the log: gap and speed are missing from the evade events, the attempt's age from the "prep" rows.
- Ends of the 25: back "exit" 8 with NO oncoming car (oncClear true), abort validate 6, abort no_exit 5, rebuild 2, back oncoming 1, back gap 1, done 2.
- At the lift the pass side said: junction 5, nothing yet 5, sight 2, model 2, others 1 each. Seen oncoming cars were 5 % of the waits.

## Work, in this order, one commit each
1. Reproduce in the simulation (tests/lua/test_vown_pass.lua's harness): an open straight two-way road, lead 13 m/s, own car arriving at 31 m/s from
   300 m (and 25 against 17, 36 against 20), no oncoming car; the same with an oncoming car that has gone by before the car arrives. Print gap and
   speed at the lift, gap and surplus at the start, lowest speed, seconds until past. These are the before numbers.
2. The run: while a pass is wanted for this moving lead (known speed, not braking) the comfort target and its entry ramp do not slow the car until
   the last braking point: gap - followGap <= dv^2 / (2 a) + max(6 m, tRun dv), a = the real braking here (stopCap). From there today's comfort
   braking at the rate that is needed. leadStop stays as it is. tRun = ONE value per approach (lead id + generation): style.runT 1.0 s, absolute
   minimum in code 0.4 s; kept in st, logged in the dec row with the surplus speed. No random draw yet, only the hook.
3. The start from the run: find in the simulation what holds a ready plan ("prep", "rebuild", lead drift) at 60-190 m and take out what is only
   caution. A pass from the run must start in time to go by without lifting. Log gap, v and vL in the evade events.
4. Back "exit" with no oncoming car: with a clear oncoming lane, enough sight and surplus speed (or acceleration to get by) the car goes on.
   VEH.passFarSkip: with a large surplus decide at the last point where the way back behind the lead still fits; after it going on is better than an
   abort, unless an oncoming car really meets it.
Absolute limits stay: a seen oncoming car, the sight need, the hard stop, the ground. Not here: the oncoming time margin (passMargin), shoulder
passes (q124), the junction rule.

## Done when
- The three free-road cases pass without a lift that costs more than about 2 m/s; new tests hold it. When the pass is refused late (an oncoming car
  appears) the car brakes behind the lead without contact, also without ABS on asphalt; a test holds it.
- test_guard, test_guards, test_vown_traffic, test_vown_pass, test_pass, test_speed, test_parked, test_vown_pic pass. An old test that expects the early lift may move to the
  new behaviour with a comment; a new contact or off-road is a bug, not a test change.

## Game log of ee1fa40 (q115 + q117), 201806, ge_t 65-394, two-way road, Covet turbo: item 4 is the biggest fault now
14 starts in 4.7 min (before: 25 in 21 min), 1 done. 9 turned back with trigger "exit", 7 of them with no oncoming car (oncClear) and full throttle, gaining:
- 178.6-181.3: 28 -> 33 m/s against 26; lock "b" because sReal 222.1 > sEnd 217.2 (drift 2.11): 5 m. Brakes to 27 and returns behind.
- 170.9-172.4: 26.5 -> 29 against 17 -> 22; sReal 145.9 > sEnd 129.9.
- 254.4-257.0: 28 -> 33 against 28-29.7, lock "b" on carA = the passed car itself. 266.5-268.8: 25 -> 29.5 against 24-25, carA = a car further ahead (24950).
- 303 and 354: back "gap" at 35 m/s. Aborts before the divider: rebuild drift 2.0-2.3 (2), validate with vt 5.4-6.2 s, the passed car (2).
Wanted: past the divider, with no oncoming car and the sight for it, a passed car that speeds up or a return that has moved makes the return later (the
plan is stretched or made anew from here), not a "back". Back only for an oncoming car, sight that runs out, a closed road ahead, or when the car has
stopped gaining for a few seconds. Before the divider the same drift re-plans instead of aborting. A drift of 2 m against a car that speeds up is normal.
