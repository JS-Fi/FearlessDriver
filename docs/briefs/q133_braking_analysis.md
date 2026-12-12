# q133: needless braking analysis (11 Dec 2026 drives)

Analysis only. No code was changed. All numbers come from the four JSONL logs in `data/pc/logs/`
(A = 222755, 0.4.23; B = 231117, 0.4.23; C = 233319_2, 0.4.24; D = 234117, 0.4.24).

## 1. Method (and what the log gives)

- The per-frame stream (rows without `event`, ~20 Hz) carries `speed`, `input.brake`, `plan.lim` (active limiter),
  `plan.veh_brake` (1 = guard brake), `plan.veh_id/veh_gap/veh_vl` (lead), `ge_state`. `tr_car` (~1 Hz) lists the
  traffic cars with `s` (longitudinal), `d` (lateral), `v`, `class`, `dir`. Event rows give the cause details.
- Braking episode: speed falls >= 3 m/s within <= 3 s (merged when < 1 s apart), only AI-driven frames. Guard brake
  episodes are the ones with `veh_brake=1` or a `veh_guard` brake/hold event in the window.
- Class = dominant `plan.lim` while the brake pedal was > 0.1 (vehicle = lead/standing car, lane = meet/lane cap,
  curve/crest/turn/corner_wait = bend), guard first.
- Needless rules (heuristic, stated so they can be argued with):
  - guard: the braked-for car never enters the own corridor (|d| < 1.0 own half-width + car half-width + 0.3 m) while
    it is 0..80 m ahead (or within 10 m behind) during the 1.5 s before to the end of the episode. Margin >= 1.5 m =
    needless, 0..1.5 m = borderline.
  - lead: (a) the lead appeared and was dropped again (`lead new` then `lead gone` for the same id) within the
    episode (flicker), or (b) the car braked >= 3 m/s BELOW the lead's own speed (undershoot, the brake was more than
    following needs).
  - meet/lane: the oncoming car passes with a centre separation >= 3.0 m (never the case in these drives).
  - bend, obstacle: needed. Crash stops excluded.
- Caveat: "needless" for lead brakes means "not needed to follow the lead", it does not judge whether the planner
  should have been going that fast (see section 4, cause 0).

## 2. Counts per drive

Driving time = frames with `ge_state=driving`. Brake pedal share = time with `input.brake` > 0.1 (full = > 0.95).
Episode counts exclude B's 25 `other_x` rows (the owner driving manually, `ge_state=manual`, not the AI).

| Drive | Driving s | Brake > 0.1 | Brake > 0.5 | Full brake | Episodes | Max speed | > 60 m/s |
|---|---|---|---|---|---|---|---|
| A 0.4.23 | 1308 | 30.6 % | 12.8 % | 4.6 % | 105 | 92.7 m/s (334 km/h) | 6 % |
| B 0.4.23 | 672 | 28.5 % | 7.7 % | 2.0 % | 68 (43 AI) | 69.8 | 0 % |
| C 0.4.24 | 402 | 30.7 % | 9.5 % | 4.8 % | 31 | 76.0 | 2 % |
| D 0.4.24 | 508 | 16.0 % | 4.8 % | 3.1 % | 42 | 49.5 | 0 % |

Episodes by class (n, brake-pedal seconds, kinetic energy shed in kJ/kg = sum of (v0^2 - vmin^2)/2000):

| Class | A | B | C | D |
|---|---|---|---|---|
| lead, needless: flicker | 16 / 78 s / 14.9 | 12 / 50 s / 5.2 | 7 / 30 s / 4.3 | 5 / 20 s / 2.6 |
| lead, needless: undershoot | 12 / 64 s / 6.1 | 10 / 42 s / 3.8 | 2 / 8 s / 0.4 | 6 / 18 s / 2.1 |
| lead, needed (closing on slower lead) | 10 / 31 s / 5.9 | 5 / 19 s / 3.8 | 8 / 35 s / 6.0 | 2 / 5 s / 1.3 |
| guard, needed (car in corridor) | 15 / 75 s / 19.6 | 7 / 36 s / 6.8 | 1 / 6 s / 1.0 | 9 / 22 s / 2.8 |
| guard, needless | 3 / 15 s / 4.2 | 1 / 13 s / 1.7 | 0 | 1 / 2 s / 0.4 |
| guard, unknown (no track data) | 5 / 25 s / 5.6 | 1 / 5 s / 0.7 | 0 | 2 / 3 s / 0.6 |
| bend (curve, crest, turn) | 19 / 49 s / 16.9 | 2 / 3 s / 0.7 | 1 / 1 s / 0.3 | 3 / 3 s / 0.3 |
| meet / lane cap | 2 (1 needless, 1 unknown) | 2 unknown | 6 unknown | 5 (4 unknown, 1 needed) |
| no limiter active ("none"/"reach") | 7 / 11 s / 2.9 | 1 | 4 / 6 s / 2.2 | 1 |
| crash stop (excluded) | 11 / 16.2 | 1 | 2 / 5.1 | 1 |

Needless share (flicker + undershoot + guard needless + meet needless), AI episodes only:
A 32 of 105 episodes (~30 %), 25.2 of 97.1 kJ/kg (26 %), ~157 brake-pedal seconds of 400;
B 23 of 43 episodes, 10.7 of 25.6 kJ/kg (the 26 kJ in B's `other_x` is manual driving);
C 9 of 31 episodes, 4.7 of 21.9 kJ/kg; D 12 of 42 episodes, 5.1 of 12.1 kJ/kg.
Minutes of needless-brake episodes (episode duration, not pedal time): A ~4.7 min, B ~2.9, C ~1.3, D ~1.8.
In A the "needed" classes still dominate the energy (guard needed 19.6, bend 16.9, lead closing 5.9), see cause 0.

Guard brake events (all `veh_guard action=brake`, whether or not they made an episode), car vs own corridor:

| Drive | Brakes | In corridor | Borderline | Needless (margin >= 1.5 m) | No track |
|---|---|---|---|---|---|
| A | 49 | 37 | 4 | 6 | 2 |
| B | 13 | 10 | 1 | 0 | 2 |
| C | 6 | 4 | 0 | 1 | 1 |
| D | 17 | 16 | 0 | 1 | 0 |

So the guard is mostly right (67 of 85 brakes have the car in the corridor, 79 %); its needless brakes are 8 (9 %), borderline 6.

Lead flicker: `lead new` followed by `lead gone` for the same id within 1 s: A 49 of 130 new leads, B 12/58, C 11/33,
D 7/30 (79 of 251 = 31 %). 0.4.24 (C, D) is not better than 0.4.23 here (33 % and 23 % vs 38 % and 21 %).

Brake heat (`stop_cap why=heat`): A 156 events (first at ge_t 429.5, capability down to 4.02 m/s^2), C 45 (first 359.8,
down to 4.21), B 1, D 3. Heat only appears in the drives that reached 60-90 m/s.

## 3. The crashes

### A, 222755, ge_t 467.8 (log: `stopping reason=crash`)
t438-442: following lead 567 at 40 m, 28 m/s; the lead "gone" at 442 (it moved to d 4.7..5.9 = other lane), the car
accelerates with no limiter (`lim=none`) 28 -> 91.6 m/s in 14 s (456), ~330 km/h. 456-460: bend ahead,
brake 1.0, 91 -> 64 m/s and `stop_cap heat` falls 7.8 -> 4.9 m/s^2 in one second (brake already hot from the earlier
brakings, first heat 429). 460-462: speed climbs again 64 -> 76 m/s with no limiter. 462: lead 667 appears at 185 m
(vl 15 m/s, `vl=15` is the SPAWN_V guess, real speed ~15-22), `veh_guard brake tc 3.67`, full brake from 76 m/s.
Gap 185 -> 134 -> 90 -> 50 -> 20 m over 5 s while speed only falls 76 -> 44 m/s (heat: capability 7.9 -> 4.4). Impact at
t468 into car 667 (gap -1.4 m, damage 1184) at ~27 m/s. Stopping from 76 m/s to 18 m/s at 4.4-8 m/s^2 needs 320-630 m;
the lead was seen at 185 m. Cause: a 330 km/h free run with no limiter in a road with 15-22 m/s traffic, detection at
~185 m only, and brakes already faded by the earlier needless / hard brakings (heat 429, 450 s).

### C, 233319_2, crash 1 at ge_t ~403.5 (`enc crash` end 403.6)
t380-383: free acceleration 62 -> 75 m/s (`lim=none`). 383: `lead new 43638` gap 189.7 m, vl 0 (a respawn guess, the car
is really an oncoming car at 26 m/s). Brake 1.0 for 2 s: 71 -> 59 m/s, `stop_cap heat` 6.2 -> 5.1; then `lead gone` the next
frame (flicker). 387-388: another full brake to 44 m/s (`lim=vehicle`). 391-392: guard brake for a side-crossing car 820,
and a lane cap, 55 -> 49 m/s. 392: `lead new 43721` at 380 m, vl 21.9 -> 15 -> 10 -> 4 -> 0.2 (a standing car), brake
starts at 395 (v 58.7, gap 305, br 0.88), heat 7.0 -> 4.2 m/s^2. 396-397: guard brake (tc 6.95), 205 m gap at v 42. 397:
`lead gone 43721`, brake released, the car re-accelerates (41.9 -> 48.9 m/s at 399) while the standing car is still
at 150 m, then guard brake for 820 (oncoming, tc 3.0) at 399, full brake 49 -> 25 m/s over 3 s, impact at 403
(damage 10063), most likely the standing / crossing car 721 (it was at s 56..101, d 3.4..5.2 beside the lane). Cause:
three false or short-lived leads/guard hits in a row (383, 388, 392) heated the brakes (capability 4.2 m/s^2) before a real
standing car showed up, and the lead on that car flipped to "gone" at 397 releasing the brake 200 m before it.

### C, crash 2 at ge_t ~462.6 (`enc crash` end 462.6)
t450-456: `lead 741` dropped (gone 450), no limiter, 36 -> 66 m/s in 6 s. 456: `lead new 820` at 158 m, 25 m/s
(vl 20.3 -> 13.4 -> 11.6 as its speed becomes known, it was braking), `veh_guard brake tc 3.99`. Brake only 0.45-0.74 (not
full) from 66 m/s: gap 107 -> 70 -> 36 -> 7 m while speed 60 -> 53 -> 45 -> 34 m/s. Impact at 460 (gap -0.4 m, 34 m/s,
damage 5298). No heat in this crash (`stop_cap` heat was 4.2 at 400 and recovered), the brake pedal stayed at 0.3-0.7
because the lead target was a moving comfort target (lead speed 20 -> 11) and the lane-cap/comfort plan did not
command full braking until the gap was gone. Cause: re-acceleration to 66 m/s into a lead that was detected at 158 m
and was decelerating, with a comfort-follow target instead of a hard stop plan (the hard stop only engages late).

## 4. Top causes of needless braking

### Cause 0 (root of the heat, not a classification): the planner runs far faster than traffic
`plan.lim=none` for 50 %+ of driving time, the car goes 60-92 m/s (6 % of A above 60 m/s) and then sheds 40-70 m/s to
meet 15-25 m/s cars. Kinetic energy of one such shed = 1.5-2 kJ/kg, a heat-fade needs ~3-4 of these in 60 s. Each lead
that appears late (150-380 m, `lead new`) at 60+ m/s is a full-brake event even when it is "needed".

### Cause 1: lead flicker (new -> gone within 1 s) with a full brake (79 events, 31 % of all leads; 40 episodes)
The brake starts on the first frame the lead is "new", and the lead disappears (lane change of the other car, oncoming
car mis-seen as lead, respawn speed guess `vL=15`/`0`). Examples: A 262 s (67 m/s, gap 499 m, brake 1.0, 67 -> 52),
A 368 s (65 m/s, gap 355, vl 15 = SPAWN_V guess, 65 -> 48), A 738 s (73 m/s, gap 209, vl 0, 73 -> 44), C 383 s
(72 m/s, gap 190, vl 0, 71 -> 53, the crash precursor), D 847 s (48 m/s -> 4 m/s).
Code: lead pick `GD.leadStop` common/fearless/guard.lua:881, comfort target `GD.comfort` guard.lua:1001, lead emitted/dropped in
`VEH.leadStep` vehicle/extensions/fearless/vown.lua:1743 (lead new/gone at :1862-1872, hold at :1946),
lead speed guess `M.SPAWN_V = 15` traffic.lua:96 (and 211: speed set to 15 along the heading when a respawned track has
< SPAWN_KNOWN seconds), `vUnk` handling traffic.lua:226-231, comfort filter `VEH.comfortFilter` called at vown.lua:~1840.

### Cause 2: lead braking below the lead's speed (30 episodes: A 12, B 10, C 2, D 6)
Comfort target / hard stop plan over-brakes: the car ends 3-25 m/s under the lead's speed, then re-accelerates.
Examples: A 628 s (32 -> 3 m/s behind a 27 m/s lead), D 901 s (31 -> 2 m/s, lead 22), D 1065 s (33 -> 7 m/s, lead 24),
A 424 s (53 -> 23, lead 30). Code: `GD.comfort` guard.lua:1001-1029 (target = vL + COMFORT_K * (gap - g); with an
unknown or guessed vL=0/15 and a large g the target is low), stopS / `st.leadStopS` and `VEH.comfortStop` in vown.lua:1790-1830,
`M.COMFORT_K = 0.3`, `M.REACT = 0.25` guard.lua:130,151. Related: lim `vehicle` entry ramp `entry = "vehicle"` vown.lua:952.

### Cause 3: guard brakes for cars outside the own corridor (8 needless + 6 borderline of 85 brakes, ~16 %)
`veh_guard brake` for an oncoming or side car that passes with >= 1.5 m margin. Examples: A 587.8 s (id 770, 48 m/s, tc 2.8,
margin 4.0 m), A 1060.0 s (id 674, 39 m/s, 10.1 m), A 1611.7 s (id 667, 37 m/s, 7.9 m), C 396.1 s (id 721, 45 m/s, tc 6.95, 2.9 m),
D 671.6 s (id 820, 20 m/s, 3.5 m). The guard is correct in ~79 % of cases and needless brakes are a minority in count but
each is a full brake at high speed (A: 4.2 kJ/kg). Code: `VEH.guardStep` vown.lua:2402 (`GD.check` call at :2420, brake send at
:2466, `VEH.CLEAR` release :2478), `M.check` common/fearless/guard.lua:566 (tc threshold), `VEH.laneGuardSkip` /
`VEH.nearGuardSkip` skip rules, `VEH.guardPassing`.

Not a cause here: meet/lane caps (`meet_cap`, `lane_slow`) account for 17 episodes with low energy (< 3.6 kJ/kg
total); no clear needless case could be established with the lateral-separation rule (all passes at 1.9-2.0 m centre
offset on 3.8 m hw roads, i.e. needed by geometry). Bend braking (A 19 episodes, 16.9 kJ/kg) is needed.

## 5. Not done

- No frame-by-frame confirmation that the dropped leads were physically leaving the lane (only `tr_car` 1 Hz).
- `no_track` guard brakes (A 2, B 2, C 1) and 12 "unknown" guard episodes could not be judged.
- Meet/lane cap needless-ness not evaluated with the road width (`hw` of the edge), only centre separation.
- Heat energy not modelled; the brake heat state (`bte`) was not tracked per frame (it is in the plan: `bte`).
- 0.4.24 vs 0.4.23 comparison is weak (C and D are 6 and 8 min of AI driving, A is 22 min).
- The pre-crash `veh_guard` hold events at C 399 s (id 820) were not traced to the guard decision.
- The 3 "lane" `solve_fail` cases (`lane_slow why=solve_fail`) were not examined.

## 6. q133b re-measured (12 Dec 2026): braking below the lead's speed is not a comfort-target problem
The undershoot rule above compared the own speed with the lead's speed at the start of the episode. Example A 628 s
("32 -> 3 m/s behind a 27 m/s lead"): the lead itself slowed from 27 to 3.8 m/s and the car followed it at a steady 28 m gap.
That is ordinary following, not needless braking.

Re-measured against the lead's current speed, with the brake > 0.15 and the own speed more than 3 m/s under `veh_vl` for at
least 0.5 s, there are 11 episodes in all four drives:
- lane cap (`lane_slow` "late", the meet logic while returning from or aborting a pass): 6;
- curve limiter: 2;
- guard brakes in the q132 pass-return case (A 219.9): 1;
- obstacle stop (B 497): 1;
- the comfort target (`lim=vehicle`): 1. That is B 780.7, 5.9 m/s under for 0.7 s.

The comfort target (`GD.comfort`, `VEH.comfortFilter`) does not over-brake in these drives, so q133b has no fix. The lane-cap
cases belong to the pass-return / meet logic (q132b).

## 7. q133c (12 Dec 2026): guard brakes outside the corridor. Recorded, not fixed
The three drive A examples brake for a car that was just respawned. Each car was tracked far behind under the same id
(s -369..-456) and then appeared 120-190 m ahead:
- 587.8: 24770, oncoming at 189 m, `tc` 2.78;
- 1059.95: 24674, class `off`, d -12;
- 1611.67: 24667, `crossing`, d -9.5, `tc` 3.4.

The guard braked on the first samples and released 0.2 s later each time, losing about 2 m/s.

The guard's settle hold for fresh tracks (guard.lua ~816, 0.4.4 P2) does not cover these cases:
- it holds only the `oncoming` class;
- it holds only a track first seen within `TR.FRESH_DS` 150 m;
- its curtain check gives up the hold for an oncoming car in the corridor at speed.

A candidate fix would mark a jumped track fresh at any distance and hold `crossing` / `off` respawns as well. It touches
safety-critical code and needs log replays to show the effect, so it is left for later. The brief allows this: fix only
with a clear general cause. The impact is small: 8 needless brakes of 85, each ~0.2 s.

**q133c tried and rejected (12 Dec 2026).** A distance-based hold for a just-respawned, unconfirmed track (gap beyond
v*(late + FRESH_S + margin) + v^2/(2*stopA) + 30 m/s * remaining hold + 5 m) was implemented (branch q133c-respawn-hold,
bcf203f / a06e21c) and reverted after review: the reserve covers the other car's closing only until the hold ends, not
during the own reaction and braking (a counterexample at 48 m/s, stopA 10, an oncoming car braking in our lane at 185 m
postpones a needed brake); a dropout or id swap can reopen the hold; a far jumped track kept the old settle hold after
confirmation. Making the reach safe removes the hold from the logged cases, so the 8 of 85 short brakes stay as they are.
