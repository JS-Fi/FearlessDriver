# q115: drive in a lane and change lanes on a one-way road; q116: follow closer, brake as the car really can

Customer 7.12. 17:05, first motorway drive with 9858991: "timid driving on the motorway", "even the game's own AI overtakes Fearless".
Standing line: bold passing everywhere, crashes acceptable, margins from his own clean passes.

## Evidence: data/pc/logs/beamng_earth_20261207_170111.jsonl, ge_t 111-200 (car "nine", no ABS, I-90, lanes "++", hw 4)
- 90 s, about 60 pass decisions in mode "lanes", NONE started: rebuild (most), no_ground, height/step 180-320 m ahead, no_gap, edge, clear.
- The car drives between the lanes (dev -1.6 .. +1.3), the traffic in lanes at d -2 and +2: every car of both lanes is its lead,
  veh_guard brakes 22 -> 18 m/s for cars beside it, and no line fits on either side. Event line_ne why "not_eligible".
- Cause: VEH.hasLanes / laneEligible need lb >= 1, so a one-way road always drives the "full" line.
- A motorway pass goes through the oncoming pass's machinery: an end point locked before the start, the whole line (250-500 m) probed,
  thrown away whenever the lead speeds up or the window moves. A lane change needs none of it.
- The speed: 22 m/s at 67 m behind a 20 m/s lead, 22-24 m/s at 100 m. guard.leadStop lets the lead brake at leadDecelMax 10 while
  the own stop is stopA 3.94 (no_abs). The guard's own full brakings in the same log: 21.8 -> 18.9 m/s in 0.3 s (about 9 m/s^2).

## q115: lane driving
- A known one-way carriageway with lf >= 2 (and lb 0), traffic in range: the car drives in a lane (centre: the map's width / lf), with
  the lane mode's existing bounds and entry (line.bounds "lane", st.laneEntry). No traffic in range: the full line as today.
- A small pure module (common/fearless/lanepick.lua) picks the lane at 10 Hz: per lane the nearest car ahead (gap, speed), the cars
  beside and the ones coming from behind; the lane that lets the car go faster wins. Hysteresis against flapping, but bold: a short
  gap is enough when the relative speeds keep the bodies apart during the change. Either side may pass. A change in progress may be
  taken back when the target lane closes.
- It is NOT a pass: no locked end point, no return, no sight need, no 300 m probe. The car stays in its lane until another is
  better. Ground and obstacle checks of normal driving stay. Cars of the target lane count as leads as soon as the change starts;
  the left car stops counting when the bodies no longer overlap.
- The existing pass (mode "lanes") on such a road remains only as the fallback when every lane is blocked (the shoulder, q113 wl/wr).
- Edges: lane count changes (2 -> 1, 1 -> 2, ramps), unknown lanes in between, a fade or route repair, the way into a corner or exit,
  left-hand traffic, three lanes. An absolute limit: never outside the carriageway's own lanes by a lane change.
- Two-way roads (also lf 2 with lb >= 1) as today.
- Log: an event "lane" for each choice that changes something (from, to, why, gaps, speeds) and its outcome (done / back / contact,
  time, speed gained), plus a rare sample of the choice to stay: the neural model will learn from these (q109).
- Acceptance scenarios, closed loop with the fake game (tests/lua/test_lanes.lua, test_vown_pass*.lua have the rigs): two lanes, leads at
  12-20 m/s in both, staggered 30-60 m: the car weaves through and ends ahead of all of them without contact; a slow car ahead and
  the next lane free: past it without dropping under the own speed by more than a little; a fast car from behind in the target lane: waits
  for it, then goes; side by side blockers: follows without flapping; leads that accelerate 11 -> 27 m/s as in the log.

## q116: following and braking
- A moving lead that is not braking: assume it brakes at most about as hard as the own car can (stopA and a little), not 10. A lead
  that does brake, a standing one, an unknown speed: as today.
- No-ABS braking: 0.35 of the grip is far too low a start for normal cars (3.94 here; really 8-9). Learn from short full brakings too
  (the guard's 0.3 s pulses, the ramp-up left out), and start higher; a really weak car (the Junker) comes down from its first
  measurements. Keep the profile's field brake.noabs and the rule that nothing is learned in a slide.
- Tests: the log's following case (20 m/s lead, the gap closes to about 1-1.5 s); a lead that brakes at 8 from there: no contact with
  a car that really brakes at 8; the weak car learns down; a standing queue unchanged.

## The owner's own drive as the model (same log, ge_t 322-375, "this is how I expect Fearless to work")
No ABS car, no lifting for traffic, brake used once (0.4). d: m from the carriageway's centre (hw 4, lanes at -2 and +2), right +.
| ge_t | own speed | what | own d when passing | lateral gap |
|---|---|---|---|---|
| 325 | 28-35 | right lane -> left, the car ahead 34 -> 14 m away at 11-13 m/s, right after two cars on the left | -1.3 | ~1.4 m |
| 334 | 72 | car in the right lane at 16 m/s, passed on the RIGHT SHOULDER | 5.3 | ~1.4 m |
| 338 | 86 | nearly standing car at d 1.1, passed on the left | -2.5 | ~1.7 m |
| 351 | 80 | both lanes blocked by three cars at 11-20 m/s: RIGHT SHOULDER, decided 110-125 m before | 6.2 | ~2.3 m |
| 353 | 80 | car at d 0.6, 17 m/s, passed on the left | -2.4 | ~1.1 m |
- So: closing at 55-65 m/s without slowing, the side chosen 100-150 m ahead, back towards the middle afterwards. The right (outer) paved
  shoulder is one more lane when the lanes are blocked or slower: q113's room (wl / wr) gives it; the median side never.
- The AI afterwards (ge_t 399-441) reached 65 m/s alone and then slowed to 20 for cars 100-500 m ahead (lim vehicle / reach).
- Not the AI's fault: the crash at 376-382. The owner handed over at 76 m/s, 80 m behind cars at 5 and 16 m/s in both lanes, and took
  over again after 1.2 s. Leave ge_t 375-399 of this log out of training (the AI's and the owner's rows).
