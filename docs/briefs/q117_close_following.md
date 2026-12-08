# q117: follow close, start the pass from close or with a run

Customer 7.12. 18:10: "the following distance to the car ahead is far too long. It is hard to overtake from that far, when just accelerating
up beside it takes its own time." For ALL cars and roads, not only cars without ABS (q116).

## Evidence (data/learn/rows.jsonl, x = [v, vL, gapL, ...]; the logs of 7.12.)
- AI passes that got done start from a following speed (v - vL < 4) at a gap of 18 / 26 / 32 m (median; lead 5-12 / 12-18 / 18-32 m/s),
  v - vL about 0.5-3 m/s. So the whole gap is closed by accelerating, in the oncoming lane.
- The owner's clean passes come with a median v - vL of 7-13 m/s: he does not settle behind the lead when he can go.
- Steady following with ABS (stopA 9-10): etk800 31 m at 15-20 m/s, 29 m at 20-25; luxsedan 19 and 38 m; vivace 25-28 m.
  guard.comfort's g* alone would be about 13-16 m there (0.8 s): something else holds the car back: find out what
  (VEH.readyGap = minGap + laneEntryLength, COMFORT_K 0.3, followSlack, the filter, the evader's refusals "speed" / "late").

## Wanted
1. Following a moving lead that is not braking hard: about 0.5-0.65 s, at least 5 m (20 m/s: about 12 m; 30 m/s: about 17 m), reached briskly,
   for every car. The lead's assumed braking about the own car's (q116's leadDecel also for ABS cars). A braking, standing or
   unknown lead as today. No throttle / brake pumping.
2. No falling back to make the line out fit: at equal speeds the lead moves on, so a pull-out needs little of the gap. Let the line out start
   from close (the catch-up counted), steeper within the grip, instead of VEH.readyGap's longer gap.
3. A run: coming up to a slower lead with a pass wanted and likely (the plan is there, sight and lane free or about to be), the car does not
   first slow to the lead's speed; it keeps its speed as long as braking behind the lead still fits. Waiting for an oncoming car to go by:
   time the approach so that the car reaches the lead with surplus speed just as the lane gets free, if that is a small change; else
   report it as the next step.
4. The committed pass's own safety checks (oncoming car, reserve, watch, way back) are not loosened.

q116 tried (1) for ABS cars: 7 test_vown_pass tests failed, one with a contact with an oncoming car (G1b). Find out why for each one; a test
that only encodes the old gap may be updated (list them), a contact is a bug to solve.

## Tests
Closed loop, ABS and no-ABS: follow at 15, 20, 30 m/s: the gap as above and steady; the lead brakes at 8 m/s^2: no contact for a car that brakes
9; a pass from following: time from the start until past and time in the oncoming lane before / after (both must get shorter);
a slower lead with a free road ahead: passed without dropping to its speed.
