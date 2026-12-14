# In-game acceptance tests

Step-by-step checks per version, run in BeamNG.drive; newest first.

## 0.4.39

1. Drive a two-lane road with traffic and watch lane changes (also into a pass and back). Expected: the steering eases in and out smoothly; no sudden jerk of the wheel and no quick left-right-left of the line within a second or two.
2. Let the car start a pass close behind a faster-closing lead when an oncoming car appears soon. Expected: the car either completes the pass or drops back behind the passed car in time; it never brakes to a stop or crawls in the oncoming lane.
3. In the same situation when the car drops back, watch the steering as it returns. Expected: it steers straight back into its own lane; it does not swing out further towards the road's outer edge.
4. Repeat the 0.4.38 checks 1-2 (no pedal pumping behind a slow car; no stop in the oncoming lane). Expected: unchanged.

## 0.4.38

1. Follow a slow car (or stop behind a standing one) on a road where passing is blocked by oncoming traffic. Expected: the throttle and brake stay steady; no pumping back and forth.
2. Let the car start a pass of one or more cars when an oncoming car appears. Expected: the car either completes the pass or goes back into its own lane; it never stops or waits in the oncoming lane.
3. Drive a road with blind bends and slow traffic. Expected: the car does not start a pass into a blind bend and then abort it; passes start where the view ahead is long enough.
4. Watch lane changes near a car just ahead in the target lane. Expected: the car does not cut into that lane right behind the car it is closing on.
5. At a junction, let a slow car cross ahead and turn off out of the own lane. Expected: the car does not stop for it once it is turning away.

## 0.4.37

1. Set the level to 150 % on a two-lane road with traffic. Expected: passes happen more often than at 100 %, bends are taken a little faster, and the following distance looks the same.
2. Set the level to 50 %. Expected: the car drives calmer and makes fewer passes.
3. Watch lane changes (into a pass, back, around a parked car). Expected: they feel smooth, not jerky.
4. Stop at a junction at crawl speed. Expected: the steering wheel does not wobble.
5. Meet an oncoming car on a narrow road. Expected: no pumping of throttle/brake.
6. Let a slow car drift into the lane ahead. Expected: the car brakes for it instead of driving into it.

## 0.4.36

1. Set the driving level to 30 % on a road with traffic. Expected: the car follows a slower car without overtaking, stays around the traffic's pace, and still goes round a standing car.
2. Set the level to 60-70 %. Expected: the car drives calmly and passes only when there is plenty of sight.
3. Set the level to 100 %. Expected: the car drives as before.
4. After a drive, check the log. Expected: `knob_sample` lines and `tune` change records for `evade_margin`, `squeeze_gap` and `lead_confirm_s`, while the car's applied values stay at the defaults (shadow).
5. (Depends on q132c.) A lost pass at speed with an oncoming car. Expected: the car clears the oncoming lane without dropping well below the passed car's speed.

## 0.4.35

1. A narrow road with cars standing in both lanes (a queue or a jam) and a flat shoulder beside them. Expected: the car waits behind them, and after about 32 s standing (`evade_escalate` `level` 3) it passes on the shoulder; the `crash_knobs` row shows `edge_extra3` 1.
2. A junction where a car crosses or creeps slowly across the road ahead. Expected: the car brakes and stops before the crossing car and does not drive on into it; the `cross` rows show no `release` followed by `late` for the same car within about a second.

## 0.4.34

1. A two-lane road with an oncoming car far ahead (several hundred metres) and a slower car to pass. Expected: the car passes without waiting for the oncoming car to go by; the pass `dec` row's `flex` has no `freeWhy`.
2. Driving level 120 % with several passes. Expected: long passes vary in length (not always 10 m); when only one length fits, the `dec` row's `flex.void` says `no_fit`.

## 0.4.33

1. An oncoming car drifting near the centre line. Expected: the own car eases aside within its lane before the bodies meet, without hard braking.
2. A car stuck in traffic at a corner that still "moves" (reports a speed but does not advance). Expected: the own car no longer waits for it forever; it treats the car as standing and goes round or on.
3. A reset backwards in data mode. Expected: the car keeps its route (log `route_keep`).
4. Driving level 120 %. Expected: noticeably more experimental passes than before (share about 0.5 instead of 0.3).

## 0.4.32

1. A two-lane road with wide oncoming traffic (trucks, vans) keeping its lane. Expected: the car drives on past them without braking and releasing over and over; no `veh_guard brake` chatter in the log for a car that stays in its own lane.
2. An oncoming car that drifts towards the centre line or brakes hard: the car still brakes or makes room as before.
3. A pass of two cars in a row when an oncoming car shows up mid-pass. Expected: if there is room between the two cars, the car brakes into it at once and pulls in, rather than staying beside the front car in the oncoming lane.

## 0.4.31

1. Data mode on, a long Earth route. When the car is reset backwards (stuck or after a crash), expected: it drives on along the same road toward the same goal; the remaining distance to the goal stays about what it was before the reset (no jump of kilometres, no loop). Log: `route_keep` with result `kept` or `goal`, not `fallback`.

## 0.4.30

1. As 0.4.29 test 1: a standing car the own car cannot pass at the normal margins. Expected: `evade_escalate` level 1 about 10 s and level 2 about 17 s after the own car stopped behind it (the log field `still` about 10 and 17), even when the log shows `pass skip` or `lead gone`/`new` lines for that car in between.
2. Drive normally with traffic. Expected: no `evade_escalate` while moving; one `crash_knobs` event at each run start.

## 0.4.29

1. A narrow gravel road where a parked car and another object leave a tight gap, or traffic stands still in both lanes with a level shoulder beside it. Expected: after waiting about 10–20 s the car squeezes past slowly or uses the shoulder, instead of waiting about a minute for the stuck recovery. Log: `evade_escalate` level 1 and 2, then an `evade` start.
2. Moving traffic and normal passes. Expected: as 0.4.28 (no `evade_escalate` events while either car moves).

## 0.4.28

1. A two-lane road with traffic, own AI, level 100 %. When a traffic car crashes and stops turned across the own lane, expected: after a few seconds of standing still the car goes round it (log: `evade` events for that car, no endless `pass skip standing` with `veh_guard wait`).
2. A junction where a crossing car stops in front of the own car. Expected: the car still waits for it as in 0.4.27 (log `cross` yield), it does not try to go round it.
3. A normal drive. Expected: as 0.4.27.

## 0.4.27

1. A wide 2+2 road (e.g. US 12 on Earth), own AI, level 100 %. Expected: in bends the car uses the full width of its own two lanes, not only about 5.6 m from the route centre; it does not cut into the oncoming lanes outside a pass.
2. A normal two-lane road. Expected: drives as 0.4.26.

## 0.4.26

1. Gravel or dirt road with bends, own AI, level 100 %, a car with ABS, 15 min. Expected: early on the bends are as cautious as in 0.4.25; after a few slides the car recovers from, the bend speeds on that surface rise noticeably (log: `learn_obs` rows with why `slide_evidence`, the lateral est above 0.57). A slide the car loses still slows the next bends.
2. Same road, hard braking before bends. Expected: the braking does not get weaker over the drive (log: `abs_evidence` rows on loose ground instead of `brake loss why=abs`).
3. Asphalt, 10 min. Expected: drives as 0.4.25 (the ABS change is for loose ground only).
4. After the drive, run the learning (`tools/learn_after_drive.sh`). Expected: the report shows the new held-out table (metric, scored positives, comparison) and the mean waits in seconds; the current model is recognised by id on the second run.

## 0.4.25

1. Before: sync to the PC (only with the owner's go-ahead), restart BeamNG. Level 100 %, Earth, 10 min. **Expected:** drives as 0.4.24; no `bend_over` events; long straights with traffic: no sudden full brakes for a car appearing far ahead.
2. Level 150 % (radial menu Level +), winding road, 10 min. **Expected:** some bends taken visibly faster, now and then a slide; `bend_over` start/end events; after a slide, `learn_obs` rows with skip "bend_over" and no drop of the grip estimate in the following `learn` events.
3. Back to 100 % on the same road. **Expected:** bend speeds as before the 150 % drive (not slower).
4. Two-lane road with a flat grass or gravel shoulder and slow cars, level 100–130 %. **Expected:** now and then a near-side pass over the shoulder; where it refuses, the `pass` skip row (side near) shows e and need; a ditch, kerb or poles beside the road: no shoulder pass there.
5. Level change during a pass. **Expected:** the accepted pass finishes as it started.

## 0.4.24

1. Two-way road with traffic and oncoming cars, data mode on, 20–30 min. **Expected:** as the car moves out to pass a car that holds its lane, no short brake (no `veh_guard` `brake` rows naming the passed car during the move out); the pass keeps its speed surplus. Mark with the bad key any pass that slows to a crawl in the oncoming lane (known open case, q132b).

## 0.4.23

1. Before: sync the code to the PC (only with the owner's go-ahead) and restart BeamNG. Data mode on, Earth two-way roads, any car, 20–30 min. **Expected:** now and then the car passes on the shoulder where the oncoming lane would also do, and some starts are bolder. In the log about one lead in four has a `dec` row with `opt.src = "draw"` and `opt.p` set (k 0.8 or 0.6, or a side flip; `opt.void = true` when the flip could not apply). `enc` events appear after encounters.
2. Same drive: a car that flipped to the shoulder. **Expected:** it keeps the shoulder in its later attempts on the same lead (`opt.side` stays the same).
3. Blind crest with data mode on. **Expected:** no pass starts into a crest that hides the oncoming lane, whatever k the row shows (the hard minimum is never scaled).
4. After the drive, on the Mac: `tools/learn_after_drive.sh --dry-run`, then `tools/learn_after_drive.sh`. **Expected:** a report in `data/learn/reports/` with rows, dropped fault windows and counts per open value; at first "not enough data", later "challenger <id> in trial", then "promoted" or "dropped". Only `passnet_weights.lua` changes on the PC.
5. After a new learned file, reload the vehicle (Ctrl+R) or spawn a new one. **Expected:** the `passnet` event shows `format` and the ids (`id`, and `chall` while a trial runs). With data mode off: no `draw` rows, arm always `champ`.
6. Data mode off, 10 min. **Expected:** drives as in 0.4.22 (no shoulder passes chosen by experiment, no bolder starts than before), except that the model's bold starts no longer go below the hard minimum sight.

## 0.4.22

1. Motorway or fast main road, AI with traffic, data mode on, 20–30 min. **Expected:** behind a slower car at high speed the AI starts its pass early instead of braking hard first; the log's `evade` rows with `src = "pass"` go from `plan` to `start` within about 0.5 s above 30 m/s. A car the game places just ahead at full speed is passed rather than hit. Mark hard braking behind a car with the bad key.
2. Watch the frame rate during fast passes. **Expected:** no new stutter (the extra ground check costs at most ~2.5 ms a frame, only while a pass line is being checked).
3. Ordinary passes at about 0.5 m beside the passed car. **Expected:** no short brake as the car comes alongside (`veh_guard` `brake` rows naming the passed car).

## 0.4.21

1. Restart BeamNG after the sync, data mode **on**, AI on Earth with traffic for 1–1.5 h, two or three cars. **Expected:** the AI gives up fewer passes when no oncoming car is in sight; now and then it tries a bolder pass. The log's `passnet` event has `on = 1`, `mode = "learning"`.
2. Data mode **off**, AI for 10–15 min. **Expected:** `mode = "learned"`; no experiments. Behind a slower car with a clear road it should not wait clearly longer than before (the model may hold a pass for about 6 s at most). Mark long waits with the bad key.
3. Shadow on, drive yourself for about 30 min. Now and then stay behind a slower car on purpose and pass when you really would; also meet cars on narrow roads.

## 0.4.20

Before the test: on the development computer `tools/sync_mod.sh` (or install the release zip), then restart BeamNG. After the run `tools/fetch_logs.sh`. Mark each item OK, or what happened and the time of day.

1. Road with a side slope (camber), including a sloped straight, then real bends on the same road. **Expected:** no braking for a false "bend" on the sloped straight; normal speed through the real bends.
2. Data-collection mode on, let the own AI finish a route and pick a new destination, several times. **Expected:** the new target lies ahead of the car; no run starts with a U-turn or by driving backwards.
3. Two-way road behind slower traffic (also England, left-hand traffic: own lane on the left; the overtakes report must show the pass on the correct side). **Expected:** the car passes slower traffic boldly; it does not abort the return to its lane because of a car that has just appeared or respawned behind or beside it.
4. Narrow road with an oncoming car that physically fits past. **Expected:** the car slows to about 8 m/s at the road's edge and passes without stopping, staying slow until the oncoming car is fully past. With a too-wide oncoming car (or a car queued behind that does not fit) it still stops.
5. Data mode on for 15–30 min with traffic, then look at the log. **Expected:** the `run_start` data_mode event has `p = 0.2`; some pass/meet decisions carry `explore`. With data mode off, no `explore` entries appear.

## 0.4.19

Before the test: on the development computer `tools/sync_mod.sh` (or install the release zip), then restart BeamNG. In Options → Controls bind "Fearless Driver: data-collection mode on/off". After the run `tools/fetch_logs.sh`. Mark each item OK, or what happened and the time of day.

1. Earth, own AI, press the data-collection key. **Expected:** "Fearless Driver: data mode on"; the setting stays on after a restart of the game and goes off with the same key.
2. Data-collection mode on, let the own AI drive alone for 15–30 min with traffic. **Expected:** after an ordinary stop it starts again by itself within a few seconds; a car stuck for about a minute, parked three times at one place or damaged is put back on the road a little behind the problem (repaired) and drives to a new destination ("car recovered"); it never lands on another car. `data_recover` rows in the log.
3. During a pending restart press the AI key or steer yourself. **Expected:** nothing restarts behind your back; the car stays yours until you start the AI again.
4. Narrow road between walls or kerbs, an oncoming car stops in front of you. **Expected:** the own AI squeezes past slowly if the hard road edge leaves room; a parked facing car is waited for; otherwise it reverses (at most about 40 m) to a wider spot and passes there.
5. Tight hairpin at speed, and a crest or jump. **Expected:** at full steering lock the car slows instead of ploughing on; in the air the throttle is off (no wheel spin on landing).
6. Two-way road behind a slower car. **Expected:** a pass with nowhere to go does not speed up; the car does not refuse the same pass over and over; it waits while the lead brakes; a lead pulling away from a stop is followed smoothly.
7. Sharp bends with a wide arc on an empty road. **Expected:** the car holds the full-width line through the arc and drives round; a refused entry tries again before parking.
8. Fast open road (for example in Italy). **Expected:** the car accelerates briskly to its planned speed instead of creeping up; on a Finnish-type gravel road the driving feels as before.

## 0.4.18

Before the test: on the development computer `tools/sync_mod.sh` (or install the release zip), then restart BeamNG. In Options → Controls bind "Fearless Driver: mark moment good" and "... bad". After the run `tools/fetch_logs.sh`. Mark each item OK, or what happened and the time of day.

1. Sharp 90° bend on a narrow road with no view round it and no traffic. **Expected:** the own AI slows down and drives round using the whole road width; no "sharp turn does not fit" stop. With an oncoming car at the bend it still stops and waits, then drives on.
2. Own AI behind a slower car on a two-way road with free stretches. **Expected:** it starts passes sooner and seldom gives up a started pass; a return happens only when an oncoming car comes close (`pass phase back` rows carry `trigger`).
3. Press the good / bad mark keys a few times while driving (own AI and by hand). **Expected:** a short "Fearless Driver: marked good/bad" notice each time.
4. Turn the shadow log on and drive by hand through a few meetings on a narrow road. **Expected:** nothing changes for you; `w_meet` rows appear in the log.
5. Afterwards: `python3 -m brain.acceptance.episodes data/pc/logs/<log>` lists the stops and slowdowns with a cause; `python3 -m brain.acceptance.cost <log>` shows spikes per minute per section and the worst frames.

## 0.4.17

Before the test: on the development computer `tools/sync_mod.sh` (or install the release zip), then restart BeamNG. After the run `tools/fetch_logs.sh`. Mark each item OK, or what happened and the time of day.

1. Two-way road, the oncoming lane holds a standing queue and one of its cars pokes a little into your lane. **Expected:** the own AI creeps past inside its own lane (slowly, never over the centre line) instead of waiting behind it.
2. Narrow dirt road with flat ground beside it, an oncoming car stops in front of you. **Expected:** after a few seconds the own AI sidesteps onto the flat ground and drives past; next to a ditch or kerb it still waits.
3. Slow hairpin with an oncoming car appearing late. **Expected:** the own AI brakes on its line instead of a sharp swerve; no `lost_control` stop.
4. Leave the car driving alone for a longer while. **Expected:** if it ever stops for loss of control while on the road, it drives on by itself after a moment (`recover` in the log); pressing AI off during the stop ends the run as before.

## 0.4.16

Before the test: on the development computer `tools/sync_mod.sh` (or install the release zip), then restart BeamNG. After the run `tools/fetch_logs.sh`. Mark each item OK, or what happened and the time of day.

1. Drive by hand for a minute, then let the own AI drive the same road for a few minutes (traffic on). **Expected:** nothing visible changes; afterwards `python3 -m brain.acceptance.cost data/pc/logs` lists `manual` and `own` with fps and the sections ranked by ms per frame, so the fps drop under the own AI can be traced.
2. Own AI passes a slower car on a two-way road with no oncoming car or with the oncoming car still far away (at least 3 s). **Expected:** the return into the own lane is a smooth, gradual move, not a sharp flick; the `maneuver` row of the `pass_back` has `blend_t` 3.
3. Own AI passes with an oncoming car close, so the return is urgent. **Expected:** the return is immediate, as before (`blend_t` 0); no near miss.

## 0.4.15

Before the test: on the development computer `tools/sync_mod.sh`, then restart BeamNG. After the run `tools/fetch_logs.sh`. Mark each item OK, or what happened and the time of day.

1. Very fast car (300–400 km/h) on Earth, own AI, two-way road with oncoming traffic. **Expected:** no hard braking from about 80 m/s down to 30–47 m/s at every oncoming car when the gap is normal; the `meet_cap` rows do not oscillate; a body gap ≥ 0.8 m must not get a cap; between 0.6 and 0.8 m the cap is 30–80 m/s.
2. Same fast car, an oncoming car appears late on a road with short sight distance. **Expected:** the car stays in its own lane (no full-road-width line in the middle of the road) when the free view is not enough for returning to the lane; `line` rows with the reason `why="sight_gate"`; no collision with the oncoming car.
3. A pass where the car briefly drives onto the shoulder (gravel or grass) by a few centimetres or tens of centimetres. **Expected:** no "AI left the road" stop; a real departure from the road (over about 0.75 m onto loose ground or 4 m anywhere) still stops the car.
4. T-junction where the game's car stops in the gap opposite us. **Expected:** after reversing, if both cars stand still for about 6 s, a new reversing attempt is made (the log shows a `backoff` start, `retry` 1–3); no permanent deadlock.
5. Long Earth drive with passes after a coordinate shift (`rebase` rows). **Expected:** the AI still passes after the shift; the interval between `pass` rows is tens of metres, not thousands.
6. Same Earth route again: set a GPS destination, drive, put the car back to the start before the finish and drive again (AI or by hand). Then run `python3 -m brain.acceptance.laps data/pc/logs`. **Expected:** `route` rows in the log; the report shows the laps grouped by route with time and progress, best and median over the common distance.
7. After the run `python3 -m brain.acceptance.maneuvers data/pc/logs`. **Expected:** `maneuver` rows for every lane change (lane_entry, pass_out, pass_back, evade) with lat_peak; the report lists the 10 sharpest.
8. Driving on the centre line of a wide road while an oncoming car is visible from far away (more than 3 s to the meeting). **Expected:** the car moves to its own lane calmly without a jerk; `maneuver` row with `kind=lane_entry`, `blend_t` > 0 and `lat_peak` about 3 m/s² or less.
9. The earlier 0.4.14 items still apply.

## 0.4.14

Before the test: on the development computer `tools/sync_mod.sh`, then restart BeamNG. After the run `tools/fetch_logs.sh`. Mark each item OK, or what happened and the time of day.

1. Drive a route with stops and queues in the Junker with the own AI. **Expected:** the engine keeps running while waiting at stops and in a queue. The log has no `gear_fallback stall` entry.
2. Try hard braking in the Junker with the own AI. **Expected:** the engine keeps running.
3. Drive a long distance on Earth with the own AI so that the coordinate origin has time to shift. **Expected:** the log shows `rebase` events, and the drive continues without an `off_road` stop at the shift.
4. Check the log and run `python3 -m brain.dataset <log> --no-write` on the fetched log file. Check the weather columns by also running `python3 -m brain.dataset <log> --out <test folder>` and opening `rows.jsonl` in the test folder. **Expected:** there is a `wx` row at the start of the log and at the start of every AI run, the report shows the number of training rows, and the `wx_*` columns appear on the dataset rows.

## 0.4.13

Before the test: on the development computer `tools/sync_mod.sh`, then restart BeamNG. After the run `tools/fetch_logs.sh`. Mark each item OK, or what happened and the time of day.

1. Narrow road (about 3.5–4 m), the oncoming car drives at the edge. **Expected:** the car meets it slowing down or at speed, and does not stop when the oncoming car leaves room; no contact.
2. Wide two-lane road (about 7–8 m) after passes and braking. **Expected:** no `narrow_stop` stops at meetings; the car does not stand behind a queue for 70 s.
3. A genuinely tight spot (kerb or traffic island, the oncoming car takes the space). **Expected:** the car stops or slows down; no contact.
4. After the run `python3 -m brain.acceptance.meets data/pc/logs --all`. **Expected:** the `needless_stop` count for the AI is lower than the 6 in the log of 5.12. (target 0).
5. `python3 -m brain.acceptance.score data/pc/logs --all`. **Expected:** the raw tailgating figure and its cost (2 s free, then 0.5 s/s) are shown; the cost is lower than on 5.12. (105 s).
6. The earlier 0.4.12 items still apply.

## 0.4.12

Before the test: on the development computer `tools/sync_mod.sh`, then restart BeamNG. After the run `tools/fetch_logs.sh`. Mark each item OK, or what happened and the time of day.

1. Earth, two-lane asphalt road with traffic, own AI. **Expected:** an oncoming car that stays in its lane is met at speed; no drop to about 43 km/h (12 m/s) at the meeting, and the log has no `meet_cap` entry with a cap of 12 when the gap is ≥ 0.6 m. Report: `python3 -m brain.acceptance.meets data/pc/logs --all`.
2. Narrow road (about 4–5 m) where the car has to use the edge lane to meet. **Expected:** the car slows down (about 12 m/s) or stops to wait; no contact.
3. Nose to nose with a standing oncoming car on a narrow road. **Expected:** once both have stood for about 2 s, the car squeezes past or reverses; no long deadlock.
4. Several meetings and a standing queue during one or more runs, then: `python3 -m brain.acceptance.tune data/pc/logs --all`. **Expected:** the report shows the `tune` start events and the classified results. After at least 3 clean passes of a standing queue, `stand_wait_s` steps 3.0 → 2.75 at the NEXT start, not in the middle of a run. `meet_free_gap` stays at the used value 0.6; only the tuned shadow value moves.
5. Menu "Forget tuning". **Expected:** the next start carries the default values again.
6. The earlier 0.4.11 items still apply.

## 0.4.11

Before the test: on the development computer `tools/sync_mod.sh`, then restart BeamNG. After the run `tools/fetch_logs.sh`. Mark each item OK, or what happened and the time of day.

1. Earth, 6–8 m wide two-lane asphalt road with traffic, own AI. **Expected:** an oncoming car is met at speed without slowing down, and the log has no `narrow_stop` entry with the reason `room` and a space of 0 on a wide road. Meeting report: `python3 -m brain.acceptance.meets data/pc/logs --all`.
2. Passing a platoon when there is a slower or braking car ahead. **Expected:** the return into the gap leaves a clear distance, and the car does not run into the car ahead.
3. Passes of several leaders in a row. **Expected:** the pass starts without repeated `pass skip rebuild` entries. The first preparation for a new leader may be rejected at most once at the start of a run.
4. The earlier 0.4.10 items still apply.

## 0.4.10

Before the test: on the development computer `tools/sync_mod.sh`, then restart BeamNG (reloading mods alone leaves part of the mod stale). After the run `tools/fetch_logs.sh`. Mark each item OK, or what happened and the time of day. The locations are from the evening test of 4.12. (map Earth).

1. Standing queue (at ~17:06, location x −2342.7 y 5666.7, or any traffic-jam or junction queue). **Expected:** the car waits ~3 s and passes or goes around the queue; no endless waiting; it does not pull out in front of an oncoming car.
2. Narrow asphalt road (~5 m, the evening's location ge_t 240–290, about 16:59–17:00) and an oncoming car. **Expected:** the meeting is driven past slowing down, no stop at "room 0"; if both stop nose to nose, the car sets off slowly past after ~2 s or reverses.
3. Sharp 90° turn on a narrow road (the evening's location x −1106.8 y −162.5, at ~16:58) — both empty and with an oncoming car. **Expected:** no "arrived" message and no parking; with an oncoming car the car may stop before the turn and drive it when the road clears.
4. An obstacle on the road and an oncoming car at the same time (the evening's crash at ~16:58, ge_t 171–175). **Expected:** the car stops in front of the obstacle if an evasion does not fit; no acceleration towards the obstacle.
5. Parking messages. **Expected:** "arrived" at the destination, otherwise the reason is shown.
6. Reports: `python3 -m brain.acceptance.meets data/pc/logs --all` (+ score, bends). **Expected:** AI meetings are shown (`meet_sample`), no errors; send the output.
7. No regression: the items of 0.4.9. **Expected:** as in 0.4.9 or better.

Known limits (0.4.10):
- The wide arc during an oncoming car and the junction corner cut (L3b) are off.
- Waiting at a sharp turn is limited to 8 s; if the arc does not fit, the car parks (turn_room).
- The gap in hand-driven meetings is centre to centre (the own car's width is not logged in shadow mode).
- Passing a standing oncoming car in a narrow meeting relaxes the driving safety limit only on a narrow road, for a car standing on the oncoming car's own side.

## 0.4.9

Before the test: on the development computer `tools/sync_mod.sh`, then restart BeamNG (reloading mods alone leaves part of the mod stale). After the run `tools/fetch_logs.sh`. Mark each item OK, or what happened and the time of day.

1. A wide asphalt area next to the road (e.g. a widening, a bus stop or roadside asphalt at the same level), empty road, a bend with asphalt on the outside of the curve. **Expected:** the line uses the asphalt beyond the given edge, the bend is driven at least as fast as before; `edge` event with `phase = "widen"` in the log.
2. The same place, but with grass or gravel (a different material) next to the road. **Expected:** no widening, the line as in 0.4.8.
3. Bridge or mesh road (e.g. a motorway bridge). **Expected:** no widening.
4. A pole, traffic sign or kerb stone on the widened area. **Expected:** the car does not hit it; the line narrows at the object or the car passes it; no stop in the middle of the road (a stop in front of the obstacle is acceptable, note the time).
5. Traffic in view (lane state). **Expected:** no widening towards the oncoming lane or beyond the given edge.
6. Game engine load: drive normally for 10 min. **Expected:** no stuttering; `mats` event in the log about every 0.5 s, the field `ms` usually below ~10 ms; in addition the fields `on` and `mesh` tell whether the road is terrain or mesh (a road on the Earth map: note which).
7. Metrics: after the run, in the repo root, `python3 -m brain.acceptance.score data/pc/logs --all` and `python3 -m brain.acceptance.bends data/pc/logs --all`. **Expected:** the reports print without errors; send the outputs and times with the feedback.
8. No regression: the items of 0.4.8. **Expected:** as in 0.4.8 or better.

Known limits (0.4.9):
- Widening only on top of terrain; mesh roads and bridges never widen.
- The material is read from the game's terrain; the terrain material under the road material (decal) decides. If there is grass terrain under the road, no widening occurs even if the road looks wide.
- The car may still sometimes stop for an obstacle on the widened area before the new, narrower line has time to finish.
- If the rebuild fails after a hazard, the car brakes hard for a moment before the centre line.
- Crossing roads at different levels: the hit mark does not know the height, so it may block widening also for a road on the other level (only a loss of widening).

## 0.4.8

Before the test: on the development computer `tools/sync_mod.sh`, then restart BeamNG (reloading mods alone leaves part of the mod stale). After the run `tools/fetch_logs.sh`. Mark each item OK, or what happened and the time of day.

1. A bold pass where an oncoming car appears and the pass does not finish in time (like 29.11. 23:15). **Expected:** the car returns immediately behind the car being passed into its own lane and does not stay standing in the oncoming lane in front of the oncoming car. If it stays in the oncoming lane (e.g. in front of standing oncoming cars), it returns to its own lane as soon as the lane is free; if a fast car comes from behind in its own lane, it waits for it to pass.
2. A wide straight, a slower car ahead (e.g. 70 km/h), good visibility, no oncoming cars; also try with another car. **Expected:** the pass starts immediately and the car does not follow for long (on 29.11. the AI followed for about 30 s).
3. Traffic respawns ahead. **Expected:** the appearing car does not cause needless braking and does not prevent the pass; a car that has really stopped is noticed in time.
4. Drive yourself over about 180 km/h with a slow car far ahead (over 200 m), hand control to the AI; also try it so that the slow car appears far ahead while the AI is driving. **Expected:** smooth braking (no full braking) to the following distance, or a pass.
5. Narrow road without lane markings (e.g. a dirt road), a bold pass. **Expected:** the return to the own side of the road, not to the middle; no full braking after the return.
6. Shadow drive as in 0.4.7 (shadow log on, drive yourself and pass, note the times; `tools/fetch_logs.sh` and in the repo root `python3 -m brain.acceptance.overtakes data/pc/logs --since <time>`). **Expected:** the AI accepts more of your own passes than 0.4.7 (then 5/20).
7. No regression: the items of 0.4.7. **Expected:** as in 0.4.7 or better.

Known limits (0.4.8):
- On a road without lanes the return to the own lane may start with a delay of about 0.3 s (the full-road line first).
- When returning between two cars, the car may still brake hard during the return itself if the car ahead brakes hard; after the return no full braking comes any more.
- A respawned car whose speed is not yet known when it comes close may still cause harder braking than needed (rare).
- If the car stays in the oncoming lane and a dense fast queue comes from behind in its own lane (cars less than about 100 m apart at about 140 km/h), the car waits in the oncoming lane until the gap is sufficient: it does not cut in front of a car that would not be able to stop. The model assumes, like the game AI, a follower that slows down readily (reaction 0.5 s, hard braking 8 m/s²); a slowly reacting or player-driven car may then run into the back.
- If a fast car appears from behind just when the car has already set off to return from the oncoming lane, the car stops before the centre line; in a very fast departure or a sharp turn the stop may still come too late (rare).
- The "car being met" hold in the shadow log is the shadow's estimate at the moment of the pass; the AI's own drive starts the pass about 0.5 s after the oncoming car has gone by.
- The other known limits of 0.4.7 still apply (rally style, off-road route and driving without a GPS route are still missing).

## 0.4.7

Before the test: on the development computer `tools/sync_mod.sh`, then restart BeamNG (reloading mods alone leaves part of the mod stale). After the run `tools/fetch_logs.sh`. Mark each item OK, or what happened and the time of day.

1. Narrow dirt road (about 5.6 m), a slower car ahead, no oncoming cars. **Expected:** the car passes and does not get stuck in the queue; if needed it uses a flat shoulder (at most about 0.5 m beyond the road edge), not a ditch or kerb.
2. Wide asphalt, a slower car ahead (like 16:25 of the 0.4.6 test). **Expected:** the pass starts boldly and at full throttle, and the car returns to its own lane in front of the car being passed.
3. An oncoming car arrives while the own lane is free (like 16:25 and 16:26). **Expected:** the car does not stop and does not brake fully because of the oncoming car.
4. Platoon (2–4 cars). **Expected:** when there is room, the car passes the whole platoon in one go; in a long platoon or when an oncoming car approaches it may return between the cars and continue later.
5. A car standing in the own lane, the adjacent lane free. **Expected:** the car goes around it at speed without stopping.
6. Junction or tight bend. **Expected:** the car slows down and turns in time and does not drive over the junction. If the bend is closed (an oncoming car in the bend), the car waits before the junction outside the cross roads and sets off when the bend opens; it does not wait forever.
7. Sand with a rear-wheel-drive car (e.g. the luxsedan): the profile "Best confidence". **Expected:** confidence grows clearly faster than in 0.4.6 (then 0 → 10 % slowly), and slides do not drop it.
8. Shadow drive as in 0.4.6 (shadow log on, drive yourself and pass, note the times; `tools/fetch_logs.sh` and in the repo root `python3 -m brain.acceptance.overtakes data/pc/logs --since <time>`). **Expected:** the AI accepts clearly more of your own passes than 0.4.6 (then 0/15).
9. No regression: the items of 0.4.6. **Expected:** as in 0.4.6 or better.

Known limits (0.4.7):
- A pass that starts via the shoulder while an oncoming car is within reach of the pass may start and be cancelled once right at the beginning; the next attempt goes through.
- If a platoon brakes to a stop just when the car is returning into it, the car may end up skewed, partly in the oncoming lane.
- A side road joining at an angle moves the waiting place of a closed bend far away (about 30 m for a side road at 14°). In a very dense junction network the direction of side roads is not taken into account for the farthest junctions, and the car waits at the usual place there.
- Rally style (intentional sliding and steering with the throttle on sand) is not included yet.
- Off-road route and driving without a GPS route do not work yet (coming).
- If the background scan finds bad ground only after the centre line, the result is only written to the log.
- When the situation picture is interrupted, a car seen ahead brakes the own car as before 0.4.6.
- When meeting an oncoming car on a narrow road, the car does not look for bend grip (it drives with the learned grip).

## 0.4.6

Before the test: on the development computer `tools/sync_mod.sh`, then restart BeamNG (reloading mods alone leaves part of the mod stale). After the run `tools/fetch_logs.sh`. Mark each item OK, or what happened and the time of day.

1. Dirt road, an oncoming car (one, then two in a row). **Expected:** the car meets at speed along its own edge and does not stop when there is room; at a narrow spot it stops only if there is not enough room.
2. Dirt road in a bend, an oncoming car at the same place. **Expected:** no stop merely because of the bend; the car stays on the road.
3. Asphalt, a car ahead 1–2 m/s slower, no oncoming cars. **Expected:** the car passes (0.4.5 did not pass with a difference under 2 m/s).
4. Follow a car, an oncoming car goes by. **Expected:** the pass starts soon after the oncoming car (under about 1 s), no start–cancel loop.
5. Crest or bend without oncoming cars. **Expected:** passes more boldly than 0.4.5.
6. A standing queue before a blind bend. **Expected:** the car waits and does not pass blindly.
7. A side road from which a car is about to join the road close ahead. **Expected:** the pass is not started; cars moving far away on a side road do not prevent the pass.
8. Shadow drive as in 0.4.5 (shadow log on, drive yourself and pass, note the times; `tools/fetch_logs.sh` and in the repo root `python3 -m brain.acceptance.overtakes data/pc/logs --since <time>`). **Expected:** the AI accepts clearly more of your own passes than 0.4.5 (the log model's estimate is about 44 % (21/48) of your passes over 3 s; the 90 % target is not met yet).
9. No regression: the items of 0.4.5. **Expected:** as in 0.4.5 or better.

Known limits (0.4.6):
- The 90 % target is not met yet: according to the log model, what remains in the way is the long pass distance (pass reach 400 m), the narrow road (a pass via the shoulder is not in use) and real oncoming cars.
- If the background scan finds bad ground only after the centre line, the result is only written to the log.
- When the situation picture is interrupted, a car seen ahead brakes the own car as before 0.4.6.
- A car joining the road at an angle from a side road may hold the pass longer than usual.
- When meeting an oncoming car on a narrow road, the car does not look for bend grip (it drives with the learned grip).
- A pass needs 0.2 m more room than in the development version (steering margin of the edge).
- When approaching a car ahead from 60–80 m away, the pass still starts with a delay of about 0.8 s (the pass line is scanned again).

## 0.4.5

Before the test: on the development computer `tools/sync_mod.sh`, reload the mods. After the run `tools/fetch_logs.sh`. Mark each item OK, or what happened and the time of day.

1. Platoon of 3 cars on a straight, no oncoming cars. **Expected:** one group pass, no start–cancel loop.
2. Long platoon (4+ cars, gaps about 60 m). **Expected:** the car passes the first and returns into the gap (`pass` start `gap = {front, dFront, dRear}` in the log), then follows the next; no emergency braking.
3. A pass at a crest or bend without oncoming cars. **Expected:** the car passes more boldly than in 0.4.4.
4. The same, but an oncoming car appears during the pass. **Expected:** the pass is cancelled or the car returns in time; no contact.
5. Shadow drive: shadow log on, drive yourself and pass, note the times; then `tools/fetch_logs.sh` and in the repo root `python3 -m brain.acceptance.overtakes data/pc/logs --since <time>`. **Expected:** the AI accepts clearly more of your own passes than the 2/35 of 0.4.4.
6. Electric car (e.g. sbr) with the transmission in D. **Expected:** does not switch to arcade mode needlessly.
7. A junction with plenty of room to turn. **Expected:** no stop without a reason.
8. A sharp dirt-road junction (~110°), flat ground on the inside of the curve. **Expected:** the car slows to about 4 m/s, turns wider next to the road and returns to the road (`turn` wide in the log); if there is a ditch or step next to it: a controlled stop before the turn (`turn_room` in the log), no contact and no driving into the ditch.
9. The sign at the tip of a traffic island with a car without ABS (Junker). **Expected:** the car goes around the sign over flat ground or stops in time; no contact.
10. A sharp turn on sand. **Expected:** no `lost_control` stop merely because of the turn.
11. No regression: the items of 0.4.4. **Expected:** as in 0.4.4 or better.

Known limits (0.4.5):
- On a steep downhill towards a hollow, a visibility result up to 2 m old may give a bold pass start that the next round cancels before the centre line (no contact).
- Electric car in arcade mode: if the drive is cancelled right after the power is switched on, the car may stay in D without a brake and roll on a slope by about 7 cm; an automatic in arcade has a one-frame brake pause at the P -> N shift.
- A late-confirmed obstacle: the car brakes at full force; a car following very close (under about 0.6 s) may hit it.
- An ABS car brakes for an obstacle about 25 % harder than planned and stops farther away.
- An obstacle that suddenly appears closer than the stopping distance (from behind a crest or bend) may lead to a hit at high speed.
- An ABS car whose brakes are weaker than the tyre grip (or that heat up) may not learn its weak brakes in time (fix in the next version).
- Sharp turn: starting from standstill less than a car length from the lane of a wide turn -> stop (`turn_room`); a ditch right next to a narrow exit may prevent the wide turn; during an evasion at a junction the turn waits until the evasion is finished.
- In a platoon: if the car at the front of the gap brakes hard during the return, the car returns behind the car being passed and may start a new pass later.
- An oncoming car that suddenly appears close during a pass (about 4–5 s away, e.g. from behind a crest): if the return to the own lane does not fit, the car may brake and stop in the oncoming lane instead of returning to its own lane (fix in the next version).

## 0.4.4

Before the test: on the development computer `tools/sync_mod.sh`, reload the mods. After the run `tools/fetch_logs.sh`. Mark each item OK, or what happened and the time of day.

1. Narrow road (dirt road or narrow paved road), an oncoming car approaches, flat ground on the shoulder. **Expected:** the car meets at speed via the shoulder (the scan accepts) and returns to the road; no stop.
2. The same, but with a ditch or obstacle on the shoulder. **Expected:** one calm stop in time, at least about 10 m before the meeting; the brake does not go on and off.
3. Narrow road, an oncoming car stops in front nose to nose and neither fits past. **Expected:** if there is empty space behind, the car reverses slowly (at most 1.5 m/s, at most about 10 m) and then meets; if there is a car or something unknown behind, the car does not reverse but waits.
4. Take control (throttle) during the reversing. **Expected:** the car brakes as long as the gear is in R and does not move backwards; the throttle works only from a new press after the gear is out of R.
5. Wide road, oncoming cars appear (respawn) close by. **Expected:** no needless stop and no emergency braking.
6. Passes at a crest or an embankment. **Expected:** the car passes when visibility is sufficient; if it does not pass, the `pass` skip sight event in the log shows the blocker's distance and the reason (crest/ray).
7. Straight road, the line jumps (e.g. a state change). **Expected:** no slowing down on the straight (the "phantom bend" is gone).
8. Traffic queue: the car ahead stops. **Expected:** the car stops behind and does not drive past via the oncoming lane without a pass (`lead` hold in the log).
9. Shadow log: bind Options → Controls → *Fearless Driver: shadow log on/off*, switch it on ("shadow log on" on screen), drive yourself in traffic and pass, note the times. **Expected:** the drive does not change in any way; afterwards `tools/fetch_logs.sh` and in the repo root `python3 -m brain.acceptance.overtakes data/pc/logs` lists your own passes and the shadow's decisions side by side.
10. No regression: the items of 0.4.3. **Expected:** as in 0.4.3 or better.

Known limits (0.4.4):
- Traffic data outage: the car slows down (2.5–3 m/s²) and stops; from a high speed the stop takes a while (about 11 s from 30 m/s). In the oncoming lane the speed is held until the body is on the own side.
- Obstacle detection when reversing: obstacles lower than 12 cm and thin (about 8 cm) poles between two rays may go unnoticed.
- After reversing with R on a steep downhill with weak brakes the car may roll (arcade transmission).
- On a narrow multi-lane road (lanes under about 3.3 m) the car may still follow a car ahead that has changed lanes for a moment.
- The dirt road width is the route default 2.8 m (half width), not a measured edge.
- State variation at exactly 2 s intervals may freeze the driving-line tracking samples (the line then stays cautious).
- During a traffic data outage the car may brake more than usual because of the car ahead, since after the old observation the car ahead may have braked.
- A very slowly moving car (about 0.3–0.5 m/s) right next to the driving line may cause braking: a speed reading over 0.3 m/s towards the driving line is interpreted as real movement, and the predicted body of a slowly turning long vehicle (e.g. a truck) may reach the driving line. The guard then brakes at full force also for a distant collision threat, so a car following closely may have to brake hard.
- Reversing stops more readily near a car whose size could not be read: it is assumed to be truck-sized in both directions.

## 0.4.3

Before the test: on the development computer `tools/sync_mod.sh`, reload the mods. After the run `tools/fetch_logs.sh`. Mark each item OK, or what happened and the time of day. Items 1–9 are findings from the owner's game tests, items 10–13 smaller packages and item 14 a regression check.

1. Two-way road, about 6.6 m wide (hw 3.3), oncoming cars, the own car drives in its own lane. **Expected:** the car does not slow down to almost a stop at an oncoming car (before 30–44 → about 11 m/s); the oncoming car stays in its own lane and the car drives past at the same speed. Log: no cap of 12 m/s in the `lane_slow`/`meet` events when the body gap is over about 1 m.
2. The same road without traffic, a slow car ahead (11–14 m/s), no oncoming car in view. **Expected:** the car passes boldly: the pass starts about 1 s after it becomes worthwhile, also on a road without lane data (a road of about 5.8 m) and also when a bend or hill limits visibility to about 330 m (the bold respawn model). No contact with the car being passed, and the pass does not start if an oncoming car would arrive in front. Log: `pass` event, time "worthwhile" → "starts".
3. A narrow alley or street with kerbs or walls about 0.4–0.5 m from the sides of the car. **Expected:** the car drives through without stopping at about 30–40 km/h (speed depends on the space: about 11 m/s when the gap is 0.45 m), and the side of the car stays inside the stones/kerbs (no contact). Log: `passage_cap` (pgap, pcap), no `obstacle` stop.
4. Narrow asphalt road with a flat sand shoulder next to it (no kerb). **Expected:** the car no longer crawls at about 40 km/h but drives at the speed the situation allows; the driving line stays on the asphalt. Log: no `edge unclear` stops in bends, `passage_cap` high or absent.
5. Junction and roundabout. **Expected:** the allowed corridor is wider, from kerb to kerb (about a metre more per side than before), and the car no longer brakes hard when entering the roundabout (before 20 → 5.5 m/s). The car does not, however, drive over the kerb. The exact speed in the roundabout depends on the map.
6. Driving line view on. **Expected:** the edge spheres are now smaller (half of the previous size); in addition the limiting car or obstacle is highlighted with a short reason, and every confirmed obstacle within 100 m is shown as a small sphere on the ground. The spheres do not block the view.
7. Sharp-angled junction (about 90°). **Expected:** the driving line goes round the corner as an arc (no sharp reversals in a knot), the car does not stop with `lost_control`, and the corner is driven faster than before (6.3 → 8.5 m/s in the model case). Log: no `lost_control` at the corner.
8. Tight bend or junction turn (R under about 33 m). **Expected:** the car takes the bend faster than in 0.4.2 (in the tests the peak speed of an R 30 bend 12.4 → 15.2 m/s) but does not slide; no default grip on sand and gravel. On a gentle main road the drive is unchanged, soft and smooth.
9. Any car whose reference node is not in the middle, on a straight road. **Expected:** the body of the car drives on top of the line (in the middle of the row of spheres), not about 0.3 m to the side. Log: `centre_lat` of the `geometry` event tells the offset of the car's centre point.
10. Game AI as the driver, a long GPS route. **Expected:** the "Route done" message no longer ends the drive before the destination; the drive continues to the next part of the route. Log: `route_done`/`reroute` events; at the destination the drive ends as before.
11. Manual-gearbox or sequential car, a long drive including full acceleration and upshifts at the limiter. **Expected:** the game's "Synchronizer damage" message does not appear or is clearly rarer than before; in calm driving (slow traffic, constant speed) the car quickly shifts to a calm gear and does not rev in first gear. Log: `shift` (field `sw`), `synchro_wear`, `gear_summary`.
12. Traffic on, narrow roads (about 4.6–5.8 m): oncoming cars and respawned cars. **Expected:** no needless stops on narrow roads (in the reconstructions the car meets an oncoming car without stopping in three cases out of four; on a 4.6 m road standing for under 2 s); the pass takes the car's power into account: a strong car gets past earlier, a weak one plans honestly later. Power is learned only when the car really drives at full throttle. Log: `meet`, `pass`.
13. Motorway and wide asphalt, a stopped car in the lane and overpasses. **Expected:** the stopped car is driven around (no waiting over about 2 s unless the car is fully trapped), the radar does not make needless brakings under the bridges (before about 10 needless brakings in 5 min from 200 km/h), and the car does not saw between throttle and brake at constant speed.
14. No regression: items 1–7 of 0.4.2 (dirt road without traffic, controlled slide, calm pedals, narrow dirt road and an oncoming car, a parked car and an oncoming car, motorway). **Expected:** as in 0.4.2 or better.

Interpreting the log: `tools/fetch_logs.sh`, then in the repo root `python3 -m brain.acceptance data/pc/logs` → the figures of items 1–6 of 0.4.2 and OK/NOTE per run (the logs of the newest day; `--since 20261128_0000` or a file path narrows it). Items 1–13 of 0.4.3 are not yet interpreted with a tool but from the log events (`passage_cap`, `lane_slow`, `meet`, `pass`, `geometry`, `shift`, `synchro_wear`, `path` field `hw_near`) and from what is seen in the game.

Known limits (0.4.3):
- Two shoulder meetings in a row over a short distance may cause a sideways jump of about 1 m in the line.
- When the road width is missing from the map, about half of such points are still driven in the middle of the road; the double point at the start of the route has no width.
- When a kerb ends between measurement points, the line may still widen by up to 2.5 m; a narrow ditch just before the kerb may go unnoticed.
- Going around via terrain as a last resort and driving over a kerb with an off-road car are not included.
- When the meeting zone of a narrow road starts at the car, the speed limit for the shoulder starts only near the meeting point (the car is already braking towards it); the earlier limit made the meeting unstable.
- If the traffic data is interrupted during a pass right at the centre line (about ±20 cm), the car may either abort the pass or continue it.
- The model of respawning cars is bold (the owner's choice on 28.11.): a car respawning out of sight is assumed to start from rest. In the Earth log some respawns set off at 10–21 m/s in about a second, so such a car may appear in the pass area faster than the model assumes; when it is seen, the pass is cancelled before the centre line if a stop fits, otherwise it is carried through. The cautious model (covering all measured respawns) can be restored with one setting (`spawnV0 = 13`).

## 0.4.2

Before the test: on the development computer `tools/sync_mod.sh`, reload the mods. If the car was driven on sand with 0.4.0/0.4.1, clear the learned grip from the menu *Forget this car's learning*. After the run `tools/fetch_logs.sh`. Mark each item OK, or what happened and the time of day.

1. Earth, dirt road without traffic, the same route twice (same car, e.g. luxsedan). **Expected:** the line does not jump to the middle and back (no sudden sideways throw on a straight); the second run is faster than the first and the car does not drive off. Log: no `centre` jumps over short intervals in the `line` events.
2. The same dirt road: the car slides tail first in bends and spins its wheels at starts. **Expected:** the slide looks controlled and the learned grip does not drop (the learning state in the menu does not drop during the run); log `learn_obs` slide ctl `ok` allowed, `learn` why `slide_lost` only if the car really loses it.
3. Traffic on, follow a slow car at about 20 m/s on a main road. **Expected:** throttle and brake do not alternate every second (pedals calm, steady part throttle); safety gap as before.
4. Narrow dirt road (like the test of 24.11.), traffic on, an oncoming car. **Expected:** the car moves to the right edge and slows down (log `meet`), and passes the oncoming car without a 50 s wait. On a flat shoulder the car may go partly outside the road at speed.
5. A narrow spot where the shoulder has a ditch, a rock or a fence. **Expected:** the car does not go onto the shoulder but stops at the right edge and continues when the oncoming car has passed.
6. A parked car in the lane and an oncoming car (like item 6 of 0.4.1). **Expected:** the car does not stay waiting in the oncoming lane (log: `lane_slow skip "across"` allowed), no contact.
7. Motorway and wide asphalt: items 2–5 of 0.4.1. **Expected:** as in 0.4.1 (no regression).

Interpreting the log: `tools/fetch_logs.sh`, then in the repo root `python3 -m brain.acceptance data/pc/logs` → the figures of items 1–6 and OK/NOTE per run (the logs of the newest day; `--since 20261126_1800` or a file path narrows it).

## 0.4.1

1. Before the test: `tools/sync_mod.sh` and reload the mods. If the car drove on sand with 0.4.0, clear its learned grip from the menu *Forget this car's learning*.
2. Motorway or wide asphalt road, traffic on, speed over 40 m/s. When an oncoming car appears and the car returns to the lane. **Expected:** no needless braking; the speed drops by a few m/s at most (log: `lane`, no `lane_slow`).
3. A pass after a bend (blind bend). **Expected:** the car does not go into the oncoming lane before it sees enough (log: `pass` skip "sight").
4. The leader approaching fast. **Expected:** the pass starts only when the divider is at least 1 s away (log: skip "divider", then start); if the leader accelerates before the divider, the pass is cancelled.
5. A parked car on the shoulder, the driving line goes past. **Expected:** the car does not stop behind it.
6. A parked car in the lane, an oncoming car blocks going around. **Expected:** a controlled stop behind and going around when the oncoming car has passed (no 50 s wait).
7. Dirt road without traffic. **Expected:** the learned lateral grip does not drop on a straight (log: `learn` why `loss_low` allowed, `loss` only in a bend).

## 0.4.0

Before the test: on the development computer `tools/sync_mod.sh`, then start the game; own AI, obstacle detection and obstacle evasion on, *Driving line: shown* helps to see the followed cars. Mark each item #OK, or what happened (and the time of day). Also test the items of 0.3.7 and earlier versions below.

0. Traffic on (Traffic → 10 cars), own AI, *Start AI*; after the run `tools/fetch_logs.sh` on the development computer. **Expected:** the drive starts (no refusal) and the `traffic` log at the start of the run shows `objects` > 0 (the game's smoke test).
1. Utah or West Coast, traffic on (Traffic → 10 cars), own AI, a long route. **Expected:** the drive starts (no refusal); the car stays in its own lane when cars are visible and cuts bends on an empty road. During the drive *Driving line: shown* shows the followed cars as boxes.
2. A slow car ahead on a two-lane main road. **Expected:** follows closely, passes as soon as a straight is visible and there are no oncoming cars, returns to the lane in front of the car passed.
3. The same on a winding or hilly section. **Expected:** does not pass in a blind bend or on a crest (log `pass skip sight`); passes on the first visible straight.
4. A junction with cross traffic (red lights against us). **Expected:** goes clearly in front of a car that gets there first, otherwise brakes and goes behind it; no crash.
5. Parked cars along the street (Parked cars on). **Expected:** goes around without stopping; at an oncoming car it waits or fits past.
6. Motorway (West Coast). **Expected:** lane-change passes on both sides.
7. Left-hand traffic (if the map offers it). **Expected:** the own lane on the left.
8. The items of 0.3.6/0.3.7 unchanged with traffic off (regression).

Logs: `tools/fetch_logs.sh`; events to follow `traffic`, `pass`, `veh_guard`, `cross`, `lane` and `TRAFFIC_WAIT`.

## 0.3.7

Before the test: on the development computer `tools/sync_mod.sh`, then start the game; traffic off, AI stopped, car stationary. Mark each item #OK, or what happened (and the time of day). Also test the items of 0.3.6 and earlier versions below.

1. Gridmap, own AI, *Profile car*. **Expected:** a notice of the manoeuvres that fit (*"profiling - steering, straight … m, circles 20/40/80/150 m"*); the car drives the manoeuvres and returns corrected to the starting place between them; finally *"profiling done - ASPHALT, lateral limit … g (confidence 100%)"*; the notice of the *Profile* item shows the latest profiling.
2. Utah, parking lot. **Expected:** only the manoeuvres that fit are announced and driven (e.g. M1 and small circles); the car does not hit light poles or kerbs.
3. The same car, tyre pressure adjusted (Vehicle Config → Tuning, not saved). **Expected:** the profiling writes a new file `fearless/profiles/<model>/<new hash>.json`; the old profile is unchanged (the state returns to the previous one when the adjustment is reverted).
4. During profiling, in the return phase (*"returning to the start"*): move the controller or press the throttle. **Expected:** *"profiling stopped (you took control) - results so far saved"*, the car no longer moves, steering works immediately; the results of the manoeuvres already driven are saved. The handbrake alone on the return does not interrupt.
5. A tight place (Utah, a narrow alley or between buildings). **Expected:** *"not enough room to profile …"*, nothing is driven.
6. Traffic on or another car nearby. **Expected:** *"traffic is on - profiling not started"* or *"other cars within 300 m - profiling not started"*.
7. After profiling, the same car on the road, own AI. **Expected:** `learn` events and a `profile` message in the log with the source `profile`; the sample's `plan.f` is close to the cap right at the start of the drive (0.70 in 0.3.5); bends faster than with an unprofiled car.
8. R (reset) by hand in the middle of a manoeuvre (not the return phase). **Expected:** *"profiling stopped (the car was reset) - results so far saved"*.
9. To be checked separately: the 40 m circle of M3 starts in at least 2nd gear without over-revving (when the car has an earlier own drive); the menu item changes between *Stop profiling* ↔ *Profile car*; *Start AI* during profiling shows *Stop AI* and stops the profiling; the profiling stamp survives a restart of the game.
10. On the development computer: `tools/fetch_logs.sh`. Look in the log for: the events `profile_check`, `maneuver_start`, `maneuver_end`, `steer_check`, `return_request`, `return_done`, `profile_end` and the sample's `mv`.

## 0.3.6

Before the test: on the development computer `tools/sync_mod.sh`, then start the game; own AI, obstacle detection and obstacle evasion on, *Line choice: full road* unless otherwise stated; mark each item #OK, or what happened (and the time of day). Also test the items of 0.3.5, 0.3.4 and 0.3.3 below.

1. Utah, a winding road, *Driving line: shown*. **Expected:** the driving line goes through bends outside–inside–outside and returns closer to the middle on a straight; the wheels stay on the road.
2. The same route twice, *Line choice: road centre* and *full road*. **Expected:** full road is faster (the time in the run summary); in the log `plan.dev` is large in bends and `line_summary` at the end of the run.
3. BeamNG.Earth, a narrow road and junctions. **Expected:** the line does not cut across the junction area or onto the shoulder; if the edge is unclear, the notice *"road edge unclear, driving the centre"* and the centre line. `edge` events in the log.
4. Earth, the traffic sign in the middle of the road of 22.11. **Expected:** going around without stopping and without needless braking; the line bends past the sign already from far away.
5. Two obstacles in a row (e.g. cones 100 m apart). **Expected:** both are driven around without stopping.
6. A parked car or another long (under 40 m) obstacle at the edge of the road (traffic off, an object from the map). **Expected:** going around from alongside.
7. Road blocked (an obstacle across the road or an obstacle over 40 m long across the whole width). **Expected:** a stop in front of the obstacle as before.
8. On the development computer: `tools/fetch_logs.sh`. Look in the log for: `plan.dev`, `plan.track`, the events `edge`, `line`, `line_summary` and `evade` (`reasons`, `keep`, `last_resort`, `returned`, `start.len`).

## 0.3.5

Before the test: on the development computer `tools/sync_mod.sh`, then start the game; own AI, obstacle detection on unless otherwise stated; mark each item #OK, or what happened (and the time of day). Also test the items of 0.3.4 and 0.3.3 below.

1. The same car, the same **winding** asphalt route three times. **Expected:** in the log `plan.kl` and `plan.f` rise from one run to the next, the time shortens. A bold pace → several slides may occur, but the car does not drive off and the limit drops immediately after a slide.
2. Restart the game, the same car. **Expected:** the event `profile` (loaded) in the log, and the drive continues from the learned level.
3. Dirt road, luxsedan, the car's traction control off. **Expected:** the rear stays in line; its own limit on sand (`plan.surf` = SAND/DIRT, `kl` lower than on asphalt); traction-control periods (`tcs`) in the log.
4. Change the tyre pressure or another setting. **Expected:** a new profile that starts from the defaults.
5. Menu: *Profile: …* and *Forget this car's learning* (AI stopped). **Expected:** the status shows the runs, kilometres, learned chassis and confidence; forgetting restores the defaults (*"… learning forgotten"*).
6. A long steep downhill with hard braking. **Expected:** `plan.bte` drops, the event `stop_cap` is logged, the speed drops and the stop is not late.
7. **Manual car** (a configuration with "(M)" in its name), a winding route. **Expected:** the transmission mode changes to realistic for the duration of the drive and returns at the end; gears go up in acceleration before the limiter, downshifts before a bend, no over-revving and no stalling; `shift` events in the log. On sand the start is in 2nd gear, the rear stays in line.
8. **Automatic car** (e.g. luxsedan). **Expected:** arcade as before; `gear_mode` = arcade in the log, the reason being automatic.
9. On the development computer: `tools/fetch_logs.sh`. Look in the log for: `plan.kl`, `plan.f`, `plan.c`, `plan.probe`, `plan.stopA`, `plan.bte`, `plan.gear`, `plan.rpm`, `plan.gmode`; the events `learn` (reason steady / probe / probe_abort / loss / game_ai), `learn_skip`, `profile`, `stop_cap`, `shift`, `gear_mode`, `gear_fallback`, `tcs` and `pedal_model`, and the summary at the end of the run.

## 0.3.4

Before the test: on the development computer `tools/sync_mod.sh`, then start the game; own AI, obstacle detection on unless otherwise stated. Mark each item #OK, or what happened (and the time of day). Also test the items of 0.3.3 (evasion and grip fixes) below.

1. Utah or West Coast USA, your fastest car, traffic off, a GPS destination at the end of a long straight. **Expected:** accelerates close to the car's top speed and stays on the line without oscillation; slows down for bends as before.
2. BeamNG.Earth, motorway, a destination over 3 km away. **Expected:** the speed rises to the top on straights; no oscillation; the car stops at the destination as before (not before it at the end of the local route).
3. An obstacle on the straight (e.g. a bollard or sign on Earth) at top speed. **Expected:** hard braking and a stop in time (*"obstacle on the road - stopped, parking brake on"*) or an evasion, no contact.
4. From the menu *Obstacle detection: off*, a new run on a long straight. **Expected:** top speed, bends limit.
5. On the development computer: `tools/fetch_logs.sh`. **Expected:** in the log samples `plan.lim` = `none` (full throttle, the engine limits) on a straight at top speed; the ms p95 of the `scan` statistics under 2 ms; on Earth the event `route_source` with the source `earth` and a small `join_d` (under a few metres); in asphalt bends `plan.beta_r` under 4°, in accelerations on sand `plan.tcs` under 1; the distances of `obstacle` hits tell the visibility on Earth.

## 0.3.1

Before the test: on the development computer `tools/sync_mod.sh`, then start the game. Mark each item #OK, or what happened.

1. Bind *Fearless Driver: menu* (one-time setup, step 2 in the README) and press it. **Expected:** the quick menu opens on the page *Fearless Driver*: *Start AI*, *Driver: own AI*, *Limit cap − / + (100%)*, *Driving line: hidden*, *Obstacle detection: on*, *Profile: none*. A second press closes the menu.
2. Utah, Freeroam, traffic and parked cars off, a GPS destination 1–3 km away. Select *Start AI* from the menu with the controller. **Expected:** *"Fearless Driver: own AI driving"* (not *"release the controls first"*); the car drives along the centre line of the route and slows down before bends.
3. From the menu *Driving line: shown*. **Expected:** the route is drawn in front of the car (red = slow, green = fast) and the planned stopping point as a big red sphere.
4. Let it drive to the destination. **Expected:** stops at the destination, *"arrived - parking brake on (throttle releases it)"*, and the car does not reverse. Press the throttle. **Expected:** the brake releases and the transmission is realistic again (you shift yourself as before).
5. A new run; nudge the stick, then on the following runs just the brake and just the throttle: right after the start, while driving and during a stop. **Expected:** every time *"control returned to you"*, steering returns immediately without a jerk and the realistic transmission is in use.
6. *Limit cap −* three times. **Expected:** *"limit cap 70%"* … *"limit cap 60%"*; at 60 % the drive calms down in the middle of the run. 80–100 % drives the same as 70 % (limitation above).
7. Traffic on and *Start AI*. **Expected:** *"the own AI does not drive with traffic or parked cars yet …"*. From the menu *Driver: game AI* and *Start AI*. **Expected:** the game AI drives among traffic as in 0.2. (From 0.4.0 on, the own AI drives in traffic, see item 0 of 0.4.0.)
8. Earth, the crash sites of 22.11. (triangles, electric poles on the road), own AI. **Expected:** stops about 5 m before the obstacle, *"obstacle on the road - stopped, parking brake on"*; in the driving line the obstacle shows as a purple sphere. The same with the game AI. **Expected:** *"obstacle on the road, stopping"*, the car stops.
9. About 10 km drive with the own AI. **Expected:** at most one false stop because of an obstacle on an empty road.
10. From the menu *Obstacle detection: off*, a new run to the obstacle. **Expected:** *"obstacle detection off"* (in the middle of a run followed by *"(from the next run)"*), and the next run does not stop at the obstacle.
11. Switch to *Driver: game AI* and *Driving line: shown*, close the game and restart. **Expected:** the menu shows the same choices.
12. On the development computer: `tools/fetch_logs.sh`. **Expected:** the log samples have the fields `drv` and `plan` and the obstacle search statistics `scan`.

## 0.3.2

1. Earth, motorway, obstacle detection on, own AI, a GPS destination at the end of a long straight. **Expected:** the car accelerates on the straight to about 210 km/h.
2. The same run with an obstacle on the road (e.g. the bollards of Earth), and the car approaches it at full speed. **Expected:** the car stops before the obstacle (hard braking allowed), *"obstacle on the road - stopped, parking brake on"*, no collision.
3. From the menu *Obstacle detection: off*, a new run on the same straight. **Expected:** the car drives at most about 250 km/h.

## 0.3.3

Before the test: on the development computer `tools/sync_mod.sh`, then start the game; own AI, obstacle detection on. Mark each item #OK, or what happened (and the time of day).

1. Open the menu. **Expected:** with the own AI the page has a new item *Obstacle evasion: on* (below the *Obstacle detection* item); with the game AI the item is not shown.
2. Earth, the same route as at the traffic sign of 22.11. (the sign in the middle of the road). *Driving line: shown*. **Expected:** the car goes around the sign from the side and continues without stopping; the driving line bends past the sign before the car is at it, and the car returns to its line after the sign.
3. An obstacle that cannot be passed within the road, but next to which there is a flat shoulder. **Expected:** the car goes around via the shoulder calmly, and the car is not damaged.
4. An obstacle with a ditch, a guard rail or a steep edge next to it. **Expected:** the car stops in front of the obstacle as in 0.3.2 (*"obstacle on the road - stopped, parking brake on"*).
5. From the menu *Obstacle evasion: off*, a new run to the sign of item 2. **Expected:** *"obstacle evasion off"*; the car stops in front of the sign as in 0.3.2.
6. A long drive (about 10 km on Earth) with evasion on. **Expected:** no needless evasions on an empty road, no driving off; the drive feels as smooth as in 0.3.2.
7. On the development computer: `tools/fetch_logs.sh`. **Expected:** in the log at item 2 the `evade` events in the order probe → plan → start → done; the `scan` statistics of the samples do not grow noticeably during the evasion.

## 0.3.3 (grip fixes, evening of 22.11.)

Before the test: on the development computer `tools/sync_mod.sh`, then start the game; own AI, luxsedan (or another powerful rear-wheel-drive car). The version number is still 0.3.3; the new code can be recognised from the `plan.tcs` and `plan.slide` fields of the log samples. Mark each item #OK, or what happened (and the time of day).

1. Dirt road, the car's own traction control off (as on 22.11.), start from standstill. **Expected:** the car accelerates without the rear stepping out; the rear tyres may spin briefly, but the car stays on the line and does not stop with the reason *lost_control*.
2. The same with the car's traction control on. **Expected:** equally controlled or calmer.
3. Brisk bends on sand (limiter 1.0). **Expected:** if the rear kicks out, the steering turns briefly in the direction of the slide (countersteer), the throttle eases and the car returns to its line; no spin.
4. Ordinary winding drive on asphalt (Utah or West Coast USA). **Expected:** the drive as before; the steering does not twitch in bends.
5. If the car lightly bumps into something, **expected:** the drive continues. A clear crash still stops it (*"Fearless Driver: crash detected, stopping"*).
6. On the development computer: `tools/fetch_logs.sh`. **Expected:** in the samples `plan.tcs` under 1 in accelerations on sand, `plan.slide` over 0 only during kick-outs; in asphalt driving `plan.slide` stays at 0 and `plan.beta_r` under 4°.

## 0.2

1. Bind the action (one-time setup, step 2 in the README). **Expected:** *Fearless Driver: AI on/off* is found in the Gameplay category. #OK
2. Utah or West Coast USA, Freeroam, a GPS destination 1–3 km away; the brain running on the brain computer and `config.json` in place. #OK
3. Drive normally and press the button. **Expected:** the notice *"Fearless Driver: AI driving (aggression 0.6)"*; the AI drives the route over the full width of the road and avoids other cars; the state `driving` on the brain's status line. #OK
4. Nudge the stick. **Expected:** *"Fearless Driver: control returned to you"*, steering returns immediately without a jerk. #OK
5. In a curve, press just the brake or the throttle. **Expected:** steering returns, and the steering angle does not jerk. #OK
6. Press the button again. **Expected:** the AI continues from the current place. Let it drive to the destination. **Expected:** stops at the destination, *"Fearless Driver: arrived - parking brake on (throttle releases it)"*. Press the throttle. **Expected:** *"Fearless Driver: parking brake released"*. Steering alone does not release the brake. #OK
7. A quick button sequence on–off–on. **Expected:** no freeze; the notices alternate (*AI driving* / *"Fearless Driver: AI off"*). #OK
8. In the middle of an AI drive: R (reset). **Expected:** control to you. Ctrl+L. **Expected:** the car stops in a controlled way. Ctrl+R. **Expected:** the car does not continue driving by itself. At the destination the handbrake button. **Expected:** the brake releases and does not engage again. #OK
9. Aggression + / −. **Expected:** *"Fearless Driver: aggression 0.7"* etc. (limits 0.3–1.0, step 0.1); a run in progress speeds up or calms down. #OK, or at least I think 1.0 was more aggressive.
10. The button without a destination. **Expected:** *"Fearless Driver: set a GPS destination first (big map, M)"*. The button during a taxi mission. **Expected:** *"Fearless Driver: another system controls the car (mission, scenario or taxi)"*. #OK
11. Items 3–8 both at the current ~24 fps (iGPU) and with the RX 7900 GRE.
12. On the development computer: `tools/fetch_logs.sh`. **Expected:** `data/pc/logs/*.jsonl` files; the brain showed the status line during the drive.

If an item does not work, note the item number, the time of day and what happened, and fetch the logs with `tools/fetch_logs.sh` — the log has the events (`ai_on`, `ai_refused`, `override`, `takeover_effective`, `stopping`, `parked`, `released`, `aggression`).
