# q140a: do not brake for an oncoming car unless nothing fits past it

Owner (13.12.): Fearless should not brake for an oncoming car unless there is no way at all to fit past it.
Log: `data/pc/logs/beamng_earth_20261213_012516.jsonl` (0.4.29 drive; right-hand traffic: own d +1.2).

## Root cause in code

**A (236 s crash, car 24662 in our lane).** `lanemode.narrowAt` / `meetStep` judge "narrow" from the road width alone
(`m.narrow`): `meet skip wide` (hw 3.1, own 3.1, need 2.8). The lane bounds of a wide road (`line.laneBounds`) keep the
line in its own lane (lo = divider + margins), and the meet inner bound (`meet.raise`) is applied on narrow samples only.
Nothing reads the oncoming car's lateral band, so a car at d 1.29 against the own line at d 1.2 moves nothing. Only
`veh_guard brake` (tc 2.9 s) answered.

**B (q142, 69 brakes 1950-2280 s).** The oncoming car holds its lane (d -1.3..-1.6, own d +1.25), the bodies clear by
0.46 m, `meet` says wide. `VEH.guardStep` still hands the car to `GD.check`, whose swept prediction (lateral uncertainty
`guardLat0` + rate, mirror pad) overlaps the own box: a brake, release, brake chatter at 0.5 s, near-stops from 12 m/s.

## Change

1. `meet.swerve(o)` (pure): the oncoming car's band (len/wid/dpsi) against the own line's band + pad; nil when clear, else
   the free sides' bounds {neg, pos} and the preferred side (towards the road centre = the lane the car vacated).
   `meet.swerveRaise` is line.bounds' step: opens the lane bound of the side passed on up to the road's own room from
   the car's place (`openA`) and caps the free side on the meeting stretch `[sA, sZ]`; full pad first, then the least
   (`style.meetGap`); a corridor under LANE_MIN_W on both sides = no swerve (bounds untouched, guard is the last resort).
2. `line.laneBounds`: `opts.swerve` applied on samples not narrow; the oncoming cap (`lx.onc`/`oncS`) is skipped on them.
3. `vown`: `VEH.swerveStep` (after `meetStep`): record `st.swerve` for the nearest moving oncoming meeting that is not
   narrow, lane line driven, settled fix (dFix >= SETTLE_FIXES), overlap judged against the own line when the record began
   (`d0`, so the line moving off does not end it), ended after SWERVE_HOLD 1 s clear by SWERVE_REL 0.3 m. `swerveCtx`
   gives the stretch like `meetCtx`; `laneKey` carries `|w<sig>` so the window rebuilds when the bound moves > 0.3 m.
   Event `meet {phase = "swerve", reason = "oncoming_lat", side, bound, own, car, ds, v}` once per car.
4. (B) No guard skip (Codex review of the skip: the clearance was judged at the car's current place, not at the meeting
   point, and bypassed the lane entry's measured offset). `VEH.clearGuardSkip` and `VEH.CLEAR_ON` are removed; the
   guard's own prediction (meeting point on the predicted line, `meetEntryOffset`, age extrapolation) stays the only
   judge. The false brakes came from the car's envelope: a 2.28 m car in its own lane of a 6.4 m road has its near
   side 0.14 m OVER the divider, so `meet.holdsLane` said "not holding its lane" and the guard swept the full box
   (guardLat0 0.2 + UNC_LAT_RATE 0.15 t = 0.55 m at the meeting 2.3 s ahead, 0.58 at 2.5 s) over a 0.46 m body gap;
   the holdsLane box (meetLat0 0.1 + meetLatRate 0.03 t = 0.17 m) clears. Fix in `guard.check`: `holdsLane(..., tol)`
   with `GD.LANE_TOL` 0.3 m over the divider for a settled (`dFix >= SETTLE_FIXES`), fresh (age <= FRESH_S), moving
   (>= `LANE_TOL_MIN_V` 2 m/s), dimsKnown, not velBad/vUnk/dirBad track whose sideways speed towards us is under
   `LANE_TOL_V` 0.25 m/s, that has stayed under `traffic.CALM_V` 0.25 m/s sideways for `LANE_CALM_S` 3 s (`tr.calmT`;
   a car that just drifted over keeps the full box), is not braking harder than `LANE_TOL_ACC` -1 m/s^2 and is at most
   `LANE_TOL_MAX_V` 16 m/s (vown_lane A: a car braking from 25 m/s to stand in the lane: the late brake the tolerance
   allowed left the own car stopped with the pass refused "moved"; the early brake of the full box lets the evader pass).
   The vown_lane control "near side over the divider" moved to 0.45 m over (0.17 m steady is the log case, now tolerated).
   Everything else keeps today's envelope (the old holdsLane at 0.5 m/s, the full box).
   No hysteresis added: the 0.5 s brake/release chatter was the conflict sitting at the sweep's end (tc 2.5 s)
   and goes with the false conflict.

## What stays

Narrow-road meet (B1/B3, strips, narrowStop), standing/parked cars (q134/q140 B), the pass planner, the guard's code and
its settle/wait/standing logic, the guard for every car (no skip).

## Gates (senior decisions 13.12.)

- Swerve (A): not while `passBusy`; the own car within SWERVE_SETTLE (0.6 m) of its line; the trigger is a real
  overlap of the bodies with the least pad (a car holding its lane with room is the meeting cap's); the side is the one
  with the shorter shift (tie: the lane the car vacated), shifts over SWERVE_MAX_SHIFT (3 m) are no swerve; the free side
  must hold no other oncoming/standing track on the stretch or arriving there before the own car has passed
  (`VEH.swerveFreeSideBusy`).
- Fixes: `swerveBounds` crashed (nil least bound) when the car overlapped the full pad only -> driver_error in the
  739/L3 hold tests.

## State / open

- (Superseded by "Swerve on (q140a A)" below: A is on since 0.4.33.) B (envelope fix) is on and green. A was OFF (`VEH.SWERVE_ON = false`; `swerveStep` clears an existing record then): in the fake scene A the record starts at the sight horizon
  (ds ~116 m, 3.3 s) but the line shifts only at BOUND_SLOPE 1:15 (2.8 m = ~42 m) through the window rebuild; at
  4.3 s the guard brakes (tc 3.3 s) with the path still ~1.8 m from the car at its place, and the car stops short and is
  hit. Needed next: a meet speed cap that lets the lateral shift finish before the meeting (speed from the shift and the
  line's lateral rate), no general slowdown, and a faster shift (a steeper slope for the swerve stretch).
- The swerve line crosses the divider; the free-side check is the only protection (no pass reservations).

## Tests

`tests/lua/test_vown_swerve.lua`: meet.swerve / swerveRaise maths; scene A (flag on: event + line to the oncoming side; contact still open), C (free side occupied: no swerve), D (flag off: none), A2 (no
corridor: no swerve, guard brakes), B (6.4 m road, bodies 0.46 m apart: no brake, speed stays 20 m/s; before: brake and a stop), E (swerve flag off clears a record).
`tests/lua/test_guard.lua` (q142): the envelope (old LANE_TOL 0 conflicts), unknown dims / drift 0.45 m/s keep the full box, own line closer to the centre at the meeting point (Codex 1), own car 1.4 m off its line in a lane entry (Codex 2).

### Codex re-review of q142 (fixed)

- Freshness uses the real observation age (`T.clock - tr.t`, not the age clamped for the prediction), and `tr.calmT` restarts at a gap over `TR.FRESH_S` between observations, a new gen, or an invalid/drifting sample (evaluated once per observation, `tr.calmSeen`): an unseen car or one re-seen after a gap gets the full envelope until a fresh `LANE_CALM_S` of calm.
- The tolerance needs the sideways speed now under `LANE_TOL_V` (0.1 m/s; any growing drift: full margin at once) and the guard's own predicted bodies (the track's body with no uncertainty against the own planned/entry-offset body, the horizon swept) `LANE_TOL_GAP` (0.35 m) apart; the log case keeps 0.46 m. Also `dimsKnown == true` and finite `tr.t` / `tr.calmT` required.
- Tests: test_guard (gap/unseen/fresh calm, 0.12 m/s drift, 0.25 m body gap, meeting-point geometry with 0.46 m at the car's current place, 30 m and 60 m), test_vown_swerve B2 (production `meetEntryOffset`: measured offset at 30 m, nil at 60 m).

## Swerve on (q140a A) - what made it work

`VEH.SWERVE_ON = true`. Fake scene A (oncoming car in the own lane, 6.2 m road, sight 116 m): no contact, no guard brake, no
slowdown (least speed 22 m/s while the car is ahead; before: brake at 4.3 s, stop, contact). Causes and fixes:

1. **Slope.** `line.limitSlope` moved the swerve's bound ramp at `BOUND_SLOPE` 1:15 (3 m = 45 m): the line left the car's
   place too late. Samples marked `p.swerve` now move at `meet.SWERVE_SLOPE` = 1/6 (= `line.LANE_SLOPE_MAX`, the lane
   change's own steepest). The line itself is still the least-curvature one the band leaves, so a steeper *bound* only
   puts the free side's cap close to the meeting and lets the line use all the room before it (scene A: 0 -> 1.4 m over
   ~60 m, 1:40, ~2 m/s^2 sideways at 33 m/s).
2. **Guard envelope in the pad.** The free side's full pad was `guardLat0 + meetGap` (0.5 m); the guard's own box grows
   `guardLat0 + UNC_LAT_RATE t` (0.65-0.7 m at the 3 s meeting), so the planned line was 0.2 m short and it braked (tc 3.3 s).
   `VEH.swerveFullPad` = `guardLat0 + UNC_LAT_RATE * t + SWERVE_PAD_SLACK` (0.1 m), t = time to the end of the bodies'
   overlap at the closing speed; frozen in the record (`sw.padFull`) so the bound does not move back as the cars close.
   No guard skip: the guard still sweeps the planned line, which now clears its own envelope.
3. **Room.** The full pad often does not fit the road's room (6.2 m road: room 2.0, bound 1.7, corridor under w), then only the
   least pad (bodies 0.3 m apart) was left, inside the guard's box. `meet.swerveRaise`: when the full pad does not fit, the
   bound is as far out as the room allows with a corridor of 2 w (else w), but never nearer the car than the least pad.
4. **Stretch slack.** The meeting's place is read at today's speeds, the plan speeds up (27 -> 33 m/s) and the line came
   back at `sZ` just before the guard's sweep reached the cars. `swerveCtx`: `SWERVE_SLACK` 0.25 of the way to the meeting
   each side, at least `SWERVE_SLACK_MIN` 8 m.
5. **Speed cap** (`VEH.swerveCap`, in `laneCapsStep`'s list as `{-1, meeting end, v, sw = id}`): nil while the shift left
   (from the line at the car to the least bound) fits in the way to the first body overlap at the current speed
   (`line.laneEntryLength(h, v)`: the soft-start slide at `LANE_ALAT` 4 m/s^2); else the fastest speed at which it fits,
   floor `SWERVE_VMIN` 8 m/s, steps of 0.5 m/s. Not a general slowdown; in the fake scenes it does not engage (the shift
   is ~30 m at 25 m/s against 70+ m of room), it is for a late sight.

Constants: `meet.SWERVE_SLOPE` 1/6, `VEH.SWERVE_PAD_SLACK` 0.1, `VEH.SWERVE_SLACK` 0.25, `VEH.SWERVE_SLACK_MIN` 8,
`VEH.SWERVE_VMIN` 8.

Open: a meeting whose first sight is under ~3 s away (fake: 110 m, oncoming car at 20 m/s, own 14 m/s) is braked by the
guard at the first fix (tc 2.7 s, `best`) before the record can start (settled fix); that is the guard's last resort, not
the swerve's (no skip). The line may take the room's far side (scene A: 1.9 m of 2.0, the car's side 0.18 m from the
node-radius edge of the road): the room is the hard limit every lane bound already uses.

Tests: `test_vown_swerve` A (no contact, no brake, least speed > 15, gap > 0.5), A3 (sight at 200/150/110 m, a 25 m/s
oncoming car), D (flag set off explicitly), swerveRaise (room 1.2 / 1.0 compromise), swerveCap unit test.
