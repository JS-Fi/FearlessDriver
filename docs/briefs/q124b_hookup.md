# q124b: hooking the shoulder pass into vown.lua (a proposal, after q122a is merged)

Step A (done, this branch): `common/fearless/shoulder.lua` (pure) and `tests/lua/test_shoulder.lua`. Nothing else was touched.
This file: what the owner does (measured), what the AI can see of the shoulder (read from the code), where to call the module,
which machinery carries the manoeuvre, what to log, risks, tests. Marked: [M] measured in the log, [C] read in code, [I] inferred / not verified.

## 1. The owner's near-side passes (log 183105, ge_t 5306 on; helper scripts in scratchpad/q124/)
Source: `brain.acceptance.overtakes.analyse` (side "near" = never across the divider, own d at least 1 m right of the lead's) and the
`w_tr_car` / `w_pass` / telemetry records. d = lateral from the road centre line (right +), hw = the map's half width (3.3 on 23 of 24).
Own width 1.9 (w_meet own_w), own length 4.3 assumed (not logged). 41 near rows = 24 manoeuvres (one per approach; 33 cars, several cars per go)
after leaving out 4 rows in the two LEFT_OUT windows (6022-6032 fence on the shoulder, 6540-6550 hole before a bridge) and 4 rows where he stood or crawled (v < 15 m/s).
- [M] peak d of the body centre: median 4.7 m (p10 3.6, p90 6.9, max 7.4) = 1.4 m beyond hw (p25 1.2, p75 2.2, p90 3.6, max 4.1). The car's
  outer side is 0.95 m further: 8 of 24 reach more than 3.0 m beyond hw (the survey's cap, see section 2).
- [M] body gap to the passed car beside it (lateral, at the sample nearest abeam, 4 Hz): median 0.8 m, p25 0.4, p10 0.2, min -1.3 (a contact), max 3.2.
- [M] own speed leaving the lane: median 48 m/s (p25 42, p75 56, min 28, max 66); passed cars 0-29 m/s (median 16). Surplus per car:
  median 32 m/s, p10 22, min 15, max 55. Speed beside the car median 49 m/s.
- [M] where he leaves the lane: body gap to the nearest car median 126 m (p25 40, p10 21, min 5); the lateral move is done well before the car.
  The module's "latest start that is out before the car" gives about 110 m at 45 m/s for 2.4 m sideways: the same order.
- [M] out for 2-12 s (median 7.5, p25 5.3, p75 8.4); he is back in the lane when the passed car is 94 m behind (p10 117 m, p90 54 m) at the
  median. Several cars in one go on 7 of 24 approaches (up to 3 cars).
- [M] ground under the wheels while out (`w_pass.surf`): 16 of 24 asphalt only, 8 touched dirt/grass (7 of them with the centre more than
  2 m beyond hw). Windows: `w_path.mat` is the terrain material at hw -0.3 / +0.3 / +0.8 m on both sides of 3 points only: not usable per pass.
- Damage in the 4 near rows flagged "damage": 2 inside LEFT_OUT (6027 fence on the shoulder, 6540-6544 hole), leaving
  - ge 6100.4-6100.5, 49 -> 27 m/s, own d 5.4-6.4 (2.1-3.1 beyond hw), nearest car 11 m behind and 3.7 m aside: not a car. Ground or an
    object on the dirt/grass shoulder (surf asphalt, dirt, dust, grass over the pass). [I] ground, the log does not say what.
  - ge 6403.1, 66 -> 64 m/s, damage 18564 (the one over 500 limit): a contact with the passed car (lat gap -1.3 m: the bodies overlapped), the car
    swung from d 2.3 to 5.5 in about 1 s at a surplus of 54 m/s and a start gap of 23 m. A scrape of 236 at ge 6366.4 (d 4.6, hw 2.7) is below the limit.
  So the 2 real hits outside LEFT_OUT are a late swerve into the passed car and ground / an object on a dirt shoulder; none is a thing the survey was known to have flagged.
- Defaults in the module (`SH.DEFAULT`): side 0.5 (between his p10 and p25), edge 0.3, strip 2.8, obst 0.6, surplus 10 (his minimum 15); floors in `SH.ABS`.
- Not measurable from this log: the room he thought he had (no width of the shoulder is logged), the width of the dirt, objects beside the road,
  his decision time. [M] There is no `side` field in the w_* records; "near" is the analyser's inference.

## 2. What the AI knows of the shoulder, in time (code, main at 827993a)
All run-time state is in `st` of vown.lua: `st.edgeMap` (created per run, vown.lua:8402, `EDGE.newMap({outer = true})`), `st.win.pts` (the window's
points: hw, hwGiven, mxL / mxR, junction, jlegs), `st.edgeRun`, `st.traffic.tracks`.
- [C] Edge probe (edge.lua): a sample every 5 m (STEP, :76) of the raw route, up to max(200 m, 5 s * v) ahead (:79-80: 200 m to 40 m/s, 300 m at 60),
  400 m at a start (:95). Each edge point is ok / kerb / ditch / step / no_ground. The map keeps the records for the run in world coordinates (header,
  :1-60), so a later window reuses them. Freshness: the records do not expire; a changed scene is only seen by rays and traffic.
- [C] Outer survey beyond hw (edge.lua:176-257): flat to hwE + 1.0 m by downward rays WITHOUT a material; a level ray at 0.5 m height finds thin walls and
  fences (:210); further out, down to hwE + LN.EXT_MAX = 3.0 m (line.lua:138), a flat extent every 0.5 m (:248), only where the material extent
  mxR proves the road's own groundmodel (matext.lua:1-12, EXT_MAX 3.0 at matext.lua:19); level rays at 0.3 / 0.6 / 1.0 / 1.4 m catch poles and cap the
  extent 0.5 m inside (:252-255). A flat extent widens a sample only with 3 flat records within +-5 m and no bad one within 10 m (FLAT_MIN :265, SWEEP :154).
  The survey takes what the frame's rays leave after the edge points: it "may lag behind" (:225-228), no record means no widening.
- [C] Material extents (matext): GE looks the groundmodels up per window point, 0.5 m steps, at most 3.0 m beyond hw; range 300 m ahead of the window's
  start, 8 s * v up to 600 m on a known one-way road (matext.lua:138-144); window resent every 0.5 s / 50 m. On one-way roads also p.wl / p.wr (q113).
- [C] `ED.outerLaterals(map, pts)` (edge.lua:1496) gives fL, fR (flat extent, m from the route point), xL, xR, kL, kR per sample; `CN.shoulderGround(map, pts, s0, s1, dir, sh)`
  (cons.lua:431) is the existing yes/no with reasons "ground" / "survey" (sample not surveyed); `VEH.passShoulder` (vown.lua:12473) uses it with only
  `PS.SHOULDER` = 0.5 m (pass.lua:484) and `PASS_SHOULDER_AHEAD` 100 m. The near-side pass needs the numbers, not the yes/no: room sample `{s = p.s, e = fR[i], eP = p.mxR}`.
- [C] Obstacles beside the road: `fearless/probe` ground probe along a given line, cells every 0.15-0.5 m, heights 0.15 / 0.35 / 0.7 / 1.2 m (probe.lua:60, :86),
  with a swept variant for a shoulder line (evader.lua:100, 488-502); it is what "the solved line beyond the lane mode's bounds is ground-probed" means.
  Cost is rays per metre: a 300 m shoulder line is thousands of rays over several frames. Parked / standing cars: `st.traffic.tracks` (class stopped, d, wid, len).
  Side roads: window `p.junction` / `p.jlegs` (edge.lua:491).
- Enough for a pass at 25-40 m/s [C]: reach 200 m (5-8 s) covers a pass of start gap ~110 m + hold + way back ~ 180-280 m only barely at 40 m/s; at 25 m/s
  yes. At the owner's 48 m/s the reach is 240 m: too short for his median pass (he decides 110-150 m before and is out for ~350 m) [I, arithmetic].
- Missing [C]: (1) the cap of 3.0 m beyond hw, 8 of his 24 approaches went further (a limit of the line / survey, not of the module); (2) level ground that is not
  the road's groundmodel (dirt, grass) is surveyed only to hwE + 1.0 m, because the extension needs the material proof: 8 of 24 of his passes touched such ground;
  (3) friction on it is not seen (the guard's MU_SHOULDER 0.55, vown.lua:303); (4) whether a fence end / post is seen early at 40 m/s from the shoulder
  is q120's test and NOT verified here; (5) no per-sample lag flag: a sample not yet surveyed is simply missing (module: "unknown", fine);
  (6) the shoulder's far side (what is beyond e) is unknown: a ditch just past the surveyed edge is not in the room.

## 3. Where it is called
`VEH.passRound(c, k, pr)` (vown.lua:13490) runs each frame with a lead; today `PS.plan` is made for mode "oncoming" (left, with the sight need) or "lanes" (one-way).
Proposal: a call `VEH.shoulderTry(c, k, pr, tr, v, abilities)` in passRound right after the lead / lane-driving checks (before the oncoming plan), only when
`st.rhd` side's shoulder exists and no `st.pass`. Its inputs, built once per frame (cache like `laneCarsC`):
- ego: `{s = pr.s, lat = pr.lat, v = vPlan, hl = d.front/rear, hw = d.halfWidth}`; vPlan = the profile's speed for a pass (q122's "keep the present speed"), `vMax` = abilities' reach.
- cars: the lead and the chain ahead on path (tracks class lead / stopped, onRoad, not oncoming) with `s = tr.ds + pr.s`, `lat = tr.d`, `v`, `hl`, `hw` (tr.len / tr.wid) and `vlat` (d/dt of tr.d, smoothed; the drift test).
- room: from `ED.outerLaterals(st.edgeMap, subWindow)` over [pr.s - 10, pr.s + reach]: `{s, e = fR[i] (fL[i] for left traffic) or hw when none, eP = mxR}`;
  samples without a survey are left out (the module says "unknown").
- obstacles: edge map bad records on that side with a lateral (post, fence_end), tracks of class stopped / parked off the lane (parked), `jlegs` of the near side (side_road).
- opts: `rhd = st.rhd == true`, `median` from the window's one-way flag (matext dropMedian logic: the median side never), learnable `side`, `strip`, `edge`, `obst`, `surplus`.
Result handling: `ok` -> carry out; `why == "speed"` -> retry once at `vNeed + 1` when `abilities` can reach it (q122 momentum); other reasons -> log a skip
(rate-limited like `VEH.passSkip`) and fall through to the oncoming plan. A pass on the near side is tried first only when the oncoming one is blocked or slower (a choice, not a rule: the learned head decides later; in data mode draw the side where both fit).

## 4. What carries the manoeuvre
Reuse the pass record and its step, do not write a second state machine.
- Start / commit: build `st.pass = {id, plan, t0, crossed, back}` as `VEH.passCommitted` does (vown.lua:14057) with a plan carrying
  `mode = "near"`, `ids`, `cars`, `s`, `sIn = sHoldA`, `sEnd = sHoldB`, `sRet = sEnd`, `tPass = tOut - tIn`, `dPass`, `vL`, `rhd`. `passStep` (vown.lua:14745) reads these for crossing,
  the way back and "done"; no oncoming reserve, no sight need (mode "lanes" already skips both: pass.lua:975-983, :1045 [I: not traced through passStep]).
- The line: `pass.lua runsAt` (:960-1000) builds the pass line's bounds from the road at `s`; "lanes" widens them with `a.wl / a.wr`. A near-side plan needs `wR = max(hw, e(s))` there and a lane-mode bounds
  allowance up to `uOut` (`line.bounds` / `cons.apply`); that is the part inside pass.lua / line.lua: wait for q122a. The module's track is the plan and the acceptance gate, the line builder draws the real curve; check
  `max |line lat - track lat| < 0.3 m` in the acceptance.
- Ground gate: the solved line is ground-probed like every pass line before commit (passAccept, vown.lua:13746); keep it, with the swept shoulder probe (evader.lua:488) over the hold stretch.
- Abort / return: before the commit the pass is refused as today. After it: `passEnd(c, k, "back" | "early" | "done", why)` (vown.lua:14545). Near-side aborts: (a) a new obstacle on the shoulder by the probe or radar: go back
  into the lane behind the car when the gap behind it still fits, else brake (the guard); (b) the passed car drifts right (`vlat` over `SH.DRIFT`) or brakes: re-plan with `SH.plan` each 0.2 s from the car's state, abort when it says anything but ok and the old track is no longer
  safe; (c) the way back blocked: `traffic` -> stay out as far as the room lasts, then brake. Never abort after the last point where the way back behind the car fits (q122's Codex note).
- The speed: `vNeed` (module) is a floor; the profile keeps its present speed (q122) and does not drop to the lead's.

## 5. What to log (so that brain/learn can train)
Today `train.py:127` takes hand rows only with `side == "far"`, and AI rows only from mode "oncoming" starts. Near-side passes need the same two kinds of rows:
- `passLog` phase "start" with `mode = "near"`, `side = "near"`, the module's numbers: `uOut`, `e_min` / `eP_min` over the hold, `kind`, `vNeed`, `surplus`, `gapStart`, `k`, `tIn`, `tOut`, the parameters in force (`side`, `strip`, `edge`, `obst`, `surplus`),
  the survey's age (`st.t - window time`) and reach (m of room known).
- the outcome in the end record: `res` done / back / abort, `hit` (damage jump, the 500 limit of the owner's passes), `lat_gap_min` (body gap to each passed car, min over the pass, from the tracks), `lat_peak`, `t_out`, `v_beside`, `surf` under the wheels while out, `abort_why`.
- skip rows with the module's `why` (narrow, shoulder_end, unknown, post, ...), rate-limited, with the same features: the model needs the "not possible" cases to learn the room.
- hand rows: the analyser's `near` classification into the dataset (`brain/dataset/hand.py` / `recover.py`): `side = "near"` rows with `crash` from the damage jump, ground kind from `w_pass.surf`, and the room from `w_tr_car own.hw` + `d`; train.py: label `crash` for side "near" too, the head or an input `side` (brief q124: "side as an input or an own head"; the near side's ground inputs (e, eP, kind) differ from the far side's oncoming inputs, so an own head is the safer start).
- no `side` exists in w_* records today: add `side` to the watch's verdict (`watch.lua`) rather than infer it later.

## 6. Risks
1. The ground beyond the survey (a ditch, a drop just past e) [C]: the room says where the flat ends, not what follows; the owner's hit at ge 6100 (49 -> 27 m/s on a dirt / grass shoulder) is of that kind. Keep `edge` 0.3 and the swept probe; consider a minimum e - hw - body beyond.
2. Dirt and grass are not surveyed beyond 1 m (section 2) and grip is lower: until the extension runs without the material proof, passes stay on the paved part and miss 1/3 of his.
3. A late swerve at a high surplus (ge 6403: 54 m/s, 23 m start gap) is a contact with the passed car: the module starts at the latest "out before the car", keep `ALONG` 4 m and add a start-gap floor when `surplus` is large.
4. Reach of the edge probe (200-300 m) is short at 45+ m/s [C]; the room beyond is "unknown" and the pass is refused: it will trigger less than the owner does. A longer outer-survey reach is a separate change.
5. Interaction with `veh_guard` (brakes for a car beside the lane), the lane-mode bounds (road edge) and the evader (it also uses the shoulder): one owner of the line at a time (`st.pass` holds it).
6. Passed car stops or turns right (a parking car) while the car is beside: the abort (4b) needs the gap behind it; at 40+ m/s there is none: accept (crashes are acceptable, customer 7.12) but log it.
7. Left-hand traffic: the module is mirrored and tested; the window / survey side must be taken as `rhd and fR or fL` and the median side of a one-way road never (`median` flag).
8. The module assumes constant speeds; a passed car that accelerates or brakes is caught only by the re-plan each 0.2 s.

## 7. Tests to write with the hookup (`test_vown_pass_near.lua`, the rigs of test_vown_pass*.lua / test_lanes.lua)
- Closed loop, fake game, two-way road hw 3.3 with a paved shoulder to 6.3 m: car at 40 m/s behind a 15 m/s car in the right lane with an oncoming car always in the left lane: passes on the shoulder, no contact, speed kept, back in the lane; the same with the shoulder narrowed (5.4 m): no pass, brakes / follows.
- Post / fence end on the shoulder at the start, the hold and the way back; parked car; side road; the shoulder ending before the return (an earlier return, `k` smaller).
- Passed car drifting to the edge while the car is out: abort or re-plan, no contact if the gap behind still fits.
- Data mode draws a side; the log rows carry `side`, the outcome and `hit`; `brain/learn` trains on them (python tests on a synthetic log).
- Left-hand traffic closed loop mirrored. A one-way road: near side outer only, the median never.
- Regression: the oncoming pass and lane driving unchanged (existing suites).

## 8. Open questions for the customer / decision
- Order of options: shoulder first when it fits, or only when the oncoming pass is blocked? (proposal: the better of the two by the learned head; rule: near first while no model.)
- Allow dirt / grass shoulders (needs the survey extension without the material proof and a grip estimate) or paved only for the first version?
- Surplus floor: the module's default 10 m/s (owner min 15) and the start-gap floor at high surplus.

## Decisions (7.12., before the hookup)
- Which side: the one that fits; when both fit the oncoming lane when it is clearly free, else the shoulder; data mode draws the side where both fit.
- First version: the surveyed ground as it is (paved to 3 m, level ground to 1 m). Next, after q125 (its part C touches the same survey): level dirt and grass further out.
- The module plans with a constant speed and 10 m/s surplus, which fits q122's run but never a start from following. At the hookup add the own
  acceleration (the measured envelope) so that a shoulder pass from the 0.5 s gap works too; surplus then means the speed beside the car.
- No extra start-gap floor: "late" already refuses what the sideways acceleration cannot do.
