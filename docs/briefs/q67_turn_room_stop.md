# Brief: queue 67 — "Sharp turn does not fit" ends the run at a blind 90° corner

Read HANDOFF.md first (item 67). Customer game test 2026-12-05 ~23:01, mod 0.4.17, map Earth, car sbr (~2 m wide).
Log: `data/pc/logs/beamng_earth_20261205_230019.jsonl` (gitignored; read with python, events have `event`, `ge_t`).
The owner wants to leave the car driving alone; this stop ends the run for good (parked, parking brake).

## What the log shows (ge_t 63–83.5)
- A 90° bend, not a junction: `corner` th −89.5, hws 3.8 → 2.6, lane-mode line r 2.45 (`mode lane`, s ≈ 19.5 ahead).
  Turn record at (−477.44, 531.02): k 0.41 > kMax 0.2, cNeed 2.07, env_l 1, env_r 1.84. `turn phase wide`
  `turn_wide probe ok` was accepted at 51.4 (and a second record k 0.23 at 63.1).
- 63–72: an oncoming car 25871 meets us at the corner (meet_cap narrow, narrow_stop made/released, veh_guard brake,
  `line` two_way → lane "traffic"). The car stops before the corner; `corner_wait` phase go at 72.05 (waited 8.5 s).
- 72–81.4: the car stands still (v ≈ 0, dev ≈ 1.45) in a LANE window (lane line r 2.45 < need_r 5.07), nothing
  moving near. (st.laneBuild keeps TURN_HOLD's clock stopped, so no hold_max; nothing else moves it on.)
- 81.36 `line` → full (why clear); 82.2 maneuver line_other aim_jump 0.68; the car accelerates to ~7.3 m/s.
- 82.72 `opp why evade phase enter`; 82.76 `line` → lane, why **sight_gate** (gate need 75.5, clear 17.9: the
  corner is blind) — VEH.fullLineGate (vown ~7079, set at ~7145) forces lane mode again; maneuver lane_entry
  aim_jump 1.59.
- 83.08 `turn phase room turn_room "close" gap −0.92`: VEH.turnWide (vown ~5026–5044) found the rear axle already
  0.92 m inside turnBlend before the probe line's start with the wide arc not adopted (r.wideOn nil) → r.close for
  good → VEH.turnStep (~5560) sets st.turnEnd → ~13583 `return "park", "turn_room"` → parked (ge msg
  "sharp turn does not fit"). turn_sample: lane y, v_in 6.08, chosen_r 2.45, need_r 5.07, outcome stopped.
- After the owner's restart (118) the same corner, standing; the log ends at 120.5 (not analysable further).

## Diagnosis to confirm (short, in the report)
1. Why the full window at 81.36 did not adopt the accepted wide arc (r.wideOn) before the car started moving
   (turnHeld? `opp evade`? dims key? turnSame?), so the later close check could fire.
2. The sight gate and the sharp turn fight: at a blind sharp corner whose lane line cannot be driven (lane r < need_r)
   the gate puts the car in a lane line it cannot drive, and lane mode never gets a wide arc (VEH.TURN_LANE_WIDE false).
3. Why the car stood ~9 s in the lane window after the meeting was over.

## Wanted behaviour (owner: bold, crashes acceptable, no needless waiting, the car must keep driving alone)
a. At a sharp turn whose own-lane line does not fit the car (need_r > lane line r) and no oncoming car is tracked
   near it, the sight gate does not force lane mode for that turn: the car keeps the accepted full-width arc and
   takes the corner at a slow speed instead (the blind corner's risk is paid with speed, not with a line that does
   not fit). Pick the cap from existing pieces (the sight/stop budget the gate already computes, or the turn's own
   slow-arc speed); say which and why. An oncoming car actually tracked keeps today's meeting behaviour.
b. A turn record refused as `close` (or `hold_max`, or a band miss) must not end a solo run: once the car stands
   (< PARK_SPEED) the turn re-probes from where the car is (a fresh record / short blend from standing, like the 61B
   standing ramp), or, when that cannot fit, the existing backoff reverses a few metres and the turn is retried.
   Bounded (e.g. ≤ 2 retries per turn per minute, logged as `turn phase retry` / `recover`), then today's park.
c. A lane window held after the meeting is over (no tracked oncoming car near the turn) must not leave the car
   standing: release the lane hold or let TURN_HOLD's clock run so b. takes over.

## Tests
Unit tests reproducing the geometry (fake window/turn helpers in tests/lua: grep `turn_room`, `turnWide`,
`TURN_HOLD_MAX_S`, `fullLineGate` for the existing turn and lane-mode tests; test_vown_hairpin_stop.lua and
test_vown_standoff.lua from 0.4.17 for the recovery pattern): a 90° bend hw 3.8 → 2.6, sbr dims, blind (sight
17.9 m), no traffic → the car drives through on the wide arc without a park and without a lane switch at the corner;
the same with an oncoming car tracked → today's meeting stop (no regression); a car that ends up `close` standing
before the turn → it retries and drives on (no park) within a bounded time; a turn that truly cannot fit (band too
narrow) → still parks after the bounded retries.

## Rules
English code/comments in the file's style; no new dependencies; do not touch tools/, README, CHANGELOG, versions,
HANDOFF.md or PROGRESS.md (the senior writes those). Never bare `luajit`: use `tools/run_lua_tests.sh` (targeted
names first, then the whole suite `tools/run_lua_tests.sh -j 6`, ~10 min; report pass/fail counts). Never `pkill -f`.
Do not commit. Budget ~60 commands; do a. and b. first (they end the run), c. after. If one clearly needs much more,
finish the others and report what is left.

## Report
Diagnosis 1–3 (≤ 15 lines), per item the changed functions (file:line), tests added, targeted + whole-suite results,
open doubts.
