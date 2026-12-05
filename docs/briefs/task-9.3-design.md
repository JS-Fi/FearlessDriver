# Task 9.3 design (GE profiler session) — hand-over from the research agent

API facts: `docs/api-notes.md` → "0.3.7 profiler". Plan: `docs/v0.3.7-profiling-plan.md` §3.2, §3.7, §10 (§10.1: every
move is its own run; §10.7 corridor scan). Nothing implemented yet.

## 0. Decisions (senior may overrule)
- **Return = `spawn.safeTeleport(veh, pos, quatFromDir(dir, up), true, nil, false, false, true)`**: repair + move +
  ground snap in one call, 1 `onReset` in the car. Pose stored at session start: `getPosition`, `getDirectionVector`,
  `getDirectionVectorUp`.
- **Before the teleport GE releases the parked run** (`release(runId, "profile")` + silent detach in main), the teleport
  one frame later. A reset of a PARKED run would otherwise send `stopped reset` (harmless after the detach, but noisy).
- **Ray API:** GE global `castRayStatic(o, unitDir, len)` → distance (`>= len` = no hit). No vehicle fallback; missing →
  refuse `no_raycast`.
- **Reset handbrake:** needs no code in `vdrive` (see api-notes); 9.3 only adds the game's behaviour to the fake world
  and a frame-level test.
- **Priors come from the car** (stopCap, mu, wheelbase, size are vehicle-side): new vdrive command `priors(reqId, opts)`
  → message `priors`. GE never guesses them.
- **Space check in a pure module** `common/fearless/room.lua` (testable with `fake_rays` without a GE env); the session
  state machine in `ge/extensions/fearless/profiler.lua`. Runs go through `fearless_main` (heartbeat, ack timeout,
  profile saving, stale filtering already there) via three small exported functions.
- Scan corridor half width = `footprint.halfWidth` (§10.7: swept area + half width + 1 m; M3 + 10 m). §3.2's M2 ±5 m
  lane is overridden by §10.7; vprofile's `AREA_SLACK` 5 m stays the abort margin.
- Partial results: each run's profile is already saved by main (`profileOption` → `rememberProfileRun` →
  `onProfileMessage`), so every finished move is kept whatever ends the session. The profiler keeps a session summary
  (`state().results`). `profiled` stamp, notices, log events, status → 9.4.

## 1. `common/fearless/room.lua` (pure, new)
Local frame of the start pose (x forward, y left, as `maneuver.footprint`); world = `x0 + x*f + y*l`, l = (−fy, fx).
Constants: `GRID` 5 m, `GRID_FINE` 2.5 m (M1 and M3 r ≤ 40), `RAY_H = {0.5, 1.0}`, `GROUND_TOL` 0.2 m, `HEIGHT_MAX`
0.5 m, `SLOPE_MAX` 2° (tan), `DOWN_FROM` 10 m above z0, `DOWN_LEN` 30 m, `SEG_MAX` 2 m (along), lane spacing ≤
`carWidth`, `M2_SCAN_V` 50 m/s, `RADIAL_STEP` 10°, `RADIAL_EXTRA` 20 m.
- `ROOM.new(pose, priors)` → scanner `sc` (pose = {x, y, z, fx, fy}; priors as `maneuver` p). Holds a station map
  (down-ray results keyed by 0.5 m cell, shared by all plans) and a plan cache keyed `kind/r/side`.
- `ROOM.step(sc, cast, budget)` → `done` (bool). Runs the scan coroutine until `budget` rays were cast (`cast(o, d, len)`
  with tables {x,y,z}, d unit); every ray counts in `sc.rays`. Coroutine error → `sc.result = {ok = false, why = "error",
  err = ...}`.
- `ROOM.result(sc)` → nil until done, then `{ok, why ("no_room" | "slope" | "no_ground" | "error"), L, m1 = bool,
  m3 = {[r] = {side, clear}}, plans = <maneuver.plans order>, rays, t}`; plus `ROOM.plansFor(sc, p, m1Res, m2aRes)`
  (below).
- **Scan order:** (1) M2 straight: 3+ lanes over ±hw2 (`hw2 = carWidth/2 + CORRIDOR`), one long ray per lane and height
  from x = 0 to `Lmax` (= `maneuver.m2` distance at `M2_SCAN_V` + margins, compute by inverting: L = A·v² + REACT·v +
  M2_MARGIN + carLen), cross rays every `SEG_MAX`, down rays every `GRID`; `L` = min(first obstacle, first station where
  height span ≥ 0.5 or a local slope ≥ 2°, Lmax). (2) M1: `footprint(M.m1(p))` → `corridor(fp)`. (3) M3, every r in
  `M3_RADII` (all, kappaMax is applied later): `radial(r, side)` for side +1 and −1 (36 rays × 2 heights from the
  centre (0, side·r) out to r + hw + 20 m; `clear` = nearest non-ground hit or the length), try the side with the larger
  `clear` first (tie: left), `corridor(footprint(M.m3(r, side, p)))`; on fail the other side.
- **`corridor(fp)`**: hw = `fp.halfWidth`; lanes at offsets −hw..hw (n = ceil(2hw / carWidth) + 1); for each footprint
  segment i→i+1 and lane: ray from `S_i + o·n_i` to `S_{i+1} + o·n_{i+1}` at each `RAY_H` above that point's ground;
  cross ray at each sample across the full width; down rays on a grid (`GRID`/`GRID_FINE`) along the arc and across
  [−hw, hw]; plus `fp.margin` past the last sample along its heading (stop reserve). Fails: no ground under a station
  → `no_ground`; span ≥ 0.5 m or neighbour slope ≥ 2° → `slope`; a horizontal hit whose z is more than `GROUND_TOL` above
  the nearest station's ground → `obstacle`. A hit within the tolerance is ground (the 0.5 m ray grazing a bump; the
  1.0 m ray covers it).
- **Selection** `ROOM.plansFor(sc, p, m1Res, m2aRes)` → list of plans for what is left, using `maneuver`:
  M1 if `m1`; M2a = `M.m2a(L, p)` and M2b = `M.m2b(L, p, m2aRes and m2aRes.brakeA)` when L ≥ 100; M3 =
  `M.m3Radii(function(r) return sc.m3[r] ~= nil end, kappa)` with `kappa = m1Res and m1Res.steer.kappaMax or
  p.kappaMax`, each `M.m3(r, sc.m3[r].side, p)`. The first call (no results) gives the whole session list; the profiler
  calls it again after M1 and after M2a (replans M2b, M3). Empty first list (L < 100 and no r ≥ 20) → `why = "no_room"`.
- Budget estimate: M3 r = 150 one side ≈ 16 k rays, all radii one side + M1 + M2 ≈ 35 k → ~120 frames at 300/frame
  (2 s at 60 fps). Cache down rays by cell so overlapping M3 sides/radii reuse them.

## 2. Vehicle side (small)
- `vown.M.priors(profile)` (no `st`): `geo = geometry()`; `g0` = valid `profile.steer.g0` else `defaultG0(geo.wheelbase)`;
  `kappaMax = g0` (steer 1); `mu = surfaceMu()`; `aBrake = emergency()` (= stopCap at bte 1);
  `aAccel = dirLimit({profile = profile, mu = mu, cap = CAP_MAX, stop = aBrake}, "accel", 10)`; `carWidth`, `carLen`
  from `obj:getInitialWidth/Length` (defaults as `bodyDims`). Returns the `maneuver` priors table.
- `vdrive.M.priors(reqId, opts)`: refuses nothing; `send("priors", run and run.id, {req_id = reqId, priors =
  G("fearless_vown").priors(PROFILE.validate(opts.profile))})`. Add `"priors"` to nothing else.
- `vprofile` `report`: add `g0 = st.plan.g0` for M1 (the G0 later runs pass as `opts.g0`).

## 3. `fearless_main` coupling (9.3, minimal)
- `DRIVERS.profile = true`.
- `M.startProfileRun(plan, g0)` → `runId` or `nil, why`: same as `startRun`'s common part (vehicle, `foreignActive`,
  `newRunId`, run state with `runDriver = "profile"`, `enterStarting`, `loadVdrive`, `profileOption`) and the command
  `start(id, {}, {driver = "profile", plan = <lit>, g0 = <num|nil>, cap, obstacles = true, countersteer}%s)`.
  Plan literal: a `lit()` like `test_vprofile.lua:24-33` (put it in `fearless_util` if one does not exist). Log
  `ai_start_sent` with `{drv = "profile", move = plan.kind}`.
- `M.endProfileRun(runId, reason)` → bool: if `runId == runId` and state ≠ MANUAL: `command(release(id, reason))`,
  `releasedLoggedRun = id`, `detach()`; no notice.
- `M.runInfo()` → `{id = runId, state = state, driver = runDriver, attached = attached}`; `M.trafficState =
  trafficActive`.
- `handleMessage`: `kind == "priors"` → profiler `onPriors(msg)`, return. After `applyRunMessage(kind, msg)` (attached
  run only): `if runDriver == "profile" then pf.onRunMessage(kind, msg) end` (`pcall`, `rawget(_G,
  "fearless_profiler")`).
- `frame`: no `sendWindow` and no game-AI arrival for `runDriver == "profile"` (`runDriver ~= "own"` → `== "game"`).
  `onVehicleMapmgrUpdate`: profile → return. `onVehicleSpawned`: profile like own (`sendStatus`).
- `M.toggle`: `if pf and pf.active() then pf.stop("button") return end` first.
- `M.dependencies` += `"fearless_profiler"` (loads it; modScript unchanged). Run notices for profile runs stay as they
  are in 9.3 (9.4 silences/replaces them).

## 4. `ge/extensions/fearless/profiler.lua` (new)
State `S = {phase, reason, pose, priors, sc, plans, i, runId, moveRes, results, damaged, t, arrivedT, reqId}`.
Constants: `RAYS_PER_FRAME` 300, `STILL_V` 0.2 m/s, `TILT_MAX` 3°, `CAR_BAN_M` 300, `PRIORS_TIMEOUT_S` 2,
`SETTLE_DIST` 2 m, `SETTLE_V` 0.2 m/s, `SETTLE_S` 0.5, `SETTLE_MAX_S` 5, `MOVED_DIST` 3 m, `MOVED_V` 1 m/s,
`DAMAGE_STREAK` 2.
- **Public API:** `M.start()` → `true` or `false, reason`; `M.stop(reason)` → bool; `M.active()`; `M.state()` (copy:
  phase, reason, i, n, plans kinds, results, rays); `M.onPriors(msg)`; `M.onRunMessage(kind, msg)`;
  `M.onUpdate(dtReal, dtSim)`; `M.setWorld(w)` / `M.setRunner(r)` (tests; nil = defaults);
  `M.onVehicleSwitched`, `M.onClientEndMission` → `stop("vehicle" | "level")`.
- **World adapter** (default from globals, `pcall` everywhere): `w.player()` → `{veh, id, pos, dir, up, vel}`;
  `w.vehicles()` → `{{id, pos, active}}` from `getAllVehicles`; `w.cast(o, d, len)` → `castRayStatic` with two reused
  `vec3`; `w.teleport(veh, pose)` → `spawn.safeTeleport(...)` (§0); `w.traffic()` → `fearless_main.trafficState()`;
  `w.hasRays()`. **Runner adapter** (default `fearless_main`): `start(plan, g0)`, `finish(runId, reason)` (=
  `endProfileRun`), `info()`, `isRunning()`, `command(veh, call)` for the priors query (main exports `M.queryPriors(lit)`
  or the profiler queues `fearless_vdrive.priors(...)` itself through `veh:queueLuaCommand`; pick the latter, the
  CMD prefix from main's `CMD_PREFIX` pattern).
- **`start()` preconditions** (sync, in order, reason code returned): `active` → `busy`; runner running → `running`;
  no player car → `no_vehicle`; speed ≥ 0.2 → `moving`; pitch = asin(dir.z) or roll = asin((dir × up).z) ≥ 3° → `tilt`;
  `w.traffic()` → `traffic`; another vehicle (id ≠ player, `active ~= false`) within 300 m → `cars`; `not w.hasRays()`
  → `no_raycast`. Then store pose, send priors query → phase `priors`.
- **Phases** (`tick` each `onUpdate`; any error → `stop("error")`):
  - `priors`: wait `onPriors` with our `reqId` (timeout 2 s → `stop("no_ack")`) → `sc = ROOM.new(pose, priors)` →
    `checking`.
  - `checking`: `ROOM.step(sc, w.cast, RAYS_PER_FRAME)`; done → `res.ok` false → `stop(res.why)` (`no_room`, `slope`,
    `no_ground`); else `plans = ROOM.plansFor(sc, priors)` → `startMove(1)`.
  - `startMove(i)`: re-check cars 300 m (→ `stop("cars")`) and traffic; `runId = runner.start(plan, g0)`; nil →
    `stop(why)`. Phase `running`, `moveRes = nil`.
  - `running`: `onRunMessage`: `maneuver` → `moveRes = msg`; `profile_frozen` or `stopping`/`stopped` reason
    `crash`/`damage` → `S.hit = true`; end kinds: `parked` → `endMove("parked")`; `override` → `stop("player")`;
    `refused` → `stop(msg.reason == "input_held" and "player" or msg.reason)`; `stopped` → `stop(msg.reason)` (reset,
    foreign_ai, watchdog...); `released` (not ours) → `stop("player")`. Poll: `runner.info().id ~= runId` or state
    `manual` without an end message → `stop("lost")` (GE's `no_ack` detach).
  - `endMove`: why = `moveRes.why`. `area` → `stop("area")` (car stays PARKED, no return); `stuck` → `stop("stuck")`;
    damage (`S.hit` or why `damage`/`crash`) → `damaged + 1`, ≥ 2 → `stop("crash")` (after the return? no: stop at
    once, car stays); else `damaged = 0`. Record `results[#+1] = {move, why, void, n, steer, brakeA}`. Keep M1's
    `steer` and `g0` (`msg.g0` when `steer.g0Ok`), M2a's `brakeA`; after M1 or M2a re-plan the rest with
    `ROOM.plansFor`. Then `runner.finish(runId, "profile")` → phase `returning`.
  - `returning` (next frame): `w.teleport(veh, pose)` → `settling`, `t = 0`.
  - `settling`: d = horizontal distance to the pose, v = speed. d < 2 and v < 0.2 → `still += dt` else 0; `arrived`
    once d < 2. `still ≥ 0.5` → next move or, after the last, `stop("done")`. Arrived and (d > 3 or v > 1) →
    `stop("player")`. `t > 5` → `stop("return_failed")`.
- **`stop(reason)`**: idempotent; a run of ours still owned (`running`) → `runner.finish(runId, reason)` (the Stop AI
  path; also `vehicle`, `level`); phase `done` (reason "done") or `stopped`; keeps `results`. Return value of the
  start refusals and the `stop` reasons are the codes 9.4 maps to §3.9 texts.

## 5. Fake world (tests/lua)
- `W.resetVehicle(game, retainDebug, opts)`: with `opts.parkingBrake` (or `game.resetParkingBrake`) after
  `input.reset()` call `rawget(venv, "input").event("parkingbrake", 1, FI.FILTER_DIRECT)` (no source = the game's
  `setParkingBrakeOnSpawn`, through vinput's hook). Default off: `test_vdrive_lifecycle` "reset mid-drive" expects 0.
- `W.teleport(game, pos, dir)`: `W.resetVehicle(game, nil, {parkingBrake = true})`, then `FC.place(car, x, y,
  atan2(dir.y, dir.x), 0)` (no car: set `game.veh`); `game.teleports[#+1]`.
- GE stubs: `quatFromDir(dir, up)` → `{dir = dir, up = up}`; `spawn = {safeTeleport = function(veh, pos, rot, ...)
  W.teleport(game, pos, rot.dir) end}`; `castRayStatic = R.caster(game.car and game.car.world or game.rayWorld)`;
  geVehicle `getDirectionVectorUp` (`game.veh.up` or (0,0,1)), `getActive` true; `W.addVehicle(game, id, pos)` for
  extra cars in `getAllVehicles` (fix `getObjectCount`/`getObject` to match).

## 6. Tests → DoD
`tests/lua/test_room.lua` (pure, `fake_rays` world, priors as `test_vprofile.lua`):
- `flat field: M1, M2a, M2b and M3 20/40/80/150 planned` (L = Lmax, rays ≤ 40 k).
- `box on the M3 r = 80 rim: r 80 dropped (both sides blocked) / other side chosen (one side)`.
- `80 m wide strip (walls ±40 m): no circle r ≥ 20 fits sideways → only M2 if L ≥ 100; strip 80 m long → no_room`.
- `slope 2.5° (car tilt < 3°) → why slope`; `0.3 m bump inside the corridor → ok (ground tolerance)`.
- `low box 0.6 m on the M2 lane → L shortened to the box`; `budget: step(…, 300) never casts more than 300`.
`tests/lua/test_profiler.lua` (`W.gameLikeGE({car = …})`, real `fearless_main` + vdrive + vprofile; register both in
`run_tests.lua`):
- `other car 250 m → start false "cars"; 350 m → session starts`; `traffic on → "traffic"`; `moving → "moving"`.
- `flat field session: M1 → M2a → M2b → M3… each its own run, teleport after each, done; stats.runs unchanged`
  (may limit plans to M1 + one M3 r 20 via `setWorld`-reduced room for speed).
- `first frame after the reset: next run started, no override/refused, poll baseline has parkingbrake 1` — step
  frame by frame after `W.teleport`, assert `input.lastInputs.local.parkingbrake == 1` and no `override` in the
  first 10 frames of the next run.
- `player throttle between runs (car moves after the teleport) → stopped "player", results of move 1 kept`
  (profile saved: `fearless_profiles` has the M1 g0/steer).
- `steering held when the next run starts → refused input_held → stopped "player"`.
- `damage twice in a row → stopped "crash"; once then clean → continues` (fake damage via the vdrive freeze path or
  inject `profile_frozen` through `onRunMessage`).
- `leaving the area (fake car pushed sideways) → stopped "area", no teleport`.
- `teleport that never arrives (setWorld teleport no-op) → "return_failed" after 5 s`.
- `Stop AI (main.toggle) mid-run and between runs → stopped "button", no new run`.
- `reset mid-run → stopped "reset"`.
- Unchanged: `test_vdrive_lifecycle`, `test_ge_lifecycle` (reset default without handbrake), all others green.

## 7. Boundary 9.3 / 9.4
- 9.3: `room.lua`, `profiler.lua`, main coupling §3, vehicle `priors` + `g0` field, fake world §5, tests §6,
  api-notes (done). Session testable end to end via `fearless_profiler.start()`.
- 9.4: menu *Profile car* (+ "stop the AI first", "stop the car first"), all §3.9 notices from the profiler's codes
  (incl. "checking space", per-move, "returning", done/stopped texts) and silencing main's run notices for profile
  runs, `profile.profiled` stamp at session end, §4 log events (`profile_check`, `maneuver_start/end`, return events,
  `profile_end`), profile status line, M3 start gear, `test_menu` update and the e2e "menu → saved profile" test.

## 8. Implementation chunks (one Opus agent each, ~100 tool calls)
- **A: `room.lua` + `test_room.lua`** (pure; depends only on `maneuver`, `fake_rays`).
- **B: vehicle `priors` + `g0` field, main coupling §3, `profiler.lua`, fake world §5, `test_profiler.lua`.**
  If B overruns: B1 = vehicle + main + fake world + profiler without interruption tests; B2 = interruption tests.
