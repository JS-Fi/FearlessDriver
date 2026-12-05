# Task 9.2 design (vprofile) — hand-over from the research agent

Status: `learn.lua` `L.step` now sets `s.now = {ax, ay, sign}` every frame (done). Nothing else implemented.

Findings:
- `vlearn` already skips `learnInto` and `recordSteer` for `src = "profile"` (9.1). Missing: per-frame read-out.
- `grip.apply` already counts `stats.events[src]` per changing observation → `stats.events.profile` is free.
- `vown` recovery never triggers for `src = "profile"` (`lastLoss` own only, `plan.probe` own only) → `recoverActive` false; fine, M3 stops at first loss.
- `vdrive` sends the profile message before the end message only if `r.profileStarted`; `profileStart` sets it and adds 1 to `stats.runs` → profile runs keep the flag, skip the count.

## a) vlearn.lua
`M.now(runId)` → `{ax, ay, sign, surf, share}` from `st.s.now` and `st.contact` (`.surf`, `.share`), nil when no run / no `now`.

## b) vown.lua (small; without the new opts behaviour unchanged)
- `M.start`: `st.man = type(opts.maneuver) == "table" and opts.maneuver or nil`.
- Line: `st.line = (opts.line == "centre" or st.man) and "centre" or "full"`.
- After `if g0p and st.mode == "drive"`: if `opts.g0` positive number → `st.G0, st.mode = opts.g0, "drive"` (skip standstill sweep).
- `rebuildProfile`: `brakeF` local variable, `latF`, `accF` likewise. If `st.man`: `latF = accF = SP.const(MAN_FREE = 100)`, `brakeF = SP.const(g.stop)`; use them in `SP.profile`. Profile keeps only stops: `stopCap`, radar vMax, obstacle, path end.
- `driveStep`: `man = st.man and st.mode == "drive" and st.man or nil`.
  - Steering: after `steer = C.steer(...)`, before slide blend: if `num(man.steer)` → `steer = clamp(man.steer,-1,1)`, `kCmd = st.G0 * steer` (M1 only, open loop).
  - Speed: after `vPlan, aPlan = SP.at(...)` (and past-end line) call helper `manTarget(man, vPlan, aPlan, v)`:
    - `man.v`: `min(man.v, profile v)` with `aPlan = man.a` when the manoeuvre speed is lower, else profile plan.
    - `man.brake > 0`: pedals `{thr = 0, brk = man.brake}`.
    - `man.throttle`: pedals `{thr = man.throttle, brk = 0}` only while `v` < profile speed, else profile speed loop.
  - Pedals replace `C.longitudinal`; TCS, slide, `slipLimit`, `C.gate` still apply after.
  - `lrn.step`: `src = st.man and "profile" or "own"`. Store `st.betaR = betaR`.
- `lostControl`: with `st.man` only the beta limit (25°); heading/off-road skipped (vprofile checks area).
- `M.tick` park: with `st.man` skip `arrived`/`path_end` park, keep obstacle park.
- Gear gating unchanged: `lat = abs(kCmd)*v²/now.lat` divides by the learned limit.
- `M.maneuverState()` → `{mode, G0, K, kStep, locking, tcs = st.tcs.v < TCS_HOLD, recover = st.recover ~= nil, betaR, latErr = st.plan.lat_err, stop = st.lim.stop}`.

## c) new vehicle/extensions/fearless/vprofile.lua
Back-end delegating to `fearless_vown` + manoeuvre logic. Deps `fearless_vown`, `fearless_vlearn`.
Constants: `PATH_STEP` 2 m · `BACK` 10 m (path starts behind car) · `STRAIGHT_EXTRA` 100 m · `STOP_A` 2 m/s² (≤ stop) ·
`AREA_SLACK` 5 m · `STUCK_S` 30 s past `TIMEOUT_S` · `M1_K_S` 3 s.
- `check`: `opts.plan.kind` in m1, m2a, m2b, m3.
- `start`: start pose from `getPosition`/`getDirectionVector`; left = (−fy, fx). Path points:
  M1 straight, length = footprint extent + `STRAIGHT_EXTRA`; M2 straight length `plan.L` (profile end never binds before
  the brake point due to the 1.3 factor); M3 circle centre local (0, side·r), point (r·sin φ, side·(r − r·cos φ)), φ = s/r,
  many laps on one path, length ≈ `TIMEOUT_S·(v0 + RAMP·TIMEOUT_S/2) + 200` (25-segment projection hint keeps laps apart, r ≥ 20).
  z = car z, no `hw`. `vown.start(r, nodes, {path = {seq = 1, pts = pts}, maneuver = st.man, g0 = opts.g0, line = "centre",
  evasion = false, obstacles = opts.obstacles, cap = opts.cap, countersteer = opts.countersteer}, c)`.
- `proof`, `beginStop`, `reload` → vown's. `stopped` → `vown.stopped`; unfinished manoeuvre is void.
- `tick`: 1) `vown.tick` first (learn sign matches sample). 2) vown action before done → `MAN.abort`, pass action through.
  3) stopping or `mode ~= "drive"` → return. 4) on drive: M1 sets `plan.g0` = vown standstill G0; `MAN.start(plan)`,
  `fp = MAN.footprint(plan)`. 5) each frame (skip `simDt` ≤ 0) sample: `t`; `u` forward from vown kinematics; `ax, ay,
  lossSign, surf, share` from `vlearn.now`; `steer, throttle, brake` electrics; `beta = betaR`, `latErr`, `mu` = raw
  `getStaticFrictionCoef`; `shifting` from `vgear.shifting`/`isShifting`; `abs` = `absActive` or `locking`; `tcsActive`;
  `recoverActive`. 6) aborts: `r.profileFrozen` → "damage" + `stop`; area: nearest footprint sample (start local frame)
  farther than `halfWidth + AREA_SLACK` (last sample: `max(that, fp.margin)`) → "area" + `stop`; `t > TIMEOUT_S + STUCK_S`
  → "stuck" + `stop`. 7) `MAN.step` → copy target into `st.man`: stop phase `v` falls by `STOP_A` from speed at stop start,
  `a = -STOP_A`; pedals as given; else `v`, `a = M3_RAMP` during ramp; `steer` only M1. 8) `tg.done` → finish, return
  `"park", "profiled"`: `MAN.result` → `MAN.observations` → `GRIP.apply(r.profile, o, {frozen = false})`, `c.send("learn",
  r.id, change)` per change; M1 `PR.steerRecordG0(profile, plan.g0)` only if `res.steer.g0Ok` else `steer_check` log;
  M1 K → `steerRecordK(surf, K, M1_K_S)`; M3 vown K → `steerRecordK(surf, K, seconds with kStep in manoeuvre)`;
  `maneuver` log message (kind, why, gate, n observations, steer, brakeA).
- `M.plan()`: vown's plan + manoeuvre kind and phase. `FAIL_REASON` = vown's.

## d) vdrive.lua
`BACKENDS.profile = "fearless_vprofile"` + `M.dependencies`; `start`: driver "profile" when `opts.driver == "profile"`;
`endForeign`: profile like own; `profileStart`: no `stats.runs + 1` for profile but keep `profileStarted`;
`profileTick`: no km for profile; header comment.

## e) tests/lua/test_vprofile.lua (register in run_tests.lua)
Setup from `test_grip_drive.lua` (`newGame`, `cmd`, `lit`). `fearless_vdrive.start("r1", {}, {driver = "profile",
plan = <lit plan>, profile = PR.literal(fresh)})`, heartbeat every frame, end on `parked`/`stopped`.
Priors: g0 0.21, kappaMax 0.24, aAccel 4, aBrake 0.8·0.95·mu·scale·g, carLen 4.6, carWidth 1.8, mu = raw coefficient.
Fake car: true grip `FC.MATERIALS` μ (asphalt 1.0, gravel 0.55); `frictionCoefScale` scales only the reported coefficient;
true G0 ≈ 0.593/2.8 = 0.212; surfaces via `surfaceAt`.
- DoD1: M3 r = 40, asphalt + gravel × scale 0.8/1.0/1.2: a_pre/g within ±5 % of μ, est·mu_raw·g ≈ 0.97·a_pre in lat bin.
- DoD2: patch `game.venv.package.loaded["fearless/control"].steer` to clamp ±0.15 → `why == "line"`, no `limit`, events `floor`.
- DoD3: M1 → `res.steer.g0Ok`, recorded `profile.steer.g0` within ±10 % of 0.212 (raw ratio ≈ 0.90 incl. understeer).
- DoD4: `car = {gearbox = FC.MANUAL6}`: no `shift` message in the last ~2 s before the M3 event.
- DoD5: M2a (L = 150), M2b (with M2a `brakeA`): travel + carLen/2 ≤ L − 10, |lateral| < 5 m.
- DoD6: DoD1 (scale 1.0) and DoD5 at frameDt 1/24 and 1/68.
- Also: profile run leaves `stats.runs` and km unchanged; profile message before `parked`.

Senior decisions: `AREA_SLACK` 5 m accepted. `vgear` launch learning during profile runs is accepted (real driving data).
M3 start gear by expected top speed (§3.8) and `profile.profiled` → 9.4.
