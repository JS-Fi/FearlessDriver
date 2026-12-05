-- Tests for the profiling manoeuvres, pure (fearless/maneuver;
-- docs/v0.3.7-profiling-plan.md 3.2-3.5, 5 and 10; task 9.1b).
local T = require("testlib")
local E = require("env")

local env = E.newEnv()
local M = env.require("fearless/maneuver")
local L = env.require("fearless/learn")

local abs, sqrt, pi = math.abs, math.sqrt, math.pi
local DT = 1 / 60

local P = {g0 = 0.06, kappaMax = 0.18, aAccel = 4, aBrake = 8, carLen = 4.5, carWidth = 1.9, mu = 1}

local function copy(t, over)
  local o = {}
  for k, v in pairs(t) do o[k] = v end
  for k, v in pairs(over or {}) do o[k] = v end
  return o
end

-- A car for the programs: first-order curvature lag tau, understeer K,
-- acceleration limits, optional lateral grip aMax (over it the yaw rate
-- saturates and learn's "yaw" sign shows). extra(sample, target, run, t)
-- edits each sample.
local function drive(plan, car)
  car = car or {}
  local g0, kmax = car.g0 or plan.g0 or P.g0, car.kappaMax or plan.kappaMax or P.kappaMax
  local aAcc, aBrk, K, tau = car.aAccel or plan.aAccel, car.aBrake or plan.aBrake, car.K or 0, car.tau or 0
  local run = M.start(plan)
  local u, kap, t, x = 0, 0, 0, 0
  local tg = M.step(run, {t = 0, u = 0, ax = 0, ay = 0, steer = 0, surf = "ASPHALT", share = 1, mu = 1})
  local log = {}
  while not tg.done and t < 200 do
    local a
    if (tg.throttle or 0) > 0 then a = aAcc
    elseif (tg.brake or 0) > 0 then a = -aBrk
    else a = math.max(-aBrk, math.min(aAcc, ((tg.v or 0) - u) / DT)) end
    local uNew = math.max(0, u + a * DT)
    a = (uNew - u) / DT
    u = uNew
    local steer, kCmd
    if tg.radius then
      kCmd = 1 / tg.radius
      steer = math.max(-1, math.min(1, kCmd * (1 + K * u * u) / g0))
    else
      steer = tg.steer or 0
      kCmd = (steer < 0 and -1 or 1) * math.min(g0 * abs(steer) / (1 + K * u * u), kmax)
    end
    kap = tau > 0 and kap + (kCmd - kap) * math.min(1, DT / tau) or kCmd
    local ay = u * u * kap
    local sample = {t = t + DT, u = u, ax = a, ay = ay, steer = steer, throttle = tg.throttle or (a > 0.1 and 0.5 or 0),
      brake = tg.brake or (a < -0.1 and 0.5 or 0), surf = "ASPHALT", share = 1, mu = 1}
    -- over the grip a_y saturates; learn's understeer sign shows after its
    -- 0.3 s window (L.STEADY_WINDOW_S)
    if car.aMax and abs(ay) > car.aMax then
      sample.ay = (ay < 0 and -1 or 1) * car.aMax
      run.satT = run.satT or t
      sample.steer = steer + 0.2 * (t - run.satT) -- the controller steers more, the car does not follow
      if t - run.satT >= L.STEADY_WINDOW_S then sample.lossSign = "yaw" end
    end
    t = t + DT
    x = x + u * DT
    if car.extra then car.extra(sample, tg, run, t) end
    log[#log + 1] = {t = t, x = x, u = u, phase = tg.phase, tg = tg}
    tg = M.step(run, sample)
  end
  return M.result(run), run, log
end

-- An M3-like buffer: n samples at DT, f(i, t) -> sample overrides; default a
-- lateral ramp ay = 4 + 2 t (m/s^2) at u = 12 with the steering growing.
local function ramp(n, f)
  local buf = M.newBuffer(M.BUFFER_S)
  for i = 1, n do
    local t = i * DT
    local s = {t = t, u = 12, ax = 0.1, ay = 4 + 2 * t, steer = 0.3 + 0.05 * t, throttle = 0.6, beta = 0.01,
      latErr = 0.2, surf = "ASPHALT", share = 1, mu = 1}
    if f then s = copy(s, f(i, t, s)) end
    M.push(buf, s)
  end
  return buf
end

-- A loss from tOn: a_y saturates PLATEAU_S before it (the ramp's value then,
-- PLATEAU), the beta sign from tOn and a_y falling while it slides.
local PLATEAU_S = 0.3
local function plateau(tOn) return 4 + 2 * (tOn - PLATEAU_S) end
local function lossAt(tOn, over)
  return function(_, t, s)
    local o = {}
    if t >= tOn - PLATEAU_S then o.ay = plateau(tOn) end
    if t >= tOn then
      o.beta = math.rad(8)
      o.ay = plateau(tOn) - 2 * (t - tOn)
    end
    for k, v in pairs(over and over(t, s) or {}) do o[k] = v end
    return o
  end
end

-- Plans --------------------------------------------------------------------------------------

T.test("maneuver: M1 steps alternate 1 s each, then the slow lock lap and the stop", function()
  local _, run, log = drive(M.m1(P))
  local seq, last = {}, nil
  for _, e in ipairs(log) do
    local key = e.tg.phase .. (e.tg.phase == "step" and (":" .. e.tg.steer) or "")
    if key ~= last then seq[#seq + 1], last = {key = key, t = e.t}, key end
  end
  local want = {"accel", "step:0.1", "step:-0.1", "step:0.2", "step:-0.2", "step:0.3", "step:-0.3", "slow", "lock", "stop"}
  T.eq(#seq, #want, "phase count")
  for i, k in ipairs(want) do T.eq(seq[i].key, k, "phase " .. i) end
  for i = 2, 7 do T.near(seq[i + 1].t - seq[i].t, M.M1_STEP_S, 2 * DT, "step " .. i .. " lasts 1 s") end
  T.ok(abs(run.yaw - run.yaw0) >= 2 * pi, "one full revolution in the lock")
  T.ok(M.result(run).why == "done", "done")
end)

T.test("maneuver: M2 test speed follows 3.2 with the 10.2 margins; L < 100 m or no priors -> nil", function()
  local a, b = M.m2a(200, P), M.m2b(200, P)
  T.eq(a.v, M.M2A_V, "M2a at 15 m/s")
  local D = 200 - M.M2_MARGIN - P.carLen
  local v = b.v
  T.near(v * v * (1 / (2 * P.aAccel) + M.M2_BRAKE_FACTOR / (2 * P.aBrake)) + M.M2_REACT_S * v, D, 1e-6, "v solves")
  T.eq(M.m2b(5000, P).v, M.M2_V_MAX, "at most 50 m/s")
  T.eq(M.m2a(99, P), nil, "L < 100")
  T.eq(M.m2b(200, copy(P, {aBrake = 0})), nil, "no braking prior")
  T.ok(M.m2b(200, P, 4).v < b.v, "a measured deceleration under stopCap lowers v")
  T.near(M.m2b(200, P, 20).v, b.v, 1e-9, "one over stopCap does not raise it")
  T.eq(M.m2b(200, P, 4).aBrake, 4, "a_brake = min(stopCap, measured)")
end)

T.test("maneuver: M2b brakes from the distance left and stops before L - margins with the priors", function()
  local plan = M.m2b(200, P)
  local res, _, log = drive(plan)
  local brakeX, xEnd
  for _, e in ipairs(log) do
    if e.tg.phase == "brake" and not brakeX then brakeX = e.x end
    xEnd = e.x
  end
  T.ok(brakeX, "braked")
  T.ok(xEnd <= 200 - M.M2_MARGIN - P.carLen + 1e-6, "stopped before L - 10 m - car length: " .. xEnd)
  T.eq(res.why, "done", "done")
  T.near(res.brakeA, P.aBrake, 0.05, "M2's deceleration for M2b")
end)

T.test("maneuver: M2b starts braking from the distance even when the test speed is not reached", function()
  local plan = M.m2b(200, P)
  local _, _, log = drive(plan, {aAccel = P.aAccel / 2})
  local first, vMax, xEnd
  for _, e in ipairs(log) do
    vMax = math.max(vMax or 0, e.u)
    if e.tg.phase == "brake" and not first then first = e end
    xEnd = e.x
  end
  T.ok(vMax < M.V_REACH * plan.v, "the target speed was not reached")
  T.ok(first, "braking began anyway")
  local u = first.u
  T.ok(first.x + M.M2_REACT_S * u + M.M2_BRAKE_FACTOR * u * u / (2 * P.aBrake) >= plan.stopAt - 0.5, "at the brake point")
  T.ok(xEnd <= plan.stopAt + 1e-6, "stopped in the room")
end)

T.test("maneuver: M3 starts at sqrt(0.3 mu g r) and ramps 0.5 m/s per s", function()
  local plan = M.m3(40, 1, P)
  T.near(plan.v0, sqrt(0.3 * P.mu * L.GRAVITY * 40), 1e-9, "v0")
  local run = M.start(plan)
  local tg = M.step(run, {t = 0, u = 0})
  T.eq(tg.phase, "accel", "accelerating")
  T.eq(tg.radius, 40, "left circle")
  tg = M.step(run, {t = 1, u = plan.v0, ax = 0, ay = plan.v0 ^ 2 / 40, steer = 0.2, surf = "ASPHALT", mu = 1})
  T.eq(tg.phase, "ramp", "ramping")
  tg = M.step(run, {t = 3, u = plan.v0 + 1, ax = 0, ay = (plan.v0 + 1) ^ 2 / 40, steer = 0.2, surf = "ASPHALT", mu = 1})
  T.near(tg.v, plan.v0 + 2 * M.M3_RAMP, 1e-9, "target after 2 s of ramp")
  T.eq(M.m3(40, -1, P).side, -1, "right")
end)

T.test("maneuver: M3 radii fit the room and are >= 1.5 / kappaMax", function()
  local function upTo(rMax) return function(r) return r <= rMax end end
  T.deepEq(M.m3Radii(upTo(80), 0.05), {40, 80}, "1.5 / 0.05 = 30 m")
  T.deepEq(M.m3Radii(upTo(1000), 0.2), {20, 40, 80, 150}, "all")
  T.deepEq(M.m3Radii(upTo(10), 0.2), {}, "no room")
end)

T.test("maneuver: plans in order M1, M2a, M2b, M3; the side that fits; no room -> {}", function()
  local all = M.plans({L = 300, fits = function(plan) return plan.kind ~= "m3" or plan.side == -1 end}, P)
  local kinds = {}
  for i, p in ipairs(all) do kinds[i] = p.kind .. (p.r and p.r or "") end
  T.deepEq(kinds, {"m1", "m2a", "m2b", "m320", "m340", "m380", "m3150"}, "order")
  T.eq(all[4].side, -1, "the right side fits")
  T.deepEq(M.plans({L = 80, fits = function() return false end}, P), {}, "not enough room")
  local onlyCircle = M.plans({L = 50, fits = function(plan) return plan.kind == "m3" and plan.r <= 20 end}, P)
  T.eq(#onlyCircle, 1, "one circle")
end)

-- Footprint ---------------------------------------------------------------------------------

local function spacingOk(f)
  for i = 2, #f.samples do
    local a, b = f.samples[i - 1], f.samples[i]
    if (a.x - b.x) ^ 2 + (a.y - b.y) ^ 2 > M.SAMPLE_M ^ 2 + 1e-6 then return false, i end
  end
  return true
end

T.test("maneuver: footprint of M2 stays on the straight within L with the stopping margin", function()
  local plan = M.m2b(250, P)
  local f = M.footprint(plan)
  T.ok(spacingOk(f), "samples <= 2 m apart")
  for _, s in ipairs(f.samples) do T.near(s.y, 0, 1e-9, "on the line") end
  local last = f.samples[#f.samples]
  T.ok(last.x + f.margin <= 250 + 1e-6, "end + margin within L")
  T.ok(last.x > 150, "used the straight")
  T.eq(f.margin, M.M2_MARGIN + P.carLen, "margin")
  T.near(f.halfWidth, P.carWidth / 2 + M.CORRIDOR, 1e-9, "corridor")
end)

T.test("maneuver: footprint of M3 is the circle once, with the slide reserve", function()
  for _, side in ipairs({1, -1}) do
    local f = M.footprint(M.m3(20, side, P))
    T.ok(spacingOk(f), "samples <= 2 m apart")
    local seen = {}
    for _, s in ipairs(f.samples) do
      T.near(sqrt(s.x ^ 2 + (s.y - side * 20) ^ 2), 20, 0.05, "on the circle")
      seen[math.floor((math.atan2(s.y - side * 20, s.x) + pi) / (2 * pi) * 12) % 12] = true
    end
    for k = 0, 11 do T.ok(seen[k], "covers sector " .. k) end
    T.ok(#f.samples <= 2 * pi * 20 / (0.75 * M.SAMPLE_M) + 3, "laps once: " .. #f.samples)
    T.near(f.halfWidth, P.carWidth / 2 + M.CORRIDOR + M.M3_SLIDE, 1e-9, "slide reserve")
  end
end)

T.test("maneuver: footprint of M1 stays near the start and covers the lock lap", function()
  local f = M.footprint(M.m1(P))
  T.ok(spacingOk(f), "samples <= 2 m apart")
  local far = 0
  for _, s in ipairs(f.samples) do far = math.max(far, sqrt(s.x ^ 2 + s.y ^ 2)) end
  T.ok(far < 100, "within 100 m: " .. far)
  T.ok(#f.samples > 20, "a path")
end)

-- Buffer --------------------------------------------------------------------------------------

T.test("maneuver: the buffer keeps 2 s and drops shifting samples and SHIFT_HOLD_S after", function()
  local buf = M.newBuffer(M.BUFFER_S)
  for i = 1, 300 do M.push(buf, {t = i * DT, u = 10}) end
  T.ok(buf.s[#buf.s].t - buf.s[1].t >= M.BUFFER_S - 1e-9, "at least 2 s")
  T.ok(buf.s[2].t > buf.s[#buf.s].t - M.BUFFER_S, "no more")
  T.eq(M.push(buf, {t = 5.01, u = 10, shifting = true}), false, "shifting dropped")
  T.eq(M.push(buf, {t = 5.2, u = 10}), false, "within the hold")
  T.eq(M.push(buf, {t = 5.32, u = 10}), true, "after it")
end)

-- Classification (3.4) ------------------------------------------------------------------------

T.test("maneuver: grip lost with a_y saturated -> limit, a_pre and a_ok from before the onset only", function()
  local tOn = 1.75
  local buf = ramp(120, lossAt(tOn))
  local c = M.classify(buf, 10)
  T.eq(c.why, "loss", "loss")
  T.eq(c.gate, nil, "valid")
  local ev = c.events[1]
  T.eq(ev.kind, "limit", "limit")
  T.eq(ev.dir, "lat", "lateral")
  -- a_pre: the largest 0.5 s median before the onset (the plateau), a_ok
  -- the largest 1 s lower quartile (the ramp 0.75 s before the onset)
  T.near(ev.a_pre, plateau(tOn), 1e-9, "a_pre")
  T.near(ev.a_ok, 4 + 2 * (tOn - DT - 0.75), 0.04, "a_ok")
  T.ok(ev.a_ok < ev.a_pre, "a_ok < a_pre")
  -- a post-onset a_y over the plateau changes neither (only pre-onset samples)
  local spike = M.classify(ramp(120, lossAt(tOn, function(t) return t >= tOn + 0.1 and {ay = 12} or nil end)), 10)
  T.eq(spike.gate, "not_saturated", "a_y grew after the onset")
  local post = M.classify(ramp(120, lossAt(tOn, function(t)
    return t >= tOn and t < tOn + 0.05 and {ay = 12} or nil end)), 10)
  T.near(post.events[1].a_pre, plateau(tOn), 1e-9, "a_pre ignores a post-onset spike")
  T.near(ev.v, 12, 1e-9, "onset speed")
end)

T.test("maneuver: grip lost while a_y still grows -> floor (M3 not saturated)", function()
  local buf = ramp(120, function(_, t) return t >= 1.75 and {lossSign = "yaw"} or {} end)
  local c = M.classify(buf, 10)
  T.eq(c.why, "loss", "loss")
  T.eq(c.gate, "not_saturated", "a_y grows")
  T.eq(c.events[1].kind, "floor", "floor")
  T.eq(c.events[1].a_pre, nil, "no a_pre")
end)

T.test("maneuver: understeer with a_y flat and the steering growing -> limit", function()
  local function flatFrom(steer)
    return function(_, t)
      if t < 1.45 then return {} end
      return {lossSign = t >= 1.75 and "yaw" or nil, ay = 4 + 2 * 1.45, steer = steer(t)}
    end
  end
  local c = M.classify(ramp(120, flatFrom(function(t) return 0.3 + 0.2 * t end)), 10)
  T.eq(c.events[1].kind, "limit", "limit")
  local flat = ramp(120, flatFrom(function() return 0.4 end))
  T.eq(M.classify(flat, 10).gate, "not_saturated", "steering did not grow")
end)

T.test("maneuver: tracking fails (line > 2 m, no slide) -> floor; learn's line sign is no slide", function()
  local buf = ramp(120, function(_, t) return t >= 1.7 and {latErr = 2.5, lossSign = "line"} or {} end)
  local c = M.classify(buf, 10)
  T.eq(c.why, "line", "line")
  T.eq(c.events[1].kind, "floor", "floor")
  T.ok(c.events[1].a_ok > 0, "a_ok")
  local short = ramp(120, function(_, t) return t >= 1.9 and {latErr = 2.5} or {} end)
  T.eq(M.classify(short, 10), nil, "under LOSS_S: goes on")
end)

T.test("maneuver: steering at the lock 0.3 s -> floor", function()
  local c = M.classify(ramp(120, function(_, t) return t >= 1.62 and {steer = 0.97} or {} end), 10)
  T.eq(c.why, "lock", "lock")
  T.eq(c.events[1].kind, "floor", "floor")
  T.eq(M.classify(ramp(120, function(_, t) return t >= 1.8 and {steer = 0.97} or {} end), 10), nil, "0.2 s")
end)

T.test("maneuver: out of power 2 s -> floor", function()
  local buf = ramp(130, function() return {throttle = 1, ax = 0.05, ay = 6} end)
  local c = M.classify(buf, 10)
  T.eq(c.why, "power", "power")
  T.eq(c.events[1].kind, "floor", "floor")
  T.near(c.events[1].a_ok, 6, 1e-9, "a_ok")
  T.eq(M.classify(ramp(100, function() return {throttle = 1, ax = 0.05} end), 10), nil, "under 2 s")
end)

T.test("maneuver: the 60 s time limit -> floor", function()
  T.eq(M.classify(ramp(120), 59), nil, "goes on")
  local c = M.classify(ramp(120), 60)
  T.eq(c.why, "timeout", "timeout")
  T.eq(c.events[1].kind, "floor", "floor")
  T.near(c.events[1].a_ok, 4 + 2 * (2 - 0.75), 0.04, "the last 1 s's lower quartile")
end)

T.test("maneuver: damage, area, stuck or player -> no result", function()
  local run = M.start(M.m3(20, 1, P))
  M.step(run, {t = 0, u = 0})
  T.eq(M.result(run), nil, "not done yet")
  M.abort(run, "damage")
  local res = M.result(run)
  T.ok(res.void, "void")
  T.eq(res.why, "damage", "why")
  T.deepEq(M.observations(res), {}, "no observations")
  T.ok(M.step(run, {t = 1, u = 5}).done, "done")
end)

-- Validity gates (10.4) -------------------------------------------------------------------------

T.test("maneuver: a limit with a transient, a mixed direction or surface, an assist or a shift -> floor", function()
  local tOn = 1.75
  local cases = {
    transient = function(t) return t > tOn - 0.6 and t < tOn - 0.4 and {ay = 4 + 2 * t + 2} or nil end,
    direction = function(t) return t > tOn - 0.3 and t < tOn and {ax = 4} or nil end,
    surface = function(t) return t > tOn - 0.3 and t < tOn and {share = 0.7} or nil end,
    assist = function(t) return t > tOn - 0.3 and t < tOn and {tcsActive = true} or nil end,
  }
  for gate, over in pairs(cases) do
    local c = M.classify(ramp(120, lossAt(tOn, over)), 10)
    T.eq(c.why, "loss", gate .. ": loss")
    T.eq(c.gate, gate, gate)
    T.eq(c.events[1].kind, "floor", gate .. ": floor")
  end
  local other = M.classify(ramp(120, lossAt(tOn, function(t) return t > tOn - 0.3 and {surf = "COBBLESTONE"} or nil end)), 10)
  T.eq(other.events[1], nil, "the onset's surface had no steady second: no event")
end)

T.test("maneuver: a shift near the onset -> floor; its samples are dropped", function()
  local tOn = 1.75
  local buf = ramp(120, lossAt(tOn, function(t)
    return abs(t - (tOn - 0.5)) < DT / 2 and {shifting = true} or nil
  end))
  for _, e in ipairs(buf.s) do T.ok(not e.shifting, "no shifting sample") end
  local c = M.classify(buf, 10)
  T.eq(c.gate, "shift", "shift")
  T.eq(c.events[1].kind, "floor", "floor")
end)

T.test("maneuver: the recovery on before the onset -> floor from the samples before it", function()
  local tOn = 1.75
  local c = M.classify(ramp(120, lossAt(tOn, function(t) return t >= tOn - 0.2 and {recoverActive = true} or nil end)), 10)
  T.eq(c.gate, "recover", "recover")
  T.eq(c.events[1].kind, "floor", "floor")
  T.near(c.events[1].a_ok, 4 + 2 * (tOn - 0.2 - DT - 0.75), 0.03, "a_ok before the recovery")
end)

-- M3 end to end ----------------------------------------------------------------------------------

T.test("maneuver: M3 on a car with 7 m/s^2 of grip finds the limit", function()
  local res = drive(M.m3(40, 1, P), {aMax = 7})
  T.eq(res.why, "loss", "loss")
  T.eq(res.gate, nil, "valid")
  local obs = M.observations(res)
  T.eq(#obs, 1, "one observation")
  local o = obs[1]
  T.eq(o.kind, "limit", "limit")
  T.ok(abs(o.a_pre - 7) <= 0.35, "a_pre within 5 %: " .. o.a_pre)
  T.ok(o.a_ok <= o.a_pre, "a_ok <= a_pre")
  T.eq(o.bin, L.bin(o.v), "bin")
end)

T.test("maneuver: M3 without a limit times out at 60 s -> floor", function()
  local res = drive(M.m3(20, -1, P), {})
  T.eq(res.why, "timeout", "timeout")
  T.eq(res.events[1].kind, "floor", "floor")
end)

-- M2 results (10.6) -------------------------------------------------------------------------------

local function brakeEvents(res)
  local out = {}
  for _, ev in ipairs(res.events) do
    if ev.dir == "brake" then out[#out + 1] = ev end
  end
  return out
end

T.test("maneuver: M2 braking with ABS -> limit per bin, without -> floor; accelerating always floor", function()
  local plan = M.m2b(300, P)
  local withAbs = drive(plan, {extra = function(s, tg) if tg.phase == "brake" then s.abs = true end end})
  local b = brakeEvents(withAbs)
  T.ok(#b >= 2, "bins 0-15 and 15-30")
  for _, ev in ipairs(b) do
    T.eq(ev.kind, "limit", "ABS: limit")
    T.near(ev.a_pre, P.aBrake, 0.05, "its deceleration")
  end
  local obs = M.observations(withAbs)
  T.eq(#obs, #withAbs.events, "every event observed")
  for _, o in ipairs(obs) do
    T.eq(o.bin, L.bin(o.v), "bin = learn.bin(v)")
    T.eq(o.src, "profile", "src")
  end
  local plain = drive(plan)
  for _, ev in ipairs(brakeEvents(plain)) do T.eq(ev.kind, "floor", "no ABS: floor") end
  local accel = 0
  for _, ev in ipairs(plain.events) do
    if ev.dir == "accel" then
      accel = accel + 1
      T.eq(ev.kind, "floor", "accel floor")
      T.near(ev.a_ok, P.aAccel, 0.05, "accel a_ok")
    end
  end
  T.ok(accel >= 2, "accel bins")
end)

T.test("maneuver: M2 braking interval under 0.5 s or split by a shift -> no braking result", function()
  local plan = M.m2a(150, P)
  local res = drive(plan, {extra = function(s, tg, run)
    if tg.phase == "brake" then
      run.b0 = run.b0 or s.t
      if s.t - run.b0 > 0.4 then s.brake = 0.5 end
    end
  end})
  T.deepEq(brakeEvents(res), {}, "short interval")
  T.eq(res.brakeA, nil, "no M2a deceleration")
  local split = drive(plan, {extra = function(s, tg, run)
    if tg.phase == "brake" then
      run.b0 = run.b0 or s.t
      local d = s.t - run.b0
      if abs(d - 0.4) < DT / 2 or abs(d - 0.9) < DT / 2 or abs(d - 1.4) < DT / 2 then s.shifting = true end
    end
  end})
  T.deepEq(brakeEvents(split), {}, "no 0.5 s without a shift")
end)

-- M1 results (3.5) ----------------------------------------------------------------------------------

T.test("maneuver: M1 checks G0 and returns K, the delay and kappaMax", function()
  local plan = M.m1(P)
  local res = drive(plan, {tau = 0.1, K = 0.002})
  local st = res.steer
  T.ok(st.g0Ok, "G0 accepted: " .. tostring(st.g0Ratio))
  T.near(st.K, 0.002, 0.0003, "K")
  T.ok(st.delay > 0.05 and st.delay < 0.15, "delay ~ tau: " .. tostring(st.delay))
  T.near(st.kappaMax, math.min(P.g0 / (1 + 0.002 * 16), P.kappaMax), 0.003, "kappaMax")
  T.deepEq(M.observations(res), {}, "no grip observations")
  local off = drive(plan, {g0 = P.g0 * 1.5})
  T.ok(not off.steer.g0Ok, "a 1.5x G0 is rejected: " .. tostring(off.steer.g0Ratio))
end)

-- Observations (3.5) -----------------------------------------------------------------------------------

T.test("maneuver: observations carry the contract's fields, learn.bin(v) and src profile", function()
  local res = {kind = "m3", why = "loss", events = {
    {kind = "limit", dir = "lat", surf = "ASPHALT", v = 16.04, mu = 0.98765, a_ok = 6.123, a_pre = 7.456},
    {kind = "floor", dir = "brake", surf = "GRAVEL", v = 12, mu = 0.7, a_ok = 5, a_pre = 6},
    {kind = "floor", dir = "lat", surf = "RUBBER", v = 12, mu = 1, a_ok = 5},
    {kind = "limit", dir = "lat", surf = "ASPHALT", v = 12, mu = 1, a_ok = 5},
    {kind = "floor", dir = "lat", surf = "ASPHALT", v = 12, a_ok = 5},
  }}
  local obs = M.observations(res)
  T.eq(#obs, 2, "unknown surface, a limit without a_pre and no mu dropped")
  T.deepEq(obs[1], {kind = "limit", src = "profile", surf = "ASPHALT", dir = "lat", bin = L.bin(16.04), v = 16,
    mu = 0.988, a_ok = 6.12, a_pre = 7.46}, "limit")
  T.eq(obs[2].a_pre, nil, "a floor has no a_pre")
  T.eq(obs[2].bin, 1, "bin 0-15")
  T.eq(obs[2].src, "profile", "src")
end)

T.test("maneuver tracking: same-pose aim jump projects onto the lateral axis", function()
  T.near(M.aimJump(12, 4, 17, 7, 1, 0), 3, 1e-9)
  T.near(M.aimJump(12, 4, 17, 7, 0, 1), 5, 1e-9)
  T.near(M.aimJump(12, 4, 17, 7, 5 / math.sqrt(34), 3 / math.sqrt(34)), 0, 1e-9)
end)

T.test("maneuver tracking: peaks include the switch request and quiet time must be continuous", function()
  local track, row = {}, {t0 = 1, kind = "lane_entry", aim_jump = 0.8}
  T.eq(M.trackOpen(track, row, 20, 0, 0, 0.875), nil)
  T.eq(M.trackStep(track, 1, 20, 0, 1, 0, -0.5), nil)
  T.eq(M.trackStep(track, 1.125, 22, 1, 1, 0, -0.25), nil)
  T.eq(M.trackStep(track, 1.5, 23, 1, 1, 0, -0.25), nil)
  T.eq(M.trackStep(track, 1.625, 23, 0.875, 1, 0, -0.25), nil)
  T.eq(M.trackStep(track, 2, 24, 0.875, 1, 0, -0.25), nil)
  T.eq(M.trackStep(track, 2.125, 24, 0.875, 1, 0, -0.25), row)
  T.near(row.dur, 1.125, 1e-9)
  T.near(row.lat_peak, 8, 1e-9)
  T.near(row.steer_rate_peak, 4, 1e-9)
  T.eq(M.trackClose(track, 3), nil, "already emitted")
end)

T.test("maneuver tracking: a new switch closes the previous row and clears its peaks", function()
  local track, old, new = {}, {t0 = 0, kind = "pass_out"}, {t0 = 0.25, kind = "pass_back"}
  M.trackOpen(track, old, 0, 0, nil, nil)
  M.trackStep(track, 0.125, 2, 0, 0, 1, 0.5)
  T.eq(M.trackOpen(track, new, 2, 0, 0.5, 0.125), old)
  T.near(old.dur, 0.25, 1e-9)
  T.near(old.lat_peak, 16, 1e-9)
  T.eq(M.trackClose(track, 0.375), new)
  T.eq(new.lat_peak, 0)
  T.eq(new.steer_rate_peak, 0)
end)

T.test("maneuver tracking: continuous lateral acceleration reaches the six-second cap", function()
  local track, row = {}, {t0 = 10, kind = "evade"}
  M.trackOpen(track, row, 20, 0, 0, 9.875)
  for i = 1, 47 do
    T.eq(M.trackStep(track, 10 + i / 8, 20, -i / 4, 1, 0, 0), nil)
  end
  T.eq(M.trackStep(track, 16.03, 20, -12.06, 1, 0, 0), row)
  T.eq(row.dur, 6)
  T.near(row.lat_peak, 2, 1e-9)
end)

T.test("maneuver: no globals leak", function()
  T.deepEq(E.leaks and E.leaks(env) or {}, {}, "leaks")
end)
