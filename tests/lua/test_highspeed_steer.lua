-- Steering at high speed (docs/v0.3.4-topspeed-plan.md 3.7, 5, 8.4): the
-- 90 m look-ahead cap, evasion's 40 m one, K learning from small inputs at
-- speed, and the fast fake car held on straights and R 1-3 km curves at
-- 60-111 m/s through the full GE -> vehicle window chain (windows every
-- 0.5 s, also late ones), with the default and a slower steering actuator.
local T = require("testlib")
local CL = require("chain_lib") -- first: it sets the mod's package.path
local S = require("sim")
local FC = require("fake_car")
local P = require("fearless/path")
local C = require("fearless/control")
local PR = require("fearless/profile")

local abs, max, min, huge = math.abs, math.max, math.min, math.huge

local HW = CL.HW

-- Unit: look-ahead caps -----------------------------------------------------------------

T.test("highspeed steer: lookahead clamps to [6, 90] m, evasion's to [6, 40] m", function()
  T.eq(C.lookahead(0), 6, "standstill")
  T.near(C.lookahead(60), 40, 1e-12, "60 m/s: unchanged")
  T.near(C.lookahead(111), 70.6, 1e-9, "111 m/s")
  T.eq(C.lookahead(200), 90, "upper clamp")
  T.eq(C.evadeLookahead(0), 6, "evasion: standstill")
  T.near(C.evadeLookahead(30), 22, 1e-12, "evasion: 0.6 v + 4")
  T.eq(C.evadeLookahead(111), 40, "evasion: the old 40 m cap")
  T.near(C.pursuitPoint(P.build({{x = 0, y = 0}, {x = 0, y = 500}}, {smoothIter = 0}), 0, 111,
    C.EVADE_LOOKAHEAD_MAX).s, 40, 1e-9, "pursuitPoint takes the cap")
end)

-- Unit: K learning at top speed ---------------------------------------------------------

-- The fake car's steady state (fake_car: front angle = 34 deg * s, yaw rate
-- u tan(angle) / (L (1 + K u^2))), fed to understeerK with the exact G0 of
-- that input; 100 Hz for 6 s from the vehicle's weak K = 0 prior.
local LOCK, L, K_TRUE, U = math.rad(34), 2.7, 0.0015, 111

local function learnSteady(radius)
  local acc = C.newUndersteer(0, 3)
  local s = math.atan(L * (1 + K_TRUE * U * U) / radius) / LOCK
  local G0, r, k = math.tan(LOCK * s) / (s * L), U / radius, nil
  for _ = 1, 600 do k = C.understeerK(acc, G0, s, U, r, 0.01 / 3, 0.3, 12, 0.01) end
  return k, s
end

T.test("highspeed steer: K converges at 111 m/s on R 3 km and R 5 km", function()
  for _, radius in ipairs({3000, 5000}) do
    local k, s = learnSteady(radius)
    T.near(k, K_TRUE, 0.05 * K_TRUE, string.format("R %d m (s %.4f): K %.6f", radius, s, k))
  end
end)

-- A weave: the yaw lags the input by 60 degrees (a 2 s swing, ~0.33 s late)
-- around R 3 km. Only the in-phase part of the yaw counts, so K comes out
-- lower than the car's (calmer steering), never higher.
T.test("highspeed steer: a lagged weave does not push K high", function()
  local acc = C.newUndersteer(0, 3)
  local G0, w, phase = 0.2, 2 * math.pi / 2, math.rad(60)
  local g = G0 * U / (1 + K_TRUE * U * U) -- yaw rate per unit input, steady state
  local s0 = (U / 3000) / g
  local k
  for i = 1, 1200 do
    local t = i * 0.01
    local s, r = s0 * (1 + math.sin(w * t)), g * s0 * (1 + math.sin(w * t - phase))
    k = C.understeerK(acc, G0, s, U, r, 0.01 / 3, 0.3, 12, 0.01) or k
  end
  T.ok(k and k <= K_TRUE * 1.02 and k > 0.5 * K_TRUE, "K " .. tostring(k))
end)

-- Closed loop through the window chain ----------------------------------------------------

-- powerAccel for a car whose full-throttle top speed on the flat is `top`
-- (FC.FAST's drag): powerAccel / v = drag v^2 + rolling.
local function powerFor(top)
  return top * (FC.FAST.drag * top * top + FC.DEFAULTS.rolling)
end

-- Lateral-error swings: zero crossings with 0.05 m hysteresis (a crossing
-- counts when the error goes from beyond +0.05 to beyond -0.05 m or back).
local SWING = 0.05

-- The profile a run that learned K on the grippy tyres leaves (60 steady
-- seconds; g0 nil: the moving start keeps the default G0).
local function steerProfile(k, g0)
  local p = PR.defaults("test|steer|0", {model = "test", config = "steer", hash = "0"})
  p.steer = {g0 = g0, k = {GRIPPY = {k = k, s = 60}}}
  return p
end

-- Drives case c and returns the measurements from c.from s (default 1) on.
-- c: segments (route), top (m/s, the car's terminal speed), car (extra car
-- options), secs, late (window delays, chain_lib.feeder), k (the car has
-- learned K before: the start's profile carries it, steerProfile; nil =
-- cold, K = 0), profile (the start's profile instead), each(game, st, plan)
-- (every frame).
local function drive(c)
  local nodes, line = CL.route(c.segments, 14, c.jitter or 0.1)
  local raw = P.build(nodes, {hw = HW, smoothIter = 0, smoothZIter = 0})
  local clean = P.build(line, {hw = HW, smoothIter = 0, smoothZIter = 0})
  -- Grippy tyres (mu 1.6): the profile's 0.7 * 0.6 * 0.95 mu g = 6.26 m/s^2
  -- takes R 2 km at 111 m/s.
  local car = {powerAccel = powerFor(c.top), drag = FC.FAST.drag, speed = c.v0 or c.top,
    surfaceAt = function() return FC.GRIPPY end}
  for key, v in pairs(c.car or {}) do car[key] = v end
  local game = CL.newGame(car)
  -- the centre line (0.3.6 line "centre"): these cases measure how far the
  -- car leaves the clean route line, which the full road's line does on purpose
  CL.start(game, nodes, raw, car.speed, c.k and steerProfile(c.k) or c.profile, 'line = "centre"')
  local feed = CL.feeder(game, nodes, raw, FC.speed, c.late)
  local m = {maxLat = 0, maxLine = 0, swings = 0, vMin = huge, vMax = 0, lastMax = 0, earlyMax = 0}
  local side, from, secs = 0, c.from or 1, c.secs
  while game.t < secs do
    feed.tick()
    S.step(game)
    local st = CL.vown(game).debugState()
    T.ok(st, c.name .. ": the run goes on: " .. CL.trail(game))
    if not st then break end
    local plan = CL.vown(game).plan()
    if c.each then c.each(game, st, plan) end
    if game.t >= from and plan and plan.mode == "drive" and plan.lat_err then
      local lat, v = plan.lat_err, FC.speed(game.car)
      m.maxLat = max(m.maxLat, abs(lat))
      m.maxLine = max(m.maxLine, abs(P.project(clean, game.car.x, game.car.y).lat))
      if game.t >= secs - 3 then m.lastMax = max(m.lastMax, abs(lat))
      else m.earlyMax = max(m.earlyMax, abs(lat)) end
      local now = lat > SWING and 1 or lat < -SWING and -1 or side
      if side ~= 0 and now ~= side then m.swings = m.swings + 1 end
      side = now
      m.vMin, m.vMax = min(m.vMin, v), max(m.vMax, v)
    end
    m.K = st.K
  end
  m.secs = secs - from
  m.late = feed.late
  m.state = rawget(game.venv, "fearless_vdrive").onSerialize("save").run
  m.state = m.state and m.state.state or "manual"
  m.trail = CL.trail(game)
  local lrn = rawget(game.venv, "fearless_vlearn")
  m.profile = lrn and lrn.debugState() and lrn.debugState().profile
  return m
end

local function report(name, m)
  print(string.format("highspeed steer (%s): max lateral error %.3f m (plan), %.3f m off the clean line,"
    .. " %d swings > %.2f m in %.0f s, last 3 s %.3f m (before %.3f m), speed %.1f-%.1f m/s, K %.5f%s", name,
    m.maxLat, m.maxLine, m.swings, SWING, m.secs, m.lastMax, m.earlyMax, m.vMin, m.vMax, m.K or 0,
    m.late > 0 and string.format(", %d late windows", m.late) or ""))
end

local EVERY_8TH_LATE = function(n) return n % 8 == 4 and 1 or 0 end

local CASES = {
  {name = "straight 60 m/s", top = 60, segments = {{len = 4000}}, secs = 12},
  {name = "straight 85 m/s", top = 85, segments = {{len = 4500}}, secs = 12},
  {name = "straight 111 m/s", top = 111, segments = {{len = 5000}}, secs = 12},
  {name = "straight 111 m/s, late windows", top = 111, segments = {{len = 5000}}, secs = 12,
    late = EVERY_8TH_LATE},
  {name = "R 3 km 111 m/s", top = 111, segments = {{len = 300}, {r = 3000, deg = 25}, {len = 3500}}, secs = 14,
    k = 0.0015},
  {name = "R 2 km 111 m/s", top = 111, segments = {{len = 300}, {r = 2000, deg = 35, right = true},
    {len = 3500}}, secs = 14, k = 0.0015},
  {name = "R 2 km 111 m/s, late windows", top = 111, segments = {{len = 300}, {r = 2000, deg = 35},
    {len = 3500}}, secs = 14, k = 0.0015, late = EVERY_8TH_LATE},
  -- R 1 km: the profile's limit is sqrt(6.26 * 1000) = 79 m/s; the line
  -- eases the curve's entry and exit over ~30 m (up to ~0.3 m inside)
  {name = "R 1 km at the profile's speed", top = 90, segments = {{len = 500}, {r = 1000, deg = 60, right = true},
    {len = 3500}}, secs = 16, k = 0.0015, vMin = 75, maxLine = 0.45},
  {name = "R 2 km 111 m/s, slow steering", top = 111, segments = {{len = 300}, {r = 2000, deg = 35},
    {len = 3500}}, secs = 14, k = 0.0015, car = {steerTau = 0.15, yawTau = 0.25}},
  -- Cold: K = 0 under-steers ~20 times at 111 m/s (K u^2 ~ 18), so the car
  -- drifts on the straight (~0.5 m) and learns K only at the curve's entry.
  {name = "R 2 km 111 m/s, cold K", top = 111, segments = {{len = 600}, {r = 2000, deg = 35, right = true},
    {len = 3500}}, secs = 16, maxLat = 0.6, maxLine = 0.35},
}

T.test("highspeed steer: the fast car holds the line at 60-111 m/s through the window chain", function()
  for _, c in ipairs(CASES) do
    local m = drive(c)
    report(c.name, m)
    T.eq(m.state, "driving", c.name .. ": still driving: " .. m.trail)
    T.ok(m.maxLat < (c.maxLat or 0.5), c.name .. ": max lateral error " .. m.maxLat)
    -- the own line stays near the route (the corridor energy once ran gentle
    -- curves onto the corridor's edge: 0.70-0.89 m) and does not brake: R 2 km
    -- at 111 m/s is just within the grippy tyres' 111.9 m/s
    T.ok(m.maxLine < (c.maxLine or 0.3), c.name .. ": off the clean line " .. m.maxLine)
    T.ok(m.vMin >= (c.vMin or 0.95 * c.top), string.format("%s: min speed %.1f m/s", c.name, m.vMin))
    T.ok(m.swings <= 3 * m.secs / 10, c.name .. ": no weave: " .. m.swings .. " swings in " .. m.secs .. " s")
    -- not growing: the last 3 s stay within the earlier maximum, or under
    -- the 0.2 m the window chain's noise alone gives on a straight at 111 m/s
    T.ok(m.lastMax <= max(m.earlyMax, 0.2), string.format("%s: the swing does not grow: last 3 s %.3f m, before %.3f m",
      c.name, m.lastMax, m.earlyMax))
  end
end)

-- The profile's K (docs/v0.3.5-grip-plan.md 3.7, 8 task 5) -------------------------------

-- The real path end to end: a cold run records K on the grippy tyres
-- (fearless_vlearn into the run's profile), the next run loads it from the
-- start's profile and holds R 2 km at 111 m/s on the line from the start.
T.test("highspeed steer: a cold run's recorded K loads into the next run (R 2 km 111 m/s)", function()
  local first = drive({name = "record", top = 111, segments = {{len = 600}, {r = 2000, deg = 35, right = true},
    {len = 3500}}, secs = 16, profile = steerProfile(0)})
  T.eq(first.state, "driving", "the first run drives: " .. first.trail)
  local rec = first.profile and first.profile.steer
  local e = rec and rec.k and rec.k.GRIPPY
  T.ok(e and e.s > 60 + 3, "steady seconds recorded: " .. tostring(e and e.s))
  T.near(e and e.k or 0, first.K, 1e-12, "the run's K recorded")
  local loaded = assert(PR.validate(PR.copy(first.profile), first.profile.key))
  local kStart
  local m = drive({name = "loaded", top = 111, segments = {{len = 300}, {r = 2000, deg = 35, right = true},
    {len = 3500}}, secs = 14, profile = loaded,
    each = function(_, st) kStart = kStart or st.K end})
  report("R 2 km 111 m/s, K recorded by a cold run", m)
  T.near(kStart, e.k, 1e-12, "the loaded K drives from the first frame")
  T.eq(m.state, "driving", "still driving: " .. m.trail)
  T.ok(m.maxLat < 0.5, "max lateral error " .. m.maxLat)
  T.ok(m.maxLine < 0.3, "off the clean line " .. m.maxLine)
end)

-- A bounded start value: a loaded K 3 and 0.3 times the car's is within
-- 20 % of it soon in a steady curve of the prior's design point (u 60 m/s,
-- aLat 4 m/s^2: R 900 m), without leaving the road. The car's K is the one a
-- cold run learns there (~0.0019: the fake car's understeerK 0.0015 seen through the
-- default G0 and the actuator).
T.test("highspeed steer: a wrong loaded K (3x, 0.3x) converges within 20 % in a steady curve", function()
  local segs = {{len = 300}, {r = 900, deg = 60}, {len = 1500}}
  local function run(name, k)
    local tIn, tOut, ref
    local m = drive({name = name, top = 60, segments = segs, secs = 21, profile = steerProfile(k),
      each = function(game, st)
        if st.kStep and not tIn then tIn = game.t end
        if tIn and st.kStep then
          ref = ref or {}
          ref[#ref + 1] = {t = game.t, k = st.K}
        end
      end})
    return m, tIn, ref
  end
  local cold, coldIn, coldTrace = run("cold", 0)
  T.ok(coldIn and coldTrace, "the curve teaches K")
  local kCar = cold.K
  T.ok(kCar > 0.0012 and kCar < 0.0025, "the car's K " .. kCar)
  for _, f in ipairs({3, 0.3}) do
    local m, tIn, trace = run(string.format("%.1fx", f), f * kCar)
    T.ok(tIn and trace, f .. "x: the curve teaches K")
    local tLast = tIn
    for _, smp in ipairs(trace or {}) do
      if abs(smp.k - kCar) > 0.2 * kCar then tLast = smp.t end
    end
    local conv = tLast - tIn
    print(string.format("highspeed steer: loaded K %.1fx (%.5f): within 20 %% of %.5f after %.2f s in the curve"
      .. " (u 60 m/s, R 900 m), K at the end %.5f, max lateral error %.3f m, %.3f m off the clean line",
      f, f * kCar, kCar, conv, m.K, m.maxLat, m.maxLine))
    T.ok(conv <= 6.5, string.format("%.1fx: within 20 %% after %.2f s", f, conv))
    T.eq(m.state, "driving", f .. "x: still driving: " .. m.trail)
    T.ok(m.maxLat < HW - 1, f .. "x: on the road: max lateral error " .. m.maxLat)
  end
end)

-- The start values: K of the entry with the most steady seconds until
-- fearless_vlearn knows the start surface, then that surface's; the saved G0
-- for a moving start only (a start at standstill sweeps and measures its own).
T.test("highspeed steer: the start surface's K once known; the saved G0 only for a moving start", function()
  local function prof()
    local p = steerProfile(0.0016, 0.25)
    p.steer.k.GRIPPY.s = 10
    p.steer.k.ASPHALT = {k = 0.004, s = 100}
    return p
  end
  local first, known
  local m = drive({name = "moving", top = 30, segments = {{len = 400}}, secs = 1, profile = prof(),
    each = function(game, st)
      first = first or {K = st.K, G0 = st.G0, surf = st.kSurf}
      if game.t >= 0.2 and not known then known = {K = st.K, surf = st.kSurf} end
    end})
  T.eq(m.state, "driving", "moving: " .. m.trail)
  T.deepEq(first, {K = 0.004, G0 = 0.25, surf = "ASPHALT"}, "before the surface is known: the most seconds, saved G0")
  T.deepEq(known, {K = 0.0016, surf = "GRIPPY"}, "the start surface's K")
  local g0
  m = drive({name = "standstill", top = 20, v0 = 0, segments = {{len = 400}}, secs = 4, profile = prof(),
    each = function(_, st) if st.mode == "drive" then g0 = g0 or st.G0 end end})
  T.ok(g0 and abs(g0 - 0.25) > 0.01 and g0 > 0.15 and g0 < 0.3, "the sweep's G0 wins: " .. tostring(g0))
end)

return T
