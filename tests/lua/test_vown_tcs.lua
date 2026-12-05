-- Own driver traction control on the fake car: a powerful rear-wheel-drive car
-- on gravel (the customer's luxsedan, PC log 2026-11-22 runs _3 and _4) spun
-- its rear wheels from a standstill, the rear axle lost its side grip and the
-- car fishtailed into a tree / a lost_control stop. The throttle limiter
-- (fearless/control tcs, the game AI's own formula) keeps the slip down.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local FC = require("fake_car")
local C = require("fearless/control")

local abs, max, rad, sqrt = math.abs, math.max, math.rad, math.sqrt
local HW = 3.5

-- Route points every 5 m from (0, 0) heading north. segments: {len = m} or
-- {r = m, deg = angle, right = bool}. Returns the points and the length.
local function track(segments)
  local pts = {{x = 0, y = 0, z = 0, hw = HW}}
  local x, y, th, total = 0, 0, math.pi / 2, 0
  for _, seg in ipairs(segments) do
    local len = seg.len or seg.r * rad(seg.deg)
    local n = math.max(1, math.ceil(len / 5))
    for _ = 1, n do
      local ds = len / n
      local turn = seg.r and (seg.right and -1 or 1) * ds / seg.r or 0
      local mid = th + turn / 2
      x, y, th = x + math.cos(mid) * ds, y + math.sin(mid) * ds, th + turn
      pts[#pts + 1] = {x = x, y = y, z = 0, hw = HW}
    end
    total = total + len
  end
  return pts, total
end

local function lit(v)
  local t = type(v)
  if t == "table" then
    local out = {}
    for k, x in pairs(v) do out[#out + 1] = "[" .. lit(k) .. "]=" .. lit(x) end
    return "{" .. table.concat(out, ",") .. "}"
  elseif t == "string" then return string.format("%q", v)
  elseif t == "number" then return string.format("%.17g", v) end
  return tostring(v)
end

local function newGame(car)
  local game = W.gameLikeGE({car = car or {}})
  game.vmsgs = {}
  rawset(game.genv, "fearless_main", {onVehicleMessage = function(m)
    if m.kind ~= "sample" then
      m._t = game.t
      game.vmsgs[#game.vmsgs + 1] = m
    end
  end})
  E.loadExtension(game.venv, E.VEHICLE_DIR, "fearless_vdrive")
  return game
end

local function cmd(game, code) game.vehQueue[#game.vehQueue + 1] = code end
local function vown(game) return rawget(game.venv, "fearless_vown") end

local function find(game, kind, reason)
  for _, m in ipairs(game.vmsgs) do
    if m.kind == kind and (reason == nil or m.reason == reason) then return m end
  end
  return nil
end

local function trail(game)
  local out = {}
  for _, m in ipairs(game.vmsgs) do out[#out + 1] = tostring(m.kind) .. "(" .. tostring(m.reason) .. ")" end
  return table.concat(out, " ")
end

local function start(game, runId, pts, goalDist)
  cmd(game, string.format("fearless_vdrive.start(%q, {}, {driver = %q, cap = 1, path = %s})", runId, "own",
    lit({seq = 1, pts = pts, goalDist = goalDist})))
end

local function parked(game) return find(game, "parked") ~= nil or find(game, "stopped") ~= nil end

-- The driven wheels' largest slip (m/s), as the game AI reads it.
local function propSlip(game)
  local slip = 0
  for i = 0, 3 do
    local wd = game.venv.wheels.wheels[i]
    if wd.isPropulsed then slip = max(slip, wd.lastSlip or 0) end
  end
  return slip
end

-- Steps to done(game) or maxS. Records the driven-wheel slip, the longest
-- spell of wheelspin (slip over the own driver's locking threshold
-- 0.5 + 0.25 v, vown SLIP_BASE/SLIP_SHARE: 3 m/s at 10 m/s), the side slip,
-- the yaw rate, the route error and the smallest TCS coefficient reported.
local function run(game, runId, maxS, done)
  local st = {maxLat = 0, maxBeta = 0, maxSlip = 0, spinS = 0, maxSpinS = 0, minTcs = 1, maxR = 0}
  while not done(game) and game.t < maxS do
    cmd(game, string.format("fearless_vdrive.heartbeat(%q, %d)", runId, game.frame))
    local t0 = game.t
    S.step(game)
    local car, plan = game.car, vown(game).plan()
    if plan and plan.mode == "drive" then
      local slip = propSlip(game)
      st.maxSlip = max(st.maxSlip, slip)
      st.spinS = slip > 0.5 + 0.25 * FC.speed(car) and st.spinS + (game.t - t0) or 0
      st.maxSpinS = max(st.maxSpinS, st.spinS)
      st.maxBeta = max(st.maxBeta, abs(FC.sideslip(car)))
      st.maxR = max(st.maxR, abs(car.r))
      if plan.lat_err then st.maxLat = max(st.maxLat, abs(plan.lat_err)) end
      if plan.tcs then st.minTcs = math.min(st.minTcs, plan.tcs) end
    end
  end
  return done(game), st
end

local function fmt(st)
  return string.format("maxSlip %.1f spin %.2f s lat %.2f beta %.1f deg r %.2f tcs %.2f", st.maxSlip,
    st.maxSpinS, st.maxLat, math.deg(st.maxBeta), st.maxR, st.minTcs)
end

-- The luxsedan: rear-wheel drive, far more drive than the gravel's rear grip
-- (~2.7 m/s^2) at any throttle the speed loop asks for (ACCEL_FULL = 4). A
-- spinning rear axle loses its side grip and the tail steps out at the log's
-- yaw rates (fake_car's slide phase; without TCS the gentle curve ends in a stop).
local LUXSEDAN = {drive = "rear", accelMax = 12, powerAccel = 400, spinSlide = true}

local function gravel(extra)
  local car = {surfaceAt = function() return FC.GRAVEL end}
  for k, v in pairs(extra or {}) do car[k] = v end
  return car
end

-- DoD: the log's failure ------------------------------------------------------------

-- The route error is compared with the default car's on the same gravel
-- route (it never spins there): the smoothing corridor alone gives ~0.8 m on
-- a bend, so a fixed 0.5 m holds only on the straight.
for _, case in ipairs({
  {name = "straight", segs = {{len = 250}}},
  {name = "near-straight", segs = {{len = 20}, {r = 500, deg = 25}, {len = 60}}},
  {name = "gentle curve", segs = {{len = 30}, {r = 120, deg = 45, right = true}, {len = 120}}},
}) do
  T.test("own driver TCS: a powerful RWD car on gravel pulls away without spinning (" .. case.name .. ")",
    function()
      local pts, total = track(case.segs)
      local ref = newGame(gravel())
      start(ref, "r0", pts, total)
      local _, rst = run(ref, "r0", 90, parked)
      local game = newGame(gravel(LUXSEDAN))
      start(game, "r1", pts, total)
      local ok, st = run(game, "r1", 90, parked)
      T.ok(ok and find(game, "parked", "arrived"), "parked at the goal: " .. trail(game))
      T.eq(find(game, "stopping"), nil, "no stop on the way: " .. trail(game))
      -- Without TCS the wheels spin at the fake's 15 m/s cap for the whole
      -- pull-away; with it a spin is cut within 0.3 s (as the slip limiter
      -- eases a locked wheel, test_vown.lua) and never runs away.
      T.ok(st.maxSpinS < 0.3, "wheelspin is cut within 0.3 s: " .. fmt(st))
      T.ok(st.maxSlip < 5, "the slip never runs away: " .. fmt(st))
      T.ok(st.maxLat < 0.5 or st.maxLat <= rst.maxLat + 0.2, "on the route as the default car ("
        .. string.format("%.2f", rst.maxLat) .. "): " .. fmt(st))
      T.ok(st.minTcs < 0.9, "TCS acted: " .. fmt(st))
    end)
end

-- DoD: grip-limited driving is untouched ---------------------------------------------

-- The fake's working slip (up to 8 % at the grip limit) stays under the TCS
-- allowance (0.5 m/s + 10 %): the throttle is never touched.
T.test("own driver TCS: the default car on asphalt keeps its full throttle", function()
  local game = newGame()
  local pts, total = track({{len = 80}, {r = 60, deg = 90, right = true}, {len = 60}})
  start(game, "r1", pts, total)
  local ok, st = run(game, "r1", 90, parked)
  T.ok(ok and find(game, "parked", "arrived"), "parked at the goal: " .. trail(game))
  T.eq(st.minTcs, 1, "tcs stays 1: " .. fmt(st))
end)

-- DoD: a spin that ends in a stop -------------------------------------------------

-- The luxsedan spins pulling away on gravel, and while the cut is deep a
-- soft patch (the fake's rolling resistance at 8 m/s^2) stops it in the
-- same run. It stands on asphalt then, held by 3.9 m/s^2 of resistance: a
-- climb that holds a stopped car without rolling it back (the resistance
-- never reverses the car). That is more than the cut throttle gives (~0.3
-- of accelMax 12: 3.6), less than the asphalt's rear grip (~4.4): with the
-- coefficient frozen at the standstill (ai.lua) the car would never move
-- again. (The climb lets the car move before its wheels spin, so the hold
-- while they spin at a standstill is not reached here.)
T.test("own driver TCS: after a spin that ends in a stop the car pulls away again", function()
  local surface = FC.GRAVEL
  local car = {surfaceAt = function() return surface end}
  for k, v in pairs(LUXSEDAN) do car[k] = v end
  local game = newGame(car)
  local pts, total = track({{len = 400}})
  start(game, "r1", pts, total)
  local function plan() return vown(game).plan() or {} end
  run(game, "r1", 20, function() return plan().mode == "drive" and (plan().tcs or 1) < 0.5 end)
  T.ok((plan().tcs or 1) < 0.5, "the spin cut the throttle: " .. tostring(plan().tcs))
  game.car.p.rolling = 8
  run(game, "r1", game.t + 3, function(g) return FC.speed(g.car) == 0 end)
  local tcsStop = plan().tcs or 1
  T.ok(FC.speed(game.car) == 0 and tcsStop < 0.6, "stopped with the cut: " .. tcsStop .. ", " .. trail(game))

  surface, game.car.p.rolling = FC.ASPHALT, 3.9
  local t0, prev, rose, dropped = game.t, tcsStop, 0, false
  run(game, "r1", t0 + 3, function(g)
    local tc = plan().tcs or 1
    if FC.speed(g.car) <= 0.05 then
      if C.tcsCoef(propSlip(g), 0) == 1 and tc < prev then dropped = true end
      rose = max(rose, tc - tcsStop)
    end
    prev = tc
    return FC.speed(g.car) > 2
  end)
  T.ok(rose > 0.05 and not dropped, string.format("at the standstill it opens again (+%.2f)", rose))
  T.ok(FC.speed(game.car) > 2, string.format("the car pulls away up the climb: %.2f m/s after %.1f s",
    FC.speed(game.car), game.t - t0))

  game.car.p.rolling = FC.DEFAULTS.rolling
  local top = 0
  run(game, "r1", game.t + 4, function()
    top = max(top, plan().tcs or 0)
    return false
  end)
  T.ok(top >= 0.9 and FC.speed(game.car) > 8, string.format("on the flat the throttle comes back near full: %.2f,"
    .. " %.1f m/s", top, FC.speed(game.car)))
  T.eq(find(game, "stopping"), nil, "no stop: " .. trail(game))
end)

-- 0.4.2 9c: the loose surfaces' working slip (plan 3.5) -------------------------------

-- The class vown hands to tcsCoef, recorded by wrapping the vehicle env's
-- fearless/control (vown calls it through the module table).
local function recordClasses(game)
  local VC = game.venv.package.loaded["fearless/control"]
  local orig, seen = VC.tcsCoef, {}
  VC.tcsCoef = function(slip, v, class)
    seen[tostring(class)] = (seen[tostring(class)] or 0) + 1
    return orig(slip, v, class)
  end
  return seen
end

local function classes(seen)
  local out = {}
  for k, n in pairs(seen) do out[#out + 1] = k .. " x" .. n end
  table.sort(out)
  return table.concat(out, ", ")
end

T.test("own driver TCS: the loose working slip only when every wheel is on a loose surface", function()
  for _, case in ipairs({
    {name = "GRAVEL", car = gravel(LUXSEDAN), want = "loose"},
    {name = "DIRT", car = {surfaceAt = function() return FC.DIRT end}, want = "loose"},
    {name = "ASPHALT", car = {}, want = "nil"},
    {name = "right wheels on GRAVEL", car = {wheelMaterial = function(i) return (i == 1 or i == 3) and FC.GRAVEL
      or FC.ASPHALT end}, want = "nil"},
  }) do
    local game = newGame(case.car)
    local seen = recordClasses(game)
    local pts, total = track({{len = 200}})
    start(game, "r1", pts, total)
    run(game, "r1", 6, function() return false end)
    local other = 0
    for k, n in pairs(seen) do if k ~= case.want and k ~= "nil" then other = other + n end end
    T.ok((seen[case.want] or 0) > 100 and other == 0, case.name .. ": " .. case.want .. " (" .. classes(seen) .. ")")
  end
end)

-- A launch 0 -> 20 m/s on a straight. HEAD (d165664, before 9c) measured
-- with this same launch: the luxsedan 11.200 s on GRAVEL, 6.183 s on
-- ASPHALT; the default car 7.100 s on ASPHALT. The fake car's tyre has no
-- grip peak at a larger slip: under its grip the slip grows with the force
-- (8 % of the speed at the limit), past it the axle spins at 0.9 of its grip
-- and half its side grip. A wider working slip can therefore not pull
-- harder here (the game's gravel can, plan 3.5): GRAVEL may be no slower
-- than HEAD within one frame's rounding (the wider allowance lets the
-- start's spin last a frame longer: 11.217 s), asphalt is within 2 %.
local LAUNCH_HEAD = {luxGravel = 11.200, luxAsphalt = 6.183, defaultAsphalt = 7.100}

local function launch(car)
  local game = newGame(car)
  local pts, total = track({{len = 500}})
  start(game, "r1", pts, total)
  local _, st = run(game, "r1", 40, function(g) return FC.speed(g.car) >= 20 end)
  return game.t, st, game
end

T.test("own driver TCS: a launch 0 -> 20 m/s on GRAVEL is not slower than before 9c, on ASPHALT within 2 %",
  function()
    local tg, sg, gg = launch(gravel(LUXSEDAN))
    local ta, sa = launch(LUXSEDAN)
    local td = launch({})
    io.write(string.format("TCS launch 0 -> 20 m/s: luxsedan GRAVEL %.3f s (HEAD %.3f), ASPHALT %.3f s (HEAD %.3f),"
      .. " default ASPHALT %.3f s (HEAD %.3f)\n", tg, LAUNCH_HEAD.luxGravel, ta, LAUNCH_HEAD.luxAsphalt, td,
      LAUNCH_HEAD.defaultAsphalt))
    T.ok(FC.speed(gg.car) >= 20 and find(gg, "stopping") == nil, "GRAVEL: 20 m/s, no stop: " .. trail(gg))
    T.ok(tg <= LAUNCH_HEAD.luxGravel + 1 / 60 + 1e-9, "GRAVEL: not slower than HEAD: " .. tg)
    T.ok(sg.minTcs < 0.9 and sg.maxSlip < 5, "GRAVEL: TCS still cuts the spin: " .. fmt(sg))
    T.ok(math.abs(ta / LAUNCH_HEAD.luxAsphalt - 1) <= 0.02, "luxsedan ASPHALT within 2 %: " .. ta .. " " .. fmt(sa))
    T.ok(math.abs(td / LAUNCH_HEAD.defaultAsphalt - 1) <= 0.02, "default ASPHALT within 2 %: " .. td)
  end)

-- Unit: the coefficient and its smoothing ----------------------------------------------

T.test("control.tcs: the game AI's formula on the slip beyond the working slip", function()
  T.eq(C.tcsCoef(0, 10), 1, "no slip")
  T.eq(C.tcsCoef(1.5, 10), 1, "the working slip (0.5 + 0.1 v) keeps the full throttle")
  T.near(C.tcsCoef(3.5, 10), (10 - 2 * 2) / 10, 1e-12, "2 m/s of spin at 10 m/s")
  T.near(C.tcsCoef(1.55, 0.5), (3 - 1) / 3, 1e-12, "the reference speed is at least 3 m/s")
  T.near(C.tcsCoef(20, 10), 0.05 / 10, 1e-12, "the floor (ai.lua: max(0.05, ...) / vRef)")
  T.eq(C.tcsCoef(0 / 0, 10), 1, "no number: no limit")
end)

T.test("control.tcs: the smoother cuts and recovers at its rates", function()
  local s = C.newTcs()
  T.eq(s.v, 1, "starts open")
  local v = C.tcsSmooth(s, 0.05, 0.1)
  T.ok(v < 1 and v > 0.05, "cuts gradually: " .. v)
  for _ = 1, 200 do C.tcsSmooth(s, 0.05, 0.1) end
  T.near(s.v, 0.05, 0.01, "settles at the target")
  local up = C.tcsSmooth(s, 1, 0.1)
  T.ok(up > 0.05, "recovers")
  T.eq(C.tcsSmooth(s, 1, 0), up, "dt 0 holds")
end)
