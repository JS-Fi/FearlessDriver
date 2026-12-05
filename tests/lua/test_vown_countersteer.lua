-- Own driver oversteer recovery on the fake car: when the rear steps out the
-- driver counter-steers (front wheels along the front axle's travel, a
-- little beyond it towards the path's yaw rate) and eases the throttle, so
-- the car comes back to its path instead of spinning. Start opts.countersteer
-- = false turns it off for the comparison.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local FC = require("fake_car")
local C = require("fearless/control")

local abs, max, rad, deg = math.abs, math.max, math.rad, math.deg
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

local function start(game, runId, pts, goalDist, countersteer)
  cmd(game, string.format("fearless_vdrive.start(%q, {}, {driver = %q, cap = 1, countersteer = %s, path = %s})",
    runId, "own", tostring(countersteer ~= false), lit({seq = 1, pts = pts, goalDist = goalDist})))
end

local function parked(game) return find(game, "parked") ~= nil or find(game, "stopped") ~= nil end
local function stopping(game) return find(game, "stopping") ~= nil or parked(game) end

-- Steps to done(game) or maxS; records the body side slip, the slide weight,
-- the rear slip angle and the route error while driving, and the last time
-- the route error was over `latOk` (m). yawGrip: |yaw rate - the path's|
-- (rad/s) in the first frame the rear grips again after a kick.
local function run(game, runId, maxS, done, latOk)
  local st = {maxBeta = 0, maxSlide = 0, maxBetaR = 0, maxLat = 0, lastOff = nil}
  local kicked = game.car.rearFree > 0
  while not done(game) and game.t < maxS do
    cmd(game, string.format("fearless_vdrive.heartbeat(%q, %d)", runId, game.frame))
    S.step(game)
    local plan = vown(game).plan()
    if plan and plan.mode == "drive" then
      if kicked and game.car.rearFree <= 0 and not st.yawGrip then
        st.yawGrip = abs(game.car.r - (plan.k or 0) * FC.body(game.car))
      end
      st.maxBeta = max(st.maxBeta, abs(FC.sideslip(game.car)))
      st.maxSlide = max(st.maxSlide, plan.slide or 0)
      st.maxBetaR = max(st.maxBetaR, abs(plan.beta_r or 0))
      if plan.lat_err then
        st.maxLat = max(st.maxLat, abs(plan.lat_err))
        if latOk and abs(plan.lat_err) > latOk then st.lastOff = game.t end
      end
    end
  end
  return done(game), st
end

local function fmt(st)
  return string.format("beta %.1f deg, slide %.2f, beta_r %.1f deg, lat %.2f m", deg(st.maxBeta), st.maxSlide,
    st.maxBetaR, st.maxLat)
end

-- DoD a: a yaw kick (the rear's side grip gone for 0.5 s) ----------------------------

-- On a long straight the car accelerates (most of the rear's grip goes to
-- the drive, as in power oversteer). It is kicked once it reaches v. The
-- route error is compared with the same run without the kick.
local KICK_S = 0.5
local function kicked(v, yawRate, countersteer)
  local game = newGame()
  local pts = track({{len = 1500}})
  start(game, "r1", pts, nil, countersteer)
  run(game, "r1", 60, function(g) return FC.speed(g.car) >= v or stopping(g) end)
  local t0 = game.t
  if yawRate ~= 0 then FC.kick(game.car, yawRate, KICK_S) end
  local _, st = run(game, "r1", t0 + 8, stopping, 0.25)
  return game, st, t0
end

for _, case in ipairs({{v = 15, kick = 1.2}, {v = 25, kick = 0.8}}) do
  for _, dir in ipairs({1, -1}) do
    local side = dir > 0 and "right" or "left"
    T.test(string.format("own driver counter-steer: a %.1f rad/s yaw kick at %d m/s (%s) is caught",
      case.kick, case.v, side), function()
      local _, ref = kicked(case.v, 0, true)
      local off, ost = kicked(case.v, dir * case.kick, false)
      T.ok(find(off, "stopping", "lost_control") or find(off, "stopping", "off_road"),
        "without counter-steer the car is lost (" .. fmt(ost) .. "): " .. trail(off))
      local game, st, t0 = kicked(case.v, dir * case.kick, true)
      T.eq(find(game, "stopping"), nil, "no stop: " .. trail(game))
      T.ok(st.maxBeta < rad(15), "side slip well under 25 degrees: " .. fmt(st))
      T.ok(st.maxSlide > 0.5, "the slide was seen: " .. fmt(st))
      -- Back on the line as the unkicked run (+0.2 m). Most of the time is the
      -- path law taking back the metres the kick cost; the slide is over
      -- within ~0.7 s.
      T.ok(ref.maxLat < 0.05, "the unkicked run's error: " .. fmt(ref))
      local back = (st.lastOff or t0) - t0
      T.ok(back < 4.5, string.format("back on the line %.1f s after the kick: %s", back, fmt(st)))
    end)
  end
end

-- DoD b: power oversteer on gravel -----------------------------------------------------

-- The luxsedan of test_vown_tcs: far more rear drive than the gravel's grip;
-- a spinning rear axle loses its side grip. In a curve the tail steps out.
local LUXSEDAN = {drive = "rear", accelMax = 12, powerAccel = 400, spinSlide = true}

local function gravel(extra)
  local car = {surfaceAt = function() return FC.GRAVEL end}
  for k, v in pairs(extra or {}) do car[k] = v end
  return car
end

-- The pull-away and the curve as in test_vown_tcs: traction control keeps
-- the rear from spinning, so the slide never builds.
T.test("own driver counter-steer: a powerful RWD car on gravel holds its line through a curve", function()
  local pts, total = track({{len = 30}, {r = 60, deg = 90, right = true}, {len = 100}})
  local game = newGame(gravel(LUXSEDAN))
  start(game, "r1", pts, total, true)
  local ok, st = run(game, "r1", 90, parked)
  T.ok(ok and find(game, "parked", "arrived"), "parked at the goal: " .. trail(game))
  T.eq(find(game, "stopping"), nil, "no stop on the way: " .. trail(game))
  T.ok(st.maxBeta < rad(5), "side slip " .. fmt(st))
end)

-- Mid-curve the rear lets go for 0.5 s (a power spike or a bump). At ~11 m/s
-- on gravel the body's side slip is set by physics, not by the steering:
-- the kick's yaw rate (u r ~ 11 m/s^2) swings the velocity off the heading
-- far faster than the axles' side forces (~3 + 1.7 m/s^2) can follow. A
-- two-mass model of this car (Iz = m lf lr) with all of the front's force
-- against the yaw from the first instant peaks at ~10 degrees; with the
-- fake's steering (rate limit ~70 deg/s, wheel lag 0.05 s) and the rear's
-- friction it really has, ~14; a 0.05 s reaction (the slide weight's
-- attack), ~16. Without counter-steer the path law peaks at ~17 too, but it
-- leaves the yaw spinning on into the curve (0.7 rad/s off the path's when
-- the rear grips again: a real car would snap round there, the fake's grip
-- forgives it). The counter-steer has stopped the yaw by then (0.16) and holds the
-- rear's slip lower; the route error is alike (~0.7 m).
T.test("own driver counter-steer: the RWD car on gravel catches its tail mid-curve", function()
  local pts, total = track({{len = 30}, {r = 60, deg = 120, right = true}, {len = 120}})
  local function inCurve(g)
    local p = vown(g).plan()
    return stopping(g) or (p and (p.k or 0) > 0.8 / 60 and g.t > 5)
  end
  local res = {}
  for _, cs in ipairs({false, true}) do
    local game = newGame(gravel(LUXSEDAN))
    start(game, "r1", pts, total, cs)
    run(game, "r1", 60, inCurve)
    FC.kick(game.car, 1.0, 0.5)
    local ok, st = run(game, "r1", 120, parked)
    res[cs] = {game = game, ok = ok, st = st}
  end
  local on, off = res[true], res[false]
  local function yaw(st) return string.format("%s, yaw at grip %.2f rad/s", fmt(st), st.yawGrip or -1) end
  T.ok(on.ok and find(on.game, "parked", "arrived"), "parked at the goal: " .. trail(on.game))
  T.eq(find(on.game, "stopping"), nil, "no stop on the way: " .. trail(on.game))
  T.ok(on.st.maxSlide > 0.5, "the slide was seen: " .. fmt(on.st))
  T.ok(on.st.maxBeta < rad(18), "side slip within ~1 degree of the physical floor: " .. fmt(on.st))
  T.ok(on.st.yawGrip and off.st.yawGrip and on.st.yawGrip < 0.25 and on.st.yawGrip < 0.5 * off.st.yawGrip,
    "the yaw is caught before the rear grips (without: " .. yaw(off.st) .. "): " .. yaw(on.st))
  T.ok(on.st.maxBetaR < off.st.maxBetaR - 2, "the rear slides less (without: " .. fmt(off.st) .. "): " .. fmt(on.st))
  T.ok(on.st.maxBeta <= off.st.maxBeta + rad(1) and on.st.maxLat <= off.st.maxLat + 0.05,
    "no worse than without (" .. fmt(off.st) .. "): " .. fmt(on.st))
end)

-- DoD c: grip-limited driving never sees a slide -------------------------------------------

for _, case in ipairs({
  {name = "R 60", segs = {{len = 80}, {r = 60, deg = 90, right = true}, {len = 60}}},
  {name = "R 40 left", segs = {{len = 150}, {r = 40, deg = 90}, {len = 60}}},
}) do
  T.test("own driver counter-steer: the default car on asphalt never blends (" .. case.name .. ")", function()
    local game = newGame()
    local pts, total = track(case.segs)
    start(game, "r1", pts, total, true)
    local ok, st = run(game, "r1", 90, parked)
    T.ok(ok and find(game, "parked", "arrived"), "parked at the goal: " .. trail(game))
    T.eq(st.maxSlide, 0, "slide stays 0: " .. fmt(st))
    T.ok(st.maxBetaR < deg(C.SLIDE_ON), "rear slip under the threshold: " .. fmt(st))
  end)
end

-- The fake car's slide physics -----------------------------------------------------------

-- The recovery tests prove something only if a slide moves the car by its
-- axle forces alone: one physics substep (FC.step with FC.PHYS_DT) at 20 m/s
-- with the rear's side grip gone, the wheels straight and no pedals.
T.test("fake car: a slide moves the body by the same axle forces as its yaw", function()
  local function slideStep(r)
    local game = W.gameLikeGE({car = {speed = 20}})
    local car = game.car
    FC.kick(car, r, 0.5)
    local u0, r0 = FC.body(car), car.r
    FC.step(car, FC.PHYS_DT)
    return car, u0, r0
  end
  local p = FC.DEFAULTS
  local lr, lf = p.wheelbase * p.frontWeight, p.wheelbase * (1 - p.frontWeight)

  -- No yaw, no side slip, straight wheels: no side force, nothing moves.
  local still = slideStep(0)
  local f = still.slideForces
  T.ok(f ~= nil, "the slide branch ran")
  T.eq(f and f.fF, 0, "front side force 0")
  T.eq(f and f.fR, 0, "rear side force 0")
  T.eq(f and f.aY, 0, "lateral acceleration 0")
  local _, w = FC.body(still)
  T.ok(abs(w) < 1e-12 and still.r == 0, "w and r stay 0: " .. w .. ", " .. still.r)

  -- Yawing right with straight wheels: the front moves right, so its tyres
  -- push left; the rear moves left and its friction pushes right. Both
  -- oppose the yaw, and their sum moves the body.
  local car, u0, r0 = slideStep(0.5)
  f = car.slideForces or {}
  T.ok((f.fF or 0) < 0, "front side force to the left: " .. tostring(f.fF))
  T.ok((f.fR or 0) > 0, "rear side force to the right: " .. tostring(f.fR))
  T.near(f.aY, f.fF + f.fR, 1e-12, "aY = fF + fR")
  T.near(f.rDot, f.fF / lr - f.fR / lf, 1e-12, "r' = fF / lr - fR / lf (Iz = m lf lr)")
  T.near(car.r, r0 + f.rDot * FC.PHYS_DT, 1e-12, "the yaw rate took the step")
  _, w = FC.body(car)
  local want = (f.aY - u0 * car.r) * FC.PHYS_DT -- w' = aY - u r
  T.near(w, want, 0.02 * abs(want), "the body moved sideways by the same forces: " .. w .. " vs " .. want)

  -- Gripping: no slide forces recorded.
  local grip = W.gameLikeGE({car = {speed = 20}}).car
  FC.step(grip, FC.PHYS_DT)
  T.eq(grip.slideForces, nil, "none outside a slide")
end)

-- DoD d: the pure maths ----------------------------------------------------------------

T.test("control.lateralAt: points ahead move with the yaw, points behind against it", function()
  T.eq(C.lateralAt(0, 0.5, 2), 1, "turning right moves the front right")
  T.eq(C.lateralAt(0, 0.5, -1.5), -0.75, "and the rear left")
  T.eq(C.lateralAt(1, -0.2, 0), 1, "the reference point keeps its own")
  T.eq(C.lateralAt(0 / 0, 1, 1), 1, "no number: 0")
end)

T.test("control.slideTarget: 0 up to 4 degrees, 1 from 10, both signs, not slow", function()
  T.eq(C.slideTarget(rad(3), 20), 0, "under the threshold")
  T.near(C.slideTarget(rad(7), 20), 0.5, 1e-9, "half way")
  T.near(C.slideTarget(-rad(7), 20), 0.5, 1e-9, "the other side")
  T.eq(C.slideTarget(rad(30), 20), 1, "full")
  T.eq(C.slideTarget(rad(30), C.SLIDE_SPEED), 0, "at the speed floor")
  T.eq(C.slideTarget(rad(30), 0 / 0), 0, "no speed")
end)

T.test("control.slideSmooth: catches fast, lets go slower, ends at exactly 0", function()
  local s = C.newSlide()
  T.eq(C.slideSmooth(s, 0, 0.02), 0, "stays 0")
  local up = C.slideSmooth(s, 1, 0.05)
  T.near(up, 1 - math.exp(-1), 1e-9, "one attack time constant")
  for _ = 1, 20 do C.slideSmooth(s, 1, 0.02) end
  local top = s.v
  local down = C.slideSmooth(s, 0, 0.05)
  T.ok(top - down < up, "releases slower than it attacks: " .. (top - down))
  for _ = 1, 200 do C.slideSmooth(s, 0, 0.02) end
  T.eq(s.v, 0, "released to exactly 0")
  T.eq(C.slideSmooth(s, 1, 0), 0, "dt 0 holds")
end)

T.test("control.counterSteer: the wheels follow the front axle's travel, both ways", function()
  local gl = 0.25 * 2.8
  -- Tail out to the left (the car yaws right, its front travels left): the
  -- wheels point left along it, and further left while the yaw is too fast.
  local s, travel = C.counterSteer(20, -2, 0.5, 0, gl, 0)
  T.near(travel, math.atan2(-2, 20), 1e-12, "travel direction")
  T.near(math.atan(s * gl), travel - rad(5), 1e-9, "travel plus the full front slip against the yaw")
  T.ok(s < 0, "steers left")
  local m = C.counterSteer(20, 2, -0.5, 0, gl, 0)
  T.near(m, -s, 1e-12, "mirror image")
  -- Yaw rate on the path's: no extra slip, the wheels follow the travel.
  local z = C.counterSteer(20, -2, 0.1, 0.1, gl, 0)
  T.near(math.atan(z * gl), math.atan2(-2, 20), 1e-9, "zero front slip")
  -- Half the yaw rate error of full: half the slip.
  local h = C.counterSteer(20, 0, 0, 0.25, gl, 0)
  T.near(math.atan(h * gl), rad(2.5), 1e-9, "half")
  -- A travel direction turning left: aim where it will be.
  local l = C.counterSteer(20, 0, 0, 0, gl, -1)
  T.near(math.atan(l * gl), -0.1, 1e-9, "lead 0.1 s")
  T.eq(C.counterSteer(20, -40, 0, 0, gl, 0), -1, "clamped to full lock")
  T.eq(C.counterSteer(20, -2, 0, 0, 0, 0), 0, "no gain: straight")
end)

T.test("control.blendSteer: path law at 0, counter-steer at 1, clamped", function()
  T.eq(C.blendSteer(0.4, -0.2, 0), 0.4, "path law")
  T.eq(C.blendSteer(0.4, -0.2, 1), -0.2, "counter-steer")
  T.near(C.blendSteer(0.4, -0.2, 0.5), 0.1, 1e-12, "half")
  T.eq(C.blendSteer(2, 2, 0.5), 1, "clamped")
end)
