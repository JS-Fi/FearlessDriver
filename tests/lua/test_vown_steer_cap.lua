-- The own driver's steering-demand cap and the airborne throttle cut (vown
-- driveStep; PC log 2026-12-06 cases 75b and 75a). The speed plan reads the
-- path ahead, the steering the pursuit aim: when a window change restarts
-- the route at the car in a new direction, the steer went to full lock while
-- the plan saw a straight and kept the throttle (5.8 -> 12 m/s, a demand of
-- 27 m/s^2 against a limit of ~10: the car left the road). And a jump's
-- throttle in the air made a hard landing.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local FC = require("fake_car")

local abs, max, sqrt = math.abs, math.max, math.sqrt

local function straight(len)
  local pts = {}
  for i = 0, math.ceil(len / 5) do pts[#pts + 1] = {x = 0, y = i * 5, z = 0, hw = 3.5} end
  return pts, len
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
    if m.kind ~= "sample" then game.vmsgs[#game.vmsgs + 1] = m end
  end})
  E.loadExtension(game.venv, E.VEHICLE_DIR, "fearless_vdrive")
  return game
end

local function cmd(game, code) game.vehQueue[#game.vehQueue + 1] = code end
local function vown(game) return rawget(game.venv, "fearless_vown") end

local function start(game, runId, pts, goalDist)
  cmd(game, string.format("fearless_vdrive.start(%q, {}, {driver = %q, cap = 1, path = %s})", runId, "own",
    lit({seq = 1, pts = pts, goalDist = goalDist})))
end

-- One heartbeat and step; the plan and the written throttle after it.
local function step(game, runId)
  cmd(game, string.format("fearless_vdrive.heartbeat(%q, %d)", runId, game.frame))
  S.step(game)
  local thr = game.venv.input.state.throttle
  return vown(game).plan(), thr and thr.val or 0
end

-- The pursuit's extra curvature (1/m) from sim time t0 on: the steering demand
-- the speed plan (a straight path) does not see. The vehicle env has its own
-- copy of fearless/control (env.package.loaded), patched once it is loaded.
local function kick(game, extra, t0)
  local ctl = game.venv.package.loaded["fearless/control"]
  if not ctl or ctl.kicked then return end
  local orig = ctl.pursuit
  ctl.kicked = true
  ctl.pursuit = function(...)
    local k = orig(...)
    if game.t >= t0 then k = k + extra end
    return k
  end
end

T.test("steer cap: full-lock demand on a straight plan caps the speed and cuts the throttle", function()
  local game = newGame()
  local pts, total = straight(600)
  start(game, "r1", pts, total)
  local T0 = 4
  local tCap, vCap0, vAtCap, vKick, thrAbove, vLater, straightPlan = nil, nil, nil, nil, 0, nil, true
  while game.t < 7 do
    kick(game, 0.2, T0)
    local plan, thr = step(game, "r1")
    local v = FC.speed(game.car)
    if plan and game.t > T0 then
      vKick = vKick or v
      if plan.k_path and abs(plan.k_path) > 0.01 then straightPlan = false end
      if plan.lim == "steer_cap" then
        if not tCap then tCap, vCap0, vAtCap = game.t, plan.v, v end
        if v > plan.v + 0.5 and thr > 0 then thrAbove = thrAbove + 1 end
      end
      if tCap and not vLater and game.t >= tCap + 0.2 then vLater = v end
    end
  end
  T.ok(straightPlan, "the plan saw a straight")
  T.ok(vKick and vKick > 4 and vKick < 14, "kicked at a few m/s: " .. tostring(vKick))
  T.ok(tCap ~= nil and tCap < T0 + 0.2, "the cap latched at the kick (plan.lim steer_cap): " .. tostring(tCap))
  -- sqrt(0.8 lat / 0.2) with the lateral limit of a few m/s^2 .. 1 g
  T.ok(vCap0 ~= nil and vCap0 >= 2 and vCap0 < 9, "capped speed " .. tostring(vCap0))
  T.eq(thrAbove, 0, "no throttle above the cap")
  T.ok(vLater and vLater < vAtCap - 0.5, "the speed comes down: " .. string.format("%.1f -> %.1f", vAtCap or -1, vLater or -1))
end)

T.test("steer cap: a normal bend within grip never shows the cap", function()
  local game = newGame()
  local pts, total = straight(80)
  local x, y, th = 0, 80, math.pi / 2
  for _ = 1, 20 do
    th = th - 5 / 60
    x, y = x + math.cos(th) * 5, y + math.sin(th) * 5
    pts[#pts + 1] = {x = x, y = y, z = 0, hw = 3.5}
  end
  for _ = 1, 20 do
    x, y = x + math.cos(th) * 5, y + math.sin(th) * 5
    pts[#pts + 1] = {x = x, y = y, z = 0, hw = 3.5}
  end
  start(game, "r1", pts, total + 200)
  local n, seen = 0, false
  while game.t < 40 do
    local plan = step(game, "r1")
    if plan and plan.mode == "drive" then
      n = n + 1
      if plan.lim == "steer_cap" then seen = true end
    end
  end
  T.ok(n > 100, "drove: " .. n)
  T.ok(not seen, "no steer_cap in a bend at the planned speed")
end)

T.test("airborne: no throttle while the wheels carry no load, throttle again on landing", function()
  local air = false
  local game = newGame({airborne = function() return air end})
  local pts, total = straight(600)
  start(game, "r1", pts, total)
  local thrAir, thrBefore, thrAfter = 0, 0, 0
  while game.t < 14 do
    local t = game.t
    air = t > 6 and t < 8
    local plan, thr = step(game, "r1")
    if plan and plan.mode == "drive" then
      if t > 5 and t < 6 then thrBefore = max(thrBefore, thr) end
      if t > 6.2 and t < 8 then thrAir = max(thrAir, thr) end
      if t > 9 then thrAfter = max(thrAfter, thr) end
      if t > 6.5 and t < 7.5 then T.eq(plan.air, 1, "plan.air while airborne") end
    end
  end
  T.ok(thrBefore > 0.2, "driving on the throttle before: " .. thrBefore)
  T.eq(thrAir, 0, "no throttle in the air")
  T.ok(thrAfter > 0.1, "throttle back after landing: " .. thrAfter)
end)


-- (0.4.19 review) VEH.SCAP.airborne: with the car's mass known the wheels' total load against its weight
-- decides (a crest that unloads one axle is no flight, four equally light wheels are); without it all but one
-- wheel under a tenth of the mean load.
T.test("airborne: the total load against the car's weight; the no-mass fallback needs all but one wheel light", function()
  local game = newGame()
  local pts, total = straight(100)
  start(game, "r1", pts, total)
  step(game, "r1")
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  local wheels = game.venv.wheels.wheels
  local function air(loads, mass)
    for i = 0, 3 do wheels[i].downForceRaw = loads[i + 1] end
    st.carMass = mass
    return V.SCAP.airborne()
  end
  -- (a 1000 kg car: 9810 N, the share 0.25 -> 2452 N)
  T.eq(air({0, 0, 3500, 3500}, 1000), false, "the front axle unloaded on a crest: not airborne (mass known)")
  T.eq(air({0, 0, 3500, 3500}, false), false, "the same, no mass: two light wheels of four are not enough")
  T.eq(air({300, 300, 300, 300}, 1000), true, "four equally light wheels: airborne (mass known)")
  T.eq(air({300, 300, 300, 300}, false), false, "the same, no mass: none under a tenth of the mean")
  T.eq(air({0, 0, 0, 3500}, false), true, "no mass: three of four wheels unloaded: airborne")
  T.eq(air({2500, 2500, 2500, 2500}, 1000), false, "normal load: not airborne")
  T.eq(air({0, 0, 0, 0}, 1000), true, "no load at all: airborne")
  T.eq(air({0, 0, 0, 0}, false), true, "no load at all, no mass: airborne")
end)
