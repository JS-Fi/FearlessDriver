-- (0.4.19, 72) The speed loop's unwind (VEH.iUnwind, control p.unwind) and the
-- accelerating direction's planning floor (grip G.ACCEL_PLAN_FLOOR). The
-- 0.4.17 Italy drive (spz_hl2_junker): the profile follows the car's speed,
-- so a negative I wound earlier never unwound (throttle 0.1-0.2, 0.45 m/s^2
-- of the planned 1.65), and the learned accelerating est 0.15 planned ~1.6
-- m/s^2 where the car did 2.1.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")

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

local function newGame()
  local game = W.gameLikeGE({car = {}})
  rawset(game.genv, "fearless_main", {onVehicleMessage = function() end})
  E.loadExtension(game.venv, E.VEHICLE_DIR, "fearless_vdrive")
  return game
end

local function cmd(game, code) game.vehQueue[#game.vehQueue + 1] = code end
local function vown(game) return rawget(game.venv, "fearless_vown") end

local function start(game, runId, pts, goalDist)
  cmd(game, string.format("fearless_vdrive.start(%q, {}, {driver = %q, cap = 1, path = %s})", runId, "own",
    lit({seq = 1, pts = pts, goalDist = goalDist})))
end

local function step(game, runId)
  cmd(game, string.format("fearless_vdrive.heartbeat(%q, %d)", runId, game.frame))
  S.step(game)
  return vown(game).plan()
end

T.test("speed unwind: iUnwind only for the plan's free acceleration, not held", function()
  local game = newGame()
  local pts, total = straight(400)
  start(game, "r1", pts, total)
  step(game, "r1")
  local V = vown(game).debugVeh()
  T.ok(V.iUnwind("none", 1.5, false) == true, "free acceleration")
  T.ok(V.iUnwind("vehicle", 1.5, false) == false, "a followed car binds")
  T.ok(V.iUnwind("none", 0, false) == false, "no acceleration asked")
  T.ok(V.iUnwind("none", -1, false) == false, "braking")
  T.ok(V.iUnwind("none", 1.5, true) == false, "held (TCS, slide, lift, shift, manoeuvre)")
  T.ok(V.iUnwind("none", nil, false) == false, "no feed-forward")
end)

T.test("speed unwind: control unwinds a negative I only while the car lags the plan's acceleration", function()
  local env = E.newEnv()
  local C = env.require("fearless/control")
  local function run(aCar, opts)
    local st = C.newLong()
    st.I = -1.2
    local v, dt = 10, 0.02
    for _ = 1, 150 do
      -- the profile follows the car: the plan's speed at the car's
      C.longitudinal(st, v + 0.05, 1.6, v, dt, {aAccel = 4, aBrake = 8, unwind = opts.unwind, hold = opts.hold})
      v = v + aCar * dt
    end
    return st.I
  end
  local lag = run(0.45, {unwind = true})
  T.ok(lag > -0.2, "lagging 0.45 of 1.6 for 3 s: unwound to " .. lag)
  T.ok(lag <= 0.05, "not past 0 (the speed error's own integration only): " .. lag)
  T.ok(run(1.6, {unwind = true}) < -1.1, "tracking the plan's acceleration: I kept")
  -- a short lag (a launch, a shift, the pedal's lag) under UNWIND_T: kept
  local st = C.newLong()
  st.I = -1.2
  local v = 10
  for _ = 1, math.floor(0.8 * C.UNWIND_T / 0.02) do
    C.longitudinal(st, v + 0.05, 1.6, v, 0.02, {aAccel = 4, aBrake = 8, unwind = true})
    v = v + 0.45 * 0.02
  end
  T.ok(st.I < -1.1, "a lag shorter than UNWIND_T: kept " .. st.I)
  T.ok(run(0.45, {}) < -1.1, "without unwind: as before")
  T.ok(run(0.45, {unwind = true, hold = true}) < -1.1, "held: kept")
end)

T.test("speed floor: the accelerating planning floor, the bins keep their own est", function()
  local env = E.newEnv()
  local G = env.require("fearless/grip")
  local PR = env.require("fearless/profile")
  local p = PR.defaults("m|p|h", {model = "m", config = "p", hash = "h"})
  local low = {0.15, 0.15, 0.5, 2, 0, 0}
  local function bins() return {low, {0.15, 0.15, 0.5, 2, 0, 0}, G.newBin(), G.newBin(), G.newBin()} end
  p.surfaces.ASPHALT = {accel = bins(), lat = bins()}
  local k = G.at(p, "ASPHALT", "accel", 10)
  T.near(k, G.ACCEL_PLAN_FLOOR, 1e-9, "accel planned from the floor")
  T.near((G.at(p, "ASPHALT", "lat", 10)), 0.15, 1e-9, "the lateral est stays")
  T.near(p.surfaces.ASPHALT.accel[1][G.EST], 0.15, 1e-9, "the bin's est unchanged")
  local lim = G.limit(p, "ASPHALT", "accel", 10)
  T.near(lim.k, G.ACCEL_PLAN_FLOOR, 1e-9, "the limit reads the floor")
  -- above the floor: the learned est as before
  p.surfaces.ASPHALT.accel = {{0.5, 0.5, 0.5, 2, 0, 0}, G.newBin(), G.newBin(), G.newBin(), G.newBin()}
  T.near((G.at(p, "ASPHALT", "accel", 1)), 0.5, 1e-9, "a higher est as learned")
end)


-- (0.4.19 review) The vehicle guard's braking after the speed loop holds the unwind (no unwind of I to 0 under the
-- guard's brake and a surge on the release): iUnwind gets held = true while st.vehBrake is set.
T.test("speed unwind: held while the vehicle guard brakes (st.vehBrake)", function()
  local game = newGame()
  local pts, total = straight(400)
  start(game, "r1", pts, total)
  step(game, "r1")
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  local orig, heldWith, heldWithout, calls = V.iUnwind, {}, {}, 0
  V.iUnwind = function(lim, aFF, held)
    calls = calls + 1
    local list = st.vehBrake and heldWith or heldWithout
    list[#list + 1] = held == true
    return orig(lim, aFF, held)
  end
  while game.t < 6 do
    -- (the guard's own clear counter far from its release)
    st.vehBrake = game.t > 3.5 and {id = 99, tc = 1, t0 = st.t, action = "brake", clear = -1e6} or nil
    step(game, "r1")
  end
  V.iUnwind = orig
  T.ok(calls > 0 and #heldWith > 0 and #heldWithout > 0, "the loop ran with and without the guard: " .. #heldWith .. "/" .. #heldWithout)
  local allHeld, anyFree = true, false
  for _, h in ipairs(heldWith) do allHeld = allHeld and h end
  for _, h in ipairs(heldWithout) do anyFree = anyFree or h end
  T.ok(allHeld, "held while the guard brakes")
  T.ok(not anyFree, "not held without the guard (the free plain start's own hold only)")
end)
