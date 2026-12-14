-- q164: no throttle/brake pumping while closing in on a slow or standing lead (log beamng_earth_20261213_220832;
-- docs/briefs/q164_comfort_cycle_diag.md). A: the comfort target's 2 g* nil gate had no hysteresis and the filter
-- dropped a target to nil at once (braking lowered g*, the gap passed 2 g*, free throttle, g* rose again, brake ...).
-- B: the run (VEH.runHold) re-armed after it was freed while a wanted pass stayed blocked.
local T = require("testlib")
local FC = require("fake_car")
local FT = require("fake_traffic")
local H = require("ge_drive")
local ENV = require("env").newEnv({})
local STYLE = ENV.require("fearless/style").fearless
local GD = ENV.require("fearless/guard")
local vown, newGame, step, startOwn = H.vown, H.newGame, H.step, H.startOwn

local function near(a, b, eps, msg)
  T.ok(type(a) == "number" and math.abs(a - b) <= eps, (msg or "near") .. ": " .. tostring(a) .. " vs " .. tostring(b))
end

-- A. The comfort target's gate ----------------------------------------------------------------------

T.test("q164 guard comfort: held target stays up to 2.5 g*, not held as before", function()
  local v, vL, a = 22, 1.2, 8.4
  local _, g = GD.comfort(500, v, vL, a, STYLE)
  local nilHeld, nilPlain = 0, 0
  for gap = 85, 100, 0.5 do
    local free = GD.comfort(gap, v, vL, a, STYLE)
    local held = GD.comfort(gap, v, vL, a, STYLE, nil, nil, nil, nil, true)
    if gap < 2.5 * g then
      T.ok(held ~= nil, "held: a target below 2.5 g*, gap " .. gap)
      if held then near(held, vL + GD.COMFORT_K * (gap - g), 1e-9, "the same linear target") end
    end
    -- not held: the old gate at 2 g*
    T.eq(free == nil, gap >= 2 * g, "not held: nil from 2 g* on, gap " .. gap)
    if free == nil then nilPlain = nilPlain + 1 end
    if held == nil then nilHeld = nilHeld + 1 end
  end
  T.ok(nilPlain > 0, "the sweep crosses 2 g* (g* " .. g .. ")")
  T.eq(nilHeld, 0, "the held sweep has no nil")
  T.eq((GD.comfort(5 * g, v, vL, a, STYLE, nil, nil, nil, nil, true)), nil, "held: nil far past 2.5 g* once the target is over the speed")
  -- the held gate's speed branch, computed at the asserted speed (15 m/s): the gap in the band past 2.5 g* where only
  -- `target < v + COMFORT_HOLD_DV` keeps the target on (at 40 m/s the band is empty: 2.5 g* is already past it)
  local v2 = 15
  local _, g2 = GD.comfort(500, v2, vL, a, STYLE)
  local gLo = GD.COMFORT_HOLD_K * g2
  local gHi = g2 + (v2 + GD.COMFORT_HOLD_DV - vL) / GD.COMFORT_K -- the target reaches v + COMFORT_HOLD_DV here
  T.ok(gHi > gLo + 1, "the speed branch's band is not empty at " .. v2 .. " m/s: " .. gLo .. " .. " .. gHi)
  local gap2 = (gLo + gHi) / 2
  T.ok(GD.comfort(gap2, v2, vL, a, STYLE, nil, nil, nil, nil, true) ~= nil, "held: the target under the speed stays on (speed branch)")
  T.eq((GD.comfort(gap2, v2, vL, a, STYLE)), nil, "not held: nil at the same gap (past 2 g*)")
  T.eq((GD.comfort(gHi + 1, v2, vL, a, STYLE, nil, nil, nil, nil, true)), nil, "held: nil once the target is over the speed")
end)

-- The pedals of a standing lead 150 m ahead, own car 30 m/s, no pass wanted (noPass): flips of throttle <-> brake in
-- the 4 s after the first braking.
local function pedalFlips(opts)
  opts = opts or {}
  local game = newGame({segments = {{len = 6000}}, car = {speed = opts.v0 or 30}, lanes = "-+"})
  local route = {}
  for i = 1, #game.names do
    local p = game.mapNodes[game.names[i]].pos
    route[#route + 1] = {p.x, p.y, p.z}
  end
  FT.install(game, {{id = 601, path = route, s0 = opts.dist or 150, speed = opts.vL or 0, offset = 1.75,
    len = 4.5, wid = 1.9}})
  startOwn(game)
  local tBrake, last, flips, log = nil, nil, 0, {}
  local t1 = game.t + 30
  while game.t < t1 do
    step(game)
    local vals = game.car.electrics.values
    local thr, brk = vals.throttle or 0, vals.brake or 0
    if not tBrake and brk > 0.05 then tBrake = game.t end
    if tBrake and game.t <= tBrake + 4 then
      local s = brk > 0.05 and -1 or thr > 0.05 and 1 or nil
      if s and last and s ~= last then flips = flips + 1 end
      if s then last = s end
      log[#log + 1] = string.format("%.1f:%s", game.t - tBrake, s == 1 and "T" or s == -1 and "B" or "-")
    end
  end
  return flips, tBrake, table.concat(log, " "), FC.speed(game.car)
end

T.test("q164 follow: a standing lead 150 m ahead at 30 m/s -> no pumping between throttle and brake", function()
  local flips, tBrake, log, v = pedalFlips()
  io.write(string.format("q164 follow: standing lead: first braking %s, %d flips in 4 s, v end %.1f\n  %s\n",
    tostring(tBrake), flips, v, log))
  T.ok(tBrake ~= nil, "the car brakes")
  T.ok(flips <= 2, "throttle<->brake flips in the 4 s after the first braking: " .. flips)
end)

-- B. The run's latch --------------------------------------------------------------------------------

T.test("q164 runHold: once freed for a lead it does not arm again; a new lead arms its own", function()
  local game = newGame({segments = {{len = 3000}}, car = {speed = 30}, lanes = "-+"})
  local route = {}
  for i = 1, #game.names do
    local p = game.mapNodes[game.names[i]].pos
    route[#route + 1] = {p.x, p.y, p.z}
  end
  FT.install(game, {{id = 601, path = route, s0 = 300, speed = 14, offset = 1.75, len = 4.5, wid = 1.9}})
  startOwn(game)
  for _ = 1, 30 do step(game) end
  local VEH, st = vown(game).debugVeh(), vown(game).debugState()
  local style = STYLE
  VEH.passWanted = function() return true end -- the pass is wanted and stays blocked
  st.passWant, st.pass, st.run = 601, nil, nil
  local a = 8
  local function hold(id, gap) return VEH.runHold(id, nil, 30, 14, gap, a, style, 1000) end
  T.eq(hold(601, 150), true, "far enough: the run holds the speed")
  T.eq(hold(601, 40), false, "past the last braking point: freed")
  T.ok(VEH.runFreed(601, nil), "freed is set")
  T.eq(hold(601, 150), false, "the blocked pass does not arm the run again (latched)")
  st.passWant = 602
  T.eq(hold(602, 150), true, "a new lead arms its own run")
end)
