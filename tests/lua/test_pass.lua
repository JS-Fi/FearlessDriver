-- fearless/pass (docs/v0.4-traffic-plan.md 3.7, 10.4, 10.5): the overtake's
-- plan, its synthetic probe, the moving footprints' validation, the way back
-- and the locked choice, pure: a straight road along +x (lat > 0 = right =
-- y < 0), the route window built from the road's centre (dev 0), the own car
-- with its rear axle at x = 0 (s 50) in the right lane, traffic state built
-- with fearless/traffic track / project / classify as fearless_vtraffic does,
-- candidate pass lines as paths whose samples carry dev / hw / lf / lb.
local T = require("testlib")
local E = require("env")

local env = E.newEnv({})
local PS = env.require("fearless/pass")
local TR = env.require("fearless/traffic")
local P = env.require("fearless/path")
local SP = env.require("fearless/speed")
local EV = env.require("fearless/evade")
local STY = env.require("fearless/style")

local abs, cos, pi, huge = math.abs, math.cos, math.pi, math.huge
local STYLE = STY.fearless
local DIMS = {front = 3.7, rear = 0.9, halfWidth = 0.925}
local S0 = 50

local function centre(lanes, hw)
  local out = {}
  for x = -50, 800, 5 do out[#out + 1] = {x = x, y = 0, z = 0, hw = hw, lf = lanes[1], lb = lanes[2]} end
  return out
end

-- A path along the road at offset dev(x) from its centre (right-positive).
local function pathOf(devFn, lanes, hw)
  lanes, hw = lanes or {1, 1}, hw or 3.5
  local nodes = {}
  for x = -50, 800, 5 do nodes[#nodes + 1] = {x = x, y = -devFn(x), z = 0, hw = hw} end
  local path = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
  for _, p in ipairs(path.pts) do
    p.dev, p.hw, p.lf, p.lb = -p.y, hw, lanes[1], lanes[2]
  end
  return path
end

local function zero() return 0 end

local function ramp(x, x0, x1, d0, d1)
  if x <= x0 then return d0 end
  if x >= x1 then return d1 end
  return d0 + (d1 - d0) * (1 - cos(pi * (x - x0) / (x1 - x0))) / 2
end

-- The pass line of the 15 -> 25 m/s case: out over x 20 .. 60 (before sIn,
-- x 66), held, back over x 107 .. 147 (from sEnd).
local function passDev(d0, d1)
  return function(x)
    if x < 80 then return ramp(x, 20, 60, d0, d1) end
    return ramp(x, 107, 147, d1, d0)
  end
end

local CENTRE = centre({1, 1}, 3.5)
local WIN = pathOf(zero)
local CAND = pathOf(passDev(1.75, -1.75))

local function ego(v, s, lat) return {s = s or S0, v = v, dims = DIMS, lat = lat or 1.75, front = DIMS.front} end

local function wish(path, v0, vMax, s0)
  return SP.profile(path, {aLat = SP.const(8), aBrake = SP.const(8), aAccel = SP.const(3), vMax = vMax, v0 = v0,
    sStart = s0 or S0})
end

local function car(id, x, y, vx)
  local hx = vx < 0 and -1 or 1
  return {id = id, pos = {x = x, y = y, z = 0}, vel = {x = vx, y = 0, z = 0}, dir = {x = hx, y = 0, z = 0},
    len = 4.5, wid = 1.9, parked = false, damage = 0}
end

local function parked(id, x, y)
  local c = car(id, x, y, 0)
  c.parked = true
  return c
end

-- The cars of list dt s earlier (moved back along their velocity).
local function priorFrame(list, dt)
  local out = {}
  for i, c in ipairs(list) do
    local v = c.vel or {x = 0, y = 0, z = 0}
    out[i] = setmetatable({pos = {x = c.pos.x - v.x * dt, y = c.pos.y - v.y * dt, z = (c.pos.z or 0) - (v.z or 0) * dt}},
      {__index = c})
  end
  return out
end

local function traffic(list, o)
  o = o or {}
  local S = TR.new(STYLE)
  -- (seen a frame before too: harmless, the omega / stillFor of a running track)
  TR.track(S, priorFrame(list, 0.1), -0.1)
  TR.track(S, list, 0)
  TR.project(S, o.centre or CENTRE, {x = (o.egoX or 0) + 1.4, y = o.egoY or -1.75, z = 0, halfLen = 2.3})
  TR.classify(S)
  return S
end

T.test("q132: the committed pass moves out behind a lane-holding car without guard braking", function()
  local H = require("ge_drive")
  local game = H.newGame({segments = {{len = 600}}, car = {speed = 50}})
  H.startOwn(game)
  local own = H.vown(game)
  local st, veh = own.debugState(), own.debugVeh()
  local path = pathOf(function(x) return ramp(x, 0, 30, 1.75, -0.5) end)
  local lead = car(801, 46, -1.75, 25)
  local tracks = traffic({lead})
  tracks.okT = tracks.clock
  local pr = P.project(path, 5, -ramp(5, 0, 30, 1.75, -0.5))
  st.path, st.win, st.dims, st.traffic = path, WIN, DIMS, tracks
  st.prof, st.pass = wish(path, 50, 50, pr.s), {plan = {ids = {801}, mode = "oncoming"}}
  local c = {send = function() end}
  veh.guardStep(c, {u = 50}, pr)
  T.eq(st.vehBrake, nil, "no guard brake for the car holding its lane")
  tracks.tracks[801].vy = 0.8
  veh.guardStep(c, {u = 50}, pr)
  T.eq(st.vehBrake and st.vehBrake.id, 801, "the full guard still brakes for drift toward the pass line")
end)

local function cellAt(cells, lat)
  local best, bd = nil, huge
  for _, c in ipairs(cells) do
    if abs(c.lat - lat) < bd then best, bd = c, abs(c.lat - lat) end
  end
  return best.state
end

local function base()
  local S = traffic({car(1, 25, -1.75, 15)})
  return S, PS.plan(S, WIN, wish(WIN, 15, 25), ego(15), STYLE, {now = 0})
end

-- The plan --------------------------------------------------------------------------------------

-- (0.4.8 fix B, F4) A respawned lead's first sample v 0 (fearless/traffic tr.vUnk): no lead to plan (no standing
-- lead's plan, its need) until its next samples tell; 13.5 m/s then: the moving lead's plan.
T.test("pass: plan - a respawn's first sample v 0 is no standing lead; 13.5 m/s next: the moving plan", function()
  local S = TR.new(STYLE)
  TR.track(S, {car(1, -80, -1.75, 15)}, -0.4)
  TR.track(S, {car(1, 60, -1.75, 0)}, -0.1)
  TR.project(S, CENTRE, {x = 1.4, y = -1.75, z = 0, halfLen = 2.3})
  TR.classify(S)
  T.eq(S.tracks[1].vUnk, true, "speed unknown")
  local plan, why = PS.plan(S, WIN, wish(WIN, 15, 25), ego(15), STYLE, {now = -0.1})
  T.eq(plan, nil, "no plan on the first sample")
  T.eq(why, "lead", "no lead yet")
  TR.track(S, {car(1, 61.35, -1.75, 13.5)}, 0)
  TR.project(S, CENTRE, {x = 1.4, y = -1.75, z = 0, halfLen = 2.3})
  TR.classify(S)
  T.eq(S.tracks[1].vUnk, nil, "known")
  plan, why = PS.plan(S, WIN, wish(WIN, 15, 25), ego(15), STYLE, {now = 0})
  T.ok(plan, "a plan " .. tostring(why))
  T.ok(plan and not plan.standing, "a moving lead's plan")
end)

T.test("pass: plan - a straight road, the lead at 15 m/s, the wish 25 m/s: tPass, sIn, sEnd by hand", function()
  local S, plan, why = base()
  T.eq(S.tracks[1].class, "lead", "class")
  T.ok(plan, "a plan " .. tostring(why))
  -- own rear axle 50 + 15 t + 1.5 t^2 to 25 m/s (t 3.333, s 116.67), then 25 m/s; the lead's
  -- front 77.25 + 15 t, rear 72.75 + 15 t. tPass: rear (axle - 0.9) = front + 5 -> 33.33 + 10 t = 83.15
  T.near(plan.tPass, 4.9817, 0.05, "tPass " .. plan.tPass)
  T.near(plan.sEnd, 156.975, 1, "sEnd = the lead's front at tPass + passGap " .. plan.sEnd)
  -- tIn: front (axle + 3.7) = rear - 4 -> 1.5 t^2 = 15.05, t 3.168, sIn 116.26
  T.near(plan.tIn, 3.1676, 0.05, "tIn " .. plan.tIn)
  T.near(plan.sIn, 116.26, 1, "sIn " .. plan.sIn)
  T.ok(plan.sIn > 72.75, "sIn beyond the lead's rear now")
  T.near(plan.dPass, plan.sEnd - S0, 1e-9, "dPass")
  T.near(plan.ramp, 62.5, 0.1, "ramp: rampReach(25)")
  T.near(plan.sRet, plan.sEnd + plan.ramp, 1e-9, "sRet")
  T.eq(plan.mode, "oncoming", "a two-way road")
  T.deepEq(plan.ids, {1}, "one car") T.eq(plan.id, 1, "the lead")
  T.near(plan.vL, 15, 1e-6, "vL") T.near(plan.dLead, 1.75, 1e-6, "its d") T.near(plan.laneHalf, 1.75, 1e-6, "lane")
  -- need (the acceptance's: reserve sightNeed from the commitment, the divider's crossing taken at sIn):
  -- s1 = sEnd + ramp / 2 (188.2), its rear passes at 3.333 + (189.1 - 116.67) / 25 = 6.23 s, from tIn 3.17 s
  T.near(plan.need, (plan.sEnd + 31.25 - S0) + 25 * (6.232 - 3.1676) + 30, 2, "need " .. plan.need)
end)

-- The play test's case (Earth log 20261125_223149, 276-345 s): a straight 1 + 1 road of half-width 5.7 m, the
-- own car at 17.5 m/s, the lead at 17.1 m/s 24 m ahead (own front to its rear), the wish 23.6 m/s. The plan's
-- sight estimate counted the whole time from now against passReach (need ~490 >= 400: "horizon" for 57 s)
-- while the acceptance (fearless_vown passSightOk) counts from the commitment against trackRange (the one pass
-- started there was accepted with need 421 and sight 597): the plan now uses the acceptance's measure.
local WIDE_HW, WIDE_LAT = 5.7, 2.85
local function wideCase(style)
  local C = centre({1, 1}, WIDE_HW)
  local win = pathOf(zero, {1, 1}, WIDE_HW)
  local S = traffic({car(1, 3.7 + 24 + 2.25, -WIDE_LAT, 17.1)}, {centre = C, egoY = -WIDE_LAT})
  return PS.plan(S, win, wish(win, 17.5, 23.6), ego(17.5, S0, WIDE_LAT), style or STYLE, {now = 0})
end

T.test("pass: plan - a wide 1 + 1 road, the lead at 17.1 m/s, the wish 23.6 m/s, clear -> a plan (not horizon)",
  function()
    local plan, why, info = wideCase()
    T.ok(plan, "a plan: " .. tostring(why) .. " " .. tostring(info and info.sub) .. " need "
      .. tostring(info and info.need))
    T.eq(plan.mode, "oncoming", "a full oncoming-lane pass")
    T.ok(plan.need and plan.need <= STYLE.trackRange, "need within the tracking's reach: " .. tostring(plan.need))
    -- the old gate: the whole time on the lane from now (25 tIn more) against passReach (0.4.6's 400 m: 0.4.7's
    -- 600 would not have refused it either)
    T.ok(plan.need + (STYLE.vAssume or 25) * plan.tIn >= 400, string.format(
      "the old estimate %.1f was refused at 0.4.6's passReach 400", plan.need + (STYLE.vAssume or 25) * plan.tIn))
    T.ok(plan.sRet - S0 <= STYLE.passReach, "the return within passReach: " .. tostring(plan.sRet - S0))
    io.write(string.format("pass: wide 1+1 case: need %.1f (from now %.1f), tIn %.2f, tPass %.2f, dPass %.1f, "
      .. "sRet - s %.1f\n", plan.need, plan.need + 25 * plan.tIn, plan.tIn, plan.tPass, plan.dPass, plan.sRet - S0))
  end)

-- (0.4.7 pass-047 3: the bold sight's need within the reach plans it, the next test; here without the bold sight)
T.test("pass: plan - the same with a sight reach (trackRange) under the need -> horizon \"need\" with its values",
  function()
    local short = setmetatable({trackRange = 300, boldSightSlack = false}, {__index = STYLE})
    local plan, why, info = wideCase(short)
    T.eq(plan, nil, "no plan") T.eq(why, "horizon")
    T.ok(type(info) == "table", "the values for the log")
    T.eq(info and info.sub, "need", "the sight need branch")
    T.ok(info and info.need > 300 and info.bound == 300, string.format("need %s > bound %s",
      tostring(info and info.need), tostring(info and info.bound)))
    T.eq(info and info.cars, 1, "one car")
    T.ok(info and math.abs(info.vL - 17.1) < 0.05 and info.vWish > 20 and info.gap > 20 and info.tPass > 0,
      "vWish, vL, gap, tPass")
  end)

T.test("pass: plan - horizon branches carry their values (sret, queue)", function()
  -- (0.4.7 pass-047, passReach 400 -> 600: the lead 40 m ahead, dRet ~612 m; at 0.4.6's 19 m, dRet ~412 m, the
  -- return is now within the reach and the need branch refuses it)
  local Sh = traffic({car(1, 3.7 + 40 + 2.25, -1.75, 22.5)})
  local plan, why, info = PS.plan(Sh, WIN, wish(WIN, 22.5, 25), ego(22.5), STYLE)
  T.eq(plan, nil) T.eq(why, "horizon")
  T.eq(info and info.sub, "sret", "the return beyond passReach")
  T.ok(info and info.dRet > STYLE.passReach and info.bound == STYLE.passReach, "dRet, bound")
  local wide = setmetatable({trackRange = 2000, passReach = 2000}, {__index = STYLE})
  -- (0.4.7 pass-047 3: a moving group's bound MAX_CARS_MOVING 5; four before at MAX_CARS 3)
  local six = {}
  for k = 0, 5 do six[#six + 1] = car(k + 1, 25 + 8 * k, -1.75, 15) end
  plan, why, info = PS.plan(traffic(six), WIN, wish(WIN, 15, 25), ego(15), wide)
  T.eq(why, "horizon") T.eq(info and info.sub, "queue") T.eq(info and info.cars, PS.MAX_CARS_MOVING)
  -- (the gap returns judged: each car ahead too close at tPass, "room")
  T.eq(info and info.gapWhy, "room", "the last car's gap: room") T.eq(info and info.gapId, 6, "gapId")
  T.eq(info and info.gaps and #info.gaps, 5, "five judged")
end)

-- 0.4.7 pass-047 3 (the customer's "Rohkea ohitus kaikkialle", d2 (a)): in bold mode the plan's bound is the
-- bold sight's need (reserve boldFits: max(needSpawn - boldSightSlack, hardMin, div)), not the classic need.
T.test("pass: plan - the classic need beyond the reach, the bold need within it -> a plan, needBold", function()
  local short = setmetatable({trackRange = 300}, {__index = STYLE})
  local plan, why, info = wideCase(short)
  T.ok(plan, "a plan: " .. tostring(why) .. " " .. tostring(info and info.sub) .. " nb " .. tostring(info and info.nb))
  T.ok(plan and plan.need > 300, "the classic need beyond 300: " .. tostring(plan and plan.need))
  T.ok(plan and plan.needBold and plan.needBold <= 300, "the bold need within it: " .. tostring(plan and plan.needBold))
  T.near(plan and plan.needBold or 0, math.max(plan.needSpawn - STYLE.boldSightSlack, plan.boldMin, plan.boldDiv), 1e-9,
    "nb = max(floor, hardMin, div)")
  local nb = plan and plan.needBold or 0
  local full = wideCase()
  T.eq(full and full.needBold, nil, "within the reach: no needBold")
  -- the bold need beyond the reach too: horizon "need", nb logged
  local tiny = setmetatable({trackRange = nb - 1}, {__index = STYLE})
  plan, why, info = wideCase(tiny)
  T.eq(plan, nil) T.eq(why, "horizon") T.eq(info and info.sub, "need")
  T.near(info and info.nb or 0, nb, 1e-6, "nb beyond the reach, logged: " .. tostring(info and info.nb))
end)

-- 0.4.7 pass-047 (the customer's decision 29.11. "Sinun tasollesi", d3: the AI's return reach on his clean
-- passes 170-500 m, 400 held 9 horizon/sret records on the fast road): passReach 400 -> 600. A 22.5 m/s lead 30 m
-- ahead, the wish 25 m/s: the return ~512 m on is planned (sret only at 0.4.6's 400).
T.test("pass: plan - a 500 m return is within passReach 600, beyond 400", function()
  T.eq(STYLE.passReach, 600, "fearless passReach")
  local S = traffic({car(1, 3.7 + 30 + 2.25, -1.75, 22.5)})
  local wide = setmetatable({trackRange = 2000}, {__index = STYLE})
  local plan, why, info = PS.plan(S, WIN, wish(WIN, 22.5, 25), ego(22.5), wide)
  T.ok(plan, "a plan: " .. tostring(why) .. " " .. tostring(info and info.sub))
  T.ok(plan and plan.sRet - S0 > 450 and plan.sRet - S0 < STYLE.passReach, "the return ~500 m on: "
    .. tostring(plan and plan.sRet - S0))
  local old = setmetatable({trackRange = 2000, passReach = 400}, {__index = STYLE})
  local p4, w4, i4 = PS.plan(S, WIN, wish(WIN, 22.5, 25), ego(22.5), old)
  T.eq(p4, nil) T.eq(w4, "horizon") T.eq(i4 and i4.sub, "sret", "at 400: sret")
  T.ok(i4 and i4.dRet > 450 and i4.bound == 400, "dRet, bound " .. tostring(i4 and i4.dRet))
end)

T.test("pass: plan - gain, a standing lead, horizon, no lead", function()
  local S = traffic({car(1, 25, -1.75, 15)})
  local plan, why, gain = PS.plan(S, WIN, wish(WIN, 15, 16), ego(15), STYLE)
  T.eq(plan, nil) T.eq(why, "gain", "the wish 16 <= 15 + 2")
  -- (for the log: the wish speed, the lead's and the gap from the own front to its rear)
  T.ok(gain and math.abs(gain.vWish - 16) < 0.5 and gain.vL == 15 and gain.gap > 0, "gain info")
  -- a standing lead: passed even at a low wish speed
  local St = traffic({car(1, 25, -1.75, 0)})
  T.eq(St.tracks[1].class, "stopped", "stopped")
  plan, why = PS.plan(St, WIN, wish(WIN, 5, 5), ego(5), STYLE)
  T.ok(plan, "a plan " .. tostring(why))
  T.near(plan.sEnd, 75 + 2.25 + 5, 0.5, "its front + passGap")
  -- the lead almost at the wish speed: the pass takes > 400 m (0.4.7 pass-047 3: the classic need beyond the
  -- reach; fearless's bold need fits it, so without the bold sight)
  local Sh = traffic({car(1, 25, -1.75, 22.5)})
  local noBold = setmetatable({boldSightSlack = false}, {__index = STYLE})
  plan, why = PS.plan(Sh, WIN, wish(WIN, 22.5, 25), ego(22.5), noBold)
  T.eq(plan, nil) T.eq(why, "horizon")
  -- no lead: none ahead, or one already beside the own front
  T.eq(select(2, PS.plan(traffic({}), WIN, wish(WIN, 15, 25), ego(15), STYLE)), "lead", "no car")
  T.eq(select(2, PS.plan(traffic({car(1, 2, -1.75, 15)}), WIN, wish(WIN, 15, 25), ego(15), STYLE)), "lead",
    "beside")
  -- by id
  plan = PS.plan(traffic({car(4, 25, -1.75, 15)}), WIN, wish(WIN, 15, 25), ego(15), STYLE, {id = 4})
  T.eq(plan and plan.id, 4, "opts.id")
  T.eq(select(2, PS.plan(traffic({car(4, 25, -1.75, 15)}), WIN, wish(WIN, 15, 25), ego(15), STYLE, {id = 9})),
    "lead", "an unknown id")
end)

T.test("pass: plan - a one-way road's pass is back before the road turns two-way", function()
  for _, from in ipairs({150, 1e9}) do
    local win = pathOf(zero)
    for _, p in ipairs(win.pts) do p.lf, p.lb = 2, p.s >= from and 2 or 0 end
    local plan, why = PS.plan(traffic({car(1, 25, -1.75, 15)}), win, wish(win, 15, 25), ego(15), STYLE)
    T.eq(plan and plan.mode, from > 1e6 and "lanes" or nil, "from " .. from)
    T.eq(why, from < 1e6 and "two_way" or nil)
  end
end)

T.test("pass: plan - a junction over [s, sRet] refuses; one beyond it does not", function()
  local S = traffic({car(1, 25, -1.75, 15)})
  local win = pathOf(zero)
  for _, p in ipairs(win.pts) do if abs(p.s - 150) < 1e-6 then p.junction = true end end
  local plan, why = PS.plan(S, win, wish(win, 15, 25), ego(15), STYLE)
  T.eq(plan, nil) T.eq(why, "junction")
  win = pathOf(zero)
  for _, p in ipairs(win.pts) do if abs(p.s - 300) < 1e-6 then p.junction = true end end
  T.ok(PS.plan(S, win, wish(win, 15, 25), ego(15), STYLE), "beyond the return's end (219)")
end)

T.test("pass: plan - a queue: a car close ahead of the lead joins, a far one does not, at most 5 moving", function()
  local S = traffic({car(1, 25, -1.75, 15), car(2, 33, -1.75, 15), car(3, 250, -1.75, 15)})
  local plan, why = PS.plan(S, WIN, wish(WIN, 15, 25), ego(15), STYLE)
  T.ok(plan, "a plan " .. tostring(why))
  T.deepEq(plan.ids, {1, 2}, "both close ones")
  -- the second's front (85.25 + 15 t) + 5 at tPass
  T.near(plan.sEnd, 85.25 + 15 * plan.tPass + 5, 0.05, "sEnd beyond the second")
  local wide = setmetatable({trackRange = 2000, passReach = 2000}, {__index = STYLE})
  local three = traffic({car(1, 25, -1.75, 15), car(2, 33, -1.75, 15), car(3, 41, -1.75, 15)})
  plan = PS.plan(three, WIN, wish(WIN, 15, 25), ego(15), wide)
  T.ok(plan and #plan.ids == 3, "three cars")
  -- (0.4.7 pass-047 3: four and five moving cars are one plan, a sixth too long a queue; at 0.4.6 a fourth)
  local list = {car(1, 25, -1.75, 15), car(2, 33, -1.75, 15), car(3, 41, -1.75, 15), car(5, 49, -1.75, 15)}
  plan, why = PS.plan(traffic(list), WIN, wish(WIN, 15, 25), ego(15), wide)
  T.ok(plan and #plan.ids == 4, "four moving cars: " .. tostring(why))
  list[#list + 1] = car(6, 57, -1.75, 15)
  plan, why = PS.plan(traffic(list), WIN, wish(WIN, 15, 25), ego(15), wide)
  T.ok(plan and #plan.ids == 5, "five moving cars: " .. tostring(why))
  list[#list + 1] = car(7, 65, -1.75, 15)
  plan, why = PS.plan(traffic(list), WIN, wish(WIN, 15, 25), ego(15), wide)
  T.eq(plan, nil) T.eq(why, "horizon", "a sixth: too long a queue")
  -- a car close ahead in the other lane is no queue member
  plan = PS.plan(traffic({car(1, 25, -1.75, 15), car(2, 33, 1.75, 15)}), WIN, wish(WIN, 15, 25), ego(15), STYLE)
  T.ok(plan and #plan.ids == 1, "another lane")
end)

-- 0.4.7 pass-047 3 (the customer's decision 29.11. "Sinun tasollesi", d2 (a)): a gap return at REAR_T 0.5 s and
-- the gap's follow headway GAP_HEADWAY 0.3 s: two cars at 16 m/s with a 40 m bumper gap, the return into it
-- (dRear 8.7 m >= 16 x 0.5); at 0.4.6's 0.8 / 0.5 s refused "dRear" (12.8 m needed), one pass of both. (Behind
-- a car at the group's speed the own track follows it at the guard's distance, dFront ~20-27 m at 16 m/s, so a
-- same-speed platoon's gap needs ~40 m whatever these two constants: d2's 19-22 m assumed the own front at the
-- follow gap.)
T.test("pass: plan - a gap return into a 40 m gap at 16 m/s (REAR_T 0.5, GAP_HEADWAY 0.3); refused at 0.8 / 0.5",
  function()
    T.eq(PS.REAR_T, 0.5, "REAR_T") T.eq(PS.GAP_HEADWAY, 0.3, "GAP_HEADWAY")
    local wide = setmetatable({trackRange = 2000, passReach = 2000}, {__index = STYLE})
    local list = {car(1, 25, -1.75, 16), car(2, 25 + 4.5 + 40, -1.75, 16)}
    local grp, why, info = PS.plan(traffic(list), WIN, wish(WIN, 16, 30), ego(16), wide)
    T.ok(grp, "a plan: " .. tostring(why) .. " " .. tostring(info and info.sub))
    -- (0.4.7 pass-047 6d, the senior's decision: the group pass comes first; no oncoming car, the reach wide: the
    -- pass of both, the gap return its fallback plan.alts[1])
    T.ok(grp and #grp.ids == 2 and grp.gap == nil, "the group pass of both first")
    local plan = grp and grp.alts and grp.alts[1]
    local g = plan and plan.gaps and plan.gaps[1]
    io.write(string.format("pass: gap return 40 m: ids %s gap front %s dFront %s follow %s dRear %s, log %s dF %s "
      .. "fl %s dR %s rr %s\n", tostring(plan and #plan.ids), tostring(plan and plan.gap and plan.gap.front),
      tostring(plan and plan.gap and plan.gap.dFront), tostring(plan and plan.gap and plan.gap.follow),
      tostring(plan and plan.gap and plan.gap.dRear), tostring(g and g.why), tostring(g and g.dF),
      tostring(g and g.fl), tostring(g and g.dR), tostring(g and g.rr)))
    T.ok(plan and #plan.ids == 1 and plan.gap and plan.gap.front == 2, "its fallback: the return into the gap before car 2")
    T.eq(g and g.why, "fits", "logged: fits") T.eq(g and g.id, 2, "its id")
    T.ok(g and g.dR >= 16 * PS.REAR_T and g.dF >= g.fl, "the gaps logged within their bounds")
    -- 0.4.6's constants (and the comfort target's follow, before pass-047 5's slot model): refused, the pass takes
    -- both
    local rt, gh, gs = PS.REAR_T, PS.GAP_HEADWAY, PS.gapSlot
    PS.REAR_T, PS.GAP_HEADWAY, PS.gapSlot = 0.8, 0.5, function() return nil end
    local old = PS.plan(traffic(list), WIN, wish(WIN, 16, 30), ego(16), wide)
    PS.REAR_T, PS.GAP_HEADWAY, PS.gapSlot = rt, gh, gs
    local og = old and old.gaps and old.gaps[1]
    T.ok(old and #old.ids == 2 and old.gap == nil and old.alts == nil, "at 0.8 / 0.5: one pass of both, no fallback")
    T.eq(og and og.why, "dRear", "refused by dRear") T.near(og and og.rr or 0, 16 * 0.8, 1e-6, "its need 12.8 m")
  end)

-- 0.4.7 pass-047 6d (the senior's decision): the group pass comes first, the gap return is the fallback when a
-- known oncoming car meets the group pass but not the gap return (the 40 m gap above, an oncoming car at 15 m/s
-- placed from near to far): at some place the gap return without an oncoming car meeting it, farther the group.
T.test("pass: plan - the group pass first; an oncoming car meeting only the group's return -> the gap return",
  function()
    local wide = setmetatable({trackRange = 2000, passReach = 2000}, {__index = STYLE})
    local list = {car(1, 25, -1.75, 16), car(2, 25 + 4.5 + 40, -1.75, 16)}
    local gapAt, groupAt = nil, nil
    for x = 150, WIN.length - 60, 10 do
      local S = traffic({list[1], list[2], car(9, x, 1.75, -15)})
      S.tracks[9].class = "oncoming"
      local plan = PS.plan(S, WIN, wish(WIN, 16, 30), ego(16), wide)
      if plan and plan.gap and plan.gap.front == 2 and not plan.onc and not gapAt then gapAt = x end
      if plan and #plan.ids == 2 and not plan.gap and not plan.onc then groupAt = groupAt or x end
    end
    io.write(string.format("pass: group first: the gap return at %s, the group from %s (path %s)\n", tostring(gapAt),
      tostring(groupAt), tostring(WIN.length)))
    T.ok(gapAt, "an oncoming car meeting only the group: the gap return")
    T.ok(groupAt and groupAt > gapAt, "farther: the group pass")
  end)

-- 0.4.7 pass-047 6 (Codex M3): a known oncoming car 215 m ahead with the path ending 200 m ahead was out of the
-- shoulder's meeting reach (off the path) and the shoulder opened; it counts at the path's end plus its distance.
T.test("pass: shoulderFree - an oncoming car beyond the path's end within the reach -> no shoulder", function()
  local L = WIN.length
  local S = traffic({car(9, L - 50 + 15, 1.75, -15)})
  S.tracks[9].class = "oncoming"
  local free, id = PS.shoulderFree(S, WIN, {s = L - 200}, nil, 0, STYLE)
  T.eq(free, false, "not free") T.eq(id, 9, "the car beyond the end")
  -- (far beyond the reach: free)
  local far = traffic({car(9, L - 50 + 2000, 1.75, -15)})
  far.tracks[9].class = "oncoming"
  T.eq(PS.shoulderFree(far, WIN, {s = L - 200}, nil, 0, STYLE), true, "far beyond the reach: free")
end)

-- 0.4.7 pass-047 6 (Codex M2): own 15 m/s, the queue cars 25 and 80 m ahead at 8 m/s, the front one seen braking
-- at 2.2 m/s^2: the own track's model stopped short of the return point (tR huge) and gapOf read that as "free",
-- a 1-car plan with no return slot. Now "tout": a group pass or none, never the 1-car plan without a slot.
T.test("pass: plan - an unreachable return point behind a braking front car is no room (tout), no 1-car plan",
  function()
    local wide = setmetatable({trackRange = 2000, passReach = 2000}, {__index = STYLE})
    local S = traffic({car(1, 25, -1.75, 8), car(2, 80, -1.75, 8)})
    S.tracks[2].accel = -2.2
    local plan, why, info = PS.plan(S, WIN, wish(WIN, 15, 25), ego(15), wide)
    local g = plan and plan.gaps and plan.gaps[1] or info and info.gaps and info.gaps[1]
    io.write(string.format("pass: M2 braking front: plan %s why %s ids %s gap %s log %s\n", tostring(plan ~= nil),
      tostring(why), tostring(plan and #plan.ids), tostring(plan and plan.gap and plan.gap.front),
      tostring(g and g.why)))
    T.ok(not (plan and #plan.ids == 1 and plan.gap == nil), "no 1-car plan without a return slot")
    T.ok(not plan or #plan.ids == 2 or plan.gap ~= nil, "a group pass, a slot, or none")
  end)

-- 0.4.7 pass-047 3 (d2 (a) masking): a gap return that finish refuses (here "sret": passReach under its
-- return) let the group grow; with the group at its bound the skip was "queue". Now its own reason.
T.test("pass: plan - a gap return refused by finish, the group at its bound -> that reason, not \"queue\"",
  function()
    local list = {car(1, 25, -1.75, 16), car(2, 25 + 4.5 + 45, -1.75, 16)}
    for k = 1, 4 do list[#list + 1] = car(2 + k, 25 + 4.5 + 45 + 8 * k, -1.75, 16) end
    local wide = setmetatable({trackRange = 2000, passReach = 2000}, {__index = STYLE})
    local gp = PS.plan(traffic({list[1], list[2]}), WIN, wish(WIN, 16, 30), ego(16), wide)
    -- (0.4.7 pass-047 6d: the group pass of both first, the gap return its fallback)
    gp = gp and (gp.gap and gp or gp.alts and gp.alts[1])
    T.ok(gp and gp.gap and gp.gap.front == 2, "with the reach: the gap return")
    local reach = gp and gp.sRet - S0 - 5 or 0
    local short = setmetatable({trackRange = 2000, passReach = reach}, {__index = STYLE})
    local plan, why, info = PS.plan(traffic(list), WIN, wish(WIN, 16, 30), ego(16), short)
    io.write(string.format("pass: refused gap return: %s %s %s gapRef %s queue %s cars %s dRet %s bound %s, gaps %s\n",
      tostring(plan), tostring(why), tostring(info and info.sub), tostring(info and info.gapRef),
      tostring(info and info.queue), tostring(info and info.cars), tostring(info and info.dRet),
      tostring(info and info.bound), tostring(info and info.gaps and #info.gaps)))
    T.eq(plan, nil) T.eq(why, "horizon")
    T.eq(info and info.sub, "sret", "the gap return's own reason") T.eq(info and info.gapRef, 1, "gapRef")
    T.eq(info and info.queue, PS.MAX_CARS_MOVING, "the group's bound beside it")
    T.eq(info and info.gaps and info.gaps[1].why, "sret", "car 2's gap: refused sret")
    T.eq(info and info.gaps and info.gaps[1].id, 2, "car 2")
  end)

-- 0.4.3 C (Earth log 20261126_154044, ge 572-629): a standing queue of 4 in the own lane, its last car 0.7 m
-- off the lane's centre (class "parked"), the oncoming lane empty: MAX_CARS 3 refused it "queue" for good.
T.test("pass: plan - a standing queue of 4, the 4th parked 0.7 m off the lane centre -> one plan of 4 (oncoming)",
  function()
    local S = traffic({car(1, 25, -1.75, 0), car(2, 37.5, -1.75, 0), car(3, 50, -1.75, 0),
      parked(4, 62, -2.45)})
    for id = 1, 3 do T.eq(S.tracks[id].class, "stopped", "queue car " .. id .. " stopped") end
    T.eq(S.tracks[4].class, "parked", "the 4th parked")
    local plan, why, info = PS.plan(S, WIN, wish(WIN, 0, 25), ego(0), STYLE, {now = 0})
    T.ok(plan, "a plan: " .. tostring(why) .. " " .. tostring(info and info.sub))
    T.deepEq(plan and plan.ids, {1, 2, 3, 4}, "the whole queue, the lead first")
    T.eq(plan and plan.mode, "oncoming", "on the oncoming lane")
    T.near(plan and plan.sEnd or 0, 62 + 2.25 + STYLE.passGap + 50, 0.5, "sEnd beyond the parked car")
  end)

T.test("pass: plan - a standing queue of 9 -> horizon \"queue\" bound 8; a moving one of 6 -> bound 5; a creeping "
  .. "car in it -> bound 3", function()
  local list = {}
  for k = 0, 8 do list[#list + 1] = car(k + 1, 25 + 8 * k, -1.75, 0) end
  local wide = setmetatable({trackRange = 2000, passReach = 2000}, {__index = STYLE})
  local plan, why, info = PS.plan(traffic(list), WIN, wish(WIN, 0, 25), ego(0), wide, {now = 0})
  T.eq(plan, nil) T.eq(why, "horizon")
  T.eq(info and info.sub, "queue", "too long a queue")
  T.eq(info and info.bound, PS.MAX_CARS_STILL, "the standing bound") T.eq(PS.MAX_CARS_STILL, 8, "8")
  T.eq(info and info.cars, 8, "8 cars taken")
  -- eight standing: within the bound
  table.remove(list)
  plan, why, info = PS.plan(traffic(list), WIN, wish(WIN, 0, 25), ego(0), wide, {now = 0})
  T.ok(plan and #plan.ids == 8, "8 standing cars: one plan " .. tostring(why) .. " " .. tostring(info and info.sub))
  -- (0.4.7 pass-047 3: every car moving (>= TR.SLOW_V): MAX_CARS_MOVING 5; 0.4.6: a moving one of 4 -> bound 3)
  T.eq(PS.MAX_CARS_MOVING, 5, "5") T.eq(PS.MAX_CARS, 3, "3")
  local six = {}
  for k = 0, 5 do six[#six + 1] = car(k + 1, 25 + 8 * k, -1.75, 15) end
  plan, why, info = PS.plan(traffic(six), WIN, wish(WIN, 15, 25), ego(15), wide)
  T.eq(plan, nil) T.eq(why, "horizon")
  T.eq(info and info.sub, "queue") T.eq(info and info.bound, PS.MAX_CARS_MOVING, "moving: bound 5")
  T.eq(info and info.cars, 5, "5 cars")
  -- a creeping car (1.5 m/s < SLOW_V 2.5, over STILL_V) in the group: MAX_CARS 3
  local four = traffic({car(1, 25, -1.75, 15), car(2, 33, -1.75, 1.5), car(3, 41, -1.75, 15), car(5, 49, -1.75, 15)})
  T.ok(1.5 < TR.SLOW_V and 1.5 > TR.STILL_V, "creeping")
  plan, why, info = PS.plan(four, WIN, wish(WIN, 15, 25), ego(15), wide)
  T.eq(plan, nil) T.eq(why, "horizon")
  T.eq(info and info.sub, "queue") T.eq(info and info.bound, PS.MAX_CARS, "a creeping car: bound 3")
  T.eq(info and info.cars, 3, "3 cars")
end)

-- The probe -------------------------------------------------------------------------------------

T.test("pass: probe - two-way: the lead's body occupied over [sIn, sEnd] with passSideGap, the oncoming lane free",
  function()
  local _, plan = base()
  local obs = PS.probe(WIN, {s = S0, front = DIMS.front}, plan, {now = 3})
  T.ok(obs, "a probe")
  T.eq(obs.id, "pass:1", "id") T.eq(PS.trackOf(obs.id), 1, "trackOf") T.eq(obs.track, 1, "track")
  T.eq(obs.src, "pass", "src") T.eq(obs.retry, true, "retry") T.eq(obs.t, 3, "clock")
  T.deepEq(obs.members, {1}, "members")
  T.near(obs.d, plan.sIn - (S0 + DIMS.front), 1e-9, "d")
  local pb = obs.probe
  T.eq(pb.state, "done") T.eq(pb.own, true) T.eq(pb.long, false)
  T.near(pb.sFront, plan.sIn, 1e-9, "sFront") T.near(pb.sBack, plan.sEnd, 1e-9, "sBack")
  T.eq(#pb.runs, 1, "one run")
  -- the fearless style (passSideGap, 0.4.3 Q2): the lead's body (lat 1.75, hw 0.95) to the edge, the
  -- evader keeping passSideGap to it
  T.near(obs.margin, STYLE.passSideGap, 1e-9, "obs.margin = passSideGap") T.near(obs.margin, 0.35, 1e-9, "0.35")
  T.near(pb.runs[1].lo, 1.75 - 0.95, 1e-6, "from the lead's body") T.near(pb.runs[1].hi, 3.5, 1e-9, "to the edge")
  T.eq(cellAt(pb.cells, 1.75), "occ", "the lead's lane") T.eq(cellAt(pb.cells, 0.9), "occ", "the lead's body")
  T.eq(cellAt(pb.cells, 0.5), "free", "beside the divider: free")
  T.eq(cellAt(pb.cells, -1.75), "free", "the oncoming lane") T.eq(cellAt(pb.cells, -0.3), "free", "")
  T.eq(pb.cells[1].state, "unk") T.eq(pb.cells[#pb.cells].state, "unk")
  T.near(pb.hits[1], 1.75, 1e-6, "the hit at the lead")
  local gaps = EV.gaps(pb.cells, {hits = pb.hits})
  local cands = EV.candidates(gaps, {halfWidth = DIMS.halfWidth, hw = 3.5, hwL = 3.5, hwR = 3.5, lat0 = 0})
  T.ok(#cands > 0, "a candidate")
  for _, c in ipairs(cands) do T.ok(c.off < 0.8 - 0.35 - DIMS.halfWidth + 1e-6, "beside the lead's body " .. c.off) end
  T.eq(PS.trackOf("veh:1"), nil, "a parked id")
  -- a style without passSideGap: the lead's lane from the divider, evade MARGIN
  local plain = setmetatable({passSideGap = false}, {__index = STYLE})
  local S2 = traffic({car(1, 25, -1.75, 15)})
  local plan2 = PS.plan(S2, WIN, wish(WIN, 15, 25), ego(15), plain, {now = 0})
  T.ok(plan2 and plan2.passSideGap == nil, "no passSideGap in the plan")
  local pb2 = PS.probe(WIN, {s = S0, front = DIMS.front}, plan2, {now = 3})
  T.eq(pb2.margin, nil, "no obs.margin: evade MARGIN")
  pb2 = pb2.probe
  T.eq(#pb2.runs, 1, "one run")
  T.near(pb2.runs[1].lo, 0, 1e-9, "from the divider") T.near(pb2.runs[1].hi, 3.5, 1e-9, "to the edge")
  T.eq(cellAt(pb2.cells, 0.1), "occ", "beside the divider") T.eq(cellAt(pb2.cells, -0.3), "free", "")
  for _, c in ipairs(EV.candidates(EV.gaps(pb2.cells, {hits = pb2.hits}),
    {halfWidth = DIMS.halfWidth, hw = 3.5, hwL = 3.5, hwR = 3.5, lat0 = 0})) do
    T.ok(c.off < 0, "on the oncoming side " .. c.off)
  end
end)

T.test("pass: probe - own direction with two lanes: only the lead's side occupied", function()
  local C2 = centre({2, 0}, 3.5)
  local W2 = pathOf(zero, {2, 0})
  local S = traffic({car(1, 25, -1.75, 15)}, {centre = C2})
  local plan, why = PS.plan(S, W2, wish(W2, 15, 25), ego(15), STYLE)
  T.ok(plan, "a plan " .. tostring(why))
  T.eq(plan.mode, "lanes") T.eq(plan.need, nil, "no sight need")
  local ob = PS.probe(W2, ego(15), plan)
  local pb = ob.probe
  T.eq(#pb.runs, 1, "the lead's side only (one way)")
  -- (0.4.7 pass-047 1b: the body alone, the evader's own MARGIN to it once;
  -- sideGap on the run as well kept two side margins)
  T.near(pb.runs[1].lo, 1.75 - 0.95, 1e-6, "side projection (the body)")
  T.eq(ob.margin, nil, "the evader's MARGIN to it")
  T.eq(cellAt(pb.cells, 1.75), "occ") T.eq(cellAt(pb.cells, -1.75), "free", "the other own lane")
  T.eq(cellAt(pb.cells, 3.4), "free", "beyond the lead's side")
  -- 2 + 1: the oncoming lane is closed as well (no reservation for it)
  local C3 = centre({2, 1}, 5.25)
  local W3 = pathOf(zero, {2, 1}, 5.25)
  S = traffic({car(1, 25, -3.5, 15)}, {centre = C3, egoY = -3.5})
  plan, why = PS.plan(S, W3, wish(W3, 15, 25), ego(15, S0, 3.5), STYLE)
  T.ok(plan, "a plan " .. tostring(why))
  T.eq(plan.mode, "lanes")
  pb = PS.probe(W3, ego(15), plan).probe
  T.eq(#pb.runs, 2, "the lead and the oncoming lane")
  T.eq(cellAt(pb.cells, 3.5), "occ", "the lead") T.eq(cellAt(pb.cells, 0), "free", "the left own lane")
  T.eq(cellAt(pb.cells, -3.5), "occ", "the oncoming lane")
  local cands = EV.candidates(EV.gaps(pb.cells, {hits = pb.hits}),
    {halfWidth = DIMS.halfWidth, hw = 5.25, hwL = 5.25, hwR = 5.25, lat0 = 0})
  T.ok(#cands == 1 and abs(cands[1].off) < 1.5, "one candidate in the left own lane")
end)

-- 0.4.7 pass-047 1 (Earth log 20261129_160335, 141-149 s and 166-170 s): the evader refused "empty" by
-- 0.04-0.56 m (lo -1.44 = -(2.8 - 1.01 - 0.35) against hi -1.48 .. -2.00) where PS.fits had 0.275 m to
-- spare (room 3.195, need 2.92): the probe laid the lead's body at its lat on the own path (measured at the
-- lead's place) over [sIn, sEnd], so where the path's dev changed (the full line cutting a bend, a prep
-- line) the box moved with it. The Earth geometry: a gravel road of hw 2.8, the lead at d 1.38, width 1.97,
-- the own car's half width 1.01; the path at dev 1.16 at the lead (x 30), falling to 0.6 at x 140 (the pass
-- stretch x 110 .. 150, path s 160 .. 200).
local CN = env.require("fearless/cons")
local LN = env.require("fearless/line")
local EARTH_HW, EARTH_D, EARTH_HWID = 2.8, 1.38, 1.97 / 2
local EARTH_CAR = {front = 3.9, rear = 1.0, halfWidth = 1.01}
local function earthDev(x) return ramp(x, 60, 140, 1.16, 0.6) end
local function earthCase()
  local path = pathOf(earthDev, {1, 1}, EARTH_HW)
  local lead = {id = 1, s = 80, v = 10.8, hl = 2.5, hw = EARTH_HWID, lat = EARTH_D - earthDev(30), d = EARTH_D}
  local plan = {id = 1, ids = {1}, cars = {lead}, sIn = 160, sEnd = 200, mode = "oncoming", rhd = false,
    passSideGap = STYLE.passSideGap, sideGap = STYLE.sideGap, dLead = EARTH_D, laneHalf = 1.4}
  return path, plan
end

T.test("pass: probe - the lead's body stays at its route offset where the path's dev changes (Earth 0.4.6)", function()
  local path, plan = earthCase()
  local obs = PS.probe(path, {s = S0, front = EARTH_CAR.front}, plan, {now = 0})
  T.ok(obs, "a probe")
  local pb = obs.probe
  T.eq(#pb.runs, 1, "one run")
  -- at sIn (x 110): the lead's inner face 1.38 - 0.985 - dev on the path
  local dIn = earthDev(110)
  T.near(pb.runs[1].lo, EARTH_D - EARTH_HWID - dIn, 0.01, "the inner face at sIn " .. pb.runs[1].lo)
  T.near(obs.lat, EARTH_D - dIn, 0.01, "the lead's lat at sIn")
  T.near(pb.hits[1], obs.lat, 1e-9, "the hit at sIn")
  T.near(obs.leadD, EARTH_D, 1e-9, "leadD") T.near(obs.devIn, dIn, 0.01, "devIn")
  -- the footprint on the road (route lat = -y): the inner face 0.395 everywhere over [sIn, sEnd]
  local fp = EV.footprint(path, pb.sFront, pb.sBack, pb.runs)
  T.ok(#fp >= 8, "a quad per step " .. #fp)
  local latMin = huge
  for _, quad in ipairs(fp) do
    for _, q in ipairs(quad) do latMin = math.min(latMin, -q.y) end
  end
  T.near(latMin, EARTH_D - EARTH_HWID, 1e-3, "the inner face on the road " .. latMin)
  -- the same lead on a constant-dev path: one quad, as before
  local flat = pathOf(function() return 1.16 end, {1, 1}, EARTH_HW)
  local pb2 = PS.probe(flat, {s = S0, front = EARTH_CAR.front}, plan, {now = 0}).probe
  T.eq(pb2.runs[1].steps, nil, "no steps on a constant dev")
  T.near(pb2.runs[1].lo, EARTH_D - EARTH_HWID - 1.16, 1e-6, "the inner face on the path")
end)

-- 0.4.18 (log 20261206_005702 ge_t 362.7): the pass line's edge margin grows with the passing speed above 20 m/s
-- (0.02 m per m/s in 5 m/s steps, at most 0.4 m); without a speed and at or below 20 m/s it is the plain margin (the fit's).
T.test("pass: edge - speed-aware: +0.3 m at 36 m/s, unchanged without a speed and below 25 m/s", function()
  local base = PS.edge()
  T.near(base, 0.35, 1e-9, "the plain margin")
  T.near(PS.edge(nil), base, 1e-9, "no speed")
  T.near(PS.edge(10), base, 1e-9, "10 m/s")
  T.near(PS.edge(20), base, 1e-9, "20 m/s")
  T.near(PS.edge(24.9), base, 1e-9, "below the first 5 m/s step")
  T.near(PS.edge(25) - base, 0.1, 1e-9, "25 m/s: +0.1 m")
  T.near(PS.edge(36) - base, 0.3, 1e-9, "36 m/s: +0.3 m (the 35 m/s step)")
  T.near(PS.edge(100) - base, 0.4, 1e-9, "capped at +0.4 m")
end)

T.test("pass: probe -> cons - the Earth pass the fit accepts gets bounds, the lead's face as the fit's (0.4.6)",
  function()
  local path, plan = earthCase()
  -- the fit: room 3.195 >= need 2.92 (2 x 1.01 + 0.35 + 0.2 + 0.35)
  local fit, fi = PS.fits({pr = {hw = EARTH_HW, d = EARTH_D}, wid = 2 * EARTH_HWID}, EARTH_HW, EARTH_CAR.halfWidth,
    STYLE, false)
  T.eq(fit, true, "the fit") T.near(fi.room, 3.2, 0.01, "room " .. fi.room) T.near(fi.need, 2.92, 0.01, "need")
  local obs = PS.probe(path, {s = S0, front = EARTH_CAR.front}, plan, {now = 0})
  local pb = obs.probe
  local cons = CN.make(path, {id = obs.id, side = "left", sFront = pb.sFront, sBack = pb.sBack, runs = pb.runs,
    v = 12, margin = obs.margin, edge = obs.edge})
  T.ok(cons, "a constraint")
  -- the decision's samples on the raw route (the road's centre, s = x + 50)
  local pts = pathOf(zero, {1, 1}, EARTH_HW).pts
  local ok, lo, hi, info = CN.apply(pts, nil, nil, {cons}, EARTH_CAR, LN.TRACK_FLOOR)
  local fail = not ok and hi or {}
  T.eq(ok, true, "bounds, not " .. tostring(lo) .. ": hi " .. tostring(fail.hi) .. " face " .. tostring(fail.faceHi))
  if ok then
    local face, edge = EARTH_D - EARTH_HWID, -(EARTH_HW - EARTH_CAR.halfWidth - PS.edge())
    local gap = STYLE.passSideGap + EARTH_CAR.halfWidth + LN.TRACK_FLOOR
    local n = 0
    for i, p in ipairs(pts) do
      if p.s >= 160 and p.s <= 200 then
        n = n + 1
        T.near(hi[i], face - gap, 1e-3, "hi = the lead's face - gap at s " .. p.s)
        T.near(lo[i], edge, 1e-3, "lo = the edge bound at s " .. p.s)
      end
    end
    T.ok(n > 0, "samples beside the lead")
    -- the spare room is the fit's: room - need
    T.near(face - gap - edge, fi.room - fi.need, 0.02, "the fit's spare room")
  end
  T.eq(info and info.faceHi, nil, "no failing sample")
  -- a wider car (half 1.2, no fit): "empty", the info names the lead's face and the gap kept to it
  local wide = {front = 3.9, rear = 1.0, halfWidth = 1.2}
  T.eq((PS.fits({pr = {hw = EARTH_HW, d = EARTH_D}, wid = 2 * EARTH_HWID}, EARTH_HW, wide.halfWidth, STYLE,
    false)), false, "no fit")
  local ok2, why2, info2 = CN.apply(pathOf(zero, {1, 1}, EARTH_HW).pts, nil, nil, {cons}, wide, LN.TRACK_FLOOR)
  T.eq(ok2, false) T.eq(why2, "empty")
  T.near(info2.faceHi, EARTH_D - EARTH_HWID, 1e-3, "the lead's face " .. tostring(info2.faceHi))
  T.near(info2.gapHi, STYLE.passSideGap + 1.2 + LN.TRACK_FLOOR, 1e-9, "the gap")
  T.eq(info2.faceLo, nil, "lo: the corridor") T.ok(info2.x and info2.y, "the sample's place")
end)

-- Validation ------------------------------------------------------------------------------------

T.test("pass: validate - free road ok; the lead faster than planned or an oncoming car between -> conflict", function()
  local _, plan = base()
  local prof = wish(CAND, 15, 25)
  local ok, why, id, margin = PS.validate(traffic({car(1, 25, -1.75, 15)}), CAND, prof, ego(15), STYLE, 0,
    {plan = plan})
  T.eq(ok, true, "the planned lead: " .. tostring(why) .. " " .. tostring(id))
  T.eq(margin, huge, "no oncoming car")
  -- the lead accelerated to 18 m/s: it is beside the return (0.4.7, reserveTail 1 -> 0.5 s: at 20 m/s the own car
  -- is caught 0.5-1 s after the return, past the tail)
  ok, why, id = PS.validate(traffic({car(1, 25, -1.75, 18)}), CAND, prof, ego(15), STYLE, 0, {plan = plan})
  T.eq(ok, false) T.eq(why, "validate") T.eq(id, 1, "the lead")
  -- an oncoming car meets the pass on its lane
  ok, why, id = PS.validate(traffic({car(1, 25, -1.75, 15), car(5, 200, 1.75, -15)}), CAND, prof, ego(15), STYLE, 0,
    {plan = plan})
  T.eq(ok, false) T.eq(why, "validate") T.eq(id, 5, "the oncoming car")
  -- a far one: ok, its margin at the return's end
  local S = traffic({car(1, 25, -1.75, 15), car(7, 700, 1.75, -20)})
  T.eq(S.tracks[7].class, "oncoming")
  ok, why, id, margin = PS.validate(S, CAND, prof, ego(15), STYLE, 0, {plan = plan})
  T.eq(ok, true, tostring(why) .. " " .. tostring(id))
  T.ok(margin > 300 and margin < 450, "margin " .. margin)
  -- skip
  T.eq((PS.validate(traffic({car(1, 25, -1.75, 15), car(5, 200, 1.75, -15)}), CAND, prof, ego(15), STYLE, 0,
    {plan = plan, skip = {[5] = true}})), true, "skipped")
end)

-- 0.4.7 pass-047 (log): a reject's 5th value {t = the meeting time, lat = the grown lateral margin: the other
-- box's lat0 + latRate (t + age) + the pad} for the passAccept skip / passStep abort / watch records (vt / vlat);
-- the 4th (the margin) stays nil.
T.test("pass: validate - a reject returns the meeting time and the grown lateral margin (5th value)", function()
  local _, plan = base()
  local prof = wish(CAND, 15, 25)
  local ok, why, id, margin, vi = PS.validate(traffic({car(1, 25, -1.75, 15), car(5, 200, 1.75, -15)}), CAND, prof,
    ego(15), STYLE, 0, {plan = plan})
  T.eq(ok, false) T.eq(why, "validate") T.eq(id, 5, "the oncoming car")
  T.eq(margin, nil, "the 4th value stays nil")
  T.ok(type(vi) == "table" and vi.t and vi.t > 0 and vi.t < 20, "the meeting time " .. tostring(vi and vi.t))
  local lat = STYLE.guardLat0 + TR.UNC_LAT_RATE * (vi and vi.t or 0) + STYLE.oncomingGap
  T.ok(vi and vi.lat and abs(vi.lat - lat) < 1e-9, string.format("the grown lateral margin %s = guardLat0 + "
    .. "UNC_LAT_RATE t + oncomingGap %s", tostring(vi and vi.lat), tostring(lat)))
  local ok2, _, _, _, vi2 = PS.validate(traffic({car(1, 25, -1.75, 15)}), CAND, prof, ego(15), STYLE, 0, {plan = plan})
  T.eq(ok2, true) T.eq(vi2, nil, "none when accepted")
end)

-- 0.4.3 Q2: under way (opts.keep) a passSideGap plan sweeps the passed cars as observed (no guardLat0).
-- 0.4.3 Q2-c: at the start too, with passSideGap 0.35 as the pad (before: sideGap 0.5 + guardLat0 0.2, a
-- line 0.575 m from the lead's body failed the start's check); under way KEEP_SLACK less (0.25 m, a
-- hysteresis). A style without passSideGap keeps sideGap + guardLat0 at the start and sideGap under way.
T.test("pass: validate - the start clearance: a passSideGap plan's passed cars at passSideGap without guardLat0, "
  .. "KEEP_SLACK less under way", function()
  local _, plan = base()
  T.ok(plan and plan.passSideGap, "a passSideGap plan")
  local S = traffic({car(1, 25, -1.75, 15)})
  local K = pathOf(passDev(1.75, -0.7)) -- the body gap 2.45 - 0.95 - 0.925 = 0.575 m
  local prof = wish(K, 15, 25)
  T.eq((PS.validate(S, K, prof, ego(15), STYLE, 0, {plan = plan})), true, "the start's check: passSideGap")
  T.eq((PS.validate(S, K, prof, ego(15), STYLE, 0, {plan = plan, keep = true})), true, "under way")
  local plain = setmetatable({passSideGap = false}, {__index = STYLE})
  local plan2 = PS.plan(traffic({car(1, 25, -1.75, 15)}), WIN, wish(WIN, 15, 25), ego(15), plain, {now = 0})
  T.eq((PS.validate(S, K, prof, ego(15), plain, 0, {plan = plan2})), false, "no passSideGap: sideGap + guardLat0")
  T.eq((PS.validate(S, K, prof, ego(15), plain, 0, {plan = plan2, keep = true})), false, "no passSideGap: kept")
  local K3 = pathOf(passDev(1.75, -0.425)) -- 0.30 m: under passSideGap, over it less KEEP_SLACK
  T.eq((PS.validate(S, K3, wish(K3, 15, 25), ego(15), STYLE, 0, {plan = plan})), false, "the start: under passSideGap")
  T.eq((PS.validate(S, K3, wish(K3, 15, 25), ego(15), STYLE, 0, {plan = plan, keep = true})), true,
    "under way: the hysteresis")
  local K2 = pathOf(passDev(1.75, -0.3)) -- 0.175 m: under passSideGap less KEEP_SLACK
  T.eq((PS.validate(S, K2, wish(K2, 15, 25), ego(15), STYLE, 0, {plan = plan, keep = true})), false,
    "under way: refused")
end)

-- 0.4.3 Q2 review: a standing passed car (below TR.STILL_V) keeps sideGap 0.5 + guardLat0 0.2 under way too, no
-- hysteresis (before: under way without guardLat0, a 0.625 m body gap passed there and failed the start's check)
T.test("pass: validate - a standing passed car keeps sideGap + guardLat0 under way too", function()
  local _, plan = base()
  T.ok(plan and plan.passSideGap, "a passSideGap plan")
  local S = traffic({car(1, 80, -1.75, 0)})
  T.ok((S.tracks[1].speed or 0) < TR.STILL_V, "standing")
  local K = pathOf(passDev(1.75, -0.75)) -- the body gap 2.5 - 0.95 - 0.925 = 0.625 m
  local prof = wish(K, 15, 25)
  T.eq((PS.validate(S, K, prof, ego(15), STYLE, 0, {plan = plan})), false, "the start: sideGap + guardLat0")
  local ok, why, id = PS.validate(S, K, prof, ego(15), STYLE, 0, {plan = plan, keep = true})
  T.eq(ok, false, "under way: the same") T.eq(why, "validate") T.eq(id, 1, "the standing car")
  local K2 = pathOf(passDev(1.75, -0.875)) -- 0.75 m: over sideGap + guardLat0
  local prof2 = wish(K2, 15, 25)
  T.eq((PS.validate(S, K2, prof2, ego(15), STYLE, 0, {plan = plan})), true, "0.75 m: the start")
  T.eq((PS.validate(S, K2, prof2, ego(15), STYLE, 0, {plan = plan, keep = true})), true, "0.75 m: under way")
end)

T.test("pass: validate - a car behind in the start lane is not swept, one in the target lane is", function()
  local _, plan = base()
  local prof = wish(CAND, 15, 25)
  local S = traffic({car(1, 25, -1.75, 15), car(6, -15, -1.75, 30)})
  T.eq(S.tracks[6].class, "behind")
  T.eq((PS.validate(S, CAND, prof, ego(15), STYLE, 0, {plan = plan})), true, "behind in the start lane")
  -- own direction with two lanes: a faster car behind in the target lane
  local C2 = centre({2, 0}, 3.5)
  local W2, K2 = pathOf(zero, {2, 0}), pathOf(passDev(1.75, -1.75), {2, 0})
  local S2 = traffic({car(1, 25, -1.75, 15), car(8, -40, 1.75, 30)}, {centre = C2})
  T.eq(S2.tracks[8].class, "behind")
  local plan2 = PS.plan(S2, W2, wish(W2, 15, 25), ego(15), STYLE)
  T.ok(plan2 and plan2.mode == "lanes", "a lanes plan")
  local ok, why, id = PS.validate(S2, K2, wish(K2, 15, 25), ego(15), STYLE, 0, {plan = plan2})
  T.eq(ok, false) T.eq(why, "validate") T.eq(id, 8, "the faster one behind in the target lane")
  local S3 = traffic({car(1, 25, -1.75, 15), car(8, -40, 1.75, 10)}, {centre = C2})
  T.eq((PS.validate(S3, K2, wish(K2, 15, 25), ego(15), STYLE, 0, {plan = plan2})), true, "a slower one")
  -- a car ahead of the passed one in the start lane: the following bound's, not swept
  local S4 = traffic({car(1, 25, -1.75, 15), car(9, 200, -1.75, 15)})
  local plan4 = PS.plan(S4, WIN, wish(WIN, 15, 25), ego(15), STYLE)
  T.deepEq(plan4.ids, {1}, "not in the queue")
  T.eq((PS.validate(S4, CAND, prof, ego(15), STYLE, 0, {plan = plan4})), true, "ahead in the start lane")
end)

-- 0.4.8 Codex fix 2 (review of M2): own 31 m/s, a car behind in the target lane at 32 m/s with the centres 11 m
-- apart (bumpers ~6.5 m), the own car over in that lane ~0.3-1.9 s on. The start's second sweep shifted the car
-- REAR_T (16 m) ahead, already past the own car: both the plain and the shifted sweep were clear while the car
-- sat 5-6 m behind the own rear (under its 16 m headway). Now the footprint is stretched over the whole headway:
-- refused on it. Under way (opts.keep) the plain sweep alone, as before.
T.test("pass: validate - a closing car behind in the target lane, its REAR_T shift past the own car -> refused",
  function()
  local C2 = centre({2, 0}, 3.5)
  local W2 = pathOf(zero, {2, 0})
  -- (out into the target lane over x 0-30, back over 60-90: in it ~1-2 s at 31 m/s)
  local K2 = pathOf(function(x)
    if x < 45 then return ramp(x, 0, 30, 1.75, -1.75) end
    return ramp(x, 60, 90, -1.75, 1.75)
  end, {2, 0})
  local prof = SP.profile(K2, {aLat = SP.const(40), aBrake = SP.const(8), aAccel = SP.const(3), vMax = 31, v0 = 31,
    sStart = S0})
  local plan = PS.plan(traffic({car(1, 25, -1.75, 15), car(8, -40, 1.75, 30)}, {centre = C2}), W2,
    wish(W2, 15, 25), ego(15), STYLE)
  T.ok(plan and plan.mode == "lanes", "a lanes plan")
  local function at(dx) return traffic({car(8, 1.4 - 11 + dx, 1.75, 32)}, {centre = C2}) end
  local S = at(0)
  T.eq(S.tracks[8].class, "behind")
  -- (the hole: the plain sweep and the REAR_T-shifted one, the old start check, both clear)
  T.eq((PS.validate(S, K2, prof, ego(31), STYLE, 0, {plan = plan, keep = true})), true, "the plain sweep clear")
  T.eq((PS.validate(at(32 * PS.REAR_T), K2, prof, ego(31), STYLE, 0, {plan = plan, keep = true})), true,
    "the shifted sweep alone clear")
  local ok, why, id = PS.validate(S, K2, prof, ego(31), STYLE, 0, {plan = plan})
  io.write(string.format("pass: Codex fix 2 closing behind: ok %s why %s id %s\n", tostring(ok), tostring(why),
    tostring(id)))
  T.eq(ok, false, "the start refused") T.eq(why, "validate") T.eq(id, 8, "on the car behind")
end)

-- The way back ----------------------------------------------------------------------------------

-- The own car on the pass line at x 45 (just across the divider) at 20 m/s,
-- the lead at x 70 at 15 m/s (the plan's; the cases place it themselves:
-- at x 80 the bumper gap 29.05 m keeps the following bound, 28.32 m).
local function backCase(list)
  local sC = P.project(CAND, 45, -0.67, nil, 0).s
  local e = {s = sC, v = 20, dims = DIMS, lat = 1.75}
  local S = traffic({car(1, 70, -1.75, 15)}, {egoX = 45, egoY = 0.67})
  local plan = PS.plan(S, WIN, wish(WIN, 20, 25, 95), {s = 95, v = 20, dims = DIMS, lat = 1.75}, STYLE)
  return traffic(list, {egoX = 45, egoY = 0.67}), plan, e
end

T.test("pass: backTrack - the lead still ahead -> ok, sRet where the speeds match; beside -> not", function()
  local S, plan, e = backCase({car(1, 80, -1.75, 15)})
  T.ok(plan, "a plan")
  local ok, margin, sRet, info = PS.backTrack(S, CAND, e, plan, STYLE, 0)
  T.eq(ok, true, "ok " .. tostring(info.why) .. " " .. tostring(info.id))
  T.eq(margin, huge, "no oncoming car")
  -- g0 = (lead rear - 4) - front = 25.05: aNeed 0.5 -> BACK_A 4, (400 - 225) / 8 m to 15 m/s
  T.near(info.aNeed, 25 / (2 * 25.05), 0.05, "aNeed") T.eq(info.a, PS.BACK_A, "a")
  T.near(sRet, e.s + DIMS.front + 21.875, 1e-6, "sRet")
  T.near(info.tRet, 1.25, 1e-9, "tRet") T.near(info.vRet, 15, 1e-6, "vRet")
  T.ok(sRet <= (130 - 2.25 + 15 * 1.25) - 4 + 0.1, "behind the lead's rear - minGap then")
  T.near(info.caps[1][1], sRet - DIMS.front, 1e-9, "the cap from the rear axle") T.eq(info.caps[1][3], info.vRet)
  -- the lead beside the own front
  S = backCase({car(1, 47, -1.75, 15)})
  ok, margin, sRet, info = PS.backTrack(S, CAND, e, plan, STYLE, 0)
  T.eq(ok, false) T.eq(info.why, "alongside") T.eq(sRet, nil)
  -- too close for stopA: 8 m ahead at 20 vs 15 -> aNeed > 7 with stopA 1
  S = backCase({car(1, 70, -1.75, 15)})
  ok, _, _, info = PS.backTrack(S, CAND, e, plan, STYLE, 0, {stopA = 0.5})
  T.eq(ok, false) T.eq(info.why, "brake")
end)

T.test("pass: backTrack - a follower in the return gap or an oncoming car -> not ok", function()
  local S, plan, e = backCase({car(1, 80, -1.75, 15), car(2, 38, -1.75, 18)})
  T.eq(S.tracks[2].class, "behind")
  local ok, _, _, info = PS.backTrack(S, CAND, e, plan, STYLE, 0)
  T.eq(ok, false) T.eq(info.why, "follower") T.eq(info.id, 2)
  -- a slow follower far behind leaves the gap
  S = backCase({car(1, 80, -1.75, 15), car(2, 0, -1.75, 15)})
  T.eq((PS.backTrack(S, CAND, e, plan, STYLE, 0)), true, "a far follower")
  S = backCase({car(1, 80, -1.75, 15), car(5, 160, 1.75, -20)})
  ok, _, _, info = PS.backTrack(S, CAND, e, plan, STYLE, 0)
  T.eq(ok, false) T.eq(info.why, "validate") T.eq(info.id, 5, "the oncoming car")
end)

-- Codex 0.4.0 #4: the way back keeps the following bound to the lead (it
-- may brake at leadDecelMax 10) once back in its lane: at the speed match
-- the bumper gap is at least boundGap(15, 15) = 4 + 15 (0.25 + 0.1) +
-- 225 / 14 - 225 / 20 = 14.07 m (28.32 m at 20 m/s: the own car brakes to
-- 15 out on the pass line first, beside the lead's lane).
T.test("pass: backTrack - the following bound at the return: braking harder for it, none fits -> bound", function()
  local BOUND = 4 + 15 * 0.35 + 225 / 14 - 225 / 20
  -- Codex's case, the bumper gap ~19.2 m at 20 vs 15 (the own front's s on
  -- the ramp a little longer than x): the need 0.83 m/s^2, BACK_A 4 leaves
  -- 19.2 - 25 / 8 = 16.1 m >= 14.07 at the match: ok
  local S, plan, e = backCase({car(1, 70, -1.75, 15)})
  local ok, _, sRet, info = PS.backTrack(S, CAND, e, plan, STYLE, 0)
  T.eq(ok, true, "ok " .. tostring(info.why))
  local leadRear = P.project(CAND, 70, -1.75, nil, 0).s - 2.25
  T.ok(leadRear + 15 * info.tRet - sRet >= BOUND - 1e-6,
    string.format("the gap at the match %.2f >= the bound %.2f", leadRear + 15 * info.tRet - sRet, BOUND))
  -- 3 m closer (~16.2 m): BACK_A would leave ~13.1 m < 14.07 -> brakes harder, just to the bound
  S = backCase({car(1, 67, -1.75, 15)})
  ok, _, sRet, info = PS.backTrack(S, CAND, e, plan, STYLE, 0)
  T.eq(ok, true, "ok " .. tostring(info.why))
  T.ok(info.a > PS.BACK_A and info.a < PS.STOP_A, "harder than BACK_A: " .. info.a)
  leadRear = P.project(CAND, 67, -1.75, nil, 0).s - 2.25
  T.near(leadRear + 15 * info.tRet - sRet, BOUND, 1e-6, "the gap at the match = the bound")
  -- 5 m closer (~14.2 m): even stopA leaves ~12.5 m < 14.07 -> refused
  S = backCase({car(1, 65, -1.75, 15)})
  ok, _, sRet, info = PS.backTrack(S, CAND, e, plan, STYLE, 0)
  T.eq(ok, false) T.eq(info.why, "bound") T.eq(info.id, 1) T.eq(sRet, nil)
  T.near(info.need, BOUND, 1e-6, "the bound at the match")
  T.eq((PS.backTrack(S, CAND, e, plan, STYLE, 0, {now = true})), false, "nor back now")
end)

-- The own car at 28 m/s, the lead 110 m ahead at 15: braking at BACK_A to
-- the match keeps it out ~70 m; an oncoming car at x 300 is met before the
-- return then, not when the car returns now. (0.4.7, reserveTail 1 -> 0.5 s,
-- oncomingGap 1.0 -> 0.6 m: one at 0.4.6's x 320 no longer refuses the match)
T.test("pass: backTrack opts.now - the lead far ahead, the way to the speed match refused -> back now", function()
  local S, plan, e = backCase({car(1, 110, -1.75, 15), car(5, 300, 1.75, -20)})
  e.v = 28
  local ok, _, sRet, info = PS.backTrack(S, CAND, e, plan, STYLE, 0)
  T.eq(ok, false) T.eq(info.why, "validate") T.eq(info.id, 5)
  T.ok(info.aNeed <= PS.BACK_NOW_A, "a gentle need " .. tostring(info.aNeed))
  local ok2, _, s2, i2 = PS.backTrack(S, CAND, e, plan, STYLE, 0, {now = true})
  T.eq(ok2, true, "back now " .. tostring(i2.why)) T.eq(i2.now, true)
  T.near(s2, e.s + DIMS.front, 1e-9, "the return from the own front") T.eq(#i2.caps, 0, "no caps")
  T.ok(s2 < sRet, "sooner than the match")
  -- met during the return or the reserveTail after it -> refused as before. (0.4.6 T, reserveTail 2 -> 1 s: the
  -- own rear back at s1 ~2.7 s; the car at x 240 meets the own front at ~3.9 s, 1.2 s after it, in the own lane
  -- 1.6 m beside: now back now; at x 220 (~3.5 s, within the tail) refused. 0.4.7, reserveTail 1 -> 0.5 s: x 220
  -- is past the tail now, x 200 (~3.0 s) within it)
  S = backCase({car(1, 110, -1.75, 15), car(5, 200, 1.75, -20)})
  ok2, _, _, i2 = PS.backTrack(S, CAND, e, plan, STYLE, 0, {now = true})
  T.eq(ok2, false) T.eq(i2.why, "validate") T.eq(i2.now, nil)
  S = backCase({car(1, 110, -1.75, 15), car(5, 220, 1.75, -20)})
  ok2, _, _, i2 = PS.backTrack(S, CAND, e, plan, STYLE, 0, {now = true})
  T.eq(ok2, true, "met past the tail: back now " .. tostring(i2.why)) T.eq(i2.now, true)
  local S2 = setmetatable({reserveTail = 2}, {__index = STYLE})
  T.eq((PS.backTrack(S, CAND, e, plan, S2, 0, {now = true})), false, "(with 0.4.5's reserveTail 2 s: refused)")
  T.eq((PS.backTrack(S, CAND, e, plan, setmetatable({reserveTail = 1}, {__index = STYLE}), 0, {now = true})), false,
    "(with 0.4.6's reserveTail 1 s: refused)")
  -- Codex 0.4.0 #4, back now: in the lead's lane from now, so the bound
  -- at 28 vs 15 m/s (58.55 m) holds now: the lead 2 m closer (~57.3 m) -> no
  S = backCase({car(1, 108, -1.75, 15), car(5, 300, 1.75, -20)})
  ok2, _, _, i2 = PS.backTrack(S, CAND, e, plan, STYLE, 0, {now = true})
  T.ok(i2.aNeed <= PS.BACK_NOW_A, "still a gentle need " .. tostring(i2.aNeed))
  T.eq(ok2, false, "back now under the following bound") T.eq(i2.now, nil)
  -- opts.soft (fearless_vown after the divider, the root of the contact in
  -- "an oncoming car appears just after the divider"): the way to the match
  -- refused, the return now under the bound is the last resort -> ok, soft
  local m2
  ok2, m2, _, i2 = PS.backTrack(S, CAND, e, plan, STYLE, 0, {now = true, soft = true})
  T.eq(ok2, true, "soft: back now under the bound " .. tostring(i2.why)) T.eq(i2.now, true) T.eq(i2.soft, true)
  T.eq(m2, -huge, "soft: the least margin (only when (a) does not count)")
  T.ok(i2.need > i2.gap, string.format("under the bound: gap %.2f < %.2f", i2.gap, i2.need))
  -- Codex 0.4.0 #2: a car parked in the start lane between the own car and
  -- the lead (x 85): back now would meet it at ~22 m/s 34 m on (the
  -- following bound needs 70 m) -> refused; the sweep runs on the pass line
  S = backCase({car(1, 110, -1.75, 15), car(5, 300, 1.75, -20), parked(7, 85, -2.1)})
  T.eq(S.tracks[7].class, "parked")
  ok2, _, _, i2 = PS.backTrack(S, CAND, e, plan, STYLE, 0, {now = true})
  T.eq(ok2, false, "not back now past a parked car") T.eq(i2.now, nil)
  T.eq((PS.backTrack(S, CAND, e, plan, STYLE, 0, {now = true, soft = true})), false, "nor soft past it")
  -- the same car on the start lane classed crossing: refused as well
  S.tracks[7].class = "crossing"
  T.eq((PS.backTrack(S, CAND, e, plan, STYLE, 0, {now = true})), false, "a crossing car on the start lane")
  -- Codex 0.4.0 re-review #2: the same car with its centre off the lane
  -- (y -3.55) but its body into it: refused by the body, not the centre
  S = backCase({car(1, 110, -1.75, 15), car(5, 300, 1.75, -20), parked(7, 85, -3.55)})
  T.eq((PS.backTrack(S, CAND, e, plan, STYLE, 0, {now = true})), false, "not back now past a body in the lane")
  T.eq((PS.backTrack(S, CAND, e, plan, STYLE, 0, {now = true, soft = true})), false, "nor soft past the body")
  -- clear of the lane by more than the side gap (y -5.5): no matter
  S = backCase({car(1, 110, -1.75, 15), car(5, 300, 1.75, -20), parked(7, 85, -5.5)})
  T.eq((PS.backTrack(S, CAND, e, plan, STYLE, 0, {now = true})), true, "a parked car off the lane: back now")
  -- the parked car just ahead of the speed match (x 100, the lead far at
  -- x 140): the return meets it -> "ahead" (the way to the match on its own)
  e.v = 20
  S = backCase({car(1, 140, -1.75, 15), parked(7, 100, -2.1)})
  ok2, _, _, i2 = PS.backTrack(S, CAND, e, plan, STYLE, 0)
  T.eq(ok2, false, "a parked car ahead of the return") T.eq(i2.why, "ahead") T.eq(i2.id, 7)
  S = backCase({car(1, 140, -1.75, 15)})
  T.eq((PS.backTrack(S, CAND, e, plan, STYLE, 0)), true, "without it: back")
  e.v = 28
  -- the lead close (a need over BACK_NOW_A): no return now (0.4.8 A: the need is no gate now; the following bound,
  -- 58.55 m at 28 vs 15, refuses it without soft)
  S = backCase({car(1, 70, -1.75, 15), car(5, 300, 1.75, -20)})
  ok2, _, _, i2 = PS.backTrack(S, CAND, e, plan, STYLE, 0, {now = true})
  T.ok(i2.aNeed > PS.BACK_NOW_A, "a hard need " .. tostring(i2.aNeed)) T.eq(i2.now, nil)
end)

-- 0.4.8 fix A F1 (the customer's 23:15, d4 A3.1): a need over BACK_NOW_A but within stopA, the way to the match
-- refused by an oncoming car: with opts.soft (after the divider, the last resort under the following bound) the
-- return now behind the lead, braking at the need (at least BACK_A); without soft the bound still refuses it.
T.test("pass: backTrack opts.now - a hard need within stopA, soft -> back now at the need", function()
  local S, plan, e = backCase({car(1, 70, -1.75, 15), car(5, 240, 1.75, -20)})
  e.v = 28
  local ok, _, _, info = PS.backTrack(S, CAND, e, plan, STYLE, 0, {now = true})
  local okS, _, _, iS = PS.backTrack(S, CAND, e, plan, STYLE, 0, {soft = true})
  T.eq(okS, false, "the serial way (soft) meets the car at x 240") T.eq(iS.why, "validate") T.eq(iS.id, 5)
  T.ok(info.aNeed > PS.BACK_NOW_A and info.aNeed <= PS.STOP_A, "a hard need within stopA " .. tostring(info.aNeed))
  T.eq(ok, false, "not soft: under the following bound")
  local m2
  ok, m2, _, info = PS.backTrack(S, CAND, e, plan, STYLE, 0, {now = true, soft = true})
  T.eq(ok, true, "soft: back now " .. tostring(info.why) .. " " .. tostring(info.id))
  T.eq(info.now, true) T.eq(info.soft, true) T.eq(m2, -huge, "the last resort's margin")
  T.ok(info.a >= info.aNeed - 1e-9 and info.a <= PS.STOP_A, "braking at the need: " .. tostring(info.a))
  -- an oncoming car met during the return now: still refused
  S = backCase({car(1, 70, -1.75, 15), car(5, 160, 1.75, -20)})
  T.eq((PS.backTrack(S, CAND, e, plan, STYLE, 0, {now = true, soft = true})), false, "met during the return")
  -- (F2) opts.hard: the return now all the same, the car it meets in info (the last resort before a stop head-on)
  ok, m2, _, info = PS.backTrack(S, CAND, e, plan, STYLE, 0, {now = true, soft = true, hard = true})
  T.eq(ok, true, "hard: back now " .. tostring(info.why)) T.eq(info.now, true) T.eq(info.hard, true)
  T.eq(info.vid, 5, "the car met") T.eq(m2, -huge) T.eq(info.soft, true)
  -- the return gap still refuses it: a car parked in the start lane on the way
  S = backCase({car(1, 110, -1.75, 15), car(5, 160, 1.75, -20), parked(7, 85, -2.1)})
  T.eq((PS.backTrack(S, CAND, e, plan, STYLE, 0, {now = true, soft = true, hard = true})), false,
    "hard: not past a parked car in the start lane")
  -- (0.4.8 fix D, M1, Codex) a car straddling the divider (its body over the return's lane): no hard return
  S = backCase({car(1, 70, -1.75, 15), car(5, 160, 0.4, -20)})
  local okH, _, _, iH = PS.backTrack(S, CAND, e, plan, STYLE, 0, {now = true, soft = true, hard = true})
  T.eq(okH, false, "hard: not through a car over the divider") T.eq(iH.why, "validate") T.eq(iH.id, 5)
  T.eq(PS.offLane(plan, CAND, S.tracks[5], 0), false, "over the divider: not confined")
  S = backCase({car(1, 70, -1.75, 15), car(5, 160, 1.75, -20)})
  T.eq(PS.offLane(plan, CAND, S.tracks[5], 0), true, "in the oncoming lane: confined")
  T.eq(PS.offLane(plan, CAND, S.tracks[1], 0), false, "the lead: not")
end)

-- 0.4.8 fix A F3 (d4 A3.3): the own car standing behind the lead (out past the divider): the way back moves at a
-- crawl (BACK_CRAWL), not at v 0 (its track never reached the return: "validate" with no car)
T.test("pass: backTrack - standing behind the lead -> ok at a crawl", function()
  local S, plan, e = backCase({car(1, 80, -1.75, 15)})
  e.v = 0
  local ok, _, _, info = PS.backTrack(S, CAND, e, plan, STYLE, 0, {now = true, soft = true})
  T.eq(ok, true, "ok " .. tostring(info.why) .. " " .. tostring(info.id))
  T.ok(info.vRet >= PS.BACK_CRAWL, "returns at a crawl: " .. tostring(info.vRet))
  ok, _, _, info = PS.backTrack(S, CAND, e, plan, STYLE, 0)
  T.eq(ok, true, "without now / soft too " .. tostring(info.why) .. " " .. tostring(info.id))
end)

-- The choice and the drift ------------------------------------------------------------------------

T.test("pass: choose - a full margin goes on unlocked; else the larger feasible margin, locked", function()
  local c, lock = PS.choose({ok = true, margin = 40}, {ok = true, margin = 100}, STYLE)
  T.eq(c, "a") T.eq(lock, nil, "nothing locked")
  c, lock = PS.choose({ok = true, margin = 20}, {ok = true, margin = 50}, STYLE)
  T.eq(c, "b") T.eq(lock.choice, "b")
  -- locked: kept, also when (a) looks better later
  T.eq((PS.choose({ok = true, margin = 100}, {ok = false}, STYLE, lock)), "b", "the lock holds")
  c, lock = PS.choose({ok = true, margin = 20}, {ok = false}, STYLE)
  T.eq(c, "a") T.eq(lock.choice, "a", "(a) alone, locked")
  T.eq((PS.choose({ok = true, margin = 10}, {ok = true, margin = 10}, STYLE)), "b", "(a) below passMargin / 2")
  T.eq((PS.choose({ok = true, margin = 20}, {ok = true, margin = 20}, STYLE)), "a", "a tie: (a)")
  c, lock = PS.choose({ok = true, margin = 10}, {ok = false}, STYLE)
  T.eq(c, "none") T.eq(lock, nil)
  T.eq((PS.choose({ok = false, margin = huge}, {ok = false}, STYLE)), "none", "(a) in conflict")
  T.eq((PS.choose({ok = true, margin = huge}, {ok = false}, STYLE)), "a", "no oncoming car")
end)

T.test("pass: drift - a lead ahead of its prediction", function()
  local _, plan = base()
  T.near((PS.drift(plan, traffic({car(1, 28, -1.75, 15)}), WIN, 0)), 3, 1e-6, "3 m ahead")
  T.eq((PS.drift(plan, traffic({car(1, 22, -1.75, 15)}), WIN, 0)), 0, "behind: 0")
  T.eq((PS.drift(plan, traffic({}), WIN, 0)), 0, "gone")
  T.eq(#E.leaks(env), 0, "no leaked globals")
end)

-- (0.4.8 fix K D2) A passed car re-accelerating from a crawl (2.3 m/s^2 from 8 m/s, 15:56:20): its plan accel
-- (max(0, tr.accel) at plan time) is in the prediction, the speed capped at max(its v, the platoon's vL).
T.test("pass: drift - a passed car's plan accel is predicted, its speed capped at the platoon's vL", function()
  local _, plan = base()
  local s0 = plan.cars[1].s
  T.eq(plan.cars[1].a, 0, "a steady lead: a 0")
  plan.t, plan.vL = -2, 15
  plan.cars[1].v, plan.cars[1].a = 8, 2.3
  T.near((PS.drift(plan, traffic({car(1, 25 + 20.6, -1.75, 12.6)}), WIN, 0)), 0, 1e-6, "on its accel: no drift")
  plan.vL = 10
  local tc = 2 / 2.3
  local pred = 8 * tc + 0.5 * 2.3 * tc * tc + 10 * (2 - tc)
  T.near((PS.drift(plan, traffic({car(1, 25 + pred + 3, -1.75, 10)}), WIN, 0)), 3, 1e-6, "capped at vL: 3 m ahead")
  plan.cars[1].v, plan.cars[1].a = 17, 1
  T.near((PS.drift(plan, traffic({car(1, 25 + 34 + 1, -1.75, 17)}), WIN, 0)), 1, 1e-6, "above vL: its own v")
  plan.cars[1].a = nil
  plan.cars[1].v = 8
  T.near((PS.drift(plan, traffic({car(1, 25 + 16 + 4.6, -1.75, 12.6)}), WIN, 0)), 4.6, 1e-6, "no a: constant speed")
  T.near(s0, plan.cars[1].s, 0, "s kept")
end)

-- (0.4.8 N3) Gravel: the customer's drive 3 (Earth log 20261130_184805_2, ge_t 840.4, DIRT_DUSTY): the route
-- window's nodes as logged (win_dump, cm deltas; 645 m, a gentle bend at 150-300 m, a node kink at 470 m), the own
-- car at 22.9 m/s 10 m into it, a lead 47 m ahead. The learned limits there: lat est K0 0.57, brake est 0.456,
-- mu 0.68: the plan's 0.7 share is 2.66 / 2.13 m/s^2 (0.27 / 0.22 g), the pass's racing share on a loose
-- surface (fearless/grip raceFp: fearless_vown dirLimit's g.race) 5.34 / 4.27. Under the 0.7 share the wish
-- track crawls through the bends (the log's new track fields) and a lead even 5 m/s slower than the own car is
-- "horizon" tpass; with the racing share the log's lead (23.25 m/s, the own car at 22.9) is planned.
do
  local XS = {352289, 840, 882, 4745, 3363, 3362, 1135, 839, 1106, 2078, 1263, 1501, 1545, 7, 2414, 1500, 1500, 1500,
    1500, 1525, 2115, 2115, 2115, 2116, 2115, 2115, 2115}
  local YS = {-714524, -542, -569, -3060, -2242, -2246, -908, -807, -1199, -2560, -1677, -2088, -2150, -10, -2993,
    -2000, -2000, -1999, -2000, -1974, -1333, -1332, -1333, -1333, -1332, -1333, -1333}
  local GD = env.require("fearless/guard")
  local GRIP = env.require("fearless/grip")
  local MU_G = 0.68 * 9.81
  -- the plan's limits (m/s^2) for the share: "crawl" (lim.fp, 0.7) or "race" (GRIP.raceFp)
  local function limits(kind)
    local out = {}
    for dir, k in pairs({lat = GRIP.K0, brake = 0.456}) do
      local lim = {k = k, fp = 0.7, f = 0.7, surf = "DIRT_DUSTY"}
      out[dir] = (kind == "race" and GRIP.raceFp(lim, 1) or lim.fp) * k * MU_G
    end
    return out
  end
  local nodes, cen, x, y = {}, {}, 0, 0
  for i = 1, #XS do
    if i > 1 then x, y = x + XS[i] / 100, y + YS[i] / 100 end
    nodes[i] = {x = x, y = y, z = 0, hw = 3.8}
    cen[i] = {x = x, y = y, z = 0, hw = 3.8, lf = 1, lb = 1}
  end
  local GPATH = P.build(nodes, {})
  for _, p in ipairs(GPATH.pts) do p.dev, p.hw, p.lf, p.lb = 0, 3.8, 1, 1 end
  local GS0, GV0 = 10, 22.9
  local function gravelPlan(kind, vL)
    local lm = limits(kind)
    local prof = SP.profile(GPATH, {aLat = SP.const(lm.lat), aBrake = SP.const(lm.brake),
      -- (4 m/s^2: the log's wish rose from 22.9 to 31.1 m/s in 2 s on the pass's envelope)
      aAccel = SP.const(4), vMax = 45, v0 = GV0, sStart = GS0})
    local pl = P.pointAt(GPATH, GS0 + DIMS.front + 47 + 2.37)
    local function at(dt)
      return {id = 1, pos = {x = pl.x - pl.tx * vL * dt, y = pl.y - pl.ty * vL * dt, z = 0},
        vel = {x = pl.tx * vL, y = pl.ty * vL, z = 0}, dir = {x = pl.tx, y = pl.ty, z = 0}, len = 4.74, wid = 2.1,
        parked = false, damage = 0}
    end
    local S = TR.new(STYLE)
    TR.track(S, {at(0.1)}, -0.1)
    TR.track(S, {at(0)}, 0)
    local pe = P.pointAt(GPATH, GS0)
    TR.project(S, cen, {x = pe.x + 1.4 * pe.tx, y = pe.y + 1.4 * pe.ty, z = 0, halfLen = 2.3})
    TR.classify(S)
    local _, info = GD.egoTrack(GPATH, prof, GS0, GV0, DIMS, PS.MAX_T)
    return info, PS.plan(S, GPATH, prof, {s = GS0, v = GV0, dims = DIMS, lat = 0}, STYLE, {now = 0})
  end

  T.test("pass: plan N3 - the gravel window under the 0.7 share: a lead 5 m/s slower is horizon tpass, the track "
    .. "facts logged", function()
    T.near(limits("crawl").lat, 2.66, 0.01, "0.7 share lat") T.near(limits("crawl").brake, 2.13, 0.01, "brake")
    local info, plan, why, f = gravelPlan("crawl", 18)
    T.eq(plan, nil, "no plan")
    T.eq(why, "horizon") T.eq(f and f.sub, "tpass")
    -- the wish track: it stands at the window's end, its least speed in the bends well under the lead's
    T.ok(f and f.trkV == 0 and f.trkD and math.abs(f.trkD - (info.sOf(PS.MAX_T) - GS0)) < 1e-6,
      "the track's end logged: " .. tostring(f and f.trkD) .. " m at " .. tostring(f and f.trkV))
    T.ok(f and f.trkMin == 0, "its least speed (standing at the end): " .. tostring(f and f.trkMin))
    local vBend = huge
    for t = 0, 25, 0.5 do vBend = math.min(vBend, info.vOf(t)) end
    T.ok(vBend < 18, string.format("under the lead's 18 m/s in the bends at 0.27 g: %.1f m/s", vBend))
    io.write(string.format("pass N3 gravel 0.7 share: trkD %.0f m, trkV %.1f, least in the first 25 s %.1f m/s\n",
      f.trkD, f.trkV, vBend))
  end)

  T.test("pass: plan N3 - the gravel window with the racing share: the log's 23.25 m/s lead is planned", function()
    local lr = limits("race")
    T.near(lr.lat, 0.8 * MU_G, 0.01, "racing lat 0.8 mu g") T.near(lr.brake, 0.8 * 0.8 * MU_G, 0.01, "braking cut by k")
    for _, vL in ipairs({23.25, 19.9, 15, 11}) do
      local _, plan, why, f = gravelPlan("race", vL)
      T.ok(plan ~= nil, string.format("lead at %.1f: a plan (%s %s, trkMin %s)", vL, tostring(why),
        tostring(f and f.sub), tostring(f and f.trkMin)))
      if plan then
        io.write(string.format("pass N3 gravel racing share, lead %.1f m/s: tPass %.1f s, sRet %.0f m, vWish %.1f\n",
          vL, plan.tPass, plan.sRet - GS0, plan.vWish))
      end
    end
    -- (the 0.7 share: none at 19.9)
    local _, p20 = gravelPlan("crawl", 19.9)
    T.eq(p20, nil, "the 0.7 share: none at 19.9")
  end)

  T.test("pass: plan N3 - gain skips carry the track facts", function()
    local S = traffic({car(1, 25, -1.75, 15)})
    local plan, why, gain = PS.plan(S, WIN, wish(WIN, 15, 16), ego(15), STYLE)
    T.eq(plan, nil) T.eq(why, "gain")
    T.ok(gain and gain.trkD and gain.trkD > 0 and gain.trkV and gain.trkMin and gain.trkMinD, "track facts")
  end)
end

T.test("q132: a lost return at motorway speed clears the oncoming lane above the lead's speed", function()
  local H = require("ge_drive")
  local FT = require("fake_traffic")
  local FC = require("fake_car")
  local game = H.newGame({segments = {{len = 3000}}, car = {speed = 50, x = 1.75}, setup = function(g)
    for i = 1, #g.names - 1 do
      local a, b = g.names[i], g.names[i + 1]
      local edge = {drivability = 1, oneWay = false, lanes = "-+", inNode = a, outNode = b}
      g.mapNodes[a].links[b], g.mapNodes[b].links[a] = edge, edge
    end
  end})
  local line, back = {}, {}
  for i, name in ipairs(game.names) do
    local p = game.mapNodes[name].pos
    line[i] = {p.x, p.y, p.z}
    back[#game.names + 1 - i] = line[i]
  end
  local F = FT.install(game, {
    {id = 801, path = line, s0 = 150, speed = 25, offset = 1.75, len = 4.5, wid = 1.9},
    {id = 802, path = line, s0 = 169.5, speed = 39, offset = 1.75, len = 4.5, wid = 1.9},
    {id = 901, path = back, s0 = 3000 - 795, speed = 23, offset = 1.75, len = 4.5, wid = 1.9},
  })
  H.startOwn(game)
  local from = #game.events + 1
  local change, minOut, metInLane, hit = nil, huge, nil, nil
  for _ = 1, 900 do
    H.step(game)
    local car = game.car
    local own = {x = car.x - 0.14 * cos(car.th), y = car.y - 0.14 * math.sin(car.th),
      yaw = car.th, hl = 2.3, hw = DIMS.halfWidth}
    local boxes = FT.boxes(F)
    local ps = H.vown(game).debugState().pass
    local leadDist = boxes[801].y - own.y
    if not change and ps and ps.crossed and leadDist < 78 then
      change = {v = FC.speed(car), lead = leadDist, front = ps.plan.gap and ps.plan.gap.front}
      -- Close the planned exit with an earlier meeting and a 15 m bumper gap in the queue.
      FT.respawn(F, 901, 3000 - (own.y + 450))
      FT.respawn(F, 802, boxes[801].y + 19.5)
    end
    hit = hit or FT.touching(F, own)[1]
    if change then
      local inLane = own.x > abs(cos(own.yaw)) * own.hl + abs(math.sin(own.yaw)) * own.hw
      if not inLane then minOut = math.min(minOut, FC.speed(car)) end
      if boxes[901].y <= own.y then
        metInLane = inLane
        break
      end
    end
  end
  local returned
  for _, e in ipairs(H.events(game, "pass", from)) do
    local p = e.rec
    if p.id == 801 and p.phase == "back" then returned = returned or p end
  end
  T.ok(change and change.front == 802 and change.v >= 48 and change.lead > 4.6,
    "the planned gap was cut off at motorway speed while still behind the lead")
  T.ok(returned and returned.v >= 25, "the pass returned before falling below the lead's speed")
  T.ok(minOut >= 25 and minOut < huge, "speed while in the oncoming lane: " .. minOut)
  T.eq(metInLane, true, "in the own lane when the oncoming car passed")
  T.eq(hit, nil, "no contact")
end)
