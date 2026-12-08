-- fearless/lanepick (q115): the lane choice on a one-way carriageway, and the own driver's lane driving closed
-- loop (fearless_main with the real vehicle side on the fake car, scripted traffic; every frame checks the
-- bodies). LANE_TRACE=1 prints each run's course.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local FT, R, FC = require("fake_traffic"), require("fake_rays"), require("fake_car")
local H = require("ge_drive")
local newGame, step, events, startOwn, vown = H.newGame, H.step, H.events, H.startOwn, H.vown
local LP = E.newEnv({}).require("fearless/lanepick")

local abs, min, max = math.abs, math.min, math.max

local ROAD = {n = 2, w = 4}
local function ego(d, v) return {d = d, v = v, hl = 2.3, hw = 0.95} end
local function car(id, ds, d, v) return {id = id, ds = ds, d = d, v = v, hl = 2.4, hw = 0.95} end

-- The choice run for t s with the cars moving and the own car sliding to its lane; returns P and the changes.
local function drive(road, e, cars, t, each)
  local P, log = LP.new(), {}
  for k = 0, t * 10 do
    if each then each(k / 10, e, cars) end
    local out = LP.step(P, e, road, cars, k / 10)
    if out == "go" or out == "back" then log[#log + 1] = out .. P.i end
    local dd = P.c - e.d
    e.d = e.d + max(-0.25, min(0.25, dd))
    for _, q in ipairs(cars) do q.ds = q.ds + (q.v - e.v) * 0.1 end
  end
  return P, log
end

T.test("lanepick: alone it stays, a slow car ahead moves it over, either side", function()
  local P, log = drive(ROAD, ego(1.5, 25), {}, 3)
  T.eq(P.i, 2, "the nearest lane") T.eq(#log, 0, "no change") T.eq(P.clear, true, "clear")
  for _, i in ipairs({1, 2}) do
    local d = i == 1 and -2 or 2
    P, log = drive(ROAD, ego(d, 25), {car("a", 100, d, 12)}, 5)
    T.deepEq(log, {"go" .. 3 - i}, "one change from lane " .. i)
    T.eq(P.i, 3 - i, "in the other lane")
  end
end)

T.test("lanepick: 70 m/s, a car at 15 m/s: the change at least 2.5 s of closing ahead", function()
  local at
  drive(ROAD, ego(2, 70), {car("a", 600, 2, 15)}, 6, function(_, e, cars)
    if not at and abs(e.d - 2) > 0.1 then at = cars[1].ds end
  end)
  T.ok(at and at > 2.5 * 55, "started at " .. tostring(at))
end)

T.test("lanepick: a faster car from behind in the target lane is let by first", function()
  local e, cars = ego(2, 15), {car("a", 14, 2, 15), car("b", -25, -2, 30)}
  local hit, over
  drive(ROAD, e, cars, 8, function(_, x, q)
    for _, b in ipairs(q) do hit = hit or (abs(b.ds) < 4.7 and abs(b.d - x.d) < 1.9) end
    if not over and x.d < 0.1 then over = q[2].ds end -- (the bodies beside each other from here on)
  end)
  T.ok(not hit and over and over > 4.7, "the fast car past before the bodies would be beside it: " .. tostring(over))
end)

T.test("lanepick: side by side blockers: no change, counted as stuck; their car is the lead", function()
  local e = ego(2, 15)
  local P, log = drive(ROAD, e, {car("a", 14, 2, 15), car("b", 14.5, -2, 15.3)}, 20)
  T.eq(#log, 0, "no flapping: " .. table.concat(log, " "))
  T.ok(P.stuck and P.stuck < 1, "stuck")
  T.eq(LP.lead(P, e, ROAD, car("a", 14, 2, 15)), "hold", "the own lane's car")
  T.eq(LP.lead(P, e, ROAD, car("b", 14, -2, 15)), "skip", "not the other lane's")
end)

T.test("lanepick: a car in the own way that brakes hard is a lead although a way through is clear (q115)", function()
  local function lead(brake, ds, d)
    local e, a = ego(2, 30), car("a", ds or 60, d or 2, 20)
    a.brake = brake
    local P = LP.new()
    LP.step(P, e, ROAD, {a}, 0)
    T.eq(P.clear, true, "a way through")
    return LP.lead(P, e, ROAD, a)
  end
  T.eq(lead(0), "skip", "not braking")
  T.eq(lead(7), "hold", "braking at 7")
  T.eq(lead(2), "skip", "braking softly")
  T.eq(lead(7, 60, -2), "skip", "braking in the other lane")
end)

T.test("lanepick: every change needs the lanes to go on, an urgent one too; the way back off the shoulder not", function()
  local function run(urgent, may)
    local e = ego(2, 30)
    e.may = function(_, u) if may == "bend" then return u end return false end
    local P, log = LP.new(), {}
    local cars = {car("a", urgent and 42 or 120, 2, 20)}
    for k = 0, 30 do
      local out = LP.step(P, e, ROAD, cars, k / 10)
      if out == "go" or out == "back" then log[#log + 1] = out .. P.i end
      cars[1].ds = cars[1].ds + (cars[1].v - e.v) * 0.1
    end
    return #log
  end
  T.eq(run(true), 0, "urgent, the road changes: no change")
  T.eq(run(false), 0, "not urgent, the road changes: no change")
  T.eq(run(true, "bend"), 1, "urgent: a bend does not stop it")
  T.eq(run(false, "bend"), 0, "not urgent: a bend does")
end)

T.test("lanepick: three lanes, the far one free: over the middle one", function()
  local road = {n = 3, w = 3.6}
  local P, log = drive(road, ego(3.6, 25), {car("a", 90, 3.6, 10), car("b", 110, 0, 10)}, 10)
  T.deepEq(log, {"go2", "go1"}, "two changes: " .. table.concat(log, " "))
  T.eq(P.i, 1, "the left lane")
end)

T.test("lanepick: the lane count changes: the lane nearest the old one's place", function()
  local P = LP.new()
  LP.step(P, ego(2, 25), ROAD, {}, 0)
  T.eq(LP.step(P, ego(2, 25), {n = 3, w = 4}, {}, 0.1), "lanes", "3 lanes")
  T.ok(P.i == 2 or P.i == 3, "beside the old place")
  LP.step(P, ego(4, 25), {n = 3, w = 4}, {}, 0.2)
end)

T.test("lanepick: the shoulder only when the lanes are blocked, with room to come back", function()
  local function run(s, cars)
    local e = ego(2, 70)
    local P, log = LP.new(), {}
    for k = 0, 60 do
      local road = {n = 2, w = 4, sh = {i = 3, c = 5.6, s = s - 7 * k}}
      local out = LP.step(P, e, road, cars, k / 10)
      if out == "go" or out == "back" then log[#log + 1] = out .. P.i end
      e.d = e.d + max(-0.25, min(0.25, P.c - e.d))
      for _, q in ipairs(cars) do q.ds = q.ds + (q.v - e.v) * 0.1 end
    end
    return table.concat(log, " ")
  end
  T.eq(run(900, {car("a", 250, 2, 15)}), "go1", "one lane free: no shoulder")
  T.eq(run(900, {car("a", 250, 2, 15), car("b", 260, -2, 12)}), "go3 go2", "both blocked: out and back")
  T.ok(not run(300, {car("a", 250, 2, 15), car("b", 260, -2, 12)}):find("go3"), "the shoulder ends too soon")
end)

-- Closed loop ---------------------------------------------------------------------------------------------

-- o = {v (own speed), hw, lanes, rhd, cars = {{y ahead, x (right +), speed}}, shoulder (paved to this x), t (s at
-- most), car (fake_car options), len, ground}. r: hit, past (s until ahead of every car), vMin, side (least side
-- gap while beside a car), xMin, xMax, changes, dmax (hardest slowing over 0.5 s, m/s^2), v (at the end).
local function run(o)
  local side = o.rhd and -1 or 1
  local opts = {speed = o.v, x = (o.x or 2) * side}
  for k, x in pairs(o.car or {}) do opts[k] = x end
  opts.world = o.ground and R.newWorld({ground = o.ground}) or nil
  local game = newGame({segments = {{len = o.len or 3000}}, car = opts, setup = function(g)
    for _, n in pairs(g.mapNodes) do n.radius = o.hw or 4 end
    for i = 1, #g.names - 1 do
      local a, b = g.names[i], g.names[i + 1]
      local y = g.mapNodes[a].pos.y
      local lanes = type(o.lanes) == "function" and o.lanes(y, g.mapNodes[a]) or o.lanes or "++"
      g.mapNodes[b].links[a] = {drivability = 1, oneWay = true, lanes = lanes, inNode = a, outNode = b}
    end
    local ge = g.genv
    if o.rhd then ge.map.getRoadRules = function() return {rightHandDrive = true} end end
    if o.shoulder then
      local tb = {getMaterialIdxWs = function(_, p) return p.x * side <= o.shoulder and 0 or 1 end,
        getMaterial = function(_, i) return {getGroundmodelName = function() return i == 0 and "ASPHALT" or "GRASS" end} end}
      rawset(ge, "scenetree", {findClassObjects = function() return {"tb"} end, findObject = function() return tb end})
      rawset(ge, "core_terrain", {getTerrainHeight = function() return 0 end})
      ge.be.getSurfaceHeightBelow = function() return 0 end
      local gp = {}
      ge.map.getGraphpath = function() return gp end
      ge.map.findClosestRoad = function(p) return W.findBestRoad(g, p, W.vec3(0, 1, 0)) end
    end
  end})
  local line = {}
  for i, n in ipairs(game.names) do
    local p = game.mapNodes[n].pos
    line[i] = {p.x, p.y, p.z}
  end
  local cars = {}
  for i, q in ipairs(o.cars) do
    cars[i] = {id = 600 + i, path = line, s0 = q[1], speed = q[3], offset = q[2] * side, len = 4.8, wid = 1.95}
  end
  local F = FT.install(game, cars, {rhd = o.rhd})
  startOwn(game)
  local r = {game = game, vMin = 999, side = 99, xMin = 99, xMax = -99, dmax = 0, t0 = game.t}
  local hist, nextT = {}, game.t
  while game.t - r.t0 < (o.t or 30) do
    step(game)
    local c = game.car
    local v = FC.speed(c)
    local box = {x = c.x, y = c.y - 0.14, yaw = c.th, hl = 2.3, hw = 0.925}
    if #FT.touching(F, box) > 0 then r.hit = r.hit or game.t - r.t0 end
    -- (the start's way onto the line and into the lane left out)
    if game.t - r.t0 > 1.5 and vown(game).debugState().lineNow == "lane" then
      r.vLane = r.vLane or v
      r.vMin = min(r.vMin, v)
    end
    r.xMin, r.xMax = min(r.xMin, c.x * side), max(r.xMax, c.x * side)
    local ahead = true
    for _, b in pairs(FT.boxes(F)) do
      if abs(b.y - box.y) < b.hl + box.hl then r.side = min(r.side, abs(b.x - box.x) - b.hw - box.hw) end
      if c.y < b.y + 10 then ahead = false end
    end
    hist[#hist + 1] = {t = game.t, v = v}
    while hist[1].t < game.t - 0.5 do table.remove(hist, 1) end
    if game.t - hist[1].t > 0.4 then r.dmax = max(r.dmax, (hist[1].v - v) / (game.t - hist[1].t)) end
    local now = os.getenv("LANE_TRACE") and vown(game).debugState()
    local sig = now and now.lanePick and tostring(now.lanePick.i) .. tostring(now.lanePick.why) .. tostring(now.lanePick.clear) .. tostring(now.lead and now.lead.id) .. tostring(now.vehBrake and now.vehBrake.id)
    if now and (game.t >= nextT or sig ~= r.sig) then
      nextT, r.sig = game.t + 0.5, sig
      local st = now
      local L, o2 = st.lanePick, {}
      for id, b in pairs(FT.boxes(F)) do o2[#o2 + 1] = string.format("%d:%.0f/%.1f", id, b.y - c.y, b.x) end
      table.sort(o2)
      print(string.format("%5.1f v%5.1f x%6.2f y%5.0f %s lane %s<-%s %s clear %s lead %s lim %s vb %s sh %s %s | %s", game.t - r.t0, v, c.x, c.y,
        tostring(st.lineNow), tostring(L and L.i), tostring(L and L.from), tostring(L and L.why), tostring(L and L.clear),
        tostring(st.lead and st.lead.id), tostring(st.comfortV and math.floor(st.comfortV)), tostring(st.vehBrake and st.vehBrake.id),
        tostring(st.laneRoad and st.laneRoad.sh and string.format("%.1f+%.0f", st.laneRoad.sh.c, st.laneRoad.sh.s)), tostring(st.lastLim or (st.plan and st.plan.lim)), table.concat(o2, " ")))
    end
    if ahead then r.past = game.t - r.t0 break end
    if r.hit then break end
  end
  r.v = FC.speed(game.car)
  r.lane, r.passes = {}, 0
  for _, e in ipairs(events(game, "lane")) do r.lane[#r.lane + 1] = e.rec end
  for _, e in ipairs(events(game, "pass")) do if e.rec.phase == "start" then r.passes = r.passes + 1 end end
  local go = {}
  for _, e in ipairs(r.lane) do if e.phase == "go" or e.phase == "back" then go[#go + 1] = e.phase .. e.to end end
  r.changes = #go
  print(string.format("lanes %s: past %s s, v %.1f -> min %.1f -> %.1f, hardest slowing %.1f, side gap %.2f, x %.2f .. %.2f, contact %s, %s, passes %d",
    o.name, r.past and string.format("%.1f", r.past) or "-", r.vLane or 0, r.vMin, r.v, r.dmax, r.side, r.xMin, r.xMax, tostring(r.hit), table.concat(go, " "), r.passes))
  return r
end

-- past without contact, the body on the map's width (or the shoulder)
local function good(r, name, wide)
  T.eq(r.hit, nil, name .. ": no contact")
  T.ok(r.past, name .. ": past every car")
  T.ok(r.xMin - 0.925 >= -4, name .. ": never past the median side: " .. r.xMin)
  T.ok(r.xMax + 0.925 <= (wide or 4), name .. ": within the road: " .. r.xMax)
end

for _, rhd in ipairs({false, true}) do
  T.test("own driver, one-way lanes: staggered cars at 12-20 m/s in both lanes -> through them all, rhd " .. tostring(rhd), function()
    local r = run({name = "weave" .. (rhd and " rhd" or ""), v = 22, rhd = rhd, t = 60,
      cars = {{60, 2, 14}, {105, -2, 12}, {150, 2, 15}, {210, -2, 18}, {255, 2, 20}}})
    good(r, "weave")
    T.ok(r.changes >= 2, "changes")
  end)
end

T.test("own driver, one-way lanes: a slow car ahead, the next lane free -> past without slowing", function()
  local r = run({name = "slow car", v = 25, cars = {{120, 2, 12}}})
  good(r, "slow car")
  T.ok(r.vMin > 23.5, "the speed kept: " .. r.vMin)
  T.eq(r.passes, 0, "no pass")
end)

T.test("own driver, one-way lanes: a fast car from behind in the next lane goes first", function()
  local r = run({name = "fast from behind", v = 15, t = 40, cars = {{30, 2, 15}, {-40, -2, function(t) return t < 12 and 24 or 40 end}}})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.changes >= 1 and r.game.car.y > 0, "then out")
end)

T.test("own driver, one-way lanes: blockers side by side -> follows, no flapping", function()
  local r = run({name = "side by side", v = 20, t = 25, cars = {{60, 2, 15}, {61, -2, 15.2}}})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.changes <= 2, "changes: " .. r.changes)
end)

T.test("own driver, one-way lanes: leads that speed up 11 -> 27 m/s (the log's)", function()
  local function up(t) return min(27, 11 + max(0, t - 6) * 1.5) end
  local r = run({name = "speeding up", v = 22, t = 60, cars = {{60, 2, up}, {95, -2, up}}})
  good(r, "speeding up")
end)

local FAST = {powerAccel = 260, drag = 0.00016}
T.test("own driver, one-way lanes: 70 m/s, one car in the right lane -> past on the left without slowing", function()
  local r = run({name = "70, one car", v = 70, car = FAST, cars = {{1100, 2, 15}}, t = 30, len = 5000})
  good(r, "70, one car")
  T.ok(r.vMin > 66, "the speed kept: " .. r.vMin)
end)

T.test("own driver, one-way lanes: 70 m/s, both lanes blocked, a paved outer shoulder -> past on it", function()
  for _, rhd in ipairs({false, true}) do
    local r = run({name = "70, shoulder" .. (rhd and " rhd" or ""), v = 70, rhd = rhd, car = FAST, shoulder = 7,
      cars = {{1100, 2, 15}, {1110, -2, 12}, {1120, 2, 18}}, t = 40, len = 5000})
    good(r, "70, shoulder", 7)
    T.ok(r.vMin > 55, "not much speed lost: " .. r.vMin)
  end
end)

T.test("own driver, one-way lanes: 70 m/s, both lanes blocked, no shoulder -> brakes, no contact", function()
  local r = run({name = "70, blocked", v = 70, car = FAST, cars = {{1150, 2, 15}, {1152, -2, 15}}, t = 35, len = 5000})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.xMax + 0.925 <= 4 and r.xMin - 0.925 >= -4, "on the lanes")
end)

T.test("own driver, one-way lanes: 2 -> 1 -> 2 lanes and an unknown stretch", function()
  local r = run({name = "lane counts", v = 25, t = 60, len = 3000, cars = {{100, 2, 12}, {420, 2, 14}},
    lanes = function(y, n)
      if y > 300 and y < 420 then n.radius = 2.2 return "+" end
      return (y < 600 or y > 660) and "++" or nil
    end})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.past, "past both")
end)
T.test("own driver, one-way lanes: 70 m/s, a third lane begins and ends -> no slowing", function()
  local r = run({name = "70, third lane", v = 70, car = FAST, t = 30, len = 5000, cars = {{1100, 2, 15}},
    lanes = function(y, n)
      if y > 900 and y < 1250 then n.radius = 6 return "+++" end
      return "++"
    end})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.past and r.vMin > r.vLane - 3, "the speed kept: " .. r.vMin)
end)
