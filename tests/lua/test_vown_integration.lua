-- The own driver in traffic end to end (docs/v0.4-traffic-plan.md 5
-- "Integraatio", 10.14; 0.4.0 subtask 10.6 part C): fearless_main with the
-- real vehicle side on the fake car, lane counts on the fake map's edges and
-- scripted cars (tests/lua/fake_traffic.lua) of every class at once - a
-- slower lead to pass, oncoming cars, parked cars, a car behind, cars
-- crossing at two junctions - and the run must reach its goal with no
-- contact. Then a load case: 20 cars within 400 m, veh_ms (the lead, guard,
-- crossing, pass and lane rounds' time) measured per traffic round.
local T = require("testlib")
local FC = require("fake_car")
local FT = require("fake_traffic")
local W = require("fake_world")
local H = require("ge_drive")
local vown, newGame, step, events, trail, startOwn, geState =
  H.vown, H.newGame, H.step, H.events, H.trail, H.startOwn, H.geState

local abs, min, max, cos, sin, huge, pi = math.abs, math.min, math.max, math.cos, math.sin, math.huge, math.pi

-- The own body (fake_car: 2.16 m ahead of the CG, 2.44 m behind it).
local OWN_HL, OWN_HW, OWN_OFF, OWN_FRONT = 2.3, 0.925, -0.14, 2.16
local function ownBox(game)
  local c = game.car
  return {x = c.x + cos(c.th) * OWN_OFF, y = c.y + sin(c.th) * OWN_OFF, yaw = c.th, hl = OWN_HL, hw = OWN_HW}
end

-- The gap (m) between two boxes along the axis that separates them most
-- (a lower bound of their distance; <= 0 when they overlap).
local function boxGap(a, b)
  local function ext(bx, ux, uy)
    return bx.hl * abs(cos(bx.yaw) * ux + sin(bx.yaw) * uy) + bx.hw * abs(-sin(bx.yaw) * ux + cos(bx.yaw) * uy)
  end
  local dx, dy, best = b.x - a.x, b.y - a.y, -huge
  for _, yaw in ipairs({a.yaw, a.yaw + pi / 2, b.yaw, b.yaw + pi / 2}) do
    local ux, uy = cos(yaw), sin(yaw)
    best = max(best, abs(dx * ux + dy * uy) - ext(a, ux, uy) - ext(b, ux, uy))
  end
  return best
end

local function laneTrack(g, lanes)
  local names = g.names
  for i = 1, #names - 1 do
    local a, b = names[i], names[i + 1]
    local edge = {drivability = 1, oneWay = false, lanes = lanes, inNode = a, outNode = b}
    g.mapNodes[a].links[b], g.mapNodes[b].links[a] = edge, edge
  end
end

-- A side road east off the route's node at y (5 m nodes from the start):
-- the route's node gets a third link (a junction).
local function sideRoad(g, name, y)
  local n = g.names[math.floor(y / 5) + 1]
  local edge = {drivability = 1, oneWay = false, lanes = "-+", inNode = n, outNode = name}
  local q = g.mapNodes[n].pos
  g.mapNodes[name] = {pos = W.vec3(q.x + 80, q.y, q.z), radius = 3.5, links = {[n] = edge}}
  g.mapNodes[n].links[name] = edge
end

local function routeLine(game, reversed)
  local out = {}
  for i = 1, #game.names do
    local p = game.mapNodes[game.names[reversed and #game.names + 1 - i or i]].pos
    out[#out + 1] = {p.x, p.y, p.z}
  end
  return out
end

local function recs(game, kind, from, phase)
  local out = {}
  for _, e in ipairs(events(game, kind, from)) do
    if phase == nil or e.rec.phase == phase then out[#out + 1] = e.rec end
  end
  return out
end

local function crossLine(game, from)
  local out = {}
  for _, e in ipairs(recs(game, "cross", from)) do out[#out + 1] = tostring(e.id) .. ":" .. e.phase .. "/" .. e.why end
  return table.concat(out, " ")
end

local function laneCar(id, line, s, speed)
  return {id = id, path = line, s0 = s, speed = speed, offset = 1.75, len = 4.5, wid = 1.9}
end

-- An oncoming car (its lane x = -1.75) starting at y (m from the start).
local function oncomingCar(id, back, Lb, y, speed)
  return {id = id, path = back, s0 = Lb - y, speed = speed, offset = 1.75, len = 4.5, wid = 1.9}
end

local function parkedCar(id, line, s, offset)
  return {id = id, path = line, s0 = s, speed = 0, offset = offset, parked = true, len = 4.5, wid = 1.9}
end

-- A car crossing the route at Y from the west (x up), out of sight until
-- FT.respawn brings it in; its path from x -X0 to +X0 (the side road east).
local CROSS_X0 = 200
local function crossCar(id, Y, z, speed)
  return {id = id, path = {{-CROSS_X0, Y, z}, {CROSS_X0, Y, z}}, s0 = 0, speed = speed, offset = 0, len = 4.5,
    wid = 1.9, gone = true}
end

-- A counting debug-draw proxy (vdraw, display only).
local function drawProxy()
  local d = {lines = 0, crossBalls = 0, texts = {}}
  d.proxy = {
    drawSphere = function(_, r) if r == 0.7 then d.crossBalls = d.crossBalls + 1 end end,
    drawLine = function() d.lines = d.lines + 1 end,
    drawText = function(_, _, _, txt) d.texts[txt] = true end,
  }
  return d
end

-- One run. o = {segments, speed, fps, maxS, setup(g), cars(game, line, back,
-- Lb, y0, z), onFrame(game, st, r), draw (vdraw every 0.5 s)}. Returns r:
-- contact, least gap per car, veh_ms per traffic round (peak, mean, n),
-- path_ms peak, the run's end.
local function run(o)
  local car = {speed = o.speed or 0}
  local game = newGame({segments = o.segments, car = car, setup = function(g)
    laneTrack(g, "-+")
    if o.setup then o.setup(g) end
  end})
  if o.fps then game.frameDt = function() return 1 / o.fps end end
  -- veh_ms in wall time (fake_world's HighPerfTimer counts game time)
  rawset(game.venv, "HighPerfTimer", function()
    local t0 = os.clock()
    return {stop = function() return (os.clock() - t0) * 1000 end}
  end)
  local line, back = routeLine(game), routeLine(game, true)
  local Lb = back[1][2] - back[#back][2]
  local tBase = game.t
  local cars = o.cars(game, line, back, Lb, game.car.y, line[1][3])
  local F = FT.install(game, cars, {clock = function() return game.t - tBase end})
  local r = {game = game, F = F, ev0 = #game.events + 1, gap = {}, vehPeak = 0, vehSum = 0, vehN = 0, pathPeak = 0,
    y0 = game.car.y, draws = nil}
  -- a fresh traffic round: veh_ms is that round's (leadStep resets it)
  local VT = rawget(game.venv, "fearless_vtraffic")
  local fresh = false
  if VT then
    local tick = VT.tick
    VT.tick = function(...)
      local s, f = tick(...)
      if f then fresh = true end
      return s, f
    end
  end
  if o.draw then
    H.main(game).setShowLine(true, true)
    r.draws = drawProxy()
  end
  startOwn(game)
  r.t0 = game.t
  local nextDraw = game.t
  local t1 = game.t + (o.maxS or 60)
  while game.t < t1 do
    fresh = false
    step(game)
    local own = ownBox(game)
    local ids = FT.touching(F, own)
    if #ids > 0 and not r.hit then r.hit = string.format("contact with %s at t %.2f y %.1f", tostring(ids[1]),
      game.t - r.t0, game.car.y - r.y0) end
    local st = vown(game).debugState()
    if st and fresh and game.t > r.t0 + 1 then
      local ms = st.vehMs or 0
      r.vehPeak, r.vehSum, r.vehN = max(r.vehPeak, ms), r.vehSum + ms, r.vehN + 1
      if ms == r.vehPeak then r.vehPeakAt = game.t - r.t0 end
    end
    if st and st.win and type(st.win.ms) == "number" then r.pathPeak = max(r.pathPeak, st.win.ms) end
    for id, b in pairs(FT.boxes(F)) do
      r.gap[id] = min(r.gap[id] or huge, boxGap(own, b))
    end
    if o.onFrame then o.onFrame(game, st, r) end
    if os.getenv("XDBG") and st and st.traffic and game.t >= (r.dbgT or 0) and (o.dbg == nil or o.dbg(game, st, r)) then
      r.dbgT = game.t + 0.25
      local parts = {}
      for id, tr in pairs(st.traffic.tracks or {}) do
        local d = st.crossPrev and st.crossPrev[id]
        parts[#parts + 1] = string.format("%s=%s(%.0f,%.0f)%s", id, tostring(tr.class), tr.x, tr.y - r.y0,
          d and (":" .. d.action .. "/" .. d.why) or "")
      end
      io.write(string.format("t %.2f y %.1f v %.2f | %s | stop %s\n", game.t - r.t0, game.car.y - r.y0,
        FC.speed(game.car), table.concat(parts, " "), tostring(st.crossStop and st.crossStop.stopS)))
    end
    -- (every 0.5 s, and once while a crossing stop is in force)
    if r.draws and (game.t >= nextDraw or (st and st.crossStop and r.draws.crossBalls == 0)) then
      nextDraw = game.t + 0.5
      rawget(game.venv, "obj").debugDrawProxy = r.draws.proxy
      rawget(game.venv, "fearless_vdraw").onDebugDraw()
    end
    local gs = geState(game)
    if gs == "parked" or gs == "manual" then
      r.ended, r.tEnd = gs, game.t - r.t0
      break
    end
  end
  return r
end

local function parkReasons(game)
  local out = {}
  for _, m in ipairs(game.msgs) do
    if m.kind == "parked" then out[#out + 1] = tostring(m.reason) end
  end
  return out
end

-- 1. Ten cars, two junctions -------------------------------------------------------------------------

-- A 3000 m straight with a lane each way and two junctions (side roads
-- east at J1 1300 m and J2 2300 m). The own car starts at 20 m/s with a
-- lead at 12 m/s 100 m ahead (to pass) and a faster one leaving ahead,
-- three oncoming cars, two parked cars (one standing into the own lane), a
-- slower car behind. At each junction a car crosses from the west: at J1 it
-- reaches the route when the own car would (yield), at J2 well before it
-- (go after); the J1 car is placed from the own car's speed and acceleration
-- (a lane entry slowdown before J1 is a known 0.4.0 limit). The run reaches
-- the goal: no contact, a pass done, a yield
-- and a go, no park but the goal's.
local J1, J2 = 1300, 2300

local function integration(fps)
  local lb = (fps or 60) .. " fps"
  local yieldSpawn, goSpawn
  local r = run({segments = {{len = 3000}}, speed = 20, fps = fps, maxS = 220, draw = true,
    dbg = function(game, _, rr) return goSpawn ~= nil and game.t - rr.t0 < goSpawn.t + 5 end,
    setup = function(g)
      sideRoad(g, "j1", J1)
      sideRoad(g, "j2", J2)
    end,
    cars = function(_, line, back, Lb, y0, z)
      return {
        laneCar(601, line, 100, 12),
        laneCar(602, line, 250, 45),
        oncomingCar(611, back, Lb, 800, 15),
        oncomingCar(612, back, Lb, 1700, 18),
        oncomingCar(613, back, Lb, 2900, 14),
        parkedCar(621, line, 650, 2.0),
        parkedCar(622, line, 1800, -3.6),
        {id = 631, path = {{1.75, y0 - 200, z}, {1.75, y0 + 3000, z}}, s0 = 170, speed = 10, offset = 0, len = 4.5,
          wid = 1.9},
        crossCar(701, y0 + J1, z, 14),
        crossCar(702, y0 + J2, z, 12),
      }
    end,
    onFrame = function(game, _, rr)
      local front = game.car.y + OWN_FRONT - rr.y0
      local v = max(FC.speed(game.car), 5)
      -- the own car's acceleration (a car speeding up after a slowdown
      -- arrives sooner than its speed says), smoothed over 0.5 s
      local dtF = game.t - (rr.intT or game.t)
      if dtF > 0 then
        local aNow = (v - (rr.intV or v)) / dtF
        rr.intA = (rr.intA or 0) + (aNow - (rr.intA or 0)) * math.min(1, dtF / 0.5)
      end
      rr.intT, rr.intV = game.t, v
      -- J1: on the route when the own car would arrive (a yield)
      if not yieldSpawn and front >= J1 - max(160, 5.2 * v) then
        local a, d = math.min(math.max(rr.intA or 0, 0), 4), J1 - front
        local tArr = a > 0.05 and (math.sqrt(v * v + 2 * a * d) - v) / a or d / v
        yieldSpawn = {t = game.t - rr.t0, v = v}
        FT.respawn(rr.F, 701, max(0, CROSS_X0 - 14 * tArr))
      end
      -- J2: just before the route 140 m ahead of the own car (go after it)
      if not goSpawn and front >= J2 - 140 then
        goSpawn = {t = game.t - rr.t0, v = v}
        FT.respawn(rr.F, 702, CROSS_X0 - 10)
      end
    end})
  local g = r.game
  local yields, gos = recs(g, "cross", r.ev0, "yield"), recs(g, "cross", r.ev0, "go")
  local done = recs(g, "pass", r.ev0, "done")
  local parks = parkReasons(g)
  local brakes = 0
  for _, e in ipairs(recs(g, "veh_guard", r.ev0)) do if e.action == "brake" then brakes = brakes + 1 end end
  local modes = {}
  for _, e in ipairs(recs(g, "traffic", r.ev0)) do if e.source ~= "ge" then modes[tostring(e.mode)] = true end end
  local texts = {}
  -- the pass's state texts (vdraw also draws the status and candidate texts)
  for t in pairs(r.draws.texts) do if t:match("^pass [^:]") then texts[#texts + 1] = t end end
  local skips = {}
  for _, e in ipairs(recs(g, "pass", r.ev0, "skip")) do skips[e.why] = (skips[e.why] or 0) + 1 end
  local sk = {}
  for why, n in pairs(skips) do sk[#sk + 1] = why .. " " .. n end
  table.sort(sk)
  local gaps = {}
  for _, id in ipairs({601, 602, 611, 612, 613, 621, 622, 631, 701, 702}) do
    gaps[#gaps + 1] = string.format("%d %.2f", id, r.gap[id] or -1)
  end
  io.write(string.format("vown integration, %s: arrived at %.1f s; %d passes done (skips: %s); cross %s "
    .. "(J1 seen at %.1f s %.1f m/s, J2 at %.1f s %.1f m/s); %d guard brakes; least gaps %s; veh_ms peak %.3f "
    .. "(at %.1f s) mean %.3f over %d rounds; path_ms peak %.1f; drawn %d lines, %d cross balls, texts %s\n", lb,
    r.tEnd or -1, #done, table.concat(sk, ", "), crossLine(g, r.ev0), yieldSpawn and yieldSpawn.t or -1,
    yieldSpawn and yieldSpawn.v or -1, goSpawn and goSpawn.t or -1, goSpawn and goSpawn.v or -1, brakes,
    table.concat(gaps, ", "), r.vehPeak, r.vehPeakAt or -1, r.vehN > 0 and r.vehSum / r.vehN or -1, r.vehN,
    r.pathPeak, r.draws.lines, r.draws.crossBalls, table.concat(texts, "|")))
  T.eq(r.hit, nil, lb .. ": no contact")
  T.eq(r.ended, "parked", lb .. ": the run ended parked: " .. trail(g))
  T.ok(#parks == 1 and parks[1] == "arrived", lb .. ": parked at the goal only: " .. table.concat(parks, ","))
  T.ok(#done >= 1, lb .. ": a pass done")
  T.ok(#yields >= 1, lb .. ": a cross yield")
  T.ok(#gos >= 1, lb .. ": a cross go")
  T.ok(modes.lane, lb .. ": traffic logged in lane mode")
  T.ok(r.draws.lines > 0 and r.draws.crossBalls > 0, lb .. ": traffic and the crossing stop drawn")
  T.ok(#texts > 0, lb .. ": the pass drawn as text")
end

T.test("vown integration: ten cars, two junctions -> the goal, no contact, passed, yielded and went", function()
  integration(nil)
end)
T.test("vown integration: at 24 fps", function() integration(24) end)
T.test("vown integration: at 25 fps", function() integration(25) end)
T.test("vown integration: at 68 fps", function() integration(68) end)

-- 2. Load: 20 cars within 400 m ---------------------------------------------------------------------

-- A 1500 m straight: three leads at 15 m/s in the own lane (the own car
-- follows), six oncoming, four crossing the route ahead, four parked on the
-- shoulders, three behind. veh_ms per traffic round over 25 s.
T.test("vown integration: load, 20 cars within 400 m -> veh_ms per round", function()
  local r = run({segments = {{len = 1500}}, speed = 15, maxS = 25,
    cars = function(_, line, back, Lb, y0, z)
      local cars = {laneCar(801, line, 60, 15), laneCar(802, line, 200, 15), laneCar(803, line, 330, 15)}
      for i = 1, 6 do cars[#cars + 1] = oncomingCar(810 + i, back, Lb, 150 + 100 * i, 15) end
      for i = 1, 4 do
        local Y, tAt = y0 + 20 + 100 * i, 2 + 4 * i
        cars[#cars + 1] = {id = 820 + i, path = {{-300, Y, z}, {300, Y, z}}, s0 = 300 - 10 * tAt, speed = 10,
          offset = 0, len = 4.5, wid = 1.9}
      end
      for i, p in ipairs({{100, -4.0}, {180, -4.0}, {260, 4.0}, {380, 4.0}}) do
        cars[#cars + 1] = parkedCar(830 + i, line, p[1], p[2])
      end
      for i = 1, 3 do
        cars[#cars + 1] = {id = 840 + i, path = {{1.75, y0 - 200, z}, {1.75, y0 + 1500, z}}, s0 = 200 - 30 * i,
          speed = 12, offset = 0, len = 4.5, wid = 1.9}
      end
      return cars
    end})
  local g = r.game
  local maxTracked = 0
  for _, e in ipairs(recs(g, "traffic", r.ev0)) do
    if e.source ~= "ge" then maxTracked = max(maxTracked, e.tracked or 0) end
  end
  local st = vown(g).debugState()
  io.write(string.format("vown integration: load, %d tracked at most (%d now); cross %s; veh_ms peak %.3f (at %.1f s) "
    .. "mean %.3f over %d rounds; path_ms peak %.1f; contact %s\n", maxTracked,
    (function() local n = 0 for _ in pairs(st and st.traffic and st.traffic.tracks or {}) do n = n + 1 end return n end)(),
    crossLine(g, r.ev0), r.vehPeak, r.vehPeakAt or -1, r.vehN > 0 and r.vehSum / r.vehN or -1, r.vehN, r.pathPeak,
    tostring(r.hit)))
  T.eq(r.hit, nil, "no contact")
  T.ok(maxTracked >= 18, "most of the 20 cars tracked: " .. maxTracked)
end)
