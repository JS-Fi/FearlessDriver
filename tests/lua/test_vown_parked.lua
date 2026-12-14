-- Parked cars and the oncoming lane's reservation (docs/v0.4-traffic-plan.md
-- 5, 8 item 4, 10.4, 10.9; 0.4.0 subtask 10.4 part B): fearless_main with the
-- real vehicle side on the fake car, lane counts on the fake map's edges and
-- scripted cars (tests/lua/fake_traffic.lua). A parked car is passed the
-- 0.3.6 way (a synthetic obstacle, fearless/parked) without stopping when the
-- pass fits; a pass over the oncoming lane waits for the lane to be free
-- (fearless/reserve check) and seen (sight rays: the static world only, the
-- cars are not in it); a held reservation lost before the return point is
-- given up; a narrow road an oncoming car cannot be met on waits before the
-- narrow stretch. Any contact between the own body and another car's,
-- checked every frame, fails the test.
local T = require("testlib")
local FC = require("fake_car")
local FT = require("fake_traffic")
local R = require("fake_rays")
local H = require("ge_drive")
local vown, newGame, step, events, trail, startOwn, geState =
  H.vown, H.newGame, H.step, H.events, H.trail, H.startOwn, H.geState

local abs, min, max, cos, sin, sqrt, huge, rad = math.abs, math.min, math.max, math.cos, math.sin, math.sqrt,
  math.huge, math.rad

-- The own body (fake_car: 2.16 m ahead of the CG, 2.44 m behind it; the
-- track 1.6 m plus the tyres): its centre 0.14 m behind the CG.
local OWN_HL, OWN_HW, OWN_OFF = 2.3, 0.925, -0.14
local function ownBox(game)
  local c = game.car
  return {x = c.x + cos(c.th) * OWN_OFF, y = c.y + sin(c.th) * OWN_OFF, yaw = c.th, hl = OWN_HL, hw = OWN_HW}
end

local function corners(b)
  local fx, fy = cos(b.yaw), sin(b.yaw)
  local out = {}
  for _, k in ipairs({{1, 1}, {1, -1}, {-1, -1}, {-1, 1}}) do
    out[#out + 1] = {b.x + k[1] * b.hl * fx + k[2] * b.hw * fy, b.y + k[1] * b.hl * fy - k[2] * b.hw * fx}
  end
  return out
end

-- The side gap (m) between the own body and a car's on a north-south
-- straight while they overlap along it, or nil.
local function sideGap(own, b)
  if abs(own.y - b.y) > own.hl + b.hl then return nil end
  local lo, hi = huge, -huge
  for _, q in ipairs(corners(own)) do lo, hi = min(lo, q[1]), max(hi, q[1]) end
  if b.x > own.x then return (b.x - b.hw) - hi end
  return lo - (b.x + b.hw)
end

-- Lane counts on every edge of the route (as test_vown_lane laneTrack).
local function laneTrack(g, lanes)
  local names = g.names
  for i = 1, #names - 1 do
    local a, b = names[i], names[i + 1]
    local edge = {drivability = 1, oneWay = false, lanes = lanes, inNode = a, outNode = b}
    g.mapNodes[a].links[b], g.mapNodes[b].links[a] = edge, edge
  end
end

-- The route's node polyline (reversed: from the far end back) and its arc lengths.
local function routeLine(game, reversed)
  local out = {}
  for i = 1, #game.names do
    local p = game.mapNodes[game.names[reversed and #game.names + 1 - i or i]].pos
    out[#out + 1] = {p.x, p.y, p.z}
  end
  return out
end

local function arcs(line)
  local S = {0}
  for i = 2, #line do
    S[i] = S[i - 1] + sqrt((line[i][1] - line[i - 1][1]) ^ 2 + (line[i][2] - line[i - 1][2]) ^ 2)
  end
  return S
end

local function guardEvents(game, action, from)
  local out = {}
  for _, e in ipairs(events(game, "veh_guard", from)) do
    if action == nil or e.rec.action == action then out[#out + 1] = e.rec end
  end
  return out
end

local function phases(game, name, from, phase)
  local out = {}
  for _, e in ipairs(events(game, name, from)) do
    if phase == nil or e.rec.phase == phase then out[#out + 1] = e end
  end
  return out
end

local function msg(game, kind, reason)
  for _, m in ipairs(game.msgs) do
    if m.kind == kind and (reason == nil or m.reason == reason) then return m end
  end
  return nil
end

-- A parked car on the route at s (offset right-positive, standing still).
local function parkedCar(id, line, s, offset)
  return {id = id, path = line, s0 = s, speed = 0, offset = offset, parked = true, len = 4.5, wid = 1.9}
end

-- One scenario. o = {segments, hwAt (y -> node radius, optional), lanes
-- (default "-+"), speed, fps, maxS, world (fake_rays world of the car),
-- cars = function(game, line, back, Lback) -> fake_traffic cars, onFrame =
-- function(game, st, r), until = function(game, st, r) -> stop the run}.
-- Returns r: the facts (contact, the least speed and side gap per parked
-- car while beside it, TRAFFIC_WAIT time, veh_ms peak).
local function run(o)
  local car = {speed = o.speed or 0, world = o.world, y = o.y}
  local game = newGame({segments = o.segments, car = car, setup = function(g)
    if o.hwAt then for _, n in pairs(g.mapNodes) do n.radius = o.hwAt(n.pos.y) end end
    laneTrack(g, o.lanes or "-+")
  end})
  if o.fps then game.frameDt = function() return 1 / o.fps end end
  -- veh_ms in wall time (fake_world's HighPerfTimer counts game time)
  rawset(game.venv, "HighPerfTimer", function()
    local t0 = os.clock()
    return {stop = function() return (os.clock() - t0) * 1000 end}
  end)
  local line, back = routeLine(game), routeLine(game, true)
  local S = arcs(line)
  local F = FT.install(game, o.cars(game, line, back, S[#S]))
  local r = {game = game, F = F, ev0 = #game.events + 1, gap = {}, vBeside = {}, waitT = 0, vehMs = 0, vMin = huge,
    parkedEarly = false}
  startOwn(game)
  r.t0 = game.t
  local t1 = game.t + (o.maxS or 60)
  while game.t < t1 do
    step(game)
    local own = ownBox(game)
    local ids = FT.touching(F, own)
    if #ids > 0 and not r.hit then r.hit = string.format("contact with %s at t %.2f", tostring(ids[1]), game.t) end
    local st = vown(game).debugState()
    if st then
      if st.trafficWait then r.waitT = r.waitT + (game.t - (r.lastT or game.t)) end
      r.vehMs = max(r.vehMs, st.vehMs or 0)
    end
    r.lastT = game.t
    local v = FC.speed(game.car)
    for _, c in ipairs(F.cars) do
      if c.parked and not c.gone then
        local b = FT.boxes(F)[c.id]
        local g = b and sideGap(own, b)
        if g then
          r.gap[c.id] = min(r.gap[c.id] or huge, g)
          r.vBeside[c.id] = min(r.vBeside[c.id] or huge, v)
        end
      end
    end
    if o.onFrame then o.onFrame(game, st, r) end
    local gs = geState(game)
    if gs == "parked" or gs == "manual" then
      r.ended = true
      break
    end
    if o["until"] and o["until"](game, st, r) then break end
  end
  return r
end

local function srcTraffic(game, from, phase, id)
  for _, e in ipairs(phases(game, "evade", from, phase)) do
    if e.rec.id == id and e.rec.src == "traffic" then return e end
  end
  return nil
end

-- 1. One parked car on a straight, no other traffic ---------------------------------------------------

-- A 600 m straight with a lane each way, the own car at 20 m/s, a car parked
-- at the right edge 200 m ahead (its outer side 0.55 m from the edge): the
-- pass leaves the own lane (no oncoming car, the road seen far) and never
-- stops: the least speed beside it, the side gap, no guard braking.
local function oneParked(fps, vMinAt)
  local r = run({segments = {{len = 600}}, speed = 20, fps = fps, maxS = 50,
    cars = function(_, line) return {parkedCar(701, line, 200, 2.0)} end,
    onFrame = function(g, _, rr)
      if g.car.y > 140 and g.car.y < 215 then rr.vMin = min(rr.vMin, FC.speed(g.car)) end
    end})
  local label = (fps or 60) .. " fps"
  T.eq(r.hit, nil, label .. ": no contact")
  T.ok(r.ended and msg(r.game, "parked", "arrived"), label .. ": arrived: " .. trail(r.game))
  T.ok(srcTraffic(r.game, r.ev0, "start", "veh:701"), label .. ": an evade start for veh:701 with src traffic")
  T.ok(r.vMin > (vMinAt or 5), string.format("%s: never stopped: the least speed %.2f m/s", label, r.vMin))
  T.eq(#guardEvents(r.game, "brake", r.ev0), 0, label .. ": no guard braking in the pass")
  T.eq(#guardEvents(r.game, "wait", r.ev0), 0, label .. ": no TRAFFIC_WAIT")
  T.ok(r.gap[701] and r.gap[701] > 0.3, string.format("%s: the side gap %.2f m", label, r.gap[701] or -1))
  local hold = phases(r.game, "reserve", r.ev0, "hold")[1]
  io.write(string.format("vown parked: one parked car, %s: the least speed %.2f m/s, side gap %.2f m, reserve %s, "
    .. "guard brakes %d, veh_ms %.3f\n", label, r.vMin, r.gap[701] or -1, hold and "held" or "none",
    #guardEvents(r.game, "brake", r.ev0), r.vehMs))
  return r
end

T.test("vown parked: a car parked at the edge 200 m ahead, no traffic -> passed without stopping, no contact",
  function() oneParked(nil) end)

for _, fps in ipairs({24, 68}) do
  T.test("vown parked: the parked car at " .. fps .. " fps -> passed without stopping", function() oneParked(fps) end)
end

-- 2. Two parked cars one after the other --------------------------------------------------------------

T.test("vown parked: two parked cars, one on each side 70 m apart -> both passed, no contact", function()
  local r = run({segments = {{len = 600}}, speed = 20, maxS = 50,
    cars = function(_, line) return {parkedCar(711, line, 200, 2.0), parkedCar(712, line, 270, -2.0)} end})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.ended and msg(r.game, "parked", "arrived"), "arrived: " .. trail(r.game))
  T.ok(srcTraffic(r.game, r.ev0, "start", "veh:711"), "the first passed")
  T.ok(srcTraffic(r.game, r.ev0, "start", "veh:712"), "the second passed")
  T.ok(r.vBeside[711] > 5 and r.vBeside[712] > 5, string.format("never stopped beside them: %.2f, %.2f m/s",
    r.vBeside[711] or -1, r.vBeside[712] or -1))
  io.write(string.format("vown parked: two on both sides: side gaps %.2f, %.2f m, speeds %.2f, %.2f m/s\n",
    r.gap[711] or -1, r.gap[712] or -1, r.vBeside[711] or -1, r.vBeside[712] or -1))
end)

T.test("vown parked: two parked cars on the same side 40 m apart -> both passed, no contact", function()
  local r = run({segments = {{len = 600}}, speed = 20, maxS = 50,
    cars = function(_, line) return {parkedCar(721, line, 200, 2.0), parkedCar(722, line, 240, 2.0)} end})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.ended and msg(r.game, "parked", "arrived"), "arrived: " .. trail(r.game))
  T.ok(r.gap[721] and r.gap[722], "beside both")
  T.ok(srcTraffic(r.game, r.ev0, "start", "veh:721"), "the first passed")
  T.ok(r.vBeside[721] > 5 and r.vBeside[722] > 5, string.format("never stopped beside them: %.2f, %.2f m/s",
    r.vBeside[721] or -1, r.vBeside[722] or -1))
  io.write(string.format("vown parked: two on the same side: side gaps %.2f, %.2f m, speeds %.2f, %.2f m/s\n",
    r.gap[721] or -1, r.gap[722] or -1, r.vBeside[721] or -1, r.vBeside[722] or -1))
end)

-- 3. Parked on both sides, no room between -------------------------------------------------------------

T.test("vown parked: cars parked on both sides at the same place, no room -> stops before, TRAFFIC_WAIT, "
  .. "never parks in 30 s, no contact", function()
  -- (q164d) A wall off the road on both sides (x beyond +-3.7, the road edge is +-3.5): with the smoother braking level 0
  -- legally pulled onto the shoulder right of 731 (x up to 4.9, flat ground: q164c round 2 L) and passed; the wall is the
  -- real obstruction there that keeps "no room" true on both shoulders.
  local world = R.newWorld()
  for _, sgn in ipairs({1, -1}) do
    R.addBox(world, {min = {x = sgn > 0 and 3.7 or -9, y = 120, z = -1}, max = {x = sgn > 0 and 9 or -3.7, y = 280, z = 3}})
  end
  -- (q164d) maxS 45 -> 50: the smoother braking (q164c) stands the car ~2.5 s later (TRAFFIC_WAIT at ~17.5 s, main ~15 s);
  -- the assertion stays "waited > 30 s", the run is just long enough to measure it.
  local r = run({segments = {{len = 600}}, speed = 20, maxS = 50, world = world,
    cars = function(_, line) return {parkedCar(731, line, 200, 2.0), parkedCar(732, line, 200, -2.0)} end,
    onFrame = function(g, st, rr)
      if st and st.trafficWait and not rr.tWait then rr.tWait = g.t end
    end})
  T.eq(r.hit, nil, "no contact")
  T.ok(not r.ended, "never parked nor ended: " .. trail(r.game))
  T.ok(r.tWait ~= nil, "TRAFFIC_WAIT")
  T.ok(r.tWait and r.game.t - r.tWait > 30, string.format("waited %.1f s", r.tWait and r.game.t - r.tWait or -1))
  T.ok(r.game.car.y + 2.16 < 200 - 2.25, string.format("stopped before them: front at %.2f", r.game.car.y + 2.16))
  local w = guardEvents(r.game, "wait", r.ev0)[1]
  T.ok(w and w.reason == "parked", "veh_guard wait, reason parked: " .. tostring(w and w.reason))
  T.eq(#phases(r.game, "evade", r.ev0, "start"), 0, "no pass started")
  io.write(string.format("vown parked: both sides: stopped %.2f m before, waited %.1f s\n",
    200 - 2.25 - (r.game.car.y + 2.16), r.tWait and r.game.t - r.tWait or -1))
end)

-- No deadlock from rest (Codex 0.4.0 #5: the sight need is no longer
-- capped at trackRange, a need beyond it is never met): the own car standing
-- 45 m behind a car parked at the right edge, no other traffic -> the pass
-- sets off from rest (its accelerating profile keeps the need within the
-- range), the reservation is held, arrived, no contact.
T.test("vown parked: standing behind a parked car, no traffic -> the pass sets off from rest, no contact", function()
  local r = run({segments = {{len = 400}}, speed = 0, maxS = 60,
    cars = function(_, line) return {parkedCar(761, line, 45, 2.0)} end})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.ended and msg(r.game, "parked", "arrived"), "arrived: " .. trail(r.game))
  T.ok(srcTraffic(r.game, r.ev0, "start", "veh:761"), "passed from rest")
  local hold = phases(r.game, "reserve", r.ev0, "hold")[1]
  T.ok(hold and hold.rec.need and hold.rec.need < 400, "held with the need " .. tostring(hold and hold.rec.need))
  T.ok(r.gap[761] and r.gap[761] > 0.3, string.format("the side gap %.2f m", r.gap[761] or -1))
  io.write(string.format("vown parked: from rest: need %.1f m, waited %.1f s, beside %.2f m/s\n",
    hold and hold.rec.need or -1, r.waitT, r.vBeside[761] or -1))
end)

-- 4. The pass would meet an oncoming car -------------------------------------------------------------

-- A parked car 250 m ahead; an oncoming car at 15 m/s that would be beside it
-- when the own car (20 m/s) gets there: the pass over its lane waits (slows
-- or stops behind the parked car) and leaves the own lane only once the
-- oncoming car is past.
T.test("vown parked: the pass would meet an oncoming car -> waits for it, passes after it, no contact", function()
  local crossY = nil
  local r = run({segments = {{len = 700}}, speed = 20, maxS = 60,
    cars = function(_, line, back, Lb)
      return {parkedCar(741, line, 250, 2.0),
        {id = 742, path = back, s0 = Lb - 430, speed = 15, offset = 1.75, len = 4.5, wid = 1.9}}
    end,
    onFrame = function(g, st, rr)
      -- the own body's left side over the centre (the oncoming lane) beside
      -- the parked car (before the lane mode is on the full road's line
      -- straddles the centre: that is no pass)
      local own = ownBox(g)
      local lo = huge
      for _, q in ipairs(corners(own)) do lo = min(lo, q[1]) end
      if own.y > 150 and own.y < 250 then rr.vMin = min(rr.vMin, FC.speed(g.car)) end
      if lo < -0.2 and abs(own.y - 250) < OWN_HL + 2.25 and not crossY then
        crossY = own.y
        local b = FT.boxes(rr.F)[742]
        rr.oncAt = b and b.y
      end
    end})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.ended and msg(r.game, "parked", "arrived"), "arrived: " .. trail(r.game))
  T.ok(crossY ~= nil, "passed over the oncoming lane")
  T.ok(r.oncAt and crossY and r.oncAt < crossY, string.format("the oncoming car behind when the pass came beside the parked car: "
    .. "own %.1f, oncoming %.1f", crossY or -1, r.oncAt or -1))
  local ref = phases(r.game, "reserve", r.ev0, "refuse")
  T.ok(#ref > 0 and ref[1].rec.why == "oncoming", "a refusal for the oncoming car")
  io.write(string.format("vown parked: oncoming at the pass: waited %.1f s (TRAFFIC_WAIT), the least speed before "
    .. "%.2f m/s, beside %.2f m/s, guard brakes %d, veh_ms %.3f\n", r.waitT, r.vMin, r.vBeside[741] or -1,
    #guardEvents(r.game, "brake", r.ev0), r.vehMs))
end)

-- 5. A blind left bend -------------------------------------------------------------------------------

-- A right bend R 50 m after a 200 m straight, a car parked at its right
-- edge (the inside) 25 m into the bend: the full road's line (no traffic in
-- sight) has its apex there, so the pass needs the oncoming lane (on a left
-- bend the line runs on the inside, past a car parked at the outer edge
-- without any pass). With a wall along the bend's inside (boxes off the
-- road) the lane ahead is not seen: no pass, the car waits behind it;
-- without the wall it passes.
local function blindBend(wall)
  local world = R.newWorld()
  if wall then
    local cx, cy = 50, 200
    for deg = 65, 200, 5 do
      local x, y = cx + 43 * cos(rad(deg)), cy + 43 * sin(rad(deg))
      R.addBox(world, {min = {x = x - 2, y = y - 2, z = -1}, max = {x = x + 2, y = y + 2, z = 4}})
    end
  end
  return run({segments = {{len = 200}, {r = 50, deg = 90, right = true}, {len = 200}}, speed = 15, maxS = wall and 40 or 45,
    world = world, cars = function(_, line)
      return {parkedCar(751, line, 225, 2.0)}
    end})
end

T.test("vown parked: a blind bend (a wall on its inside) -> no pass over the unseen oncoming lane, waits", function()
  local r = blindBend(true)
  T.eq(r.hit, nil, "no contact")
  T.ok(not r.ended, "never parked nor ended: " .. trail(r.game))
  T.eq(#phases(r.game, "evade", r.ev0, "start"), 0, "no pass started")
  local ref = phases(r.game, "reserve", r.ev0, "refuse")
  T.ok(#ref > 0 and ref[#ref].rec.why == "sight", "refused for the sight: " .. tostring(ref[#ref] and ref[#ref].rec.why))
  -- (0.4.4: the refusal names its blocker - a static hit (VEH.ray's
  -- distance) beside the path, at the sight's height over the flat road)
  local blk = ref[#ref].rec
  T.ok(blk.blk == "ray" and type(blk.blkD) == "number" and type(blk.blkAt) == "number",
    "the blocker: " .. tostring(blk.blk) .. " " .. tostring(blk.blkD) .. " at " .. tostring(blk.blkAt))
  T.ok(type(blk.blkLat) == "number" and math.abs(blk.blkLat) > 1 and type(blk.blkH) == "number"
    and blk.blkH > 1 and blk.blkH < 1.5, "off the path, at the sight's height: lat " .. tostring(blk.blkLat)
    .. " h " .. tostring(blk.blkH))
  T.ok(r.waitT > 20, string.format("TRAFFIC_WAIT %.1f s", r.waitT))
  io.write(string.format("vown parked: blind bend: waited %.1f s, sight %.1f m < need %.1f m\n", r.waitT,
    ref[#ref] and ref[#ref].rec.sight or -1, ref[#ref] and ref[#ref].rec.need or -1))
end)

T.test("vown parked: the same bend without the wall -> passed, no contact", function()
  local r = blindBend(false)
  T.eq(r.hit, nil, "no contact")
  T.ok(r.ended and msg(r.game, "parked", "arrived"), "arrived: " .. trail(r.game))
  T.ok(srcTraffic(r.game, r.ev0, "start", "veh:751"), "passed")
end)

-- 5b. A crest ahead (q125 B) ---------------------------------------------------------------------------

-- Standing behind a car parked 45 m ahead with a hill crest 130 m ahead of the pull-out: the oncoming
-- lane is seen to the crest (~110 m), under the need from a standstill. No oncoming car for a while:
-- after a short wait (VEH.SIGHT_WAIT_S) the bold sight lets the car go; an oncoming car seen in the
-- way still holds it.
local function crestStand(oncoming)
  local CREST, W, H = 95, 120, 8
  local function ground(_, y)
    local u = (y - CREST) / W
    return abs(u) < 1 and H * (1 - u * u) or 0
  end
  return run({segments = {{len = 500}}, speed = 0, maxS = 40, world = R.newWorld({ground = ground}),
    cars = function(_, line, back, L)
      local cars = {parkedCar(771, line, 45, 2.0)}
      -- (q164d) 772 drives in its own lane (offset 1.75, its lane centre as the other oncoming cars here), not on
      -- the divider: the own car waits at its right edge x~1.9 and the old offset-0 car swept past it with a
      -- 0.01 m (main) / -0.03 m (q164d) gap, a timing-shifted few cm only; now 1.85 m in both.
      if oncoming then cars[#cars + 1] = {id = 772, path = back, s0 = L - 420, speed = 14, offset = 1.75} end
      return cars
    end})
end

T.test("vown parked: standing behind a parked car with a crest ahead, no traffic -> goes after a short wait, no contact",
  function()
  local r = crestStand(false)
  T.eq(r.hit, nil, "no contact")
  local ref = phases(r.game, "reserve", r.ev0, "refuse")
  local st = phases(r.game, "evade", r.ev0, "start")[1]
  io.write(string.format("vown parked: crest: refusals %d (first sight %s need %s), started %s, ended %s\n",
    #ref, tostring(ref[1] and ref[1].rec.sight), tostring(ref[1] and ref[1].rec.need), tostring(st ~= nil), tostring(r.ended)))
  T.ok(st, "the pull-out started: " .. trail(r.game))
  T.ok(r.ended and msg(r.game, "parked", "arrived") or (r.gap[771] and r.gap[771] > 0.3), "passed the parked car")
end)

T.test("vown parked: the same crest, an oncoming car seen on the way -> no pull-out over its lane, passed after it, no contact",
  function()
  local r = crestStand(true)
  T.eq(r.hit, nil, "no contact")
  T.ok(r.ended and msg(r.game, "parked", "arrived"), "arrived: " .. trail(r.game))
  local ref = phases(r.game, "reserve", r.ev0, "refuse")
  io.write(string.format("vown parked: crest + oncoming: %d refusals, first %s, waited %.1f s\n", #ref,
    tostring(ref[1] and ref[1].rec.why), r.waitT))
end)

-- 6. An oncoming car appears before the return point -------------------------------------------------

-- An oncoming car A (15 m/s from 300 m) keeps the own car in its lane; the
-- pass of a car parked 260 m ahead is decided once A is no conflict. Then B
-- appears 460 m ahead at 25 m/s: the held reservation is lost before the
-- body crosses the divider -> abort, the car waits behind the parked car and
-- passes after B.
T.test("vown parked: an oncoming car appears before the return point -> abort, wait, pass after it, no contact",
  function()
  local spawned = false
  local r = run({segments = {{len = 800}}, speed = 20, maxS = 60,
    cars = function(_, line, back, Lb)
      return {parkedCar(761, line, 260, 2.0),
        {id = 762, path = back, s0 = Lb - 300, speed = 15, offset = 1.75, len = 4.5, wid = 1.9},
        {id = 763, path = back, s0 = Lb - 460, speed = 25, offset = 1.75, len = 4.5, wid = 1.9, gone = true}}
    end,
    onFrame = function(g, _, rr)
      if not spawned and #phases(g, "reserve", rr.ev0, "hold") > 0 then
        spawned = true
        rr.spawnT = g.t
        local Lb = rr.F.byId(763).S[#rr.F.byId(763).S]
        FT.respawn(rr.F, 763, Lb - 460)
      end
    end})
  T.eq(r.hit, nil, "no contact")
  T.ok(spawned, "a reservation was held: " .. trail(r.game))
  local ab = phases(r.game, "reserve", r.ev0, "abort")[1]
  T.ok(ab and ab.rec.why == "oncoming", "the reservation aborted for the new car")
  T.ok(r.ended and msg(r.game, "parked", "arrived"), "arrived: " .. trail(r.game))
  local starts = {}
  for _, e in ipairs(phases(r.game, "evade", r.ev0, "start")) do
    if e.rec.id == "veh:761" then starts[#starts + 1] = e end
  end
  T.ok(#starts >= 2, "the pass decided again after the abort: " .. #starts)
  io.write(string.format("vown parked: oncoming before the return point: abort at s0 %.1f, waited %.1f s, "
    .. "guard brakes %d\n", ab and ab.rec.s0 or -1, r.waitT, #guardEvents(r.game, "brake", r.ev0)))
end)

-- Codex re-review 3 of 5e/5f #2: the parked pass's own reservation check took no account of the traffic picture:
-- with getObjects gone right after the hold, the car drove past the parked car on a stale picture; an invalid
-- picture gives no approval (the pass waits) and a committed pass not yet beside the parked car is given up
T.test("vown parked: getObjects gone after the hold, before the parked car -> abort picture, no new hold until a "
  .. "valid picture, passed after, no contact", function()
  local r = run({segments = {{len = 800}}, speed = 20, maxS = 60,
    cars = function(_, line) return {parkedCar(791, line, 260, 2.0)} end,
    onFrame = function(g, _, rr)
      if not rr.cut and #phases(g, "reserve", rr.ev0, "hold") > 0 then
        rr.cut = {t = g.t, y = g.car.y, ev = #g.events + 1}
        rr.mm = g.venv.mapmgr
        rr.orig = rr.mm.getObjects
        rr.mm.getObjects = nil
      end
      if rr.cut and rr.orig and g.t > rr.cut.t + 3 then
        rr.mm.getObjects, rr.orig = rr.orig, nil
        rr.back = {t = g.t, y = g.car.y, held = #phases(g, "reserve", rr.cut.ev, "hold")}
      end
    end})
  if r.mm and r.orig then r.mm.getObjects = r.orig end
  T.eq(r.hit, nil, "no contact")
  T.ok(r.cut ~= nil, "a reservation was held: " .. trail(r.game))
  local ab = r.cut and phases(r.game, "reserve", r.cut.ev, "abort")[1]
  T.ok(ab and ab.rec.why == "picture", "the held reservation aborted: the picture (" .. tostring(ab and ab.rec.why)
    .. ")")
  T.eq(r.back and r.back.held, 0, "no new hold on the invalid picture")
  T.ok(r.back and r.back.y < 260 - 4, string.format("still behind the parked car when the picture came back: y %.1f",
    r.back and r.back.y or -1))
  T.ok(r.ended and msg(r.game, "parked", "arrived"), "passed and arrived after: " .. trail(r.game))
  io.write(string.format("vown parked: getObjects gone at y %.1f: abort %s, picture back at y %.1f\n",
    r.cut and r.cut.y or -1, tostring(ab and ab.rec.why), r.back and r.back.y or -1))
end)

-- 6b. An oncoming car once the pass is out in the oncoming lane (0.4.2 9e) -------------------------

-- The own car (from 12 m/s) passes a car parked at the right edge o.parkY
-- (200) m ahead, a car at 12 m/s ahead (o.leadS0, o.leadV). Once its body is past
-- the parked car but still over the divider, an oncoming car (18 m/s)
-- appears o.ahead m ahead. Returns r with the facts (contact, the frames
-- over the divider after it appeared, the least speed there, lane slow
-- caps / skips over the divider, the moving car's pass start before it
-- appeared).
local function overDivider(o)
  local PARK_Y = o.parkY or 200
  return run({segments = {{len = 800}}, speed = 12, maxS = 60,
    cars = function(_, line, back)
      return {parkedCar(771, line, PARK_Y, 2.0),
        {id = 772, path = back, s0 = 0, speed = 18, offset = 1.75, len = 4.5, wid = 1.9, gone = true},
        {id = 773, path = line, s0 = o.leadS0, speed = o.leadV or 12, offset = 1.75, len = 4.5, wid = 1.9}}
    end,
    onFrame = function(g, _, rr)
      local own = ownBox(g)
      local lo = huge
      for _, q in ipairs(corners(own)) do lo = min(lo, q[1]) end
      local across = lo < 0
      if not rr.spawnY and across and own.y - own.hl > PARK_Y + 2.25 then
        rr.spawnY, rr.spawnT, rr.spawnEv = own.y, g.t, #g.events + 1
        rr.leadPassed = #phases(g, "pass", rr.ev0, "start") > 0
        local S = rr.F.byId(772).S
        FT.respawn(rr.F, 772, S[#S] - (own.y + o.ahead))
      end
      local b772 = FT.boxes(rr.F)[772]
      if rr.spawnY and b772 and b772.y > own.y - 5 and across then
        rr.acrossT = (rr.acrossT or 0) + 1
        rr.vAcross = min(rr.vAcross or huge, FC.speed(g.car))
      end
      -- a lane slow cap made while the body is over the divider
      local evs = events(g, "lane_slow", rr.seen or rr.ev0)
      rr.seen = #g.events + 1
      for _, e in ipairs(evs) do
        if e.rec.skip == "across" then rr.skips = (rr.skips or 0) + 1
        elseif across then rr.capAcross = (rr.capAcross or 0) + 1 end
      end
    end})
end

-- The parked car 100 m ahead, the car ahead 120 m off: the parked car is
-- decided (its probe reaches it) before the moving car's overtake is (the
-- busy skip), so only the parked car is passed when the oncoming car
-- appears 105 m ahead (0.4.2 review: with the parked car 200 m ahead the
-- overtake, now seen honestly ~600 m, comes first: the limit test below).
-- The lane mode turns on
-- and its way into the lane is late. Over the divider the way back is the
-- escape: no lane slow cap there (only lane_slow skip "across"), the car
-- never stands with a corner on the oncoming side, no contact (before 9e
-- the cap braked the car to a stop there and the traffic wait held it
-- until the oncoming car hit it).
T.test("vown parked: an oncoming car appears after the parked car, the body over the divider -> no slow cap, "
  .. "rolls back into the lane, no contact", function()
  local r = overDivider({parkY = 100, leadS0 = 120, ahead = 105})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.spawnY ~= nil, "the oncoming car appeared with the body past the parked car over the divider: " .. trail(r.game))
  T.eq(r.leadPassed, false, "only the parked car passed when it appeared")
  T.ok((r.acrossT or 0) > 0, "the body was over the divider after it appeared")
  T.eq(r.capAcross, nil, "no lane slow cap while the body is over the divider")
  T.ok((r.vAcross or huge) >= 0.5, string.format("never stood over the divider: the least speed there %.2f m/s",
    r.vAcross or -1))
  T.ok(r.ended and msg(r.game, "parked", "arrived"), "arrived: " .. trail(r.game))
  io.write(string.format("vown parked: oncoming after the parked car: appeared at y %.1f, the least speed over the "
    .. "divider %.2f m/s, lane_slow skips %d, guard brakes %d, waited %.1f s\n", r.spawnY or -1, r.vAcross or -1,
    r.skips or 0, #guardEvents(r.game, "brake", r.ev0), r.waitT))
end)

-- A known limit (backlog: an emergency return ahead of the passed car). The
-- car ahead 120 m off at 12 m/s: its overtake is accepted early (the road
-- seen ~600 m) and the parked car's pass merges into it, so when the
-- oncoming car appears ~100 m ahead (well inside the sight the overtake
-- was accepted on: a car no real road would hide there) the body is out
-- alongside the passed car at ~57 m/s closing. No way back exists (the
-- passed car is beside it: backTrack "alongside") and no stop fits: the
-- rules leave the guard's braking (noneWay "guard"). Documents the
-- reaction only, not the outcome.
T.test("vown parked: limit: an oncoming car appears ~100 m ahead while alongside a passed moving car "
  .. "-> no escape manoeuvre exists, the guard brakes (documented limit)", function()
  local r = overDivider({leadS0 = 120, ahead = 105})
  T.ok(r.spawnY ~= nil, "the oncoming car appeared with the body over the divider: " .. trail(r.game))
  T.eq(r.leadPassed, true, "the moving car's overtake under way when it appeared")
  local none = nil
  for _, e in ipairs(phases(r.game, "pass", r.spawnEv or r.ev0, "none")) do
    if e.rec.car == 772 then none = none or e end
  end
  T.ok(none and none.rec.way == "guard", "no way back nor on: the guard's sweep decides (noneWay guard)")
  T.ok(#guardEvents(r.game, "brake", r.spawnEv or r.ev0) > 0, "the guard brakes")
  io.write(string.format("vown parked: limit, oncoming alongside a passed car: appeared at y %.1f t %.2f, %s, "
    .. "guard brakes %d\n", r.spawnY or -1, r.spawnT or -1, r.hit or "no contact", #guardEvents(r.game, "brake",
    r.ev0)))
end)

-- 7. A narrow road an oncoming car cannot be met on -------------------------------------------------

-- 300 m of a 7 m road, then 3.8 m (one lane each way of 1.9 m: the own side
-- 2.2 m < the car + 2 x 0.3): an oncoming car (1.5 m wide, 4 m/s) in the
-- narrow stretch -> the own car (15 m/s) stops before it (TRAFFIC_WAIT,
-- reason narrow) and drives on once the oncoming car is past.
T.test("vown parked: a narrow road, an oncoming car that does not fit beside -> waits before the narrow stretch, "
  .. "drives on, no contact", function()
  local r = run({segments = {{len = 520}}, speed = 15, maxS = 70, hwAt = function(y) return y >= 300 and 1.9 or 3.5 end,
    cars = function(_, _, back, Lb)
      return {{id = 771, path = back, s0 = Lb - 424, speed = 4, offset = 1.1, len = 4.5, wid = 1.5}}
    end,
    onFrame = function(g, st, rr)
      if st and st.trafficWait and not rr.waitY then rr.waitY = g.car.y + 2.16 end
    end})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.ended and msg(r.game, "parked", "arrived"), "arrived: " .. trail(r.game))
  local w = guardEvents(r.game, "wait", r.ev0)[1]
  T.ok(w and w.reason == "narrow" and w.id == 771, "veh_guard wait, reason narrow: " .. tostring(w and w.reason))
  T.ok(r.waitY and r.waitY < 300, string.format("waited before the narrow stretch: front at %.1f", r.waitY or -1))
  T.ok(#guardEvents(r.game, "go", r.ev0) > 0, "went on")
  io.write(string.format("vown parked: narrow road: waited %.1f s with the front at %.1f m (narrow from 300 m), "
    .. "guard brakes %d\n", r.waitT, r.waitY or -1, #guardEvents(r.game, "brake", r.ev0)))
end)

-- 8. The helpers on a run's state (0.4.1 review 1-4) ------------------------------------------------

local PATH = nil -- fearless/path, the car side's (onRun)

-- f(st, V) on a fresh run's state (fearless_vown debugState / debugVeh), the
-- fields it sets put back afterwards.
local function onRun(keys, f)
  local game = newGame({})
  startOwn(game)
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  PATH = PATH or game.venv.require("fearless/path")
  T.ok(st and V, "a run's state")
  local saved = {}
  for _, key in ipairs(keys) do saved[key] = st[key] end
  local ok, err = pcall(f, st, V)
  for _, key in ipairs(keys) do st[key] = saved[key] end
  if not ok then error(err, 0) end
end

-- A path on a circle of radius 12 m round (0, 0) from (12, 0), counter-clockwise, half a turn.
local function arcPath()
  local pts = {}
  for i = 0, 60 do
    local a = math.pi * i / 60
    pts[#pts + 1] = {x = 12 * cos(a), y = 12 * sin(a), z = 0, hw = 3}
  end
  return PATH.build(pts)
end

local function parkedAt(x, y, len, wid) return {x = x, y = y, z = 0, byaw = 0, len = len, wid = wid} end

T.test("vown parked: parkHits places the own body along a bend: an arc through a long box with every corner "
  .. "outside it, the front's sweep outside a bend, and a 1 m clear pass (0.4.1 review 1, 2)", function()
  onRun({"traffic", "dims"}, function(st, V)
    local path = arcPath()
    st.dims = {front = 4, rear = 1, halfWidth = 0.925}
    -- 18 x 2 m across the arc's top (corners 1.9-3.4 m outside the circle: one side of the arc)
    st.traffic = {tracks = {[1] = parkedAt(0, 11.5, 18, 2)}}
    T.eq(V.parkHits(path, 0, {1}), true, "the arc through the box hits")
    T.eq(V.parkHits(path, 30, {1}), false, "a box behind the rear axle (its corners' s <= 27.4) is passed")
    -- the front's corner reaches sqrt(12.925^2 + 4^2) = 13.53 m from the centre; a 4.5 x 1.9 box
    -- from 13.3 m (beyond the half width's band + PARK_PAD: the corners' band missed it)
    st.traffic = {tracks = {[2] = parkedAt(0, 13.3 + 0.95, 4.5, 1.9)}}
    T.eq(V.parkHits(path, 0, {2}), true, "the front's sweep outside the bend hits")
    -- the same box 1 m beyond the front's sweep: clear
    st.traffic = {tracks = {[3] = parkedAt(0, 13.53 + 1 + 0.95, 4.5, 1.9)}}
    T.eq(V.parkHits(path, 0, {3}), false, "a pass 1 m clear is no hit")
    -- a straight path 1 m beside a parked car's side: clear; 0.1 m: a hit (PARK_PAD 0.2)
    local line = PATH.build({{x = 0, y = 0, z = 0, hw = 3}, {x = 60, y = 0, z = 0, hw = 3}})
    st.traffic = {tracks = {[4] = parkedAt(30, 0.925 + 1 + 0.95, 4.5, 1.9), [5] = parkedAt(30, 0.925 + 0.1 + 0.95,
      4.5, 1.9)}}
    T.eq(V.parkHits(line, 0, {4}), false, "a straight pass 1 m beside: no hit")
    T.eq(V.parkHits(line, 0, {5}), true, "0.1 m beside: a hit")
  end)
end)

-- recBlocked with st.ev.rec, the wait and the give-up stubbed: whether the record is given up.
local function blocked(st, V)
  local gaveUp = false
  local resLog, giveUp = V.resLog, V.evadeGiveUp
  V.resLog, V.evadeGiveUp = function() end, function() gaveUp = true return true end
  local ok, err = pcall(V.recBlocked, {send = function() end}, {u = 0})
  V.resLog, V.evadeGiveUp = resLog, giveUp
  if not ok then error(err, 0) end
  return gaveUp
end

T.test("vown parked: recBlocked gives up a manoeuvre held by another member of its parked group "
  .. "(0.4.1 review 3)", function()
  onRun({"ev", "trafficWait", "pkMembers", "reserve"}, function(st, V)
    st.ev = {rec = {id = V.PK.id(11), list = {{id = V.PK.id(11)}}, clock = st.t - 5}}
    st.pkMembers = {[V.PK.id(11)] = {11, 12}}
    st.trafficWait = {t0 = st.t - 2, id = 12, by = 12, byT0 = st.t - 2}
    T.eq(blocked(st, V), true, "the group's other member holds the car: given up")
    st.trafficWait = {t0 = st.t - 2, id = 13, by = 13, byT0 = st.t - 2}
    T.eq(blocked(st, V), false, "a car outside the group: the wait's own")
    st.trafficWait = {t0 = st.t - 2, id = 11, by = 11, byT0 = st.t - 2}
    T.eq(blocked(st, V), true, "the record's own car, as before")
  end)
end)

T.test("vown parked: a wait whose cause changes to the manoeuvre's parked car gives the manoeuvre up "
  .. "REC_BLOCK_T after the change (0.4.1 review 4)", function()
  onRun({"ev", "trafficWait", "pkMembers", "reserve", "vehBrake", "t"}, function(st, V)
    local c = {send = function() end}
    local t0 = st.t
    st.ev = {rec = {id = V.PK.id(21), list = {{id = V.PK.id(21)}}, clock = t0 - 5}}
    st.pkMembers = {[V.PK.id(21)] = {21}}
    st.vehBrake = {id = 20}
    T.eq(V.waitStep(c, {speed = 0}, {s = 0}), true, "waiting for car 20")
    T.eq(st.trafficWait.id, 20)
    st.t = t0 + 3
    st.vehBrake = {id = 21}
    V.waitStep(c, {speed = 0}, {s = 0})
    T.eq(st.trafficWait.id, 20, "the wait keeps its id")
    T.eq(st.trafficWait.by, 21, "the car holding it now")
    T.eq(blocked(st, V), false, "held by the parked car only since the change")
    st.t = t0 + 3 + V.REC_BLOCK_T + 0.1
    T.eq(blocked(st, V), true, "REC_BLOCK_T after the change: given up")
  end)
end)

-- A pass committed while another is under way (0.4.2 review): the evader's
-- new record keeps the older constraint, so the reservations merge into one
-- over the union of both intervals, held until neither pass needs it. At the
-- 0.4.2 play-test build the parked car's reservation replaced the overtake's
-- (logged "replaced") and was released at the parked car's end, with the
-- line still out alongside the overtaken car.
T.test("vown parked: a pass merged into an overtake under way holds one reservation over both intervals "
  .. "until the outer pass is done and the body back over the divider (0.4.2 review)", function()
  onRun({"ev", "reserve", "resPend", "resRefused", "pass", "passPend", "pkObs", "pkMembers", "lead", "t", "leadStopS",
    "comfortV", "profDirty"}, function(st, V)
    local logs = {}
    local c = {send = function(kind, _, f) if kind == "reserve" then logs[#logs + 1] = f end end}
    local pts = {}
    for i = 0, 60 do pts[#pts + 1] = {x = 0, y = 10 * i, z = 0, hw = 3.5} end
    local path = PATH.build(pts)
    local across = true
    local acrossDiv = V.acrossDiv
    V.acrossDiv = function() return across end
    local ok, err = pcall(function()
      local outer, inner = "pass:773", V.PK.id(771)
      st.pass, st.passPend, st.pkObs, st.lead, st.pkMembers = {id = outer, done = false, plan = {ids = {773}}}, nil,
        nil, nil, nil
      st.reserve = {id = outer, s0 = 100, s1 = 320, need = 480, skip = {[773] = true}, pass = true, held = true,
        path = path}
      local rec = {id = inner, list = {{id = outer}, {id = inner}}}
      st.ev = {rec = rec, handled = {}}
      st.resPend = {id = inner, s0 = 30, s1 = 200, need = 300, skip = {[771] = true}, path = path}
      V.committed(c, rec)
      local R = st.reserve
      T.eq(R and R.id, inner, "the new pass's reservation held")
      for _, f in ipairs(logs) do T.ok(f.phase ~= "release", "nothing released at the merge: " .. tostring(f.why)) end
      T.ok(R and math.abs(R.s0 - 30) < 0.5 and math.abs(R.s1 - 320) < 0.5,
        string.format("the union of both intervals: %.1f-%.1f", R and R.s0 or -1, R and R.s1 or -1))
      T.eq(R and R.need, 480, "the larger need")
      T.ok(R and R.skip[773] and R.skip[771], "both passes' cars skipped")
      T.eq(logs[#logs] and logs[#logs].merged, outer, "the hold names the merged reservation")
      -- the inner (parked car's) pass ends: the outer overtake's constraint still listed
      rec.list = {{id = outer}}
      T.eq(V.reserveStep(c, {}, {s = 0}), false)
      T.eq(st.reserve, R, "held over the inner pass's end (merged)")
      -- the outer record ends too, its overtake not done (the body settling into the lane)
      rec.list = {}
      V.reserveStep(c, {}, {s = 0})
      T.eq(st.reserve, R, "held while the overtake is not done")
      -- the overtake done, a corner still over the divider
      st.pass.done = true
      V.reserveStep(c, {}, {s = 0})
      T.eq(st.reserve, R, "held while the body is over the divider")
      across = false
      V.reserveStep(c, {}, {s = 0})
      T.eq(st.reserve, nil, "released with the body back in its lane")
      T.eq(logs[#logs].phase, "release")
      -- the body over the divider for good: released PASS_SETTLE_T after the constraints left
      across = true
      st.reserve, R.offT, R.kept = R, nil, nil
      V.reserveStep(c, {}, {s = 0})
      T.eq(st.reserve, R, "held over the divider ...")
      st.t = st.t + V.PASS_SETTLE_T + 0.1
      V.reserveStep(c, {}, {s = 0})
      T.eq(st.reserve, nil, "... at most PASS_SETTLE_T")
      -- a pass ended early (back / abort) releases a merged reservation that holds it
      st.reserve, R.offT = R, nil
      T.ok(V.resOwns(R, outer) and V.resOwns(R, inner) and not V.resOwns(R, "pass:9"), "resOwns over the merge")
    end)
    V.acrossDiv = acrossDiv
    if not ok then error(err, 0) end
  end)
end)

-- Codex 0.4.2 review (Critical): a pass merged into the reservation under way
-- was accepted on its own (inner) interval, the union taken only for the
-- held record afterwards: an inner interval's need met by the sight while
-- the new line's whole stretch over the divider (both passes') needed far
-- more. Accepted and re-checked over the union now; a union that fails
-- refuses the new pass (the held reservation stays as it is). Its re-review:
-- the union's end was the larger of the held one's and the inner interval's
-- (cut at the inner obstacle's reach), not where the new line is back in its
-- lane (held 40-240, the new line out 58.6-561: the need 342 m checked, the
-- whole pass's 931 m not, accepted with the sight 400 m); and a failed
-- re-check with the front past the union's start (the old pass's 40 m) but
-- the body still in its lane (the new line crosses at 58.6 m) only logged
-- "late" and stopped the re-checks. A straight road along +y, the line over
-- the divider where dev < 0, the car at s 50 at 30 m/s, the sight 400 m.
T.test("vown parked: a pass merged into a held reservation is accepted and re-checked over the union "
  .. "(0.4.2 review)", function()
  local game = newGame({})
  startOwn(game)
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  local P, SP = game.venv.require("fearless/path"), game.venv.require("fearless/speed")
  local keys = {"ev", "reserve", "resPend", "resRefused", "obstacle", "traffic", "dims", "sightDist", "path", "prof",
    "t"}
  local saved = {}
  for _, key in ipairs(keys) do saved[key] = st[key] end
  local across, acrossDiv, giveUp, gaveUp = false, V.acrossDiv, V.evadeGiveUp, nil
  V.acrossDiv = function() return across end
  V.evadeGiveUp = function(_, _, why)
    gaveUp = why
    return true
  end
  local ok, err = pcall(function()
    local function line(a, b)
      local pts = {}
      for i = 0, 80 do pts[#pts + 1] = {x = 0, y = 10 * i, z = 0, hw = 3.5} end
      local path = P.build(pts, {smoothIter = 0, smoothZIter = 0})
      for _, p in ipairs(path.pts) do p.dev, p.hw, p.lf, p.lb = (p.s >= a and p.s <= b) and -0.5 or 1.75, 3.5, 1, 1 end
      return path
    end
    local function prof(path)
      return SP.profile(path, {aLat = SP.const(8), aBrake = SP.const(8), aAccel = SP.const(3), vMax = 30, v0 = 30,
        sStart = 50})
    end
    local logs = {}
    local c = {send = function(kind, _, f) if kind == "reserve" then logs[#logs + 1] = f end end}
    local outer, inner = "pass:773", V.PK.id(771)
    local cons = {id = inner, front = {x = 0, y = 220}, back = {x = 0, y = 230}, reach = 10}
    -- (a valid, recent traffic picture: VEH.picOk)
    st.obstacle, st.traffic, st.dims, st.sightDist = nil, {tracks = {}, clock = 0, okT = 0},
      {front = 3.7, rear = 0.9, halfWidth = 0.925}, 400
    local function held(path, s0, s1)
      st.reserve = {id = outer, s0 = s0, s1 = s1, need = 380, skip = {[773] = true}, pass = true, held = true,
        path = path}
      return st.reserve
    end
    local function sol(path, list) return {path = path, prof = prof(path), s = 50, v = 30, list = list} end
    -- the inner interval alone (s 100-241) needs < 400 m; the union (100-560) far more
    local long = line(100, 560)
    local R = held(long, 100, 560)
    local okA, why = V.accept(c, cons, sol(long, {{id = outer}, {id = inner}}))
    T.eq(okA, false, "the merged pass refused over the union")
    T.eq(why, "sight", "for the sight")
    T.eq(st.resPend, nil, "nothing pending")
    T.eq(st.reserve, R, "the held reservation as it is")
    T.ok(logs[#logs] and logs[#logs].phase == "refuse" and logs[#logs].need > 600,
      "refused on the union's need: " .. tostring(logs[#logs] and logs[#logs].need))
    -- the same line without the held constraint in the list: the inner pass alone, accepted
    st.resRefused = nil
    T.eq(V.accept(c, cons, sol(long, {{id = inner}})), true, "not merged: its own interval")
    T.ok(st.resPend and st.resPend.need < 400 and st.resPend.s1 < 250, "the inner interval's need: "
      .. tostring(st.resPend and st.resPend.need))
    -- the new line out from 58.6 to 561, the held one 40-240 (the inner
    -- interval cut at 240.9 by its reach): over the new line's whole stretch
    st.resRefused = nil
    local far = line(60, 561)
    R = held(far, 40, 240)
    okA, why = V.accept(c, cons, sol(far, {{id = outer}, {id = inner}}))
    T.eq(okA, false, "the merged pass refused over the new line's whole stretch")
    T.eq(why, "sight", "for the sight")
    T.eq(st.reserve, R, "the held reservation as it is")
    T.ok(logs[#logs] and logs[#logs].phase == "refuse" and logs[#logs].need > 900 and logs[#logs].s1 > 555,
      string.format("refused on the need %s to %s", tostring(logs[#logs] and logs[#logs].need),
        tostring(logs[#logs] and logs[#logs].s1)))
    -- a held interval wholly behind the car: no union
    held(long, 0, 40)
    T.eq(V.accept(c, cons, sol(long, {{id = outer}, {id = inner}})), true, "an interval behind the car: its own")
    -- a short outer stretch (from 40, its old line out earlier than the new
    -- one's 58.6, to 240): the union's need within the sight, accepted over it
    local short = line(60, 240)
    R = held(short, 40, 240)
    T.eq(V.accept(c, cons, sol(short, {{id = outer}, {id = inner}})), true, "a union within the sight: accepted")
    local Rp = st.resPend
    -- (to where the new line is back in its lane: 241.4)
    T.ok(Rp and abs(Rp.s0 - 40) < 1 and abs(Rp.s1 - 241.4) < 0.5, string.format("over the union: %.1f-%.1f",
      Rp and Rp.s0 or -1, Rp and Rp.s1 or -1))
    T.ok(Rp and Rp.skip[773], "the held pass's car skipped")
    -- held and re-checked (reserveStep) over the union: the inner constraint listed
    st.ev = {rec = {id = inner, list = {{id = outer}, cons}}, handled = {}}
    V.committed(c, st.ev.rec)
    R = st.reserve
    T.ok(R and R.prev and R.prev.id == outer, "merged")
    st.path, st.prof, st.t = short, prof(short), 0
    st.sightDist = 400
    T.eq(V.reserveStep(c, {u = 30}, {s = 50}), false, "re-checked")
    T.ok(abs(R.s0 - 40) < 1 and abs(R.s1 - 241.4) < 0.5, string.format("the re-check's interval the union: %.1f-%.1f",
      R.s0, R.s1))
    -- the sight short of the union's need, the front (53.7) past the union's
    -- start but not the new line's crossing (58.6), the body over the
    -- divider (the outer pass's line out): too late to give the merged
    -- record up; re-checked on, "late" logged once (250 m: short of the respawn need too, which for the
    -- union with fearless's spawn model from rest is under 300 m; 300 was short only under spawnV0 13)
    st.sightDist = 250
    across = true
    local n = #logs
    T.eq(V.reserveStep(c, {u = 30}, {s = 50}), false, "not given up")
    T.ok(logs[n + 1] and logs[n + 1].phase == "late", "late: " .. tostring(logs[n + 1] and logs[n + 1].phase))
    T.ok(not R.crossed, "not taken for crossed: re-checked on")
    T.eq(st.reserve, R, "still held")
    T.eq(V.reserveStep(c, {u = 30}, {s = 50}), false, "not given up")
    T.eq(#logs, n + 1, "late logged once")
    -- the same with the body in its lane (Codex's replay: the sight 0): given up
    st.sightDist, across = 0, false
    T.eq(V.reserveStep(c, {u = 30}, {s = 50}), true, "given up")
    T.ok(logs[#logs].phase == "abort" and logs[#logs].why == "sight", "aborted for the sight: "
      .. tostring(logs[#logs].phase))
    T.eq(gaveUp, "sight")
    T.eq(st.reserve, nil, "released")
  end)
  V.acrossDiv, V.evadeGiveUp = acrossDiv, giveUp
  for _, key in ipairs(keys) do st[key] = saved[key] end
  if not ok then error(err, 0) end
end)

-- Codex re-review 4: a reservation merged over two parked cars read the picture abort off its latter car only: with
-- the own front already beside the first car (the body over the divider) an invalid picture gave the whole pass up.
-- The nearest car not yet passed decides: given up only before it while the stop before it fits; beside any car the
-- pass finishes. Re-review 5: between two crossings, past the first car, the second decides.
T.test("vown parked: a pass merged over two parked cars under an invalid picture reads its nearest car not yet "
  .. "passed: beside a car the pass finishes, between the crossings the next decides (re-review 4, 5)", function()
  onRun({"ev", "reserve", "traffic", "dims", "path", "t"}, function(st, V)
    local giveUp, gaveUp = V.evadeGiveUp, nil
    V.evadeGiveUp = function(_, _, why)
      gaveUp = why
      return true
    end
    local ok, err = pcall(function()
      local pts = {}
      for i = 0, 40 do pts[#pts + 1] = {x = 0, y = 10 * i, z = 0, hw = 3.5} end
      st.path = PATH.build(pts, {smoothIter = 0, smoothZIter = 0})
      st.dims = {front = 3.7, rear = 0.9, halfWidth = 0.925}
      -- (getObjects gone: VEH.picOk false)
      st.traffic = {tracks = {}, readBad = true}
      local logs = {}
      local c = {send = function(kind, _, f) if kind == "reserve" then logs[#logs + 1] = f end end}
      local A, B = V.PK.id(771), V.PK.id(772)
      local cA = {id = A, front = {x = 0, y = 120}, back = {x = 0, y = 130}, reach = 10}
      local cB = {id = B, front = {x = 0, y = 220}, back = {x = 0, y = 230}, reach = 10}
      local function hold(merged)
        st.reserve = {id = B, s0 = 110, s1 = 240, need = 300, skip = {}, held = true, path = st.path,
          prev = merged and {id = A, s0 = 110, s1 = 140, need = 200, skip = {}, held = true, path = st.path} or nil}
        st.ev = {rec = {id = B, list = merged and {cA, cB} or {cB}}, handled = {}}
        gaveUp = nil
        return st.reserve
      end
      -- a single car's reservation as before: the front at 121.7, before car B's 220, the stop fits -> given up
      hold(false)
      T.eq(V.reserveStep(c, {u = 2}, {s = 118}), true, "single car: given up")
      T.eq(gaveUp, "picture", "for the picture")
      T.eq(st.reserve, nil, "released")
      -- merged: the front beside the first car (A, front face at 120) -> the pass finishes
      local R = hold(true)
      T.eq(V.reserveStep(c, {u = 2}, {s = 118}), false, "merged, beside the first car: not given up")
      T.eq(gaveUp, nil, "no give-up")
      T.eq(st.reserve, R, "still held")
      -- merged, the own front past the first car but its rear (127.1) still beside it (back face at 130) -> finishes
      R = hold(true)
      T.eq(V.reserveStep(c, {u = 2}, {s = 128}), false, "merged, the rear still beside the first car: not given up")
      T.eq(gaveUp, nil, "no give-up")
      T.eq(st.reserve, R, "still held")
      -- re-review 6: the rear (131.1) past the first car's back face (130) by less than two own half widths (1.85):
      -- a yawed evade's corners may still be beside it -> finishes
      R = hold(true)
      T.eq(V.reserveStep(c, {u = 2}, {s = 132}), false, "merged, the rear just past the first car: not given up")
      T.eq(st.reserve, R, "still held")
      -- re-review 5: merged, the body past the first car (rear 139.1) between the two crossings, before car B, the
      -- stop before B fits -> given up (the next car decides; it went on to the second crossing before)
      hold(true)
      st.ev.handled[A] = "passed"
      T.eq(V.reserveStep(c, {u = 2}, {s = 140}), true, "merged, past the first car, before the second: given up")
      T.eq(gaveUp, "picture", "for the picture")
      T.eq(st.reserve, nil, "released")
      -- merged, before the first car, the stop before it no longer fits (before car B it would): late, not given up
      R = hold(true)
      local n = #logs
      T.eq(V.reserveStep(c, {u = 15}, {s = 100}), false, "merged, the stop before the first car too late: not given up")
      T.eq(st.reserve, R, "still held")
      T.ok(R.late and logs[n + 1] and logs[n + 1].phase == "late", "late: " .. tostring(logs[n + 1]
        and logs[n + 1].phase))
      -- merged, well before the first car, the stop fits -> given up
      hold(true)
      T.eq(V.reserveStep(c, {u = 2}, {s = 50}), true, "merged, before the first car: given up")
      T.eq(gaveUp, "picture", "for the picture")
      T.eq(st.reserve, nil, "released")
    end)
    V.evadeGiveUp = giveUp
    if not ok then error(err, 0) end
  end)
end)

-- Codex 0.4.2 review: a pass ended early ("back": decided on the gap and the
-- speed, not on the body being back in its lane) released its reservation
-- (a merged one too) with a corner still over the divider, past
-- reserveStep's keep rule. It goes through the same rule now (VEH.resKeep).
T.test("vown parked: a pass ended by its way back with the body over the divider keeps its reservation "
  .. "until the body is back in its lane (0.4.2 review)", function()
  local game = newGame({segments = {{len = 800}}})
  startOwn(game)
  for _ = 1, 90 do step(game) end
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  T.ok(st.path and st.ev, "driving: " .. trail(game))
  local keys = {"pass", "passCaps", "reserve", "profDirty", "win", "winHint", "pending", "goalW", "path", "hint",
    "prof", "t"}
  local saved = {}
  for _, key in ipairs(keys) do saved[key] = st[key] end
  local across, acrossDiv, leadStep = true, V.acrossDiv, V.leadStep
  V.acrossDiv = function() return across end
  V.leadStep = function() end
  local ok, err = pcall(function()
    local logs = {}
    local c = {send = function(kind, _, f) if kind == "reserve" then logs[#logs + 1] = f end end}
    local k = {rx = game.car.x, ry = game.car.y, z = 0, u = 20, fx = 0, fy = 1}
    local outer = "pass:773"
    local function begin()
      st.pass = {id = outer, plan = {id = 773, ids = {773}}, t0 = st.t, crossed = true}
      st.reserve = {id = outer, s0 = 10, s1 = 200, need = 380, skip = {[773] = true}, pass = true, held = true}
      return st.reserve
    end
    local R = begin()
    V.passEnd(c, k, "back", "back", {})
    T.eq(st.pass, nil, "the pass ended")
    T.eq(st.reserve, R, "the reservation kept with the body over the divider")
    T.ok(logs[#logs] and logs[#logs].phase == "keep" and logs[#logs].why == "across",
      "logged keep across: " .. tostring(logs[#logs] and logs[#logs].phase))
    V.reserveStep(c, k, {s = 0})
    T.eq(st.reserve, R, "kept while over it")
    across = false
    V.reserveStep(c, k, {s = 0})
    T.eq(st.reserve, nil, "released with the body back in its lane")
    T.eq(logs[#logs].phase, "release")
    -- the body in its lane at the end: released at once, as before
    R = begin()
    V.passEnd(c, k, "abort", "sight", {})
    T.eq(st.reserve, nil, "released at once")
    T.ok(logs[#logs].phase == "release" and logs[#logs].why == "sight", "with the abort's reason")
  end)
  V.acrossDiv, V.leadStep = acrossDiv, leadStep
  for _, key in ipairs(keys) do st[key] = saved[key] end
  if not ok then error(err, 0) end
end)

-- Codex review B of 0.4.4 (P1k item 3): the lead hold (P7) follows only the
-- car whose pass would put the own body over the divider or within sideGap
-- of it. A same-direction car moved to the neighbouring 3.0 m lane stayed
-- held at a 1.1 m body gap (LEAD_FREE_GAP 1.4); with the driving path's
-- body on its own side of the divider beside it the hold is released after
-- LEAD_FREE_T. A path over the divider keeps it. rhd and lhd.
T.test("vown lead hold: a car in the neighbouring lane of the own direction is released when the line keeps "
  .. "the own side of the divider (P1k item 3)", function()
  onRun({"traffic", "dims", "path", "rhd", "leadHold", "t"}, function(st, V)
    local c = {send = function() end}
    for _, rhd in ipairs({true, false}) do
      local function held(dev)
        st.rhd = rhd
        st.dims = {front = 3.6, rear = 0.9, halfWidth = 0.925}
        st.path = PATH.build({{x = 0, y = 0, z = 0, hw = 4}, {x = 100, y = 0, z = 0, hw = 4}})
        -- (rhd: the oncoming side at +dev, the divider at the centre without lane data)
        for _, p in ipairs(st.path.pts) do p.dev = rhd and dev or -dev end
        st.traffic = {tracks = {[7] = {class = "ahead", x = 30, y = 2.975, z = 0, byaw = 0, len = 4.5, wid = 1.9,
          speed = 0}}}
        st.leadHold = {[7] = {}}
        local t0 = st.t
        V.leadHoldStep(c, nil, {[7] = 1.1}, {sideGap = 0.5})
        st.t = t0 + V.LEAD_FREE_T + 0.05
        V.leadHoldStep(c, nil, {[7] = 1.1}, {sideGap = 0.5})
        local ids = V.leadHoldIds(c)
        return ids ~= nil and ids[7] == true
      end
      T.eq(held(-1.5), false, "rhd " .. tostring(rhd) .. ": the body on its own side beside it: released")
      T.eq(held(0.2), true, "rhd " .. tostring(rhd) .. ": the body over the divider beside it: still held")
    end
  end)
end)

-- (P1k item 3) Parked cars are the parked logic's: a 5 degree skewed parked
-- car the swept-body test passes (parkHits false: 0.494 m between the
-- bodies, PARK_PAD 0.2) got a P1j body stop; a straight parked car already
-- followed (held) kept its stop at a 1.2 m gap. Both are passed now; one the
-- body really reaches (0.1 m) still stops.
T.test("vown lead: no lead stop or hold for a parked car the parked logic passes (parkHits false) (P1k item 3)",
  function()
  onRun({"traffic", "dims", "path", "rhd", "leadHold", "lead", "leadStopS", "comfortV", "profDirty", "narrowStop",
    "pkObs", "ev"}, function(st, V)
    local c = {send = function() end}
    local function lead(tr, hold)
      st.rhd, st.pkObs, st.ev, st.narrowStop = true, nil, nil, nil
      st.dims = {front = 3.6, rear = 0.9, halfWidth = 0.925}
      st.path = PATH.build({{x = 0, y = 0, z = 0, hw = 4}, {x = 120, y = 0, z = 0, hw = 4}})
      tr.class, tr.z, tr.len, tr.wid, tr.speed = "parked", 0, 4.5, 1.9, 0
      st.traffic = {tracks = {[9] = tr}}
      st.leadHold, st.lead, st.leadStopS = hold and {[9] = {}} or nil, nil, nil
      V.leadStep(c, {u = 10}, {s = 0, i = 1})
      return st.lead and st.lead.id, st.leadHold ~= nil and st.leadHold[9] ~= nil
    end
    -- the skewed car's nearest corner 0.925 + 0.494 m from the line
    local y5 = 0.925 + 0.494 + 2.25 * sin(rad(5)) + 0.95 * cos(rad(5))
    local id, h = lead({x = 40, y = y5, byaw = rad(5)}, false)
    T.eq(V.parkHits(st.path, 0, {9}), false, "the skewed car: parkHits false")
    T.eq(id, nil, "the skewed car: no lead stop")
    T.eq(st.leadStopS, nil, "and no stop point")
    id, h = lead({x = 40, y = 0.925 + 0.95 + 1.2, byaw = 0}, true)
    T.eq(id, nil, "a followed straight parked car at 1.2 m: no lead")
    T.eq(h, false, "and its hold dropped")
    id = lead({x = 40, y = 0.925 + 0.95 + 0.1, byaw = 0}, false)
    T.eq(id, 9, "a parked car the body reaches (0.1 m): still the lead")
  end)
end)

-- 5c. Close behind a standing car (q125 D) ---------------------------------------------------------------

-- Standing 4.3 m behind a car parked at offset OFF on the own side of a two-way road, no other traffic: the
-- corner swing of the pull-out does not fit the road's edge from here. The car backs up a little and plans
-- again (nothing close behind it), then passes; it never reverses into anything.
local y0Pass = 60
local function closeStand(off, behind)
  local rearGap = 4.3
  local y0 = 30
  return run({segments = {{len = 500}}, speed = 0, maxS = 80, y = y0, ["until"] = function(g) return g.car.y > y0 + 40 end,
    cars = function(_, line)
      local cars = {parkedCar(781, line, y0 + rearGap + 2.16 + 2.25, off)}
      if behind then cars[#cars + 1] = {id = 782, path = line, s0 = y0 - 2.44 - behind - 2.25, speed = 0,
        parked = false, len = 4.5, wid = 1.9} end
      return cars
    end,
    onFrame = function(game, st, r)
      -- (the way the car came: a trace 15 m behind it, as a car that drove up to the standing one has)
      if st and st.mode == "drive" and not r.seeded then
        r.seeded = true
        local tr = {}
        for i = -15, 0 do tr[#tr + 1] = {x = 0, y = game.car.y + i, z = 0} end
        st.boTrace = tr
      end
    end})
end

for _, off in ipairs({1.2, 1.65}) do
  T.test("vown parked: standing 4.3 m behind a car parked at offset " .. off .. " -> backs up and passes, no contact",
    function()
    local r = closeStand(off)
    local bo = phases(r.game, "backoff", r.ev0, "start")[1]
    local st = phases(r.game, "evade", r.ev0, "start")[1]
    io.write(string.format("vown parked: close %.2f: backoff %s, evade start %s, y %.1f ended %s hit %s\n", off,
      tostring(bo ~= nil), tostring(st ~= nil), r.game.car.y, tostring(r.ended), tostring(r.hit)))
    T.eq(r.hit, nil, "no contact")
    T.ok(bo and bo.rec.why == "stuck", "a back-off for the standing car (why stuck)")
    T.ok(bo and bo.rec.d >= 3 and bo.rec.d <= 5, "first back-off 3-5 m: " .. tostring(bo and bo.rec.d))
    T.ok(r.game.car.y > y0Pass, "passed: y " .. r.game.car.y)
  end)
end

T.test("vown parked: a car 1 m behind as well as the standing one ahead -> no reverse, no contact", function()
  local r = closeStand(1.2, 1.0)
  io.write(string.format("vown parked: boxed in: backoff %s, y %.1f hit %s\n",
    tostring(phases(r.game, "backoff", r.ev0, "start")[1] ~= nil), r.game.car.y, tostring(r.hit)))
  T.eq(r.hit, nil, "no contact")
  T.eq(#phases(r.game, "backoff", r.ev0, "start"), 0, "no back-off with a car close behind")
  T.ok(r.game.car.y > 29.7, "not reversed: y " .. r.game.car.y)
end)
