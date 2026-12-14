-- Cars crossing the own path (docs/v0.4-traffic-plan.md 3.9, 5, 10.12; 0.4.0
-- subtask 10.6 part B): fearless_main with the real vehicle side on the fake
-- car, lane counts on the fake map's edges and scripted cars (tests/lua/
-- fake_traffic.lua) whose tracks run across the route. fearless/cross plans
-- the crossing: the own car goes before it when it clears in time, after it
-- without a stop when it arrives later, else stops before the conflict zone
-- (a hard "vehicle" stop, TRAFFIC_WAIT standing) when the stop fits, else
-- goes on ("late": the guard is the safety net). Any contact between the
-- own body and another car's, checked every frame, fails the test.
local T = require("testlib")
local FC = require("fake_car")
local FT = require("fake_traffic")
local H = require("ge_drive")
local vown, newGame, step, events, trail, startOwn, geState =
  H.vown, H.newGame, H.step, H.events, H.trail, H.startOwn, H.geState

local abs, min, max, cos, sin, sqrt, huge, pi = math.abs, math.min, math.max, math.cos, math.sin, math.sqrt,
  math.huge, math.pi

-- The own body (fake_car: 2.16 m ahead of the CG, 2.44 m behind it; the
-- track 1.6 m plus the tyres): its centre 0.14 m behind the CG.
local OWN_HL, OWN_HW, OWN_OFF, OWN_FRONT = 2.3, 0.925, -0.14, 2.16
local function ownBox(game)
  local c = game.car
  return {x = c.x + cos(c.th) * OWN_OFF, y = c.y + sin(c.th) * OWN_OFF, yaw = c.th, hl = OWN_HL, hw = OWN_HW}
end

-- The gap (m) between two boxes along the axis that separates them most (a
-- lower bound of their distance; <= 0 when they overlap).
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

-- Lane counts on every edge of the route (as test_vown_lane laneTrack).
local function laneTrack(g, lanes)
  local names = g.names
  for i = 1, #names - 1 do
    local a, b = names[i], names[i + 1]
    local edge = {drivability = 1, oneWay = false, lanes = lanes, inNode = a, outNode = b}
    g.mapNodes[a].links[b], g.mapNodes[b].links[a] = edge, edge
  end
end

local function routeLine(game)
  local out = {}
  for i = 1, #game.names do
    local p = game.mapNodes[game.names[i]].pos
    out[#out + 1] = {p.x, p.y, p.z}
  end
  return out
end

local function guardEvents(game, action, from)
  local out = {}
  for _, e in ipairs(events(game, "veh_guard", from)) do
    if action == nil or e.rec.action == action then out[#out + 1] = e.rec end
  end
  return out
end

-- The "cross" records (phase nil: all), optionally of one car.
local function crosses(game, from, phase, id)
  local out = {}
  for _, e in ipairs(events(game, "cross", from)) do
    if (phase == nil or e.rec.phase == phase) and (id == nil or e.rec.id == id) then out[#out + 1] = e.rec end
  end
  return out
end

local function phases(game, from)
  local out = {}
  for _, e in ipairs(crosses(game, from)) do out[#out + 1] = tostring(e.id) .. ":" .. e.phase .. "/" .. e.why end
  return table.concat(out, " ")
end

-- A car crossing the route at y Y from the west (moving east, x up), at x
-- = 0 (the route's centre line) at time tAt (s from the start of the run)
-- at speed (m/s or function(t)); its path from x -X0 to +X0.
local function crossCar(id, Y, z, tAt, speed, X0)
  X0 = X0 or 200
  local v = type(speed) == "number" and speed or 10
  return {id = id, path = {{-X0, Y, z}, {X0, Y, z}}, s0 = X0 - v * tAt, speed = speed, offset = 0, len = 4.5,
    wid = 1.9}
end

-- A car in the own lane (north, x = +1.75) at s, speed m/s or function(t).
local function laneCar(id, line, s, speed)
  return {id = id, path = line, s0 = s, speed = speed, offset = 1.75, len = 4.5, wid = 1.9}
end

-- XDBG=1 in the environment traces each scenario (XDBGDT s apart, default 0.5).
local DBG = os.getenv("XDBG") ~= nil

-- One scenario. o = {segments, speed, fps, maxS, cars = function(game, line,
-- y0) -> cars (y0: the own car's y at the start), onFrame, until}. Returns
-- r: contact, the least box gap per car, vMin / vMax after the start,
-- veh_ms peak, the place and time the car stood (stop).
local function run(o)
  local car = {speed = o.speed or 0}
  local game = newGame({segments = o.segments or {{len = 1500}}, car = car, setup = function(g)
    laneTrack(g, o.lanes or "-+")
    if o.setup then o.setup(g) end
  end})
  if o.fps then game.frameDt = function() return 1 / o.fps end end
  rawset(game.venv, "HighPerfTimer", function()
    local t0 = os.clock()
    return {stop = function() return (os.clock() - t0) * 1000 end}
  end)
  local line = routeLine(game)
  local r = {game = game, ev0 = #game.events + 1, gap = {}, vehMs = 0, vMin = huge, vMax = -huge, y0 = game.car.y}
  local tBase = game.t
  local cars = o.cars(game, line, game.car.y, line[1][3])
  -- (the cars' programs count from the game's start, before the own run's start)
  local F = FT.install(game, cars, {clock = function() return game.t - tBase end})
  r.F = F
  startOwn(game)
  r.t0 = game.t
  local t1 = game.t + (o.maxS or 40)
  while game.t < t1 do
    step(game)
    local own = ownBox(game)
    local ids = FT.touching(F, own)
    if #ids > 0 and not r.hit then r.hit = string.format("contact with %s at t %.2f", tostring(ids[1]), game.t) end
    local st = vown(game).debugState()
    if st then r.vehMs = max(r.vehMs, st.vehMs or 0) end
    for id, b in pairs(FT.boxes(F)) do r.gap[id] = min(r.gap[id] or huge, boxGap(own, b)) end
    local v = FC.speed(game.car)
    if game.t > r.t0 + 0.5 then
      r.vMin, r.vMax = min(r.vMin, v), max(r.vMax, v)
      r.vDrop = max(r.vDrop or 0, r.vMax - v)
      if v < 0.3 and not r.stop then r.stop = {t = game.t, front = game.car.y + OWN_FRONT} end
    end
    if o.onFrame then o.onFrame(game, st, r) end
    if DBG and st and game.t >= (r.dbgT or 0) then
      r.dbgT = game.t + (tonumber(os.getenv("XDBGDT")) or 0.5)
      local parts = {}
      for id, d in pairs(st.crossPrev or {}) do
        parts[#parts + 1] = string.format("%s %s/%s tIn %s tOut %s tAin %s tAout %s sIn %s", id, d.action, d.why,
          tostring(d.tIn), tostring(d.tOut), tostring(d.tAin), tostring(d.tAout), tostring(d.sIn))
      end
      local cls = {}
      for id, tr in pairs(st.traffic and st.traffic.tracks or {}) do cls[#cls + 1] = id .. "=" .. tostring(tr.class) .. string.format(":%.2f", tr.speed or -1) end
      io.write(string.format("t %.2f y %.1f v %.2f %s | %s | stop %s lead %s %s end %s vb %s\n", game.t - tBase,
        game.car.y - r.y0, v, table.concat(cls, ","), table.concat(parts, "; "),
        tostring(st.crossStop and st.crossStop.stopS), tostring(st.lead and st.lead.id), tostring(st.leadStopS),
        tostring(st.limName and st.limName["end"]), tostring(st.vehBrake and st.vehBrake.action)))
    end
    local gs = geState(game)
    if gs == "parked" or gs == "manual" then
      r.ended = gs
      break
    end
    if o["until"] and o["until"](game, st, r) then break end
  end
  return r
end

local function label(fps) return (fps or 60) .. " fps" end

-- 1. The crossing car comes first -> yield, release, go after it ----------------------------------

-- A 1500 m straight, the own car at 15 m/s; a car crossing 120 m ahead at
-- 10 m/s reaches the route when the own car would: the own car brakes for
-- the stop before the zone, the crossing car passes, released, it goes on
-- behind it. No guard braking, no contact.
local function yieldCase(fps)
  local Y
  local r = run({speed = 15, fps = fps, maxS = 30,
    cars = function(_, _, y0, z)
      Y = y0 + 200
      return {crossCar(701, Y, z, 7.3, 10)}
    end,
    ["until"] = function(g) return g.car.y > Y + 30 end})
  local lb = label(fps)
  T.eq(r.hit, nil, lb .. ": no contact")
  T.ok(#crosses(r.game, r.ev0, "yield", 701) >= 1, lb .. ": yielded: " .. phases(r.game, r.ev0))
  T.ok(#crosses(r.game, r.ev0, "release", 701) >= 1, lb .. ": released: " .. phases(r.game, r.ev0))
  T.eq(#guardEvents(r.game, "brake", r.ev0), 0, lb .. ": no guard braking")
  T.ok(r.game.car.y > Y + 30, lb .. ": went on past the crossing: " .. trail(r.game))
  T.eq(r.ended, nil, lb .. ": no park")
  T.ok(r.vDrop > 5, string.format("%s: braked for it: the speed drop %.2f m/s", lb, r.vDrop or -1))
  local w = guardEvents(r.game, "go", r.ev0)[1]
  io.write(string.format("vown cross: yield, %s: %s; vMax %.2f vMin %.2f m/s, stood at front y %s (zone at %.1f), waited %s s, "
    .. "least gap %.2f m, veh_ms %.3f\n", lb, phases(r.game, r.ev0), r.vMax, r.vMin,
    r.stop and string.format("%.2f", r.stop.front - r.y0) or "-", Y - r.y0 - 0.95, tostring(w and w.waited),
    r.gap[701] or -1, r.vehMs))
end

T.test("vown cross: a crossing car first -> yield, release, the own car goes after it", function() yieldCase(nil) end)
T.test("vown cross: the yield at 24 fps", function() yieldCase(24) end)
T.test("vown cross: the yield at 68 fps", function() yieldCase(68) end)

-- 2. The own car clears first -> go, no braking -------------------------------------------------

-- The own car at 15 m/s; a car crossing 80 m ahead reaches the route 4 s
-- after the own car has passed: go "before", the speed does not drop.
local function goCase(fps)
  local Y
  local r = run({speed = 15, fps = fps, maxS = 20,
    cars = function(_, _, y0, z)
      Y = y0 + 150
      return {crossCar(702, Y, z, 8, 10)}
    end,
    ["until"] = function(g) return g.car.y > Y + 40 end})
  local lb = label(fps)
  T.eq(r.hit, nil, lb .. ": no contact")
  local gos = crosses(r.game, r.ev0, "go", 702)
  T.ok(#gos >= 1 and gos[1].why == "before", lb .. ": go before: " .. phases(r.game, r.ev0))
  T.eq(#crosses(r.game, r.ev0, "yield"), 0, lb .. ": no yield")
  T.eq(#guardEvents(r.game, "brake", r.ev0), 0, lb .. ": no guard braking")
  local drop = r.vDrop
  T.ok(drop <= 1, string.format("%s: the speed drop %.2f m/s", lb, drop))
  io.write(string.format("vown cross: go, %s: %s; speed drop %.2f m/s, least gap %.2f m, veh_ms %.3f\n", lb,
    phases(r.game, r.ev0), drop, r.gap[702] or -1, r.vehMs))
end

T.test("vown cross: the own car clears first -> go before, no braking", function() goCase(nil) end)
T.test("vown cross: the go at 24 fps", function() goCase(24) end)
T.test("vown cross: the go at 68 fps", function() goCase(68) end)

-- 3. A turning crossing car -----------------------------------------------------------------------

-- A car from the west turns left (radius 20 m, 8 m/s: 0.4 rad/s) across the
-- route 150 m ahead and on north 10 m east of it, reaching the route about
-- when the own car would: its zone is planned on the arc (fearless/cross
-- uses the turn rate), the own car keeps clear of it.
T.test("vown cross: a turning crossing car -> planned, no contact", function()
  local Y, R = nil, 20
  local r = run({speed = 15, maxS = 30,
    cars = function(_, _, y0, z)
      Y = y0 + 180
      local path = {{-200, Y, z}}
      for i = 0, 18 do
        local th = i * pi / 36
        path[#path + 1] = {-10 + R * sin(th), Y + R * (1 - cos(th)), z}
      end
      path[#path + 1] = {10, Y + 400, z}
      -- at the route (x = 0, 30 degrees into the arc) at about 6.5 s
      local sAt = 190 + R * pi / 6
      return {{id = 703, path = path, s0 = sAt - 8 * 6.5, speed = 8, offset = 0, len = 4.5, wid = 1.9}}
    end,
    ["until"] = function(g) return g.car.y > Y + 40 end})
  T.eq(r.hit, nil, "no contact")
  local cr = crosses(r.game, r.ev0, nil, 703)
  T.ok(#cr >= 1, "planned: " .. phases(r.game, r.ev0))
  T.ok(r.game.car.y > Y + 40, "went on past the crossing: " .. trail(r.game))
  T.eq(r.ended, nil, "no park")
  io.write(string.format("vown cross: turning: %s; vMax %.2f vMin %.2f m/s, least gap %.2f m, %d guard brakes, "
    .. "veh_ms %.3f\n", phases(r.game, r.ev0), r.vMax, r.vMin, r.gap[703] or -1, #guardEvents(r.game, "brake", r.ev0),
    r.vehMs))
end)

-- 4. A crossing car stops in the way -------------------------------------------------------------

-- A car crossing 150 m ahead at 8 m/s, reaching the route when the own car
-- would (yielded to), stops in the own lane (x = +1.75) for 8 s, then goes
-- on: the own car stops before it (TRAFFIC_WAIT, reason "crossing", no
-- park) and goes on once it has left.
local function stopCase(fps)
  local Y, HOLD = nil, 8
  local tAt = 5.9
  local tStop = tAt + 1.75 / 8
  local r = run({speed = 15, fps = fps, maxS = 40,
    cars = function(_, _, y0, z)
      Y = y0 + 150
      local function speed(t) return (t >= tStop and t < tStop + HOLD) and 0 or 8 end
      return {{id = 704, path = {{-200, Y, z}, {200, Y, z}}, s0 = 200 - 8 * tAt, speed = speed, offset = 0,
        len = 4.5, wid = 1.9}}
    end,
    ["until"] = function(g) return g.car.y > Y + 30 end})
  local lb = label(fps)
  T.eq(r.hit, nil, lb .. ": no contact")
  T.eq(r.ended, nil, lb .. ": no park: " .. trail(r.game))
  local waits = guardEvents(r.game, "wait", r.ev0)
  T.ok(#waits >= 1 and waits[1].reason == "crossing", lb .. ": waited for the crossing car: "
    .. tostring(waits[1] and waits[1].reason) .. " " .. phases(r.game, r.ev0))
  local go = guardEvents(r.game, "go", r.ev0)[1]
  T.ok(go ~= nil, lb .. ": the wait ended")
  T.ok(r.game.car.y > Y + 30, lb .. ": went on after it left")
  T.ok(r.stop and r.stop.front < Y - 0.95, lb .. ": stood before it")
  io.write(string.format("vown cross: stopped in the way, %s: %s; stood with the front %.2f m before its side, "
    .. "waited %s s, least gap %.2f m, %d guard brakes, veh_ms %.3f\n", lb, phases(r.game, r.ev0),
    r.stop and Y - 0.95 - r.stop.front or -1, tostring(go and go.waited), r.gap[704] or -1,
    #guardEvents(r.game, "brake", r.ev0), r.vehMs))
end

T.test("vown cross: a crossing car stops in the way -> TRAFFIC_WAIT crossing, on once it leaves",
  function() stopCase(nil) end)
T.test("vown cross: the stop in the way at 24 fps", function() stopCase(24) end)
T.test("vown cross: the stop in the way at 68 fps", function() stopCase(68) end)

-- 5. A late appearance ---------------------------------------------------------------------------

-- A crossing car at 10 m/s comes into view (behind a hedge) 5 m west of
-- the route when the own front (at about 20 m/s) is D m from it: the stop
-- no longer fits -> "late" (no stop planned), the guard keeps the bodies
-- apart (the car is through the own lane in about a second).
T.test("vown cross: a crossing car appears too late for a stop -> late, the guard keeps clear", function()
  local Y, D = nil, 18
  local r = run({speed = 15, maxS = 30,
    cars = function(_, _, y0, z)
      Y = y0 + 40
      return {{id = 705, path = {{-200, Y, z}, {200, Y, z}}, s0 = 0, speed = 10, offset = 0, len = 4.5, wid = 1.9,
        gone = true}}
    end,
    onFrame = function(game, _, rr)
      if not rr.spawned and game.car.y + OWN_FRONT >= Y - D then
        rr.spawned = {t = game.t, v = FC.speed(game.car)}
        FT.respawn(rr.F, 705, 195)
      end
    end,
    ["until"] = function(g) return g.car.y > Y + 30 end})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.spawned ~= nil, "spawned")
  local cr = crosses(r.game, r.ev0, nil, 705)
  T.ok(#cr >= 1 and cr[1].phase == "late", "late: " .. phases(r.game, r.ev0))
  T.ok(r.game.car.y > Y + 30, "went on: " .. trail(r.game))
  io.write(string.format("vown cross: late, at %.2f m/s %d m ahead: %s; %d guard brakes, vMin %.2f, least gap %.2f m, "
    .. "veh_ms %.3f\n", r.spawned and r.spawned.v or -1, D, phases(r.game, r.ev0), #guardEvents(r.game, "brake", r.ev0),
    r.vMin, r.gap[705] or -1, r.vehMs))
end)

-- 6. No pass while yielding -----------------------------------------------------------------------

-- A slower car (10 m/s) 150 m ahead in the own lane and a car crossing
-- between them when the own car would: while the own car yields to it, no
-- pass starts ("pass skip cross").
T.test("vown cross: a yield in force -> pass skip cross", function()
  local Y
  local r = run({speed = 15, maxS = 14,
    cars = function(_, line, y0, z)
      Y = y0 + 120
      return {laneCar(601, line, 150, 10), crossCar(706, Y, z, 5, 8)}
    end,
    ["until"] = function(g) return g.t > 12 end})
  T.eq(r.hit, nil, "no contact")
  T.ok(#crosses(r.game, r.ev0, "yield", 706) >= 1, "yielded: " .. phases(r.game, r.ev0))
  local sk = 0
  for _, e in ipairs(events(r.game, "pass", r.ev0)) do
    if e.rec.phase == "skip" and e.rec.why == "cross" then sk = sk + 1 end
  end
  T.ok(sk >= 1, "pass skip cross")
  io.write(string.format("vown cross: pass skip: %s; %d skip cross, least gap %.2f m\n", phases(r.game, r.ev0), sk,
    r.gap[706] or -1))
end)

-- (0.4.12 review 6) VEH.waitReason's "crossing" belongs to the track's
-- current generation: an old generation's crossPrev "yield" or crossSeen
-- mark never labels a car respawned under the same id, and a mark without
-- a generation (the old crossSeen[id] = true) no longer counts.
T.test("vown cross: 0.4.12 review 6: waitReason's crossing of an old generation -> none", function()
  local r = run({speed = 10, maxS = 1, cars = function() return {} end})
  local V, st = vown(r.game).debugVeh(), vown(r.game).debugState()
  T.ok(st ~= nil, "the driver's state")
  if not st then return end
  local saved = {st.traffic, st.crossPrev, st.crossSeen, st.cornerWait, st.narrowStop, st.pkObs}
  st.cornerWait, st.narrowStop, st.pkObs = nil, nil, nil
  st.traffic = {tracks = {[77] = {gen = 2, class = "car"}}}
  st.crossSeen = nil
  st.crossPrev = {[77] = {action = "yield", gen = 1}}
  T.eq(V.waitReason(77), nil, "an old generation's yield: none")
  st.crossPrev = {[77] = {action = "yield", gen = 2}}
  T.eq(V.waitReason(77), "crossing", "the current generation's yield")
  st.crossPrev = nil
  st.crossSeen = {[77] = 1}
  T.eq(V.waitReason(77), nil, "an old generation's crossing mark: none")
  st.crossSeen = {[77] = true}
  T.eq(V.waitReason(77), nil, "a mark without a generation: none")
  st.crossSeen = {[77] = 2}
  T.eq(V.waitReason(77), "crossing", "the current generation's mark")
  st.traffic, st.crossPrev, st.crossSeen, st.cornerWait, st.narrowStop, st.pkObs =
    saved[1], saved[2], saved[3], saved[4], saved[5], saved[6]
end)

-- (0.4.12 re-review, finding 5) An old generation's yield in st.crossPrev never reaches cross.plan: it became
-- a "release" record under the new generation in the next crossStep (stamped with it, crossSeen marked) and
-- labelled a car respawned under the same id "crossing". crossSeen marks only the current observation's cars.
T.test("vown cross: 0.4.12 re-review 5: an old generation's yield -> no release record, no crossing mark",
  function()
  local r = run({speed = 10, maxS = 1, cars = function() return {} end})
  local V, st = vown(r.game).debugVeh(), vown(r.game).debugState()
  T.ok(st ~= nil and st.prof ~= nil and st.dims ~= nil, "the driver's state with a profile")
  if not (st and st.prof and st.dims) then return end
  local saved = {st.traffic, st.crossPrev, st.crossSeen, st.cornerWait, st.narrowStop, st.pkObs, st.crossStop,
    st.limName}
  local plan, seenPrev = V.CR.plan, "none"
  V.CR.plan = function(_, ego, style, prev, opts)
    seenPrev = prev and prev[77] or false
    return plan({tracks = {}}, ego, style, prev, opts)
  end
  st.cornerWait, st.narrowStop, st.pkObs, st.limName = nil, nil, nil, nil
  st.traffic = {tracks = {[77] = {gen = 2, class = "car"}}}
  st.crossSeen = nil
  st.crossPrev = {[77] = {action = "yield", why = "yield", gen = 1}}
  local c = {send = function() end}
  local okCall, err = pcall(V.crossStep, c, {u = 10, speed = 10}, {s = 5})
  V.CR.plan = plan
  T.ok(okCall, "crossStep ran: " .. tostring(err))
  T.eq(seenPrev, false, "the old generation's yield not passed to cross.plan")
  T.eq(st.crossPrev and st.crossPrev[77], nil, "no release record for it")
  T.eq(st.crossSeen and st.crossSeen[77], nil, "no crossing mark")
  T.eq(V.waitReason(77), nil, "waitReason: none")
  -- the current generation's yield is still released (and marked from no new observation)
  st.crossSeen = nil
  st.crossPrev = {[77] = {action = "yield", why = "yield", gen = 2}}
  V.CR.plan = function(_, ego, style, prev, opts) return plan({tracks = {}}, ego, style, prev, opts) end
  okCall, err = pcall(V.crossStep, c, {u = 10, speed = 10}, {s = 5})
  V.CR.plan = plan
  T.ok(okCall, "crossStep ran: " .. tostring(err))
  local d = st.crossPrev and st.crossPrev[77]
  T.ok(d and d.why == "release" and d.gen == 2, "the current generation's yield released")
  T.eq(st.crossSeen and st.crossSeen[77], nil, "a release with no observation: no crossing mark")
  st.traffic, st.crossPrev, st.crossSeen, st.cornerWait, st.narrowStop, st.pkObs, st.crossStop, st.limName =
    saved[1], saved[2], saved[3], saved[4], saved[5], saved[6], saved[7], saved[8]
end)

-- (q157) crossStep hands cross.plan the clock (a slow car's yield holds through its zone's loss);
-- (q157 review) a new driving path moves the crossing stops (st.crossStop and the kept yields) onto it.
T.test("vown cross q157: crossStep passes the clock, crossRemap moves the crossing stops to a new path", function()
  local r = run({speed = 10, maxS = 1, cars = function() return {} end})
  local V, st = vown(r.game).debugVeh(), vown(r.game).debugState()
  T.ok(st ~= nil and st.prof ~= nil and st.dims ~= nil, "the driver's state with a profile")
  if not (st and st.prof and st.dims) then return end
  local saved = {st.traffic, st.crossPrev, st.crossSeen, st.crossStop, st.limName}
  local plan, gotT = V.CR.plan, nil
  V.CR.plan = function(_, ego, style, prev, opts)
    gotT = opts and opts.t
    return plan({tracks = {}}, ego, style, prev, opts)
  end
  st.limName, st.traffic, st.crossPrev = nil, {tracks = {}}, {}
  local okCall, err = pcall(V.crossStep, {send = function() end}, {u = 10, speed = 10}, {s = 5})
  V.CR.plan = plan
  T.ok(okCall, "crossStep ran: " .. tostring(err))
  T.eq(gotT, st.t, "the clock passed")
  local P = r.game.venv.require("fearless/path")
  local function line(y0)
    local nodes = {}
    for y = y0, 300, 5 do nodes[#nodes + 1] = {x = 0, y = y, z = 0, hw = 3.5} end
    return P.build(nodes, {smoothIter = 0, smoothZIter = 0})
  end
  local old, new = line(0), line(-100)
  st.crossStop = {stopS = 150, id = 9}
  st.crossPrev = {[9] = {action = "yield", stopS = 150}, [8] = {action = "go", why = "release"}}
  V.crossRemap(old, new)
  T.ok(abs(st.crossStop.stopS - 250) < 0.5, "the binding stop moved: " .. tostring(st.crossStop.stopS))
  T.ok(abs(st.crossPrev[9].stopS - 250) < 0.5, "the kept yield's stop moved: " .. tostring(st.crossPrev[9].stopS))
  T.eq(st.crossPrev[8].stopS, nil, "a release has no stop")
  st.traffic, st.crossPrev, st.crossSeen, st.crossStop, st.limName = saved[1], saved[2], saved[3], saved[4], saved[5]
end)

-- (q134 review) A crossing car that stopped on the own half, yawed, is class "stopped" and fearless/parked's
-- "same" blocker since q134: while the crossing plan yields to it, it is the crossing wait's, and the
-- evader's accept turns a line round it down.
T.test("vown cross: q134 review: a car yielded to at a crossing is not the parked probe's", function()
  local r = run({speed = 10, maxS = 1, cars = function() return {} end})
  local V, st = vown(r.game).debugVeh(), vown(r.game).debugState()
  T.ok(st ~= nil, "the driver's state")
  if not st then return end
  local saved = {st.crossPrev, st.obstacle, st.traffic}
  st.traffic = {tracks = {[77] = {gen = 1, class = "stopped"}, [79] = {gen = 1, class = "parked"}}}
  st.crossPrev = {[79] = {action = "yield", gen = 1}}
  T.eq(V.crossYields(79), false, "a parked car yielded to: still the probe's")
  st.crossPrev = {[77] = {action = "yield", gen = 1}}
  T.eq(V.crossYields(77), true, "a yield in force")
  T.eq(V.crossYields(78), false, "another car")
  st.crossPrev = {[77] = {action = "go", gen = 1}}
  T.eq(V.crossYields(77), false, "a go: not yielded")
  st.crossPrev = {[77] = {action = "yield", gen = 1}}
  st.obstacle = {track = 77}
  local ok, why = V.accept(nil, {}, {})
  T.eq(ok, false, "accept turns the line down")
  T.eq(why, "cross", "why cross")
  st.crossPrev, st.obstacle, st.traffic = saved[1], saved[2], saved[3]
end)
