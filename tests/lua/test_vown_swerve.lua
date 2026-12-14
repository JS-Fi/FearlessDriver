-- q140a (0.4.29 drive, docs/briefs/q140a_oncoming_swerve.md): Fearless does not brake for an oncoming car
-- unless there is no way past it.
--  A: an oncoming car in the own lane on a wide road (it turned round at a junction): the line goes to the free
--     side by the car's lateral position (meet event phase "swerve"), no stop, no brake, no contact; no corridor:
--     the guard still brakes (last resort).
--  B: an oncoming car in its own lane on a wide road whose body clears the own line by 0.46 m: no guard brake, no
--     near-stop (the guard's own envelope, GD.LANE_TOL; no skip of the car: test_guard has the unsafe cases).
-- Pure maths of meet.swerve / meet.swerveRaise first. The scenes run on the fake's left-hand traffic (st.rhd).
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end
local T = require("testlib")
local FT = require("fake_traffic")
local FC = require("fake_car")
local H = require("ge_drive")
local MT = require("fearless/meet")
local LN = require("fearless/line")
local newGame, step, events, startOwn, geState = H.newGame, H.step, H.events, H.startOwn, H.geState

local abs, min, max, cos, sin, sqrt, huge = math.abs, math.min, math.max, math.cos, math.sin, math.sqrt, math.huge

T.test("meet.swerve: the free sides of an oncoming car over the own line, none when it clears", function()
  local o = {d = 1.29, len = 4.74, wid = 2.12, dpsi = 0, ownD = 1.2, halfWidth = 1.0, pad = 0.4}
  local b, pref = MT.swerve(o)
  T.eq(pref, "neg", "right-hand traffic: the centre side (the vacated lane) is the left")
  T.near(b.neg, 1.29 - 1.06 - 1.4, 1e-9, "neg = the car's left side less pad and halfWidth")
  T.near(b.pos, 1.29 + 1.06 + 1.4, 1e-9, "pos = its right side plus both")
  o.rhd = true
  local _, p2 = MT.swerve(o)
  T.eq(p2, "pos", "left-hand traffic: the centre side is the right")
  o.d = -1.6
  T.eq(MT.swerve(o), nil, "a car in its own lane (centre 2.8 m off the line) clears the band")
  o.d = -1.0
  T.ok(MT.swerve(o) ~= nil, "overlap at 2.2 m")
  o.hold = -1
  T.eq(MT.swerve(o), nil, "(a negative hold shrinks the band)")
end)

T.test("meet.swerveRaise: opens the side passed on, caps the free side, the least pad, none when closed", function()
  local sw = {pref = "neg", b = {neg = {-1.0, -0.4}, pos = {2.0, 1.5}}, sA = 20, sZ = 40, openA = 5}
  local p = {s = 30}
  local lo, hi = MT.swerveRaise(p, 0.3, 2.0, sw, 3.0, 3.0, 0.5)
  T.near(lo, -3.0, 1e-9, "the left bound opened to the road's room")
  T.near(hi, -1.0, 1e-9, "the upper bound capped at the full pad's bound")
  T.eq(p.swerve, true, "marked")
  p = {s = 10}
  lo, hi = MT.swerveRaise(p, 0.3, 2.0, sw, 3.0, 3.0, 0.5)
  T.near(lo, -3.0, 1e-9, "before the cap only the opening")
  T.near(hi, 2.0, 1e-9, "the upper bound unchanged")
  lo, hi = MT.swerveRaise({s = 30}, 0.3, 2.0, sw, 2.3, 3.0, 0.5)
  T.near(hi, -1.0, 1e-9, "room 2.3: the full pad leaves 1.3 m")
  lo, hi = MT.swerveRaise({s = 30}, 0.3, 2.0, sw, 1.2, 3.0, 0.5)
  T.near(hi, -0.7, 1e-9, "room 1.2: the full pad leaves 0.2 m: as far out as the room allows (a corridor w), not under the least pad")
  lo, hi = MT.swerveRaise({s = 30}, 0.3, 2.0, sw, 1.0, 3.0, 0.5)
  T.near(hi, -0.5, 1e-9, "room 1.0: the same, the least pad (-0.4) leaves 0.6 m, the corridor w is out to -0.5")
  lo, hi = MT.swerveRaise({s = 30}, 0.3, 2.0, sw, 0.5, 3.0, 0.5)
  T.near(lo, 2.0, 1e-9, "no corridor on the left: the other side (lo)")
  T.near(hi, 3.0, 1e-9, "the other side (hi: its room)")
  lo, hi = MT.swerveRaise({s = 30}, 0.3, 2.0, sw, 0.5, 1.2, 0.5)
  T.near(lo, 0.3, 1e-9, "no corridor on either side: no swerve (lo)")
  T.near(hi, 2.0, 1e-9, "no swerve (hi)")
  lo = MT.swerveRaise({s = 50}, 0.3, 2.0, sw, 3.0, 3.0, 0.5)
  T.near(lo, 0.3, 1e-9, "beyond the stretch nothing")
end)

T.test("meet.swerveRaise: a side whose bounds are emptied (the traffic check failed) is never switched to "
  .. "(q140A review)", function()
  local sw = {pref = "neg", b = {neg = {-1.0, -0.4}, pos = {}}, sA = 20, sZ = 40, openA = 5}
  local lo, hi = MT.swerveRaise({s = 30}, 0.3, 2.0, sw, 0.5, 3.0, 0.5)
  T.near(lo, 0.3, 1e-9, "no corridor on the left, the right is unchecked: no swerve (lo)")
  T.near(hi, 2.0, 1e-9, "no swerve (hi)")
  sw.b.pos = {2.0, 1.5}
  lo = MT.swerveRaise({s = 30}, 0.3, 2.0, sw, 0.5, 3.0, 0.5)
  T.near(lo, 2.0, 1e-9, "(with the right's bounds kept it is taken, as before)")
end)

local OWN_W0, OWN_HL, OWN_OFF = 2.0, 2.35, -0.14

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

local function onRoute(line, S, x, y)
  local best, bs, bl = huge, 0, 0
  for i = 1, #line - 1 do
    local a, b = line[i], line[i + 1]
    local ex, ey = b[1] - a[1], b[2] - a[2]
    local l2 = ex * ex + ey * ey
    local t = l2 > 1e-9 and max(0, min(1, ((x - a[1]) * ex + (y - a[2]) * ey) / l2)) or 0
    local d = (x - a[1] - ex * t) ^ 2 + (y - a[2] - ey * t) ^ 2
    if d < best then
      local l = sqrt(l2)
      best, bs = d, S[i] + t * l
      bl = l > 1e-9 and ((x - a[1]) * ey - (y - a[2]) * ex) / l or 0
    end
  end
  return bs, bl
end

local function noLanesRhd(g)
  local names = g.names
  for i = 1, #names - 1 do
    local a, b = names[i], names[i + 1]
    local edge = {drivability = 1, oneWay = false, inNode = a, outNode = b}
    g.mapNodes[a].links[b], g.mapNodes[b].links[a] = edge, edge
  end
  g.genv.map.getRoadRules = function() return {rightHandDrive = true} end
end

-- One meeting on a two-way road of half-width o.hw: the own car at o.speed, the oncoming car o.car on the
-- reversed route (offset: its side in its own frame; -1.3 = its lane, +1.3 = the own lane), o.s0 ahead.
-- r: contact, vLo (the least speed while the car is ahead), minGap (body gap while beside), latMax (the own
-- car's greatest offset to the oncoming side of the route, rhd: positive), evs (meet / veh_guard events).
local function run(o)
  local game = newGame({segments = {{len = 900}}, car = {speed = o.speed},
    setup = function(g)
      for _, n in pairs(g.mapNodes) do n.radius = o.hw end
      noLanesRhd(g)
    end})
  game.venv.obj.getInitialWidth = function() return OWN_W0 end
  local line, back = routeLine(game), routeLine(game, true)
  local S = arcs(line)
  local car = o.car
  car.path, car.s0 = back, S[#S] - o.s0
  local cars = {car}
  for _, m in ipairs(o.more or {}) do
    m.path, m.s0 = back, S[#S] - (m.at or o.s0)
    cars[#cars + 1] = m
  end
  local F = FT.install(game, cars, {rhd = true})
  local r = {game = game, ev0 = #game.events + 1, vLo = huge, minGap = huge, latMax = -huge}
  startOwn(game)
  H.vown(game).debugVeh().SWERVE_ON = o.swerve ~= false -- (the swerve is on by default, VEH.SWERVE_ON)
  local t1 = game.t + (o.maxS or 30)
  local prevAhead
  while game.t < t1 do
    step(game)
    local c = game.car
    local box = {x = c.x + cos(c.th) * OWN_OFF, y = c.y + sin(c.th) * OWN_OFF, yaw = c.th, hl = OWN_HL, hw = OWN_W0 / 2}
    if #FT.touching(F, box) > 0 and not r.hit then r.hit = string.format("contact at t %.2f", game.t) end
    local sOwn, latOwn = onRoute(line, S, box.x, box.y)
    local b = FT.boxes(F)[car.id]
    if b then
      local sO, latO = onRoute(line, S, b.x, b.y)
      local ahead = sO - sOwn
      if ahead > 0 and game.t > 2 then r.vLo = min(r.vLo, FC.speed(c)) end
      if abs(ahead) < OWN_HL + car.len / 2 then r.minGap = min(r.minGap, abs(latO - latOwn) - OWN_W0 / 2 - b.hw) end
      if ahead > 0 and ahead < 40 then r.latMax = max(r.latMax, latOwn) end
      if prevAhead and prevAhead > 0 and ahead <= 0 and not r.meet then r.meet = {t = game.t, v = FC.speed(c)} end
      prevAhead = ahead
    end
    if r.meet and game.t > r.meet.t + 3 then break end
    local gs = geState(game)
    if gs == "parked" or gs == "manual" then break end
  end
  r.sw, r.brake = {}, 0
  for _, e in ipairs(events(game, "meet", r.ev0)) do
    if e.rec.phase == "swerve" then r.sw[#r.sw + 1] = e.rec end
  end
  for _, e in ipairs(events(game, "veh_guard", r.ev0)) do
    if e.rec.action == "brake" then r.brake = r.brake + 1 end
  end
  return r
end

local function report(label, r)
  io.write(string.format("vown swerve %s: vLo %.2f, latMax %.2f, minGap %.2f, met %s, swerve %d, brake %d, %s\n",
    label, r.vLo, r.latMax, r.minGap, tostring(r.meet ~= nil), #r.sw, r.brake, tostring(r.hit)))
end

T.test("vown swerve (A): an oncoming car in the own lane on a 6.2 m road -> a swerve event, the line goes over "
  .. "to the oncoming side (the lane the car vacated), no contact, no brake, no stop", function()
  local r = run({hw = 3.1, speed = 14, s0 = 260, swerve = true,
    car = {id = 24662, len = 4.74, wid = 2.12, offset = 1.3, speed = 10}})
  report("(A)", r)
  T.ok(#r.sw >= 1, "a swerve event")
  T.eq(r.sw[1].reason, "oncoming_lat", "its reason")
  T.ok(r.latMax > 1.0, "the own car went over to the oncoming side: " .. tostring(r.latMax))
  T.eq(r.hit, nil, "no contact")
  T.eq(r.brake, 0, "no guard brake")
  T.ok(r.vLo > 15, "no stop, no slowdown: the least speed " .. tostring(r.vLo))
  T.ok(r.minGap > 0.5, "the bodies pass with room: " .. tostring(r.minGap))
end)

-- (the same meeting from nearer by: the record starts later, the shift is shorter; the line is out before the bodies)
for _, c in ipairs({{200, 10}, {150, 10}, {110, 10}, {110, 25, 25}}) do
  T.test("vown swerve (A3): the same meeting from " .. c[1] .. " m, the oncoming car at " .. c[2] .. " m/s -> no contact, no stop",
    function()
    local r = run({hw = 3.1, speed = c[3] or 14, s0 = c[1], swerve = true,
      car = {id = 24662, len = 4.74, wid = 2.12, offset = 1.3, speed = c[2]}})
    report("(A3 " .. c[1] .. "/" .. c[2] .. ")", r)
    T.eq(r.hit, nil, "no contact")
    T.ok(r.vLo > 10, "no stop: the least speed " .. tostring(r.vLo))
  end)
end

T.test("vown swerve (A2): the same car on a 4.6 m road with no corridor beside it -> no swerve (the guard's "
  .. "last resort stays)", function()
  local r = run({hw = 2.3, speed = 14, s0 = 260, swerve = true,
    car = {id = 24662, len = 4.74, wid = 2.12, offset = 1.3, speed = 10}})
  report("(A2)", r)
  T.eq(#r.sw, 0, "no swerve record where no corridor fits")
  T.ok(r.brake >= 1, "the guard brakes")
end)

T.test("vown swerve (B): an oncoming car in its own lane on a 6.4 m road at 12 m/s, bodies 0.46 m apart -> no "
  .. "guard brake, driven through at speed", function()
  -- (offset -1.0: the 2.28 m car's near side 0.14 m over the divider, as the 0.4.29 log's d -1.3 at q142)
  local r = run({hw = 3.2, speed = 12, s0 = 260,
    car = {id = 24620, len = 5.41, wid = 2.28, offset = -1.0, speed = 10}})
  report("(B)", r)
  T.eq(r.hit, nil, "no contact")
  T.ok(r.minGap > 0.3 and r.minGap < 0.6, "the bodies pass 0.46 m apart: " .. tostring(r.minGap))
  T.eq(r.brake, 0, "no guard brake")
  T.ok(r.vLo > 6, "no near-stop: the least speed " .. tostring(r.vLo))
end)

T.test("vown swerve (B2): production's meetEntryOffset in a lane entry -> the measured offset (1.4 m off the "
  .. "target) at 30 m of gap, nil at 60 m (the return time suffices); test_guard brakes on that offset", function()
  local game = newGame({segments = {{len = 900}}, car = {speed = 14}, setup = function(g) noLanesRhd(g) end})
  startOwn(game)
  local VEH = H.vown(game).debugVeh()
  local st = H.vown(game).debugState()
  local P = require("fearless/path")
  local nodes = {}
  for y = -100, 600, 5 do nodes[#nodes + 1] = {x = 0, y = y, z = 0, hw = 3.5} end
  local path = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
  for _, p in ipairs(path.pts) do p.dev = p.y <= 5 and 1.4 or 0 end -- (the line is 1.4 m off its target here)
  st.path, st.laneEntry, st.pass, st.laneBuild = path, true, nil, nil
  st.dims = {front = 3.6, rear = 1.0, halfWidth = 0.95}
  local k = {u = 15, rx = 0, ry = 0, fx = 0, fy = 1, z = 0}
  local pr = P.project(path, k.rx, k.ry, nil, k.z)
  local rt = VEH.LM.returnTime(1.4, VEH.style())
  T.ok(rt > (30 - 5) / (15 + 11.6) and rt < (60 - 5) / (15 + 11.6),
    "the 1.4 m return takes " .. rt .. " s: more than the 30 m gap's time, less than the 60 m gap's")
  local off30 = VEH.meetEntryOffset(k, pr, 30, 11.6, 5)
  T.ok(off30 ~= nil and abs(off30 - 1.4) < 0.15, "30 m: the measured offset " .. tostring(off30))
  T.eq(VEH.meetEntryOffset(k, pr, 60, 11.6, 5), nil, "60 m: the return suffices (nil)")
end)

T.test("vown swerve (C): the free side holds another oncoming car -> no swerve record, the guard stays the last "
  .. "resort", function()
  local r = run({hw = 3.1, speed = 14, s0 = 260, swerve = true,
    car = {id = 24662, len = 4.74, wid = 2.12, offset = 1.3, speed = 10},
    more = {{id = 24663, len = 4.5, wid = 1.9, offset = -1.3, speed = 10, at = 285}}})
  report("(C)", r)
  T.eq(#r.sw, 0, "no swerve over to a lane with a car in it")
end)

T.test("vown swerve (D): the swerve switched off (VEH.SWERVE_ON = false) -> scene A has no swerve record", function()
  local r = run({hw = 3.1, speed = 14, s0 = 260, swerve = false,
    car = {id = 24662, len = 4.74, wid = 2.12, offset = 1.3, speed = 10}})
  report("(D)", r)
  T.eq(#r.sw, 0, "no swerve record with the flag off")
end)

T.test("vown swerve (E): switching the swerve off clears a record left over (no lane|w key, no swerve bounds)",
  function()
  local game = newGame({segments = {{len = 900}}, car = {speed = 14},
    setup = function(g)
      for _, n in pairs(g.mapNodes) do n.radius = 3.1 end
      noLanesRhd(g)
    end})
  game.venv.obj.getInitialWidth = function() return OWN_W0 end
  local line, back = routeLine(game), routeLine(game, true)
  local S = arcs(line)
  FT.install(game, {{id = 24662, len = 4.74, wid = 2.12, offset = 1.3, speed = 10, path = back, s0 = S[#S] - 260}},
    {rhd = true})
  startOwn(game)
  local VEH = H.vown(game).debugVeh()
  local st = H.vown(game).debugState()
  VEH.SWERVE_ON = true
  local t1 = game.t + 12
  while game.t < t1 and not st.swerve do step(game) end
  T.ok(st.swerve ~= nil, "a swerve record with the flag on")
  VEH.SWERVE_ON = false
  for _ = 1, 60 do step(game) end
  T.eq(st.swerve, nil, "the record is gone with the flag off")
end)

T.test("vown swerve cap: nil while the shift fits in the way to the bodies, else the fastest speed it fits at "
  .. "(never under SWERVE_VMIN)", function()
  local game = newGame({segments = {{len = 900}}, car = {speed = 14}, setup = function(g) noLanesRhd(g) end})
  startOwn(game)
  local VEH = H.vown(game).debugVeh()
  local st = H.vown(game).debugState()
  local P = require("fearless/path")
  local nodes = {}
  for y = -100, 600, 5 do nodes[#nodes + 1] = {x = 0, y = y, z = 0, hw = 3.5} end
  local path = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
  st.path, st.pass, st.laneBuild = path, nil, nil
  st.dims = {front = 3.6, rear = 1.0, halfWidth = 0.95}
  local k = {u = 25, rx = 0, ry = 0, fx = 0, fy = 1, z = 0}
  local function cap(ds, u, h)
    k.u = u
    st.swerve = {m = {gap = ds, ds = ds, vO = 0, len = 4.5}, mt = st.t, pref = "pos", b = {pos = {h + 0.3, h}, neg = {}}}
    return VEH.swerveCap(k)
  end
  -- (the line at 0, the least bound 1.5 m out: room = ds - (4.6 + 4.5) / 2 with no closing speed)
  T.eq(cap(120, 25, 1.5), nil, "120 m: the shift (~30 m at 25 m/s) fits, no cap")
  local c1 = cap(30, 25, 1.5)
  T.ok(c1 ~= nil and c1 < 25 and c1 >= VEH.SWERVE_VMIN, "30 m: a cap under the speed " .. tostring(c1))
  local c2 = cap(30, 25, 0.8)
  T.ok(c2 == nil or c2 > c1, "a smaller shift allows more speed " .. tostring(c2))
  T.eq(cap(5, 25, 1.5), VEH.SWERVE_VMIN, "no room: the floor")
  T.eq(cap(30, 25, 0.0), nil, "no shift left: no cap")
  local c3 = cap(30, 40, 1.5)
  T.ok(c3 == c1, "the cap does not depend on the speed it is asked at: " .. tostring(c3) .. " vs " .. tostring(c1))
  st.swerve = nil
end)

local function straightPath()
  local P = require("fearless/path")
  local nodes = {}
  for y = -100, 600, 5 do nodes[#nodes + 1] = {x = 0, y = y, z = 0, hw = 3.5} end
  return P.build(nodes, {smoothIter = 0, smoothZIter = 0}), P
end

T.test("vown swerve cap: the way to the bodies is read per candidate speed (q140A review: 52 m, 25 / 20 m/s, 2.5 m)",
  function()
  local game = newGame({segments = {{len = 900}}, car = {speed = 14}, setup = function(g) noLanesRhd(g) end})
  startOwn(game)
  local VEH = H.vown(game).debugVeh()
  local st = H.vown(game).debugState()
  st.path = straightPath()
  st.pass, st.laneBuild = nil, nil
  st.dims = {front = 3.6, rear = 1.0, halfWidth = 0.95}
  local k = {u = 25, rx = 0, ry = 0, fx = 0, fy = 1, z = 0}
  st.swerve = {m = {gap = 52, ds = 52, vO = 20, len = 4.5}, mt = st.t, pref = "pos", b = {pos = {2.8, 2.5}, neg = {}}}
  local c = VEH.swerveCap(k)
  T.ok(c ~= nil and c >= VEH.SWERVE_VMIN and c < 25, "a cap under the speed: " .. tostring(c))
  local half = (3.6 + 1.0 + 4.5) / 2
  local function room(v) return 52 * v / (v + 20) - half end
  T.ok(LN.laneEntryLength(2.5, c) <= room(c) or c == VEH.SWERVE_VMIN,
    string.format("the shift fits the way at the capped speed itself: needs %.2f m, the bodies meet at %.2f m",
      LN.laneEntryLength(2.5, c), room(c)))
  -- (read at the current speed for every candidate, as before, the answer was a speed it does not fit at)
  local old = 0
  for v = 25, VEH.SWERVE_VMIN, -0.5 do
    if LN.laneEntryLength(2.5, v) <= room(25) then old = v break end
  end
  T.ok(c < old, "the cap is below the old (current-speed) answer " .. tostring(old))
  st.swerve = nil
end)

T.test("vown swerve: the other side's bounds are kept only when its traffic check passes (q140A review)", function()
  local game = newGame({segments = {{len = 900}}, car = {speed = 14}, setup = function(g) noLanesRhd(g) end})
  startOwn(game)
  local VEH = H.vown(game).debugVeh()
  local st = H.vown(game).debugState()
  st.path = straightPath()
  st.dims = {front = 3.6, rear = 1.0, halfWidth = 0.95}
  local tr, m = {d = 0}, {id = 1, s = 50, len = 4.5}
  local pr, k = {s = 0}, {u = 10}
  local b = {neg = {-1.0, -0.5}, pos = {2.0, 1.5}}
  st.traffic = {tracks = {}}
  local p, o, key = VEH.swerveSafe(tr, m, "neg", b, pr, k)
  T.eq(p, "neg", "free road: the preferred side")
  T.eq(#o.pos, 2, "the other side's bounds kept")
  T.eq(key, "neg+", "its key")
  st.traffic.tracks[7] = {class = "oncoming", x = 2, y = -40, d = 2.5, speed = 10, len = 4.5}
  p, o, key = VEH.swerveSafe(tr, m, "neg", b, pr, k)
  T.eq(p, "neg", "a car on the other side: the preferred side stays")
  T.eq(#o.pos, 0, "the other side's bounds emptied (swerveRaise cannot switch to it)")
  T.eq(key, "neg", "its key")
  st.traffic.tracks[7].d, st.traffic.tracks[7].x = -2.5, -2
  p = VEH.swerveSafe(tr, m, "neg", b, pr, k)
  T.eq(p, nil, "a car on the preferred side: no swerve")
  st.traffic = nil
end)

T.test("vown swerve: the frozen pad is refreshed upward as the remaining time grows (q140A review)", function()
  local game = newGame({segments = {{len = 900}}, car = {speed = 14},
    setup = function(g)
      for _, n in pairs(g.mapNodes) do n.radius = 3.1 end
      noLanesRhd(g)
    end})
  game.venv.obj.getInitialWidth = function() return OWN_W0 end
  local line, back = routeLine(game), routeLine(game, true)
  local S = arcs(line)
  FT.install(game, {{id = 24662, len = 4.74, wid = 2.12, offset = 1.3, speed = 10, path = back, s0 = S[#S] - 260}},
    {rhd = true})
  startOwn(game)
  local VEH = H.vown(game).debugVeh()
  local st = H.vown(game).debugState()
  local t1 = game.t + 12
  while game.t < t1 and not st.swerve do step(game) end
  T.ok(st.swerve ~= nil, "a swerve record")
  local fast = VEH.swerveFullPad({gap = 48, vO = 2, len = 4.5}, 20)
  local slow = VEH.swerveFullPad({gap = 22.5, vO = 2, len = 4.5}, 3)
  T.ok(slow > fast, string.format("braking hard to 3 m/s with 22.5 m left asks a wider pad: %.3f vs %.3f", slow, fast))
  st.swerve.padFull = 0
  for _ = 1, 10 do step(game) end
  T.ok(st.swerve and st.swerve.padFull > 0.1, "a stored pad below today's is raised: " .. tostring(st.swerve and st.swerve.padFull))
  st.swerve.padFull = 9
  for _ = 1, 10 do step(game) end
  T.eq(st.swerve and st.swerve.padFull, 9, "a stored pad above today's is kept")
end)
