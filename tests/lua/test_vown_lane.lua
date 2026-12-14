-- The own driver's lane mode (docs/v0.4-traffic-plan.md 5, 10.6, 10.8;
-- 0.4.0 subtask 10.3): fearless_main with the real vehicle side on the fake
-- car, lane counts on the fake map's edges (as test_lanes.lua linkTrack) and
-- scripted cars (tests/lua/fake_traffic.lua). An empty road drives the full
-- road; traffic within sight puts the car in its own lane before the
-- meeting (or slows it when the way in does not fit), back to the full road
-- laneHold s after; one-way roads stay full; a narrow two-way road meets at
-- style.narrowMeet. Any contact between the own body and another car's,
-- checked every frame, fails the test.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end
local T = require("testlib")
local FC = require("fake_car")
local FT = require("fake_traffic")
local R = require("fake_rays")
local H = require("ge_drive")
local SIM = require("sim")
local FW = require("fake_world")
local main, vown, newGame, step, events, trail, startOwn, geState =
  H.main, H.vown, H.newGame, H.step, H.events, H.trail, H.startOwn, H.geState

local abs, min, max, cos, sin, sqrt, huge = math.abs, math.min, math.max, math.cos, math.sin, math.sqrt, math.huge
local function num(x) return type(x) == "number" and x == x and x > -huge and x < huge end

-- The own body (fake_car: 2.16 m ahead of the CG, 2.44 m behind it; the
-- track 1.6 m plus the tyres): its centre 0.14 m behind the CG.
local OWN_HL, OWN_HW, OWN_OFF = 2.3, 0.925, -0.14
local function ownBox(game, hw)
  local c = game.car
  return {x = c.x + cos(c.th) * OWN_OFF, y = c.y + sin(c.th) * OWN_OFF, yaw = c.th, hl = OWN_HL, hw = hw or OWN_HW}
end

-- Lane counts on every edge of the route (inNode first: lanes as seen
-- along the route), one-way or two-way; rhd: left-hand traffic.
local function laneTrack(g, lanes, oneWay, rhd)
  local names = g.names
  for i = 1, #names - 1 do
    local a, b = names[i], names[i + 1]
    local edge = {drivability = 1, oneWay = oneWay == true, lanes = lanes, inNode = a, outNode = b}
    g.mapNodes[a].links[b], g.mapNodes[b].links[a] = edge, edge
  end
  if rhd then g.genv.map.getRoadRules = function() return {rightHandDrive = true} end end
end

-- The route's node polyline (reversed: from the far end back).
local function routeLine(game, reversed)
  local out = {}
  for i = 1, #game.names do
    local p = game.mapNodes[game.names[reversed and #game.names + 1 - i or i]].pos
    out[#out + 1] = {p.x, p.y, p.z}
  end
  return out
end

-- Arc lengths of a polyline.
local function arcs(line)
  local S = {0}
  for i = 2, #line do
    S[i] = S[i - 1] + sqrt((line[i][1] - line[i - 1][1]) ^ 2 + (line[i][2] - line[i - 1][2]) ^ 2)
  end
  return S
end

-- (x, y) on the route: s and the lateral offset (right-positive), searched
-- around hint (a segment index); returns s, lat, i.
local function onRoute(line, S, x, y, hint)
  local best, bs, bl, bi = huge, 0, 0, 1
  local lo, hi = 1, #line - 1
  if hint then lo, hi = max(1, hint - 12), min(#line - 1, hint + 12) end
  for i = lo, hi do
    local a, b = line[i], line[i + 1]
    local ex, ey = b[1] - a[1], b[2] - a[2]
    local l2 = ex * ex + ey * ey
    local t = l2 > 1e-9 and max(0, min(1, ((x - a[1]) * ex + (y - a[2]) * ey) / l2)) or 0
    local qx, qy = a[1] + ex * t, a[2] + ey * t
    local d = (x - qx) ^ 2 + (y - qy) ^ 2
    if d < best then
      local l = sqrt(l2)
      best, bi = d, i
      bs = S[i] + t * l
      bl = l > 1e-9 and ((x - a[1]) * ey - (y - a[2]) * ex) / l or 0
    end
  end
  return bs, bl, bi
end

local function lineEvents(game, from)
  local out = {}
  for _, e in ipairs(events(game, "line", from)) do out[#out + 1] = e end
  return out
end

local function guardBrakes(game, from)
  local out = {}
  for _, e in ipairs(events(game, "veh_guard", from)) do
    if e.rec.action == "brake" then out[#out + 1] = e.rec end
  end
  return out
end

-- The meeting m with car id under its graded cap (0.4.3 L3, vown
-- VEH.meetCapV): at most the least cap run r saw for it + 0.5; none from a
-- body gap of meetFreeGapHi. Returns the text "cap <v> at gap <g>" or "no cap".
local function capCheck(r, id, m, label)
  local c = r.caps[id]
  local txt = c and string.format("cap %.2f at gap %.2f", c.v, num(c.gap) and c.gap or -1) or "no cap"
  T.ok(not c or m.v <= c.v + 0.5, string.format("%s: met at %.2f m/s <= the meeting cap + 0.5 (%s)", label, m.v, txt))
  return txt
end

local function msg(game, kind, reason)
  for _, m in ipairs(game.msgs) do
    if m.kind == kind and (reason == nil or m.reason == reason) then return m end
  end
  return nil
end

-- One scenario. o = {segments, hw (node radius), lanes, oneWay, rhd, speed
-- (the own car's start speed), fps, maxS, links (two-way edges without
-- lane data: main guesses the lanes from the node radius, as on Earth),
-- ownW (the own body's width, getInitialWidth), world (fake_rays world of the car:
-- its ground and the static solids), cars = function(game, back, Lback)
-- -> fake_traffic cars (back: the reversed route, Lback its length), onFrame
-- = function(game, st, r, sOwn)}. Returns r: the facts (meetings: per car
-- the own lateral, the side gap, the own speed and line when the other
-- passed; lane: the first frame in the lane mode; lane build times; caps:
-- per car the least meeting cap {v, gap}, nil without one).
local function run(o)
  local game = newGame({segments = o.segments, car = {speed = o.speed or 0, world = o.world, gearbox = o.gearbox},
    setup = function(g)
    if o.hw then for _, n in pairs(g.mapNodes) do n.radius = o.hw end end
    if o.lanes or o.links then laneTrack(g, o.lanes, o.oneWay, o.rhd) end
    if o.nodeZ then for _, n in pairs(g.mapNodes) do n.pos.z = o.nodeZ(n.pos.x, n.pos.y) end end
    if o.setup then o.setup(g) end
  end})
  local ownHw = o.ownW and o.ownW / 2 or OWN_HW
  if o.ownW then game.venv.obj.getInitialWidth = function() return o.ownW end end
  if o.fps then game.frameDt = function() return 1 / o.fps end end
  -- veh_ms in wall time (fake_world's HighPerfTimer counts game time)
  rawset(game.venv, "HighPerfTimer", function()
    local t0 = os.clock()
    return {stop = function() return (os.clock() - t0) * 1000 end}
  end)
  local line = routeLine(game)
  local S = arcs(line)
  local back = routeLine(game, true)
  local F = FT.install(game, o.cars(game, back, S[#S]), {rhd = o.rhd})
  local r = {game = game, F = F, ev0 = #game.events + 1, meets = {}, nMeet = 0, lineSeen = {}, buildMs = {},
    vehMs = 0, hint = {}, ahead = {}, latLog = {}, caps = {}}
  startOwn(game)
  local t1 = game.t + (o.maxS or 90)
  local lastWin = nil
  while game.t < t1 do
    if o.beforeInput then
      FW.trackGpsRoute(game)
      SIM.step(game, {beforeInput = o.beforeInput})
    else
      step(game)
    end
    local box = ownBox(game, ownHw)
    local ids = FT.touching(F, box)
    if #ids > 0 and not r.hit then r.hit = string.format("contact with %s at t %.2f", tostring(ids[1]), game.t) end
    local st = vown(game).debugState()
    local sOwn, latOwn, iOwn = onRoute(line, S, box.x, box.y, r.hint.own)
    r.hint.own = iOwn
    if st then
      r.lineSeen[st.lineNow or "nil"] = true
      if st.laneMode == "lane" then r.laneModeSeen = true end
      if st.lineNow == "lane" and not r.laneT then r.laneT, r.laneS = game.t, sOwn end
      if st.lineNow == "lane" and st.win and st.win ~= lastWin then
        lastWin = st.win
        r.buildMs[#r.buildMs + 1] = st.win.ms or 0
        r.vehMs = max(r.vehMs, st.vehMs or 0)
      end
      r.latLog[#r.latLog + 1] = {t = game.t, s = sOwn, lat = latOwn, line = st.lineNow}
      -- the least meeting cap per car (vown VEH.meetCapLog, st.meetCap) and its body gap
      local mc = st.meetCap
      if mc and mc.id ~= nil and num(mc.v) and (not r.caps[mc.id] or mc.v < r.caps[mc.id].v) then
        r.caps[mc.id] = {v = mc.v, gap = mc.gap}
      end
    end
    for id, b in pairs(FT.boxes(F)) do
      local sO, latO, iO = onRoute(line, S, b.x, b.y, r.hint[id])
      r.hint[id] = iO
      local ahead = sO - sOwn
      if r.ahead[id] and r.ahead[id] > 0 and ahead <= 0 and not r.meets[id] then
        r.meets[id] = {t = game.t, s = sOwn, lat = latOwn, latO = latO, gap = abs(latO - latOwn) - ownHw - b.hw,
          v = FC.speed(game.car), line = st and st.lineNow}
        r.nMeet = r.nMeet + 1
      end
      r.ahead[id] = ahead
    end
    if o.onFrame then o.onFrame(game, st, r, sOwn) end
    local gs = geState(game)
    if gs == "parked" or gs == "manual" then
      r.ended = true
      break
    end
  end
  -- (o.tail: s more after the run's end, the player's car: o.beforeInput still runs)
  local t2 = game.t + (r.ended and o.tail or 0)
  while game.t < t2 do
    FW.trackGpsRoute(game)
    SIM.step(game, {beforeInput = o.beforeInput})
  end
  return r
end

-- The way in: how far before the meeting at sMeet the own car's lateral
-- first reached within 0.1 m of its lateral there, on its side (sign).
local function entryDist(r, sMeet, latMeet)
  for _, e in ipairs(r.latLog) do
    if e.s <= sMeet and e.line == "lane" and abs(e.lat - latMeet) < 0.1 then return sMeet - e.s end
  end
  return nil
end

local function stats(list)
  local n, sum, hi = 0, 0, 0
  for _, x in ipairs(list) do n, sum, hi = n + 1, sum + x, max(hi, x) end
  return n > 0 and sum / n or 0, hi
end

-- 1. An empty road drives the full road ---------------------------------------------------------

T.test("vown lane: an empty two-way road uses the full line wherever the sight covers the return", function()
  local r = run({segments = {{len = 150}, {r = 100, deg = 60}, {len = 300}}, lanes = "-+", speed = 20,
    cars = function() return {} end, maxS = 60})
  T.ok(r.ended and msg(r.game, "parked", "arrived"), "arrived: " .. trail(r.game))
  T.ok(r.lineSeen.full, "the full road")
  for _, e in ipairs(lineEvents(r.game, r.ev0)) do
    if e.rec.value == "lane" then
      T.ok(e.rec.why == "sight_gate" and e.rec.clear < e.rec.gate, "only short sight limits the full road")
    end
  end
end)

-- 2. An oncoming car 300 m ahead -------------------------------------------------------------------

T.test("vown lane: oncoming curvature limit and aim blends survive a path refresh when there is time", function()
  local P = require("fearless/path")
  local game = newGame({segments = {{len = 1000}}, car = {speed = 25}})
  startOwn(game)
  FC.place(game.car, 50, 0, 0, 25)
  local st, veh = vown(game).debugState(), vown(game).debugVeh()
  local c = {send = function() end}
  local function line(y)
    return P.build({{x = 0, y = y, z = 0}, {x = 300, y = y, z = 0}})
  end
  local full, lane, nextLane = line(0), line(2), line(3)
  local function enter(ttc, class)
    st.path, st.hint = full, nil
    st.drivenLine, st.lineNow = "full", "lane"
    st.laneMeet = {id = 601, class = class or "oncoming", gap = 40 * ttc}
    st.traffic = {tracks = {[601] = {speed = 15, cosPsi = -1}}}
    veh.jumpCheck(full, lane, c, "lane_rebuild")
  end

  enter(4.6)
  local limit = T.ok(st.aimBlend and st.aimBlend.curvatureLimit == "lane_entry" and st.aimBlend,
    "oncoming lane entry limits curvature")
  T.near(limit.T, 3, 1e-9, "limited steering has a fixed deadline")
  T.near(st.maneuver.row.blend_t, limit.T, 1e-9, "planned duration is logged")
  T.near(veh.blendAim({x = 70, y = 2}, limit).y, 2, 1e-9, "oncoming entry uses the new path's target immediately")
  st.t = st.t + 0.5
  st.path, st.drivenLine = lane, "lane"
  veh.jumpCheck(lane, nextLane, c, "window")
  T.eq(st.aimBlend, limit, "window refresh keeps the original limit and deadline")

  -- (q165) the other non-urgent kinds (here a stopped car 4.6 s away) get the same curvature limit
  enter(4.6, "stopped")
  local stopped = T.ok(st.aimBlend and st.aimBlend.curvatureLimit == "lane_entry" and st.aimBlend,
    "a stopped-car lane entry with time limits its curvature as well")
  T.near(stopped.T, 3, 1e-9, "stopped entry uses the fixed deadline")
  T.near(stopped.lat, veh.LANE_ENTRY_LAT, 1e-9, "level 100 keeps the nominal lateral acceleration")
  T.near(st.maneuver.row.blend_t, stopped.T, 1e-9, "planned duration is logged")
  -- the positional aim blend stays off (VEH.AIM_BLEND_OTHER); only a 0.5 - 1 m line jump reaches it
  veh.AIM_BLEND_OTHER = true
  st.path, st.drivenLine, st.lineNow, st.aimBlend = lane, "lane", "full", nil
  veh.jumpCheck(lane, line(2.7), c, "window")
  local blend = st.aimBlend
  T.ok(blend and not blend.curvatureLimit, "a small line jump starts the positional blend when the flag is on")
  T.near(blend.T, 1.5, 1e-9, "a switch without a target uses the maximum")
  T.near(veh.blendAim({x = 72, y = 2.7}, blend).y, 2, 1e-9, "starts at the old aim")
  st.t = st.t + blend.T
  T.near(veh.blendAim({x = 75, y = 2.7}, blend).y, 2.7, 1e-9, "ends at the new aim")
  veh.AIM_BLEND_OTHER = false
  st.lineNow, st.aimBlend = "lane", nil

  enter(1)
  T.eq(st.aimBlend, nil, "one second to meet is too short to blend")
  T.eq(st.maneuver.row.blend_t, 0, "immediate switch is logged")
  enter(4.6)
  veh.jumpCheck(lane, nextLane, c, "obstacle", "evade")
  T.eq(st.aimBlend, nil, "evasion replaces a running blend with the new aim immediately")
  T.eq(st.maneuver.row.blend_t, 0, "evasion logs zero blend time")
  st.ev = {rec = {}}
  enter(4.6)
  T.eq(st.aimBlend, nil, "an active evasion prevents blending on any switch")
  st.ev = {cur = {}}
  enter(4.6)
  T.eq(st.aimBlend, nil, "evasion probes also use the immediate path")
end)

-- (q165) Every non-urgent lane change is curvature-limited, scaled by the driving level; urgent ones stay quick.
T.test("vown lane: non-urgent lane changes limit curvature at every speed and scale with the level", function()
  local P = require("fearless/path")
  local LV = require("fearless/level")
  local game = newGame({segments = {{len = 1000}}, car = {speed = 25}})
  startOwn(game)
  local st, veh = vown(game).debugState(), vown(game).debugVeh()
  local c = {send = function() end}
  local function line(y) return P.build({{x = 0, y = y, z = 0}, {x = 800, y = y, z = 0}}) end
  local function try(v, h, kind, why, ttc, urgent, level)
    FC.place(game.car, 50, 0, 0, v)
    st.level = level or 100
    local full, lane = line(0), line(h)
    st.path, st.hint, st.aimBlend, st.ev = full, nil, nil, nil
    st.drivenLine, st.lineNow = "full", "lane"
    st.laneMeet = {id = 601, class = why, gap = (v + 15) * ttc}
    st.traffic = {tracks = {[601] = {speed = 15, cosPsi = -1}}}
    veh.jumpCheck(full, lane, c, "lane_rebuild", kind, kind == "pass_out" and 601 or nil,
      kind == "pass_out" and (v + 15) * ttc or nil, urgent)
    return st.aimBlend
  end
  for _, v in ipairs({12, 30, 45}) do
    for _, h in ipairs({2, 3.5}) do
      for _, why in ipairs({"lead", "sight_gate", "stopped", "crossing"}) do
        local b = try(v, h, nil, why, 6)
        T.ok(b and b.curvatureLimit == "lane_entry", why .. " entry limited at " .. v .. " m/s, " .. h .. " m")
        T.ok(b and b.lat <= 2.45 + 1e-9, "|k| v^2 cap <= 2.45")
      end
      local b = try(v, h, "pass_out", "pass_start", 6)
      T.ok(b and b.curvatureLimit == "pass_out", "pass out limited at " .. v .. " m/s, " .. h .. " m")
    end
  end
  -- the level scales the cap: 30 % vs 150 %
  local lo, hi = try(30, 3.5, nil, "lead", 6, nil, 30), nil
  T.near(lo.lat, 2.45 * 0.70, 1e-9, "level 30 asks 70 % of the lateral acceleration")
  hi = try(30, 3.5, nil, "lead", 6, nil, 150)
  T.near(hi.lat, 2.45 * 1.15, 1e-9, "level 150 asks 115 %")
  T.near(LV.of(70).laneShare, 0.85, 1e-9, "level 70 share")
  T.near(LV.of(100).laneShare, 1, 1e-9, "level 100 share")
  T.ok(LV.of(130).laneShare > 1 and LV.of(130).laneShare < 1.15, "linear between 100 and 150")
  -- urgent and close ones stay quick
  T.eq(try(30, 3.5, nil, "lead", 2), nil, "a lead 2 s from contact keeps the immediate entry")
  T.eq(try(30, 3.5, nil, "lead", 3.2), nil, "a lead under 3.5 s keeps the immediate entry")
  T.ok(try(30, 3.5, nil, "lead", 3.6), "a lead beyond 3.5 s is limited")
  T.eq(try(30, 3.5, nil, "oncoming", 2), nil, "an oncoming car within 3 s keeps the immediate entry")
  T.eq(try(30, 3.5, nil, "stopped", 6, true), nil, "an urgent entry is immediate")
  T.eq(try(30, 3.5, "evade", "obstacle", 6), nil, "an evasion is immediate")
  T.eq(try(30, 3.5, "pass_out", "pass_start", 2), nil, "a pass out with contact within 3 s is immediate")
  st.level = 100
end)

-- (q165b C) The curvature request's change per frame is limited inside a curvature-limit blend only.
T.test("vown lane: the steering request's jerk is limited in a curvature-limit blend (q165b)", function()
  local P = require("fearless/path")
  local game = newGame({segments = {{len = 1000}}, car = {speed = 25}})
  startOwn(game)
  local st, veh = vown(game).debugState(), vown(game).debugVeh()
  local c = {send = function() end}
  local function line(y) return P.build({{x = 0, y = y, z = 0}, {x = 800, y = y, z = 0}}) end
  local J = veh.LANE_ENTRY_JERK
  T.near(J, 12, 1e-9, "12 m/s^3 at level 100")
  -- the step: 0 -> 0.02 1/m at 12 m/s and 0.06 s frames moves J * dt / v^2 = 0.005 per frame
  local v, dt, prev, target = 12, 0.06, 0, 0.02
  local per = J * dt / (v * v)
  local frames = 0
  while prev < target - 1e-12 and frames < 20 do
    local nxt = veh.kCmdJerkLimit(target, prev, J, v, dt)
    T.ok(nxt - prev <= per + 1e-12, "a frame moves at most J dt / v^2")
    T.ok(nxt > prev, "and keeps moving to the target")
    prev, frames = nxt, frames + 1
  end
  T.near(prev, target, 1e-12, "the target is reached")
  T.eq(frames, 4, "over 0.02 / 0.005 frames")
  T.near(veh.kCmdJerkLimit(-0.3, 0.06, J, v, dt), 0.06 - per, 1e-12, "a step the other way is limited too")
  T.near(veh.kCmdJerkLimit(0.003, 0, J, v, dt), 0.003, 1e-12, "a request inside the step passes as it is")
  T.near(veh.kCmdJerkLimit(0.5, nil, J, v, dt), 0.5, 1e-12, "no previous request, no limit")
  T.near(veh.kCmdJerkLimit(0.5, 0, J, 0.5, dt), 0.5, 1e-12, "no limit at a crawl")
  T.near(veh.kCmdJerkLimit(0.5, 0, J, v, 0), 0.5, 1e-12, "no limit without a frame time")
  T.near(veh.kCmdJerkLimit(0.5, 0, J, v, 0 / 0), 0.5, 1e-12, "no limit with a non-finite frame time")
  -- the blend carries the level's share of the jerk like the lateral acceleration
  FC.place(game.car, 50, 0, 0, 30)
  local function jerkAt(level, kind, why)
    st.level = level
    st.path, st.hint, st.aimBlend, st.ev = line(0), nil, nil, nil
    st.drivenLine, st.lineNow = "full", "lane"
    st.laneMeet = {id = 601, class = why or "sight_gate", gap = 45 * 6}
    st.traffic = {tracks = {[601] = {speed = 15, cosPsi = -1}}}
    veh.jumpCheck(st.path, line(3.5), c, "lane_rebuild", kind, kind == "pass_out" and 601 or nil,
      kind == "pass_out" and 45 * 6 or nil)
    return st.aimBlend and st.aimBlend.jerk
  end
  T.near(jerkAt(100), 12, 1e-9, "level 100 asks the nominal jerk")
  T.near(jerkAt(30), 12 * 0.70, 1e-9, "level 30 asks 70 %")
  T.near(jerkAt(150), 12 * 1.15, 1e-9, "level 150 asks 115 %")
  -- a pass's own moves and a lead entry (pass preparation) are not jerk-limited: they cost the tight passes margin
  local out = (function() jerkAt(100, "pass_out", "pass_start") return st.aimBlend end)()
  T.ok(out and out.curvatureLimit == "pass_out" and out.jerk == nil, "pass out keeps the curvature limit, no jerk limit")
  T.eq(jerkAt(100, nil, "lead"), nil, "a lead entry has no jerk limit")
  st.level = 100
  st.aimBlend = nil
end)

-- (q165b E) A lane line that just began is held against a flip to the full road.
T.test("vown lane: a fresh lane line is held for LANE_FULL_HOLD against the full road (q165b)", function()
  local game = newGame({segments = {{len = 1000}}, car = {speed = 25}})
  startOwn(game)
  local st, veh = vown(game).debugState(), vown(game).debugVeh()
  local saved = {}
  for _, key in ipairs({"laneMode", "laneModeT", "pass", "passPlan", "passWant", "man", "ev", "win", "laneL", "lineGate",
    "t"}) do saved[key] = st[key] end
  local fns = {"lanePickStep", "meetStep", "swerveStep", "laneCapsStep", "twoWayStep", "soloSharpTurn", "fullLineGate"}
  local fsaved, lm = {}, veh.LM.step
  for _, name in ipairs(fns) do fsaved[name] = veh[name] end
  local ok, err = pcall(function()
    local want, solo = "lane", false
    veh.LM.step = function() return want, nil, nil, nil end
    for _, name in ipairs(fns) do veh[name] = function() end end
    veh.soloSharpTurn = function() return solo end
    veh.fullLineGate = function() return nil end
    st.win, st.man, st.ev, st.pass, st.passPlan, st.passWant, st.lineGate = nil, nil, nil, nil, nil, nil, nil
    st.laneL, st.laneMode, st.laneModeT = nil, "full", nil
    local c = {send = function() end}
    local k = {u = 20, speed = 20}
    local pr = {s = 10, i = 1}
    local function step(t, mode, soloTurn)
      st.t, want, solo = t, mode, soloTurn or false
      veh.laneStep(c, k, pr)
      return st.laneMode
    end
    local t0 = st.t + 1
    T.eq(step(t0, "lane"), "lane", "the lane line begins")
    T.near(st.laneModeT, t0, 1e-9, "its time is kept")
    T.eq(step(t0 + 0.6, "full"), "lane", "the full road 0.6 s later is held")
    T.near(st.laneModeT, t0, 1e-9, "a held request does not restart the time")
    T.eq(step(t0 + 2.9, "full"), "lane", "still held just before the limit")
    T.eq(step(t0 + 3.1, "full"), "full", "the full road after 3.1 s goes through")
    -- a sharp solo turn needs the full road at once
    T.eq(step(t0 + 10, "lane"), "lane", "the lane again")
    T.eq(step(t0 + 10.6, "full", true), "full", "a solo sharp turn is not held")
    -- the safety direction is immediate
    st.laneMode = "full"
    T.eq(step(t0 + 20, "lane"), "lane", "full -> lane is immediate")
    -- a pass or its plan, an evasion: never held
    st.pass = {id = "pass:601"}
    T.eq(step(t0 + 20.5, "full"), "full", "an active pass is not held")
    st.pass, st.laneMode, st.laneModeT = nil, "lane", t0 + 30
    st.passWant = {id = 601}
    T.eq(step(t0 + 30.5, "full"), "full", "a pass being started is not held")
    st.passWant, st.laneMode, st.laneModeT = nil, "lane", t0 + 40
    st.ev = {rec = {}}
    veh.evLaneBack = function() return true end
    T.eq(step(t0 + 40.5, "full"), "full", "an evasion is not held")
  end)
  veh.LM.step = lm
  for _, name in ipairs(fns) do veh[name] = fsaved[name] end
  veh.evLaneBack = nil
  for key, val in pairs(saved) do st[key] = val end
  if not ok then error(err, 0) end
end)

-- (q165b F) A stopped car far ahead at a high closing speed (657.3: 205 m, 45 m/s, ttc 4.5 s) already gets the blend.
T.test("vown lane: a stopped lead far ahead gets the curvature limit (q165b)", function()
  local game = newGame({segments = {{len = 1000}}, car = {speed = 25}})
  startOwn(game)
  local veh = vown(game).debugVeh()
  T.eq(veh.laneLimitOk("lane_entry", "stopped", 4.5, false, false, 3), true, "lane entry for a stopped car, ttc 4.5")
  T.eq(veh.laneLimitOk("lane_entry", "stopped", 4.5, false, true, 3), false, "an urgent one stays quick")
end)

-- (q165 review) An aborted pass's way back is urgent: passEnd's setDrive gets urgent = true, so VEH.laneLimitOk
-- gives no curvature limit timed on the passed car. A "back" at the planned end keeps the limit.
T.test("vown lane: a pass abort's way back gets no curvature limit, a planned back does (q165 review)", function()
  local P = require("fearless/path")
  local game = newGame({segments = {{len = 1000}}, car = {speed = 25}})
  startOwn(game)
  FC.place(game.car, 50, 0, 0, 25)
  local st, veh = vown(game).debugState(), vown(game).debugVeh()
  T.eq(veh.laneLimitOk(nil, "ground", 6, false, true, 3), false, "an urgent change gets no limit")
  T.eq(veh.laneLimitOk(nil, "ground", 6, false, false, 3), true, "the same one non-urgent does")
  local function line(y) return P.build({{x = 0, y = y, z = 0}, {x = 800, y = y, z = 0}}) end
  local keys = {"pass", "passCaps", "reserve", "pending", "win", "winEnd", "path", "hint", "aimBlend", "drivenLine",
    "lineNow", "traffic", "laneMeet", "ev", "passBack", "man"}
  local saved = {}
  for _, key in ipairs(keys) do saved[key] = st[key] end
  local leadStep = veh.leadStep
  veh.leadStep = function() end
  local ok, err = pcall(function()
    local c = {send = function() end}
    local k = {rx = game.car.x, ry = game.car.y, z = 0, u = 25, vx = 0, vy = 25, fx = 0, fy = 1, speed = 25}
    local function end_(phase, why)
      st.pass = {id = "pass:601", plan = {id = 601, ids = {601}}, t0 = st.t, crossed = true}
      st.reserve, st.aimBlend, st.ev = nil, nil, st.ev or {}
      st.path, st.hint, st.drivenLine, st.lineNow = line(2), nil, "lane", "lane"
      -- a meeting car 6 s away: a non-urgent change would take the full limit
      st.traffic = {tracks = {[601] = {speed = 15, cosPsi = -1}}, clock = 0, okT = 0}
      st.laneMeet = {id = 601, class = "lead", gap = 240}
      st.pending = {pts = {{x = 0, y = 0, z = 0, hw = 3.5}, {x = 400, y = 0, z = 0, hw = 3.5},
        {x = 800, y = 0, z = 0, hw = 3.5}}}
      veh.passEnd(c, k, phase, why, {})
      return st.aimBlend
    end
    local b = end_("abort", "ground")
    T.ok(not (b and b.curvatureLimit), "an abort's return gets no curvature limit: "
      .. tostring(b and b.curvatureLimit))
    T.eq(st.pass, nil, "the pass ended")
    T.ok(st.win and st.path == st.win, "the way back is the driving path")
    -- contrast: the same state with a planned "back" (the way back behind the lead) keeps the limit
    b = end_("back", "back")
    T.ok(b and b.curvatureLimit == "pass_back", "a planned back is limited: " .. tostring(b and b.curvatureLimit))
  end)
  veh.leadStep = leadStep
  for _, key in ipairs(keys) do st[key] = saved[key] end
  if not ok then error(err, 0) end
end)

-- A long straight, the own car at 25 m/s, an oncoming car at 15 m/s in
-- its lane 300 m ahead (rhd: on the other side).
local function oncoming300(fps, rhd)
  local r = run({segments = {{len = 2000}}, lanes = "-+", rhd = rhd, speed = 25, fps = fps, maxS = 30,
    cars = function(_, back, Lb)
      return {{id = 601, path = back, s0 = Lb - 300, speed = 15, offset = rhd and -1.75 or 1.75, len = 4.5, wid = 1.9}}
    end,
    onFrame = function(g, st, rr)
      if rr.laneT and g.t - rr.laneT <= 4 then
        rr.ayPeak = max(rr.ayPeak or 0, abs(g.car.ay))
      end
      -- back to the full road after the meeting
      if rr.meets[601] and not rr.fullT and st and st.lineNow == "full" then rr.fullT = g.t end
    end})
  return r
end

local function checkOncoming(r, label, rhd)
  local game = r.game
  T.eq(r.hit, nil, label .. ": no contact")
  local m = r.meets[601]
  T.ok(m ~= nil, label .. ": met the oncoming car: " .. trail(game))
  if not m then return end
  T.ok(r.laneT and r.laneT < m.t, label .. ": in the lane mode before the meeting: " .. tostring(r.laneT))
  T.eq(m.line, "lane", label .. ": the lane at the meeting")
  if rhd then
    T.ok(m.lat < -1, string.format("%s: the own car on the left half at the meeting: lat %.2f", label, m.lat))
  else
    T.ok(m.lat > 1, string.format("%s: the own car on the right half at the meeting: lat %.2f", label, m.lat))
  end
  T.ok(m.gap > 0.5, string.format("%s: side gap %.2f m at the meeting", label, m.gap))
  local ev = lineEvents(game, r.ev0)
  local first = ev[1] and ev[1].rec
  T.ok(first and first.value == "lane" and first.why == "traffic" and first.id == 601,
    label .. ": line event lane / traffic / 601: " .. tostring(first and first.value) .. " " .. tostring(first and first.why))
  local entries = 0
  for _, e in ipairs(events(game, "maneuver", r.ev0)) do
    local row = e.rec
    if row.kind == "lane_entry" then
      entries = entries + 1
      T.eq(row.why, "oncoming", label .. ": lane entry trigger")
      T.eq(row.target, 601, label .. ": lane entry target")
      T.ok(row.dist0 > 0 and row.ttc0 > 0, label .. ": opening distance and time")
      T.ok(row.aim_jump >= 0 and row.lat_peak >= 0 and row.steer_rate_peak >= 0, label .. ": lateral metrics")
      T.ok(num(row.blend_t) and row.blend_t > 0, label .. ": lane entry blend made it into the event")
      if label == "24 fps" then
        -- The immediate switch on the same scenario measured 5.552 m/s².
        T.ok(row.lat_peak <= 5.552, label .. ": lateral peak did not exceed the immediate switch")
      end
      T.ok(row.dur > 0 and row.dur <= 6, label .. ": summary duration")
    end
  end
  T.eq(entries, 1, label .. ": one lane entry summary")
  T.ok(r.fullT, label .. ": back to the full road")
  if r.fullT then
    -- the car is behind once its rear passes ours: laneHold 3 s later the full road
    T.ok(r.fullT - m.t > 2.5 and r.fullT - m.t < 5, string.format("%s: full %.2f s after the meeting", label,
      r.fullT - m.t))
    local last = ev[#ev] and ev[#ev].rec
    T.ok(last and last.value == "full" and last.why == "clear", label .. ": line event full / clear")
  end
  T.eq(#guardBrakes(game, r.ev0), 0, label .. ": no emergency braking")
  T.eq(#events(game, "lane_slow", r.ev0), 0, label .. ": no slowing (the way in fits)")
  local ms, msHi = stats(r.buildMs)
  local dIn = entryDist(r, m.s, m.lat)
  io.write(string.format("vown lane: oncoming 300 m %s: lane %.1f m before the meeting (in the lane %.1f m before), "
    .. "lat %.2f, side gap %.2f m, peak ay %.3f m/s², full %.2f s after; "
    .. "lane window build %.2f ms mean, %.2f max (%d), veh_ms %.3f\n",
    label, m.s - r.laneS, dIn or -1, m.lat, m.gap, r.ayPeak or -1, (r.fullT or m.t) - m.t, ms, msHi, #r.buildMs, r.vehMs))
end

T.test("vown lane: an oncoming car 300 m ahead -> the own lane before the meeting, the right half there, full "
  .. "3 s after; 24 to 68 fps", function()
  -- Per-frame fake-car acceleration over the first four seconds with immediate steering.
  local baseline = {[45] = 4.15931, [60] = 4.26733, [68] = 3.82619}
  for _, fps in ipairs({45, 60, 68}) do
    local r = oncoming300(fps, false)
    checkOncoming(r, fps .. " fps")
    T.ok(r.ayPeak and r.ayPeak <= baseline[fps], string.format("%d fps: %.3f m/s² exceeded the baseline %.3f m/s²",
      fps, r.ayPeak or huge, baseline[fps]))
    T.ok(r.ayPeak <= 3, string.format("%d fps: %.3f m/s² exceeded the 3 m/s² target", fps, r.ayPeak))
  end
  checkOncoming(oncoming300(24, false), "24 fps")
end)

T.test("vown lane: left-hand traffic, an oncoming car 300 m ahead -> the left half at the meeting", function()
  checkOncoming(oncoming300(nil, true), "rhd", true)
end)

-- Codex review B of 0.4.4 (P1k item 5): the lane window's key "|o" was
-- disabled, so an oncoming car coming into range never rebuilt the window
-- with its divider cap (opts.oncoming). Now the window is rebuilt with it
-- ("|om") before the meeting and without it after the car left the range
-- (ONC_KEY_HOLD later). A stopped car facing us (class "stopped" facing us,
-- or "oncoming" under ONC_MOVING_V) is its own tag "s" (opts.oncStopped:
-- the line capped only), one moving behind it "ms". rhd and lhd.
T.test("vown lane: an oncoming car coming into range rebuilds the window with its divider cap, leaving drops it; "
  .. "a stopped car facing us is tagged apart (P1k item 5)", function()
  for _, rhd in ipairs({false, true}) do
    local seen = {}
    local r = run({segments = {{len = 1200}}, lanes = "-+", rhd = rhd, speed = 25, maxS = 30,
      cars = function(_, back, Lb)
        return {{id = 601, path = back, s0 = Lb - 300, speed = 15, offset = rhd and -1.75 or 1.75, len = 4.5,
          wid = 1.9}}
      end,
      onFrame = function(_, st, rr)
        local key = st and st.win and st.win.laneKey
        if not key then return end
        if key:find("|om", 1, true) then
          if not rr.meets[601] then seen.before = true end
        elseif rr.meets[601] and seen.before then
          seen.after = true
        end
      end})
    local label = rhd and "rhd" or "lhd"
    T.eq(r.hit, nil, label .. ": no contact")
    T.ok(r.meets[601] ~= nil, label .. ": met the oncoming car")
    T.ok(seen.before, label .. ": a window built with the oncoming car's cap ('|om') before the meeting")
    T.ok(seen.after, label .. ": and one without it after the car left")
  end
  local game = newGame({})
  startOwn(game)
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  local saved = {st.laneL, st.oncKey}
  local function tag(m)
    st.laneL, st.oncKey = {meetOnc = m}, nil
    return V.oncNear(), V.oncNear({fromS = 0})
  end
  local t1, hard1, soft1 = tag({class = "stopped", ds = 30, gap = 27.75, vO = 0, len = 4.5})
  T.ok(t1 == "s" and hard1 == nil and soft1 ~= nil, "a stopped car facing us: 's', the line capped only")
  local t2 = tag({class = "oncoming", ds = 30, gap = 30, vO = 0, len = 4.5})
  T.eq(t2, "s", "an oncoming car at zero speed: 's'")
  local t3, hard3 = tag({class = "oncoming", ds = 20, gap = 40, vO = 10, len = 4.5})
  T.ok(t3 == "m" and hard3 ~= nil, "a moving one: 'm', its stretch")
  local t4, hard4, soft4 = tag({class = "stopped", ds = 30, gap = 27.75, vO = 0, len = 4.5,
    next = {class = "oncoming", ds = 50, gap = 100, vO = 15, len = 4.5}})
  T.ok(t4 == "ms" and hard4 ~= nil and soft4 ~= nil, "a stopped one with a moving one behind it: 'ms'")
  st.laneL, st.oncKey = saved[1], saved[2]
end)

-- Learn's path-jump hold only from a measured jump (0.4.2 review 3): the
-- line state's name changing (full -> lane) with the path anchored at the
-- car moves nothing under it; a rear slide 0.5 s later is classified. A
-- jump measured over JUMP_LAT (VEH.jumpCheck) still holds.
T.test("vown lane: full -> lane without a jump at the car starts no learn hold; a measured jump does (0.4.2 review 3)",
  function()
    local P = require("fearless/path")
    local L = require("fearless/learn")
    local change, real
    local r = run({segments = {{len = 1200}}, lanes = "-+", speed = 25, maxS = 30,
      cars = function(_, back, Lb)
        return {{id = 601, path = back, s0 = Lb - 300, speed = 15, offset = 1.75, len = 4.5, wid = 1.9}}
      end,
      onFrame = function(g, st, rr)
        if not st then return end
        if not change and rr.prevLine == "full" and st.lineNow == "lane" then
          change = {t = st.t, jumpT = st.jumpT, jumpLat = st.jumpLat}
        end
        rr.prevLine = st.lineNow
        -- 0.5 s later: what learn is told (jumpAge)
        if change and change.age == nil and st.t >= change.t + 0.5 then
          change.age = st.jumpT and st.t - st.jumpT or false
        end
        -- a measured jump 2 s after the change: a path 0.5 m to the side
        if change and change.age ~= nil and not real and st.t >= change.t + 2 and st.path then
          local veh = vown(g).debugVeh()
          veh.jumpCheck(st.path, P.shift(st.path, function() return 0.5 end))
          real = {t = st.t, jumpT = st.jumpT, jumpLat = st.jumpLat}
        end
      end})
    T.ok(change, "full -> lane: " .. trail(r.game))
    if not change then return end
    io.write(string.format("vown lane: full -> lane at t %.2f, measured jump %.3f m, jumpT %s\n", change.t,
      change.jumpLat or -1, tostring(change.jumpT)))
    T.ok(change.jumpLat and change.jumpLat <= 0.3, "no geometric jump at the car: " .. tostring(change.jumpLat))
    T.ok(change.jumpT ~= change.t, "the name change set no jumpT")
    local age = change.age or nil
    T.ok(age == nil or age >= L.JUMP_HOLD_S, "learn's jumpAge 0.5 s later is no hold: " .. tostring(age))
    -- learn with that jumpAge: an own rear slide over 20 deg is lost at once
    local function slideOut(jumpAge)
      local s, out = L.new(), {}
      local c = L.contact({{mat = "ASPHALT", load = 4000}, {mat = "ASPHALT", load = 4000},
        {mat = "ASPHALT", load = 4000}, {mat = "ASPHALT", load = 4000}})
      for i = 1, 60 do
        local o = {u = 20, r = 0.25, steer = 0.2, contact = c, src = "own", gear = 3, jumpAge = jumpAge,
          beta = i > 20 and math.rad(22) or 0, demand = {lat = 5.5}, limit = {lat = 6}, vPlan = 20, lim = "curve"}
        for _, x in ipairs(L.step(s, o, 1 / 60)) do out[#out + 1] = x end
      end
      for _, x in ipairs(L.finish(s)) do out[#out + 1] = x end
      local n = 0
      for _, x in ipairs(out) do if x.kind == "loss" and x.dir == "lat" then n = n + 1 end end
      return n
    end
    T.eq(slideOut(age), 1, "the slide after the smooth change is classified (lost)")
    T.ok(real and real.jumpLat > 0.3 and real.jumpT == real.t, "a measured 0.5 m jump still sets jumpT")
    T.eq(slideOut(0.5), 0, "a slide 0.5 s after a measured jump is held")
  end)

-- 3. One-way road --------------------------------------------------------------------------------

T.test("vown lane: (q115) a car ahead on a one-way road of two lanes -> a lane of it", function()
  local r = run({segments = {{len = 150}, {r = 100, deg = 60}, {len = 500}}, lanes = "++", oneWay = true,
    speed = 20, maxS = 25,
    cars = function(game)
      return {{id = 611, path = routeLine(game), s0 = 80, speed = 22, offset = 1.75, len = 4.5, wid = 1.9}}
    end})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.laneModeSeen, "the lane switch saw the car ahead")
  T.ok(r.lineSeen.lane, "the lane bounds")
end)

-- 4. A narrow two-way road -------------------------------------------------------------------------

-- hw 2.2 m (4.4 m, one lane each way of 2.2 m: narrower than the car +
-- line.LANE_NARROW_SPARE): the own side from 0.3 m over the centre, at most
-- style.narrowMeet at the meeting; the oncoming car keeps to
-- its edge (1.5 m wide: room for both and the guard's uncertainty).
T.test("vown lane: a narrow two-way road, an oncoming car -> the own side, under the graded meeting cap (its body "
  .. "gap), no stop, no contact", function()
  local r = run({segments = {{len = 800}}, hw = 2.2, lanes = "-+", speed = 20, maxS = 40,
    cars = function(_, back, Lb)
      return {{id = 621, path = back, s0 = Lb - 350, speed = 8, offset = 1.45, len = 4.5, wid = 1.5}}
    end})
  T.eq(r.hit, nil, "no contact")
  local m = r.meets[621]
  T.ok(m ~= nil, "met it: " .. trail(r.game))
  if not m then return end
  T.eq(m.line, "lane", "the lane at the meeting")
  T.ok(m.lat > 0.5, string.format("the own side: lat %.2f", m.lat))
  -- (0.4.3 L1: the car holds its lane, 0.68 m between the bodies: style.narrowMeet, no stop; was <= 8 m/s.
  -- 0.4.3 L3: the cap graded by the gap, VEH.meetCapV; was narrowMeet, 11.83 m/s)
  T.ok(m.v > 5, string.format("no stop at the meeting: %.2f m/s", m.v))
  local cap = capCheck(r, 621, m, "narrow road")
  io.write(string.format("vown lane: narrow road: meeting at %.2f m/s, lat %.2f, side gap %.2f m, %s, guard brakes "
    .. "%d\n", m.v, m.lat, m.gap, cap, #guardBrakes(r.game, r.ev0)))
end)

-- (0.4.7 d2 fix 3) The customer's 16:26 meetings: a 5.8 m two-way road (hw
-- 2.9). The own bound (EDGE_MARGIN + the tracking allowance) left the room
-- to the oncoming car's envelope (its body + ~0.5 m) 2.20-2.27 m < need 2.32
-- although the lane fitted: the stop's fit test reads the own side on the
-- road's own room (VEH.fitSide). Here the oncoming body's near face 0.05 m
-- from the centre: the lane bound's room short (a stop before), the road's
-- own room fits -> a meeting under the graded cap, no stop, no contact.
-- 0.1 m nearer (its face 0.05 m over the centre) the road's own room is
-- short too: the stop stays.
local function d2Meet(off)
  local r = run({segments = {{len = 900}}, hw = 2.9, lanes = "-+", speed = 30, maxS = 40, ownW = 2.02,
    cars = function(_, back, Lb)
      return {{id = 623, path = back, s0 = Lb - 600, speed = 14, offset = off, len = 4.6, wid = 2.0}}
    end})
  local made, cap = 0, nil
  for _, e in ipairs(events(r.game, "narrow_stop", r.ev0)) do
    if e.rec.phase == "made" then made = made + 1 end
  end
  for _, e in ipairs(events(r.game, "meet_cap", r.ev0)) do
    if e.rec.id == 623 then cap = e.rec.cap end
  end
  return r, made, cap
end

T.test("vown lane d2: a 5.8 m two-way road, the lane fitting on the road's own room -> no narrow stop, a meeting "
  .. "under the graded cap, the bodies' gap >= 2 meetSpare, no contact", function()
  local r, made, cap = d2Meet(1.05)
  T.eq(r.hit, nil, "no contact")
  local m = r.meets[623]
  T.ok(m ~= nil, "met it: " .. trail(r.game))
  if not m then return end
  T.eq(made, 0, "no narrow stop made")
  T.eq(m.line, "lane", "the lane at the meeting")
  local sty = vown(r.game).debugVeh().STYLE.fearless
  T.ok(m.v > 5, string.format("no stop at the meeting: %.2f m/s", m.v))
  T.ok(m.gap >= 2 * sty.narrowSpare, string.format("the bodies' gap >= 2 narrowSpare: %.2f m", m.gap))
  -- (the cap the meeting ended under: the graded cap rises with the gap's estimate)
  T.ok(cap ~= nil and m.v <= cap + 0.5, string.format("met at %.2f m/s under the last meeting cap %s + 0.5", m.v,
    tostring(cap)))
  io.write(string.format("vown lane d2: 5.8 m road: meeting at %.2f m/s, lat %.2f, side gap %.2f m, last cap %s, "
    .. "guard brakes %d\n", m.v, m.lat, m.gap, tostring(cap), #guardBrakes(r.game, r.ev0)))
end)

T.test("vown lane d2: as d2, the oncoming body 0.1 m nearer -> the road's own room short too: the narrow stop "
  .. "stays, no contact", function()
  local r, made = d2Meet(0.95)
  T.eq(r.hit, nil, "no contact")
  T.ok(made >= 1, "the narrow stop made: " .. made)
  io.write(string.format("vown lane d2 short: narrow stops %d, longest stop %.2f s\n", made, r.stillMax or 0))
end)

-- VEH.narrowRoom's fit (the stop's fit test): the own side at least the
-- road's own room on a sample not blocked; a lane that truly does not fit
-- (the road's own room short too) and a blocked sample keep the stop.
T.test("vown lane d2: narrowRoom fit -> the road's own room where the bound was pinched; the stop stays where the "
  .. "lane does not fit or the sample is blocked", function()
  local r0 = run({segments = {{len = 300}}, speed = 10, maxS = 1, cars = function() return {} end})
  local V, st = vown(r0.game).debugVeh(), vown(r0.game).debugState()
  T.ok(st ~= nil, "the driver's state")
  if not st then return end
  local hw, need = 1.01, 2 * 1.01 + 2 * 0.15
  for _, rhd in ipairs({false, true}) do
    st.rhd = rhd
    local sg = rhd and -1 or 1
    -- (blocked: line's mark; 0.4.8 N2 fix: a margin-only block also carries p.blockMargin)
    local function sample(he, b, blocked)
      return {s = 10, narrow = true, bhe = he, blo = rhd and -b or -0.75, bhi = rhd and 0.75 or b, blocked = blocked,
        blockMargin = blocked}
    end
    -- the near face 0.0 m (the oncoming body at its lane centre plus its envelope)
    local near = 0
    local pinched = sample(2.9, 1.29)
    local tag = rhd and " (rhd)" or ""
    T.ok(V.narrowRoom(pinched, hw, near) < need, "the pinched bound alone is short" .. tag)
    local fit = V.narrowRoom(pinched, hw, near, nil, nil, nil, true)
    T.ok(math.abs(fit - (2.9 - 0.1)) < 1e-6, string.format("fit: on the road's own room: %.3f%s", fit, tag))
    T.ok(fit >= need, "fit: the lane fits" .. tag)
    -- a road whose own room is short: hw 2.0, the oncoming near face 0.3 m on the own side
    local narrow = sample(2.0, 0.75)
    local nr = V.narrowRoom(narrow, hw, sg * 0.3, nil, nil, nil, true)
    T.ok(nr < need, string.format("a lane that does not fit stays short: %.3f%s", nr, tag))
    -- (0.4.8 N2) a sample blocked by its own margins: on the road's own room as well; a meeting's (p.meet) or one
    -- without the road's half-width stays 0, and without fit as before
    local blkd = sample(2.9, 1.29, true)
    T.ok(math.abs(V.narrowRoom(blkd, hw, near, nil, nil, nil, true) - fit) < 1e-9, "a blocked sample: the road's "
      .. "own room" .. tag)
    T.eq(V.narrowRoom(blkd, hw, near), 0, "a blocked sample without fit stays 0" .. tag)
    local bm = sample(2.9, 1.29, true)
    bm.meet = true
    T.eq(V.narrowRoom(bm, hw, near, nil, nil, nil, true), 0, "a blocked meeting sample stays 0" .. tag)
    local bn = sample(nil, 1.29, true)
    T.eq(V.narrowRoom(bn, hw, near, nil, nil, nil, true), 0, "a blocked sample without bhe stays 0" .. tag)
    -- the drive 3 sample (18:50:09): he 3.2, the bound 1.28, the near face 0.42 m on the own side: fits
    local d3 = sample(3.2, 1.28, true)
    T.ok(V.narrowRoom(d3, hw, sg * 0.42, nil, nil, nil, true) >= need, "drive 3's blocked sample fits" .. tag)
    -- a seen kerb caps it as on a sample not blocked
    local bk = sample(2.9, 1.29, true)
    if rhd then bk.frL = 1.19 else bk.frR = 1.19 end
    T.ok(V.narrowRoom(bk, hw, near, nil, nil, nil, true) < need, "a blocked sample with a kerb stays short" .. tag)
    -- (0.4.8 N2 fix, Codex) a hard closure (no blockMargin: a kerb-tightened hard bound 1.19 m) is no fit: 0,
    -- not the road's own room 2.80 (the hard bound allowed 2.20 < need 2.32)
    local hard = sample(2.9, 1.19, true)
    hard.blockMargin = nil
    if rhd then hard.hlL = 1.19 else hard.hlR = 1.19 end
    T.eq(V.narrowRoom(hard, hw, near, nil, nil, nil, true), 0, "a hard-closed sample: no fit" .. tag)
    -- a margin-blocked sample keeps its effective hard bound in the fit: 1.19 + hw = 2.20 < need
    local mh = sample(2.9, 1.19, true)
    if rhd then mh.hlL = 1.19 else mh.hlR = 1.19 end
    local mhr = V.narrowRoom(mh, hw, near, nil, nil, nil, true)
    T.ok(math.abs(mhr - 2.20) < 1e-6 and mhr < need, string.format("margin-blocked: the hard bound caps the fit: "
      .. "%.3f%s", mhr, tag))
    -- the hard bound on the other side does not cap the own side
    local mo = sample(2.9, 1.29, true)
    if rhd then mo.hlR = 0.5 else mo.hlL = 0.5 end
    T.ok(math.abs(V.narrowRoom(mo, hw, near, nil, nil, nil, true) - fit) < 1e-9, "the other side's hard bound" .. tag)
    -- a bound wider than the road's own room (a widened sample) is kept
    local wide = sample(2.9, 1.9)
    T.ok(math.abs(V.narrowRoom(wide, hw, near, nil, nil, nil, true) - V.narrowRoom(wide, hw, near)) < 1e-9,
      "a wider bound is kept" .. tag)
    -- (Codex review M3) a seen kerb on the own side: the road's own room to
    -- it (line's p.frL / p.frR) 1.19 m and the bound capped there, the fit
    -- room 2.20 < 2.32: the stop
    local kerb = sample(2.9, 1.19)
    if rhd then kerb.frL = 1.19 else kerb.frR = 1.19 end
    local kr = V.narrowRoom(kerb, hw, near, nil, nil, nil, true)
    T.ok(math.abs(kr - 2.20) < 1e-6 and kr < need, string.format("a kerb: the fit up to it: %.3f%s", kr, tag))
    -- the kerb on the other side gives the own side back as before
    local other = sample(2.9, 1.29)
    if rhd then other.frR = 1.19 else other.frL = 1.19 end
    T.ok(math.abs(V.narrowRoom(other, hw, near, nil, nil, nil, true) - fit) < 1e-9, "a kerb on the other side" .. tag)
    -- (0.4.7 log) narrow_stop's fl: the own bound at line.CENTRE's floor
    local tf = V.narrowTerms({s = 0}, {p = sample(2.9, 0.75)}, near)
    T.eq(tf and tf.fl, true, "fl: the bound at the CENTRE floor" .. tag)
    local tn = V.narrowTerms({s = 0}, {p = pinched}, near)
    T.eq(tn and tn.fl, nil, "no fl above the floor" .. tag)
  end
end)

-- (0.4.12 game test 5.12., ge 395-404) A 3.8 m two-way road (he 1.9): the
-- narrow divider's bound (LANE_NARROW_CROSS) against the own half's road
-- bound left 0.23 m < LANE_MIN_W, the samples blocked as if the oncoming
-- car filled its half (p.blockCorr). The oncoming car drove 1.7 m outside
-- the map's edge (d -3.6), the real side gap 3.1 m, yet narrow_stop made
-- with room 0 stopped the car from 37 m/s for 5.6 s while meetStep logged
-- "fits". The stop's fit reads such a block on the own side up to the hard
-- limit against the oncoming car's near side: (a) no stop, met at speed;
-- (b) its near side 0.3 m off the centre: the room short, the stop stays.
local function corrMeet(off)
  local r = run({segments = {{len = 1500}}, hw = 1.9, lanes = "-+", speed = 35, maxS = 30, ownW = 2.0,
    cars = function(_, back, Lb)
      return {{id = 641, path = back, s0 = Lb - 400, speed = 16, offset = off, len = 4.6, wid = 1.94}}
    end})
  local made, room = 0, nil
  for _, e in ipairs(events(r.game, "narrow_stop", r.ev0)) do
    if e.rec.phase == "made" then made, room = made + 1, room and min(room, e.rec.room) or e.rec.room end
  end
  return r, made, room
end

T.test("vown lane 0.4.12 (a): a 3.8 m road, the oncoming car 1.7 m beyond the far edge -> no narrow stop, met at "
  .. "speed, no contact", function()
  local r, made = corrMeet(3.6)
  T.eq(r.hit, nil, "no contact")
  local m = r.meets[641]
  T.ok(m ~= nil, "met it: " .. trail(r.game))
  if not m then return end
  T.eq(made, 0, "no narrow stop made")
  T.ok(m.v > 30, string.format("met at speed: %.2f m/s", m.v))
  T.ok(m.gap >= 2.3 - 2 * 1.0, string.format("the side gap: %.2f m", m.gap))
  io.write(string.format("vown lane 0.4.12 (a): met at %.2f m/s, lat %.2f, side gap %.2f m\n", m.v, m.lat, m.gap))
end)

T.test("vown lane 0.4.12 (b): as (a), the oncoming car's near side 0.3 m off the centre -> the room short: the "
  .. "narrow stop stays, no contact", function()
  local r, made, room = corrMeet(1.3)
  T.eq(r.hit, nil, "no contact")
  T.ok(made >= 1, "the narrow stop made: " .. made)
  T.ok(room and room > 0 and room < 2.3, "made on the real room, short of the need: " .. tostring(room))
  local m = r.meets[641]
  T.ok(m == nil or m.v < 5, string.format("not met at speed: %.2f", m and m.v or -1))
end)

-- (0.4.12, c) narrowRoom's fit on a p.blockCorr sample: the own side on the
-- road bound (p.mroad, else the sample's bound) up to the hard limit and a
-- seen kerb against the near side; the way in's block (p.blockEntry) and a
-- block without p.blockCorr (the other side's hard limit) stay 0.
T.test("vown lane 0.4.12 (c): narrowRoom fit on a corridor's block -> the road bound to the near side; a kerb or "
  .. "hard limit keeps it short; the way in's and a hard block stay 0", function()
  local r0 = run({segments = {{len = 300}}, speed = 10, maxS = 1, cars = function() return {} end})
  local V, st = vown(r0.game).debugVeh(), vown(r0.game).debugState()
  T.ok(st ~= nil, "the driver's state")
  if not st then return end
  local hw, need = 1.0, 2.3
  for _, rhd in ipairs({false, true}) do
    st.rhd = rhd
    local sg = rhd and -1 or 1
    local tag = rhd and " (rhd)" or ""
    local function sample(o)
      local p = {s = 10, narrow = true, blocked = true, blockCorr = true, bhe = 1.9, mroad = sg * 0.8,
        blo = rhd and -0.8 or 0.57, bhi = rhd and -0.57 or 0.8}
      for k, v in pairs(o or {}) do p[k] = v end
      return p
    end
    local near = -sg * 2.48
    local a = V.narrowRoom(sample(), hw, near, nil, nil, nil, true)
    T.ok(math.abs(a - (0.8 + hw + 2.48)) < 1e-6 and a >= need, string.format("(a) the game's sample: %.3f%s", a, tag))
    T.eq(V.narrowRoom(sample(), hw, near), 0, "without fit: 0 as before" .. tag)
    -- (no p.mroad: a hard clamp of the divider's corridor without a meeting, on the sample's own bound)
    local nm = V.narrowRoom(sample({mroad = false}), hw, near, nil, nil, nil, true)
    T.ok(math.abs(nm - a) < 1e-6, string.format("no mroad: the sample's bound: %.3f%s", nm, tag))
    -- (b) the near side 0.3 m off the centre: short
    local b = V.narrowRoom(sample(), hw, -sg * 0.3, nil, nil, nil, true)
    T.ok(b < need, string.format("(b) the near side near the centre: %.3f%s", b, tag))
    -- (c) the near side 1.2 m off the centre fits on the road bound (3.0 m); the own side's hard limit at the
    -- centre (a kerb or an obstacle on the own half: line's capL / capR) keeps it short (2.2 m)
    local nc = -sg * 1.2
    T.ok(V.narrowRoom(sample(), hw, nc, nil, nil, nil, true) >= need, "(c) without the limit it fits" .. tag)
    local hl = rhd and {hlL = 0} or {hlR = 0}
    local c = V.narrowRoom(sample(hl), hw, nc, nil, nil, nil, true)
    T.ok(math.abs(c - 2.2) < 1e-6 and c < need, string.format("(c) a hard limit on the own side: %.3f%s", c, tag))
    local kb = rhd and {frL = 0, hlL = 0} or {frR = 0, hlR = 0}
    T.ok(V.narrowRoom(sample(kb), hw, nc, nil, nil, nil, true) < need, "(c) a seen kerb with it: short" .. tag)
    T.eq(V.narrowRoom(sample({blockEntry = true}), hw, near, nil, nil, nil, true), 0, "the way in's block: 0" .. tag)
    T.eq(V.narrowRoom(sample({blockCorr = false}), hw, near, nil, nil, nil, true), 0, "a hard block: 0" .. tag)
    T.eq(V.narrowRoom(sample({bhe = false}), hw, near, nil, nil, nil, true), 0, "no road half-width: 0" .. tag)
  end
end)

-- (0.4.12 review, finding 1) A truly closed gap at a kerb: a 2.0 m car (hw 1.0) on a 3.8 m two-way road (narrow),
-- a kerb 0.2 m right of the raw route (own side), the oncoming car's near side 1.7 m left of it: 1.9 m between
-- them, less than the car's width. The kerb's room (0.2 - 1.0 - TRACK_LOW < 0) is clamped to 0 in the car
-- centre's coordinates and the clamp closes the corridor against the narrow divider's bound (p.blockCorr); the
-- stop's fit must read the kerb's real position, not the clamped 0 (it read 2.7 m and skipped the stop).
T.test("vown lane 0.4.12 (d): a corridor closed at a kerb the car cannot pass -> the fit's room on the kerb's real "
  .. "position, short of the need", function()
  local L = require("fearless/line")
  local r0 = run({segments = {{len = 300}}, speed = 10, maxS = 1, cars = function() return {} end})
  local V, st = vown(r0.game).debugVeh(), vown(r0.game).debugState()
  T.ok(st ~= nil, "the driver's state")
  if not st then return end
  local hw, need, kerb, gap = 1.0, 2.3, 0.2, 1.9
  for _, rhd in ipairs({false, true}) do
    st.rhd = rhd
    local sg = rhd and -1 or 1
    local tag = rhd and " (rhd)" or ""
    local pts = {}
    for i = 0, 100 do
      pts[#pts + 1] = {s = 2 * i, x = 2 * i, y = 0, hw = 1.9, hwGiven = true, k = 0, dev = 0, lf = 1, lb = 1}
    end
    local kerbs = function(ps)
      local l, r = {}, {}
      for i = 1, #ps do if rhd then l[i] = kerb else r[i] = kerb end end
      return l, r
    end
    L.bounds("lane", {halfWidth = hw}, {rhd = rhd, kerbs = kerbs})(pts)
    local p = pts[50]
    T.ok(p.narrow and p.blocked, "a narrow sample closed by the kerb" .. tag)
    local near = -sg * (gap - kerb)
    local room = V.narrowRoom(p, hw, near, nil, nil, nil, true)
    T.ok(room < need, string.format("the fit's room %.3f short of the need %.2f (blockCorr %s)%s", room, need,
      tostring(p.blockCorr), tag))
    T.ok(room <= gap + 1e-6, string.format("the room %.3f no more than the real gap %.2f%s", room, gap, tag))
  end
end)

-- (0.4.12 re-review, finding 1) A kerb measured by the OUTER survey only (opts.kerbs' third value, edge
-- outerLaterals' kL / kR inside the road's nominal hw) limits the lane's physical bound as a kerb map record
-- does: a 2.0 m car on a 3.8 m two-way road, an outer kerb 0.90 m right of the raw route (own side), the
-- oncoming car's near side 1.05 m across the centre: a real 1.95 m gap read 2.85 m and the stop was skipped.
T.test("vown lane 0.4.12 (e): an outer survey's kerb inside hw -> the fit's room on the kerb, short of the need",
  function()
  local L = require("fearless/line")
  local r0 = run({segments = {{len = 300}}, speed = 10, maxS = 1, cars = function() return {} end})
  local V, st = vown(r0.game).debugVeh(), vown(r0.game).debugState()
  T.ok(st ~= nil, "the driver's state")
  if not st then return end
  local hw, need, kerb, gap = 1.0, 2.3, 0.90, 1.95
  for _, rhd in ipairs({false, true}) do
    st.rhd = rhd
    local sg = rhd and -1 or 1
    local tag = rhd and " (rhd)" or ""
    local pts = {}
    for i = 0, 100 do
      pts[#pts + 1] = {s = 2 * i, x = 2 * i, y = 0, hw = 1.9, hwGiven = true, k = 0, dev = 0, lf = 1, lb = 1}
    end
    local kerbs = function(ps)
      local ou = {kL = {}, kR = {}, fL = {}, fR = {}, xL = {}, xR = {}}
      for i = 1, #ps do if rhd then ou.kL[i] = kerb else ou.kR[i] = kerb end end
      return {}, {}, ou
    end
    L.bounds("lane", {halfWidth = hw}, {rhd = rhd, kerbs = kerbs})(pts)
    local p = pts[50]
    T.ok(p.narrow, "a narrow sample" .. tag)
    local near = -sg * (gap - kerb)
    local room = V.narrowRoom(p, hw, near, nil, nil, nil, true)
    T.ok(room < need, string.format("the fit's room %.3f short of the need %.2f (blocked %s)%s", room, need,
      tostring(p.blocked), tag))
    T.ok(room <= gap + 1e-6, string.format("the room %.3f no more than the real gap %.2f%s", room, gap, tag))
  end
end)

-- (0.4.12 re-review, finding 2) A corridor the oncoming car's cap at the real divider closes against the own
-- side's kerb is measured on the physical gap, not on the divider's lane bound: a 6.0 m two-way road, a kerb
-- 1.25 m right of the centre (own side), the oncoming car's near side 1.80 m across: 3.05 m between them. A
-- 2.0 m car (need 2.3 m) whose lane fits by the lane test, the cap at the divider closing the corridor at the
-- kerb: no stop (18f54b8 read room 0 there); a 2.3 m car (need 2.6 m), narrow by the lane test: no stop either.
-- The near side so close that the real gap is short of the need: short.
T.test("vown lane 0.4.12 (f): an oncoming car's cap closing a 6.0 m road's corridor at a kerb -> the fit's room on "
  .. "the real gap", function()
  local L = require("fearless/line")
  local r0 = run({segments = {{len = 300}}, speed = 10, maxS = 1, cars = function() return {} end})
  local V, st = vown(r0.game).debugVeh(), vown(r0.game).debugState()
  T.ok(st ~= nil, "the driver's state")
  if not st then return end
  local kerb, gap = 1.25, 3.05
  for _, c in ipairs({{hw = 1.0, need = 2.3, short = 0.95}, {hw = 1.15, need = 2.6, short = 1.20}}) do
    local hw, need = c.hw, c.need
    for _, rhd in ipairs({false, true}) do
      st.rhd = rhd
      local sg = rhd and -1 or 1
      local tag = string.format(" (hw %.2f%s)", hw, rhd and ", rhd" or "")
      local pts = {}
      for i = 0, 100 do
        pts[#pts + 1] = {s = 2 * i, x = 2 * i, y = 0, hw = 3.0, hwGiven = true, k = 0, dev = 0, lf = 1, lb = 1}
      end
      local kerbs = function(ps)
        local l, r = {}, {}
        for i = 1, #ps do if rhd then l[i] = kerb else r[i] = kerb end end
        return l, r
      end
      L.bounds("lane", {halfWidth = hw}, {rhd = rhd, kerbs = kerbs, oncoming = true})(pts)
      local p = pts[50]
      T.ok(p.narrow and p.blocked, "a sample closed at the kerb" .. tag)
      local room = V.narrowRoom(p, hw, -sg * (gap - kerb), nil, nil, nil, true)
      T.ok(room >= need, string.format("a %.2f m gap: the fit's room %.3f >= the need %.2f (blockCorr %s)%s", gap,
        room, need, tostring(p.blockCorr), tag))
      T.ok(room <= gap + 1e-6, string.format("the room %.3f no more than the real gap %.2f%s", room, gap, tag))
      local short = V.narrowRoom(p, hw, -sg * c.short, nil, nil, nil, true)
      T.ok(short < need, string.format("a %.2f m gap: the fit's room %.3f short%s", kerb + c.short, short, tag))
    end
  end
end)

-- (0.4.12 final check) On the blockCorr path the far bound is the nearer of the oncoming car's near side and a
-- measured kerb or hard limit between the car and it: as (f), a 2.0 m car (need 2.3 m) on a 6.0 m two-way road,
-- the own kerb 1.25 m right of the route, an island kerb 0.70 m left of it (1.95 m kerb to kerb), the oncoming
-- car's near side 1.80 m across: the gap is the kerbs' (it read 2.95 m and the stop was skipped).
T.test("vown lane 0.4.12 (g): an island kerb between the car and the oncoming car -> the fit's room kerb to kerb",
  function()
  local L = require("fearless/line")
  local r0 = run({segments = {{len = 300}}, speed = 10, maxS = 1, cars = function() return {} end})
  local V, st = vown(r0.game).debugVeh(), vown(r0.game).debugState()
  T.ok(st ~= nil, "the driver's state")
  if not st then return end
  local hw, need, own, island, gap = 1.0, 2.3, 1.25, 0.70, 1.95
  for _, rhd in ipairs({false, true}) do
    st.rhd = rhd
    local sg = rhd and -1 or 1
    local tag = rhd and " (rhd)" or ""
    local pts = {}
    for i = 0, 100 do
      pts[#pts + 1] = {s = 2 * i, x = 2 * i, y = 0, hw = 3.0, hwGiven = true, k = 0, dev = 0, lf = 1, lb = 1}
    end
    local kerbs = function(ps)
      local l, r = {}, {}
      for i = 1, #ps do
        if rhd then l[i], r[i] = own, island else l[i], r[i] = island, own end
      end
      return l, r
    end
    L.bounds("lane", {halfWidth = hw}, {rhd = rhd, kerbs = kerbs, oncoming = true})(pts)
    local p = pts[50]
    T.ok(p.narrow and p.blocked, "a sample closed between the kerbs" .. tag)
    local room = V.narrowRoom(p, hw, -sg * 1.80, nil, nil, nil, true)
    T.ok(room < need, string.format("the fit's room %.3f short of the need %.2f (blockCorr %s)%s", room, need,
      tostring(p.blockCorr), tag))
    T.ok(room <= gap + 1e-6, string.format("the room %.3f no more than the kerbs' gap %.2f%s", room, gap, tag))
  end
end)

-- Codex review M2 of 0.4.7: the corner's clearing time at a crawl. The
-- span reaching 30 m ahead, an oncoming car 210 m away at 12 m/s (its front
-- at the span in ~14.8 s): at 2.2 m/s the car needs ~17 s (+ CORNER_CLEAR_T),
-- the corner closed; the old 3 m/s floor found it clear. A standing car
-- keeps it closed; at 8 m/s it is clear.
T.test("vown lane corner clear: a crawl's clearing time at its own speed -> a corner the oncoming car reaches first "
  .. "stays closed", function()
  local r0 = run({segments = {{len = 300}}, speed = 10, maxS = 1, cars = function() return {} end})
  local V, st = vown(r0.game).debugVeh(), vown(r0.game).debugState()
  T.ok(st ~= nil, "the driver's state")
  if not st then return end
  st.prof = nil -- (no planned speeds: the car's own)
  st.traffic = {tracks = {[801] = {class = "oncoming", cosPsi = -1, ds = 210, speed = 12, len = 4.5}}}
  local len = st.dims and st.dims.front + st.dims.rear or 4.5
  local tCrawl = V.clearTime(30 + len, 2.2)
  io.write(string.format("vown lane corner clear: at 2.2 m/s %.2f s (+%.0f), the oncoming car's front at the span in "
    .. "%.2f s\n", tCrawl, V.CORNER_CLEAR_T, (210 - 2.25 - 30) / 12))
  T.eq(V.cornerClear(30, 2.2), false, "2.2 m/s: closed")
  T.eq(V.cornerClear(30, 0), false, "standing: closed")
  T.eq(V.cornerClear(30, 8), true, "8 m/s: clear")
  st.traffic = {tracks = {}}
  T.eq(V.cornerClear(30, 0), true, "no traffic: clear")
end)

-- 5. The inside of a bend, a car appearing late ------------------------------------------------------

-- A left bend R 80 m on a 7 m road: the full road's line cuts its inside,
-- the oncoming car's lane. The oncoming car appears (fake_traffic respawn)
-- 110 m ahead along the road as the own car enters the bend: in the lane
-- before the meeting, or slowed (lane_slow), and no contact.
T.test("vown lane: an oncoming car appearing late on a bend's inside -> the lane before the meeting or slowed, "
  .. "no contact", function()
  local Lb
  local r = run({segments = {{len = 200}, {r = 80, deg = 120}, {len = 400}}, lanes = "-+", speed = 22, maxS = 40,
    cars = function(_, back, L)
      Lb = L
      return {{id = 631, path = back, s0 = 0, speed = 15, offset = 1.75, len = 4.5, wid = 1.9, gone = true}}
    end,
    onFrame = function(_, _, rr, sOwn)
      if not rr.spawned and sOwn >= 205 then
        rr.spawned, rr.spawnS = true, sOwn
        FT.respawn(rr.F, 631, Lb - (sOwn + 110))
      end
    end})
  T.eq(r.hit, nil, "no contact")
  local m = r.meets[631]
  T.ok(m ~= nil, "met it: " .. trail(r.game))
  if not m then return end
  local slow = events(r.game, "lane_slow", r.ev0)
  T.ok(m.lat > 0.5 or #slow > 0, string.format("in the lane at the meeting (lat %.2f) or slowed (%d)", m.lat, #slow))
  local laneBefore = nil
  for _, e in ipairs(r.latLog) do
    if e.s >= r.spawnS and e.s <= m.s and e.line ~= "lane" then laneBefore = false end
  end
  io.write(string.format("vown lane: late oncoming in a bend: lane %.1f m before the meeting, lat %.2f at it, "
    .. "side gap %.2f m, v %.2f, lane_slow %d (vcap %s), guard brakes %d\n", m.s - (r.laneS or m.s), m.lat, m.gap,
    m.v, #slow, tostring(slow[1] and slow[1].rec.vcap), #guardBrakes(r.game, r.ev0)))
  T.ok(laneBefore == nil or #slow > 0, "the lane all the way from its appearance to the meeting, or slowed")
  -- a cap that fits applies with a corner over the divider on the bend's
  -- inside (0.4.2 9e skips only one that does not fit): a real slow cap
  local capped = false
  for _, e in ipairs(slow) do
    if type(e.rec.vcap) == "number" and e.rec.skip == nil then capped = true end
  end
  T.ok(capped, "a lane_slow record with a numeric vcap and no skip")
end)

-- 6. Ten oncoming cars on a winding 7 m road ---------------------------------------------------------

-- Bends both ways with straights between (about 1.5 km).
local BENDS = {{len = 80}, {r = 120, deg = 50, right = true}, {len = 60}, {r = 100, deg = 60}, {len = 60},
  {r = 150, deg = 45, right = true}, {len = 80}, {r = 120, deg = 70}, {len = 60}, {r = 110, deg = 50, right = true},
  {len = 80}, {r = 140, deg = 40}, {len = 200}}

-- 0.4.0 10.2 drove this on a 12 m road in the centre mode (the lane mode
-- was not there yet; test_vown_traffic keeps that one): now hw 3.5 m with
-- lanes, the oncoming cars in their lane's centre 1.75 m from the road's.
T.test("vown lane: 10 oncoming cars in their lane on a winding 7 m road -> the own lane, no emergency braking, "
  .. "no contact", function()
  local r = run({segments = BENDS, lanes = "-+", speed = 0, maxS = 130,
    cars = function(_, back)
      local cars = {}
      for i = 1, 10 do
        cars[i] = {id = 700 + i, path = back, s0 = 150 + 70 * (i - 1), speed = 15, offset = 1.75, len = 4.5, wid = 1.9}
      end
      return cars
    end})
  T.ok(r.ended and msg(r.game, "parked", "arrived"), "arrived: " .. trail(r.game))
  T.eq(r.hit, nil, "no contact")
  T.eq(r.nMeet, 10, "met all ten")
  local br = guardBrakes(r.game, r.ev0)
  T.eq(#br, 0, "no emergency braking: " .. (br[1] and string.format("id %s tc %s v %s", tostring(br[1].id),
    tostring(br[1].tc), tostring(br[1].v)) or ""))
  local gapLo, latLo, notLane = huge, huge, 0
  for _, m in pairs(r.meets) do
    gapLo, latLo = min(gapLo, m.gap), min(latLo, m.lat)
    if m.line ~= "lane" then notLane = notLane + 1 end
  end
  T.eq(notLane, 0, "the lane at every meeting")
  local ms, msHi = stats(r.buildMs)
  io.write(string.format("vown lane: 10 oncoming on hw 3.5: the least side gap %.2f m, the least own lat %.2f; lane "
    .. "window build %.2f ms mean, %.2f max (%d), veh_ms %.3f\n", gapLo, latLo, ms, msHi, #r.buildMs, r.vehMs))
end)


-- 7. The way in at speed (0.4.1) ----------------------------------------------------------------------

-- A 2.5 km straight, the own car at 45 m/s on the full road's line (the
-- road's centre, ~1.25 m off its lane's bound). An oncoming car appears
-- (fake_traffic respawn) 600 m ahead: the way into the lane slides in
-- without braking (0.4.0: the bound's corner where the anchored line ends
-- braked the car from 45 to ~16 m/s), in the lane before the meeting.
T.test("vown lane: an oncoming car appearing ahead at 45 m/s -> into the lane without braking", function()
  local Lb
  local r = run({segments = {{len = 2500}}, lanes = "-+", speed = 45, maxS = 30,
    cars = function(_, back, L)
      Lb = L
      return {{id = 641, path = back, s0 = 0, speed = 15, offset = 1.75, len = 4.5, wid = 1.9, gone = true}}
    end,
    onFrame = function(game, st, rr, sOwn)
      if not rr.spawned and sOwn >= 400 then
        rr.spawned, rr.spawnS, rr.spawnV, rr.vLo = true, sOwn, FC.speed(game.car), huge
        FT.respawn(rr.F, 641, Lb - (sOwn + 600))
      end
      if rr.spawned and not rr.meets[641] then rr.vLo = min(rr.vLo, FC.speed(game.car)) end
    end})
  T.eq(r.hit, nil, "no contact")
  local m = r.meets[641]
  T.ok(r.spawned and m ~= nil, "met it: " .. trail(r.game))
  if not m then return end
  local slow = events(r.game, "lane_slow", r.ev0)
  io.write(string.format("vown lane: oncoming at 45 m/s: %.2f m/s when it appeared, the least %.2f before the "
    .. "meeting, %.2f at it; lat %.2f, side gap %.2f m, lane_slow %d, guard brakes %d\n", r.spawnV, r.vLo, m.v,
    m.lat, m.gap, #slow, #guardBrakes(r.game, r.ev0)))
  T.ok(r.spawnV > 40, string.format("at speed when it appeared: %.2f m/s", r.spawnV))
  T.ok(r.vLo > r.spawnV - 3, string.format("no braking on the way in: %.2f -> %.2f m/s", r.spawnV, r.vLo))
  T.eq(m.line, "lane", "the lane at the meeting")
  T.ok(m.lat > 1, string.format("the right half at the meeting: lat %.2f", m.lat))
  T.eq(#slow, 0, "no lane_slow (the way in fits)")
  T.eq(#guardBrakes(r.game, r.ev0), 0, "no emergency braking")
end)

-- 8. A narrow road without lane counts (0.4.2 9b B1) ---------------------------------------------------

-- hw 2.8 m (5.6 m, Earth's gravel road of the 0.4.1 play test) and no lane
-- counts on its edges: an oncoming car proves the road two-way (line.bounds
-- assumeTwoWay: one lane each way, narrow), the own car keeps to its side
-- at style.narrowMeet, or stops at its edge before the meeting when the
-- oncoming car leaves no room beside it.
local function narrowNoLanes(car, onFrame, o)
  o = o or {}
  return run({segments = {{len = 800}}, hw = 2.8, speed = 20, maxS = o.maxS or 60, world = o.world,
    cars = function(_, back, Lb)
      car.path, car.s0 = back, Lb - 350
      return {car}
    end,
    onFrame = function(g, st, rr, sOwn)
      local v = FC.speed(g.car)
      -- the longest stop (below 0.3 m/s) and the first one's place
      if v < 0.3 then
        rr.stillT0 = rr.stillT0 or g.t
        rr.stillMax = max(rr.stillMax or 0, g.t - rr.stillT0)
        if not rr.stop and st and st.win then
          -- the lane build's driving-side bound at the car (the nearest sample)
          local box, best, bhi = ownBox(g), huge, nil
          for _, p in ipairs(st.win.pts) do
            local dd = (p.x - box.x) ^ 2 + (p.y - box.y) ^ 2
            if dd < best then best, bhi = dd, p.bhi end
          end
          local _, lat = onRoute(routeLine(g), arcs(routeLine(g)), box.x, box.y)
          rr.stop = {t = g.t, s = sOwn, lat = lat, bhi = bhi, ns = st.narrowStop ~= nil}
        end
      else
        rr.stillT0 = nil
      end
      if rr.meets[car.id] and not rr.after and v > 3 then rr.after = g.t end
      if onFrame then onFrame(g, st, rr, sOwn) end
    end})
end

T.test("vown lane A'1: a narrow road without lane counts, an oncoming car at its edge -> the lane, no meet cap "
  .. "(the body gap >= meetFreeGap), the own side, no contact", function()
  local r = narrowNoLanes({id = 651, speed = 8, offset = 1.75, len = 4.5, wid = 1.8})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.lineSeen.lane, "the lane bounds (assumed two-way)")
  local m = r.meets[651]
  T.ok(m ~= nil, "met it: " .. trail(r.game))
  if not m then return end
  T.eq(m.line, "lane", "the lane at the meeting")
  T.ok(m.lat > 0.5, string.format("the own side: lat %.2f", m.lat))
  -- (0.4.3 L1: a car holding its lane 1.5 m from the own body gets no meet cap; was <= 8 m/s)
  local sty = vown(r.game).debugVeh().STYLE.fearless
  T.ok(m.gap >= sty.meetFreeGap, string.format("the body gap at least meetFreeGap: %.2f m", m.gap))
  T.ok(m.v > sty.narrowMeet + 0.3, string.format("no meet cap at the meeting: %.2f m/s", m.v))
  T.ok((r.stillMax or 0) <= 2, string.format("no stop longer than 2 s: %.2f", r.stillMax or 0))
  local ev = lineEvents(r.game, r.ev0)
  T.ok(ev[1] and ev[1].rec.value == "lane" and ev[1].rec.id == 651, "line event lane / 651")
  -- (0.4.7: the line event's two_way, st.twoWay's car)
  T.eq(ev[1] and ev[1].rec.two_way, 651, "the lane line event's two_way: the oncoming car")
  io.write(string.format("vown lane A'1: no counts, hw 2.8: meeting at %.2f m/s, lat %.2f, side gap %.2f m, the "
    .. "longest stop %.2f s, guard brakes %d\n", m.v, m.lat, m.gap, r.stillMax or 0, #guardBrakes(r.game, r.ev0)))
end)

-- (0.4.7 d2 log) A lead alone on a road without lane counts: the lane
-- wanted (lanemode) but not eligible (no counts, no oncoming car made the
-- road two-way) -> a line_ne event, the line events unchanged.
T.test("vown lane: a lead on a road without lane counts -> line_ne not_eligible, no line event for it", function()
  local r = run({segments = {{len = 700}}, hw = 2.8, speed = 15, maxS = 15,
    cars = function(game)
      return {{id = 655, path = routeLine(game), s0 = 45, speed = 12, offset = 0, len = 4.5, wid = 1.9}}
    end})
  T.eq(r.hit, nil, "no contact")
  local ne = events(r.game, "line_ne", r.ev0)
  T.ok(#ne >= 1, "a line_ne event: " .. #ne)
  if ne[1] then
    T.eq(ne[1].rec.why, "not_eligible", "why not_eligible")
    T.eq(ne[1].rec.two_way, nil, "not two-way")
  end
  for _, e in ipairs(lineEvents(r.game, r.ev0)) do
    T.ok(e.rec.why ~= "not_eligible", "no line event not_eligible")
  end
  io.write(string.format("vown lane line_ne: %d events, line events %d\n", #ne, #lineEvents(r.game, r.ev0)))
end)

T.test("vown lane A'2: a narrow road without lane counts, a wide oncoming car near the centre, a ditch along the "
  .. "own side -> stops at the own edge before the meeting, the other passes, drives on, no contact", function()
  -- (the shoulder drops 0.6 m along the whole road: no strip is accepted, B1's
  -- contract; a flat shoulder is test B's moving meeting, 8b)
  local world = R.newWorld({ground = function(x) return x > 2.9 and -0.6 or 0 end})
  local r = narrowNoLanes({id = 652, speed = 8, offset = 0.6, len = 4.5, wid = 2.0}, nil, {world = world})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.lineSeen.lane, "the lane bounds (assumed two-way)")
  local m = r.meets[652]
  T.ok(m ~= nil, "met it: " .. trail(r.game))
  if not m then return end
  local sp = r.stop
  T.ok(sp ~= nil and sp.t < m.t, "stopped before the meeting: " .. tostring(sp and sp.t) .. " / " .. m.t)
  if sp then
    T.ok(sp.ns, "the narrow road's stop")
    T.ok(sp.bhi and sp.lat >= sp.bhi - 0.2, string.format("at its edge: lat %.2f, the bound %.2f", sp.lat,
      sp.bhi or -1))
  end
  T.ok(m.v < 0.5, string.format("standing at the meeting: %.2f m/s", m.v))
  T.ok(r.after ~= nil, "drove on after the meeting: " .. trail(r.game))
  local w = nil
  for _, e in ipairs(events(r.game, "veh_guard", r.ev0)) do
    if e.rec.action == "wait" then w = w or e.rec end
  end
  T.ok(w and w.reason == "narrow" and w.id == 652, "veh_guard wait, reason narrow: " .. tostring(w and w.reason))
  io.write(string.format("vown lane A'2: no counts, hw 2.8, a 2.0 m car near the centre: stopped %.1f m before the "
    .. "meeting at lat %.2f (bound %.2f), waited %.2f s, side gap %.2f m, on %.1f s after, guard brakes %d\n",
    sp and m.s - sp.s or -1, sp and sp.lat or -1, sp and sp.bhi or -1, r.stillMax or 0, m.gap,
    (r.after or m.t) - m.t, #guardBrakes(r.game, r.ev0)))
end)

-- 8b. A moving meeting over a probed shoulder strip (0.4.2 9b B3) -----------------------------------

-- A'2's road and car (hw 2.8 without lane counts, a 2.0 m car 0.6 m left of
-- the centre at 8 m/s): the own side cannot hold the car beside it, so the
-- meeting's corridor (fearless/meet inner: its near side + the guard's
-- uncertainty + style.meetGap) needs the shoulder. The strip is ground-probed
-- first (a meet event "probe"); accepted ("ok"), the lane bounds widen onto
-- it and the car meets the other there without stopping; rejected (a pole,
-- a ditch), B1's stop at the edge. The road runs north (+y), the right side
-- is +x. o = {id, world, onFrame, maxS}. Records the least speed after the
-- start (vLo), the least side gap while beside the other (gapLo), the own
-- lateral there (latHi), the lateral 60 m past it (backLat) and the largest
-- line jump at the car (jumpHi: st.jumpLat).
local MEET_ID0 = 670
local function meetRun(o)
  local car = {id = o.id, speed = 8, offset = 0.6, len = 4.5, wid = 2.0}
  local r = narrowNoLanes(car, function(g, st, rr, sOwn)
    rr.car, rr.id = car, o.id
    -- (the least speed before the meeting is passed: the route's end stops the car)
    if g.t > 1 and not (rr.meets[o.id] and sOwn > rr.meets[o.id].s + 30) then
      rr.vLo = min(rr.vLo or huge, FC.speed(g.car))
    end
    if st and num(st.jumpLat) then rr.jumpHi = max(rr.jumpHi or 0, st.jumpLat) end
    local b = FT.boxes(rr.F)[o.id]
    if b then
      rr.line = rr.line or routeLine(g)
      rr.S = rr.S or arcs(rr.line)
      local sO, latO = onRoute(rr.line, rr.S, b.x, b.y)
      local own = ownBox(g)
      local _, latOwn = onRoute(rr.line, rr.S, own.x, own.y)
      if abs(sO - sOwn) < OWN_HL + b.hl then
        rr.gapLo = min(rr.gapLo or huge, abs(latO - latOwn) - OWN_HW - b.hw)
        rr.latHi = max(rr.latHi or -huge, latOwn)
        rr.vBeside = max(rr.vBeside or 0, FC.speed(g.car))
      end
      rr.sO = sO
      if rr.meets[o.id] and not rr.backLat and sOwn > rr.meets[o.id].s + 60 then rr.backLat = latOwn end
    end
    if o.onFrame then o.onFrame(g, st, rr, sOwn) end
  end, {world = o.world, maxS = o.maxS})
  r.id = o.id
  return r
end

-- The meet events of a run by phase, and a one-line trail of them.
local function meetEvents(r)
  local by, list = {}, {}
  for _, e in ipairs(events(r.game, "meet", r.ev0)) do
    local ph = e.rec.phase or "?"
    by[ph] = (by[ph] or 0) + 1
    list[#list + 1] = ph .. (e.rec.reason and ("(" .. tostring(e.rec.reason) .. ")") or "")
  end
  return by, table.concat(list, " ")
end

local function checkMeetPassed(r, label)
  local by, trailM = meetEvents(r)
  local m = r.meets[r.id]
  io.write(string.format("vown lane %s: hw 2.8, a 2.0 m car at 8 m/s near the centre: met at %.2f m/s, the least "
    .. "speed %.2f, beside it at most %.2f m/s, the least side gap %.2f m, lat %.2f beside it (outer side %.2f), "
    .. "back at lat %.2f, the longest stop %.2f s, line jump %.2f m, guard brakes %d; meet: %s\n", label,
    m and m.v or -1, r.vLo or -1, r.vBeside or -1, r.gapLo or -1, r.latHi or -1, (r.latHi or -1) + OWN_HW,
    r.backLat or -1, r.stillMax or 0, r.jumpHi or 0, #guardBrakes(r.game, r.ev0), trailM))
  T.eq(r.hit, nil, label .. ": no contact")
  T.ok(m ~= nil, label .. ": met it: " .. trail(r.game))
  if not m then return end
  T.ok((by.ok or 0) >= 1, label .. ": the strip accepted: " .. trailM)
  T.ok(r.vLo and r.vLo > 3, string.format("%s: no stop, the least speed %.2f m/s", label, r.vLo or -1))
  local sty = vown(r.game).debugVeh().STYLE.fearless
  local nm = sty.narrowMeet
  T.ok(m.v <= nm + 0.3 and (r.vBeside or 0) <= nm + 0.3, string.format("%s: <= narrowMeet + 0.3 at the meeting: "
    .. "%.2f, beside %.2f m/s", label, m.v, r.vBeside or -1))
  T.ok(r.gapLo and r.gapLo >= sty.meetGap - 0.1, string.format("%s: the least side gap %.2f m", label,
    r.gapLo or -1))
  T.ok(r.latHi and r.latHi + OWN_HW > 2.8, string.format("%s: on the shoulder beside it: lat %.2f", label,
    r.latHi or -1))
  T.ok(r.latHi and r.latHi + OWN_HW <= 2.8 + 2.5, string.format("%s: within the probed shoulder: lat %.2f", label,
    r.latHi or -1))
  T.ok(r.backLat and r.backLat + OWN_HW < 2.8, string.format("%s: back on the road 60 m after it: lat %.2f", label,
    r.backLat or -1))
end

-- B1's stop at the edge (as A'2) after a rejected strip.
local function checkMeetStops(r, label)
  local by, trailM = meetEvents(r)
  local m, sp = r.meets[r.id], r.stop
  io.write(string.format("vown lane %s: hw 2.8, the shoulder not clear: stopped %.1f m before the meeting at lat %.2f "
    .. "(bound %.2f), waited %.2f s, lat %.2f beside it, the least side gap %.2f m, guard brakes %d; meet: %s\n",
    label, sp and m and m.s - sp.s or -1, sp and sp.lat or -1, sp and sp.bhi or -1, r.stillMax or 0, r.latHi or -1,
    r.gapLo or -1, #guardBrakes(r.game, r.ev0), trailM))
  T.eq(r.hit, nil, label .. ": no contact")
  T.ok(m ~= nil, label .. ": met it: " .. trail(r.game))
  if not m then return end
  T.ok((by.rejected or 0) >= 1 and (by.ok or 0) == 0, label .. ": the strip rejected: " .. trailM)
  T.ok(sp ~= nil and sp.t < m.t and sp.ns, label .. ": the narrow road's stop before the meeting")
  if sp then
    T.ok(sp.bhi and sp.lat >= sp.bhi - 0.2 and sp.lat + OWN_HW <= 2.8, string.format("%s: at its edge, on the road: "
      .. "lat %.2f, the bound %.2f", label, sp.lat, sp.bhi or -1))
  end
  T.ok(r.latHi and r.latHi + OWN_HW <= 2.8 + 0.05, string.format("%s: never on the shoulder beside it: lat %.2f",
    label, r.latHi or -1))
  T.ok(m.v < 0.5, string.format("%s: standing at the meeting: %.2f m/s", label, m.v))
  T.ok(r.after ~= nil, label .. ": drove on after the meeting: " .. trail(r.game))
end

T.test("vown lane B: a narrow road, a wide oncoming car near the centre, a flat shoulder -> probed, met on the "
  .. "shoulder without stopping, back on the road, no contact", function()
  local r = meetRun({id = MEET_ID0 + 1})
  checkMeetPassed(r, "B")
  -- (the driving builds lie inward of the probed candidate: no re-probe loop, fearless/meet check)
  local re = 0
  for _, e in ipairs(events(r.game, "meet", r.ev0)) do
    if e.rec.phase == "probe" and e.rec.reason ~= "need" then re = re + 1 end
  end
  T.ok(re <= 2, string.format("at most 2 re-probes: %d", re))
end)

T.test("vown lane C: as B, poles along the shoulder -> the strip rejected, B1's stop at the edge, no contact",
  function()
  local world = R.newWorld()
  -- 0.4 m beyond the right edge every 4 m over the stretch the meeting can lie in
  for y = 100, 360, 4 do R.addPole(world, {x = 3.2, y = y, r = 0.15, z0 = -1, z1 = 2}) end
  local r = meetRun({id = MEET_ID0 + 2, world = world})
  checkMeetStops(r, "C")
end)

T.test("vown lane ditch: as B, the shoulder drops 0.6 m -> the strip rejected, B1's stop at the edge, no contact",
  function()
  local world = R.newWorld({ground = function(x) return x > 2.9 and -0.6 or 0 end})
  local r = meetRun({id = MEET_ID0 + 3, world = world})
  checkMeetStops(r, "ditch")
end)

-- B1's room with the oncoming car's corners (0.4.2 review 2): a 12 m car
-- whose body stands 10 deg to the road (fake_traffic yaw) near its own side
-- of hw 2.8. Its sides (d +- wid / 2) leave the car + 2 NARROW_SPARE, its
-- front corner does not (6 m sin 10 deg ~ 1 m more): B1's room and stop
-- check the same envelope as the meeting's inner bound (fearless/meet
-- inner). o = {offset, world}. r.padHit: the bodies within PAD of each other.
local LONG_PAD = 0.1
local function longRun(o)
  local car = {id = 681, speed = 8, offset = o.offset, len = 12, wid = 2.0, yaw = math.rad(10)}
  local r = narrowNoLanes(car, function(g, st, rr)
    local TRm = g.venv.require("fearless/traffic")
    local b = FT.boxes(rr.F)[car.id]
    if b and not rr.padHit and TRm.overlap(ownBox(g), b, LONG_PAD) then rr.padHit = g.t end
    if st and st.narrowStop then rr.nsSeen = true end
    if st and st.meetLane then rr.mlSeen = true end
  end, {world = o.world, maxS = 70})
  return r
end

T.test("vown lane long car: a 12 m oncoming car 10 deg to the road, its sides leaving B1's room -> its corner "
  .. "counts: met on the probed shoulder or stopped at the edge, no overlap (0.4.2 review 2)", function()
  local r = longRun({offset = 1.2})
  local by, trailM = meetEvents(r)
  local m = r.meets[681]
  io.write(string.format("vown lane long car: 12 m at 10 deg, offset 1.2: met at %.2f m/s, centre gap %.2f m, "
    .. "narrow stop %s, moving meeting %s, contact %s, within %.1f m %s; meet: %s\n", m and m.v or -1,
    m and m.gap or -1, tostring(r.nsSeen), tostring(r.mlSeen), tostring(r.hit), LONG_PAD, tostring(r.padHit), trailM))
  T.eq(r.hit, nil, "no contact")
  T.eq(r.padHit, nil, "the bodies never within " .. LONG_PAD .. " m")
  T.ok(m ~= nil, "met it: " .. trail(r.game))
  T.ok(r.mlSeen, "the room beside the corner fails on the road: the moving meeting's check")
  T.ok((by.ok or 0) >= 1 or (r.stop and r.stop.ns), "on the probed shoulder or B1's stop: " .. trailM)
end)

T.test("vown lane lateral shift: as B, the oncoming car moves 0.5 m towards the own side on the approach -> the "
  .. "corridor follows, no contact, no line jump over 0.3 m", function()
  local r = meetRun({id = MEET_ID0 + 4, onFrame = function(g, _, rr, sOwn)
    -- 0.6 -> 0.1 m left of the centre (its offset on its own route, right-positive: towards the own side)
    -- over 2 s once it is 120 m ahead
    if rr.sO and rr.sO - sOwn < 120 then rr.shiftT = rr.shiftT or g.t end
    if rr.shiftT then rr.car.offset = 0.6 - 0.5 * min(1, (g.t - rr.shiftT) / 2) end
  end})
  checkMeetPassed(r, "lateral shift")
  T.ok(r.shiftT ~= nil, "the oncoming car shifted")
  T.ok((r.jumpHi or 0) <= 0.3, string.format("no line jump over 0.3 m: %.2f", r.jumpHi or 0))
end)

-- A line off the probed strip not driven (0.4.2 review 1): as B; while the
-- first accepted strip stands, meet.check is stubbed to find every lane
-- build leaving it ("deviates": in the fake the oncoming car's sideways move
-- alone does not get there, widen caps the line at the strip + SLACK). No
-- build check rejected is driven (the road build, VEH.meetRoad, or the
-- window kept drive instead), the new line is probed ("deviates"), and once
-- its strip is accepted the meeting goes on on the shoulder.
T.test("vown lane strip left: as B, meet.check finds the builds off the first strip -> none of them driven, the "
  .. "road build meanwhile, re-probed, then met on the shoulder, no contact (0.4.2 review 1)", function()
  local id = MEET_ID0 + 6
  local MTm, realCheck, first
  local rejected, rejN, drivenBad, roadN, lastPath = {}, 0, 0, 0, nil
  local ok, err = pcall(function()
    local r = meetRun({id = id, maxS = 70, onFrame = function(g, st)
      if not MTm then
        MTm = g.venv.require("fearless/meet")
        realCheck = MTm.check
        local V = vown(g)
        MTm.check = function(pts, ...)
          local ml = V.debugState().meetLane
          first = first or (ml and ml.strip)
          if ml and ml.strip and ml.strip == first then
            rejected[pts], rejN = true, rejN + 1
            return "deviates"
          end
          return realCheck(pts, ...)
        end
      end
      if not (st and st.path and st.path ~= lastPath) then return end
      lastPath = st.path
      if st.path.meetRoad then roadN = roadN + 1 end
      if rejected[st.path.pts] then drivenBad = drivenBad + 1 end
    end})
    local by, trailM = meetEvents(r)
    local m = r.meets[id]
    local reprobe = trailM:find("probe(deviates)", 1, true) ~= nil
    io.write(string.format("vown lane strip left: %d builds found off the strip, %d of them driven, %d road "
      .. "builds; met at %.2f m/s, lat %.2f beside it, the least side gap %.2f m, least speed %.2f; meet: %s\n",
      rejN, drivenBad, roadN, m and m.v or -1, r.latHi or -1, r.gapLo or -1, r.vLo or -1, trailM))
    T.ok(rejN >= 1, "meet.check found builds off the first strip")
    T.eq(drivenBad, 0, "no build off the probed strip driven")
    T.ok(reprobe, "the new line probed (deviates): " .. trailM)
    T.ok((by.ok or 0) >= 2, "the new line's strip accepted: " .. trailM)
    T.eq(r.hit, nil, "no contact")
    T.ok(m ~= nil, "met it: " .. trail(r.game))
    T.ok(r.latHi and r.latHi + OWN_HW > 2.8, string.format("met on the shoulder: lat %.2f", r.latHi or -1))
  end)
  if MTm then MTm.check = realCheck end
  if not ok then error(err, 0) end
end)

T.test("vown lane delayed probe: as B, the ground probe answers 3 s late -> not on the shoulder before ok, then "
  .. "met on it, no contact", function()
  local id = MEET_ID0 + 5
  local hold = {}
  local r = meetRun({id = id, onFrame = function(g, st, rr)
    local ob = rawget(g.venv, "fearless_vobstacle")
    if not hold.real then
      hold.real = ob.groundResult
      ob.groundResult = function(rid, key)
        local res = hold.real(rid, key)
        if type(key) == "string" and key:sub(1, 5) == "meet:" then
          hold.t0 = hold.t0 or g.t
          if g.t - hold.t0 < 3 then return {state = "probing"} end
        end
        return res
      end
    end
    local ml = st and st.meetLane
    if ml and ml.strip and not rr.okT then rr.okT = g.t end
    -- the own outer side beyond the road's edge before the strip was accepted
    local own = ownBox(g)
    rr.line = rr.line or routeLine(g)
    rr.S = rr.S or arcs(rr.line)
    local _, lat = onRoute(rr.line, rr.S, own.x, own.y)
    if not rr.okT then rr.latPre = max(rr.latPre or -huge, lat) end
  end})
  io.write(string.format("vown lane delayed probe: held from %.2f s, ok at %.2f s, lat before ok at most %.2f\n",
    hold.t0 or -1, r.okT or -1, r.latPre or -1))
  T.ok(hold.t0 ~= nil and r.okT and r.okT >= hold.t0 + 3 - 0.05, "the probe held 3 s")
  T.ok(r.latPre and r.latPre + OWN_HW <= 2.8 + 0.05, string.format("not on the shoulder before ok: lat %.2f",
    r.latPre or -1))
  checkMeetPassed(r, "delayed probe")
end)

-- 9. A car standing in the way on the narrow road (0.4.2 9b B2) ---------------------------------------

-- hw 2.8 m without lane counts, an oncoming car 2.0 m wide at 25 m/s that
-- stops in the middle (lat -0.85 from the road's centre: its right side
-- 0.15 m over it, the 0.4.1 log) and stays: a car standing still
-- fearless/parked BLOCK_STILL_S in the own corridor, facing the other way, is the evader's
-- synthetic obstacle, its cells on the shoulder (fearless/parked
-- MEET_SHOULDER); the shoulder
-- is passed when the swept ground probe finds it flat and clear (D, A), the
-- car waits at its edge when it does not (C'1 a pole, C'2 a ditch). The
-- road runs north (+y), the right side is +x; its centre is x = 0.
-- o = {world, brakeAt (the oncoming car brakes once this close ahead of
-- the own car, m; nil = at once), maxS, onFrame, holdMeet (the moving
-- meeting's shoulder probes, "meet:*", never answer: while the car still
-- moves, 8b's strip would carry the own car past it before it stops; held,
-- the own car stands at its edge as in the 0.4.1 log and the standing car
-- is the evader's)}.
local BLOCK_ID, BLOCK_DECEL = 661, 6
local function blockerRun(o)
  local brake, held = {}, {}
  local car = {id = BLOCK_ID, speed = function(t)
    if not brake.t then return 25 end
    return max(0, 25 - BLOCK_DECEL * (t - brake.t))
  end, offset = 0.85, len = 4.5, wid = 2.0}
  local r = narrowNoLanes(car, function(g, st, rr, sOwn)
    local ob = o.holdMeet and rawget(g.venv, "fearless_vobstacle")
    if ob and not held.real then
      held.real = ob.groundResult
      ob.groundResult = function(rid, key)
        if type(key) == "string" and key:sub(1, 5) == "meet:" then return {state = "probing"} end
        return held.real(rid, key)
      end
    end
    local b = FT.boxes(rr.F)[BLOCK_ID]
    if not b then return end
    rr.line = rr.line or routeLine(g)
    rr.S = rr.S or arcs(rr.line)
    local sO, latO = onRoute(rr.line, rr.S, b.x, b.y)
    if not brake.t and (o.brakeAt == nil or sO - sOwn < o.brakeAt) then brake.t = g.t end
    if brake.t and not rr.blockT and g.t > brake.t + 25 / BLOCK_DECEL then rr.blockT, rr.blockS = g.t, sO end
    -- the least side gap while beside it (a straight road: lat apart less both half-widths)
    local own = ownBox(g)
    local _, latOwn = onRoute(rr.line, rr.S, own.x, own.y)
    if abs(sO - sOwn) < OWN_HL + b.hl then
      rr.gapLo = min(rr.gapLo or huge, abs(latO - latOwn) - OWN_HW - b.hw)
      rr.latHi = max(rr.latHi or -huge, latOwn)
    end
    if rr.blockT and not rr.pastT and sOwn - OWN_HL > sO + b.hl then rr.pastT, rr.pastLat = g.t, latOwn end
    if rr.pastT and not rr.backT and sOwn > sO + 60 then rr.backT, rr.backLat = g.t, latOwn end
    if o.onFrame then o.onFrame(g, st, rr, sOwn) end
  end, o)
  return r
end

local function evadeEvents(game, from, phase)
  local out = {}
  for _, e in ipairs(events(game, "evade", from)) do
    if e.rec.id == "veh:" .. BLOCK_ID and (phase == nil or e.rec.phase == phase) then out[#out + 1] = e.rec end
  end
  return out
end

-- Passed: an evade start on the shoulder (the evader commits only once the
-- swept ground probe accepted the line), past it in time, the side gap,
-- on the shoulder beside it and back on the road after it.
local function checkPassed(r, label)
  local rej = #evadeEvents(r.game, r.ev0, "reject")
  io.write(string.format("vown lane %s: hw 2.8, a 2.0 m car standing at lat -0.85: past it %.2f s after its stop, "
    .. "the longest stop %.2f s, the least side gap %.2f m, lat %.2f beside it, back at lat %.2f; rejects %d, guard "
    .. "brakes %d; meet: %s\n", label, (r.pastT or -1) - (r.blockT or 0), r.stillMax or 0, r.gapLo or -1,
    r.latHi or -1, r.backLat or -1, rej, #guardBrakes(r.game, r.ev0), select(2, meetEvents(r))))
  T.eq(r.hit, nil, label .. ": no contact")
  T.ok(r.blockT ~= nil, label .. ": the oncoming car stood still")
  local start = evadeEvents(r.game, r.ev0, "start")[1]
  T.ok(start and start.shoulder == true and start.src == "traffic", label .. ": an evade start on the shoulder, src "
    .. "traffic: " .. tostring(start and start.shoulder) .. " " .. tostring(start and start.src))
  T.ok(r.pastT and r.blockT and r.pastT - r.blockT < 15, string.format("%s: past it %.2f s after its stop", label,
    r.pastT and r.blockT and r.pastT - r.blockT or -1))
  T.ok(r.gapLo and r.gapLo > 0.3, string.format("%s: the least side gap %.2f m", label, r.gapLo or -1))
  T.ok(r.latHi and r.latHi + OWN_HW > 2.8, string.format("%s: on the shoulder beside it: lat %.2f", label,
    r.latHi or -1))
  -- within the probed shoulder: fearless/parked MEET_SHOULDER = 2.5 m beyond the edge (plan 8.10)
  T.ok(r.latHi and r.latHi + OWN_HW <= 2.8 + 2.5, string.format("%s: within the probed shoulder: lat %.2f", label,
    r.latHi or -1))
  T.ok(r.backT and abs(r.backLat) + OWN_HW < 2.8, string.format("%s: back on the road 60 m after it: lat %.2f", label,
    r.backLat or -1))
end

T.test("vown lane D: a narrow road, an oncoming car stops in the middle far ahead -> passed over a flat shoulder, "
  .. "no contact, back on the road", function()
  checkPassed(blockerRun({maxS = 60}), "D")
end)

T.test("vown lane A: the log case, the oncoming car stops before the standing own car -> passed over the shoulder, "
  .. "no 50 s wait", function()
  checkPassed(blockerRun({brakeAt = 70, maxS = 60, holdMeet = true}), "A")
end)

local function checkWaits(r, label)
  T.eq(r.hit, nil, label .. ": no contact")
  T.ok(r.blockT ~= nil, label .. ": the oncoming car stood still")
  T.eq(#evadeEvents(r.game, r.ev0, "start"), 0, label .. ": no pass started")
  T.eq(r.pastT, nil, label .. ": not past it")
  T.ok(r.game.t - (r.blockT or r.game.t) >= 20, string.format("%s: waited %.1f s", label,
    r.game.t - (r.blockT or r.game.t)))
  local sp = r.stop
  T.ok(sp and sp.bhi and sp.lat >= sp.bhi - 0.2, string.format("%s: at its edge: lat %.2f, the bound %.2f", label,
    sp and sp.lat or -1, sp and sp.bhi or -1))
  local rej = evadeEvents(r.game, r.ev0)
  local why = {}
  for _, e in ipairs(rej) do if e.reason then why[e.reason] = (why[e.reason] or 0) + 1 end end
  local list = {}
  for k, n in pairs(why) do list[#list + 1] = k .. " " .. n end
  table.sort(list)
  io.write(string.format("vown lane %s: hw 2.8, the shoulder not clear: stopped at lat %.2f (bound %.2f), waited "
    .. "%.1f s, evade records %d (%s), guard brakes %d\n", label, sp and sp.lat or -1, sp and sp.bhi or -1,
    r.game.t - (r.blockT or r.game.t), #rej, table.concat(list, ", "), #guardBrakes(r.game, r.ev0)))
end

T.test("vown lane C'1: as A, a pole on the shoulder beside the standing car -> no pass, waits at its edge",
  function()
  local world = R.newWorld()
  local r = blockerRun({brakeAt = 70, maxS = 45, world = world, holdMeet = true, onFrame = function(_, _, rr)
    if rr.blockS and not rr.pole then
      -- beside the car's middle, 0.4 m beyond the right edge
      rr.pole = true
      R.addPole(world, {x = 3.2, y = rr.blockS, r = 0.15, z0 = -1, z1 = 2})
    end
  end})
  checkWaits(r, "C'1")
end)

T.test("vown lane C'2: as A, a ditch on the shoulder -> no pass, waits at its edge", function()
  local world = R.newWorld({ground = function(x) return x > 2.9 and -0.6 or 0 end})
  checkWaits(blockerRun({brakeAt = 70, maxS = 45, world = world}), "C'2")
end)

-- 8d. A narrow meeting behind a lead (0.4.4 P1a, the 28.11. play test's
-- face-off on a 3.2 m road): left-hand traffic without lane counts, hw 1.6,
-- the own car 2.14 m at 20 m/s behind a lead (LEAD_ID, ~24 m ahead at the
-- same speed, at the own lateral -0.48); an oncoming 2.02 m car (ONC_ID) at
-- d +1.23 (its near side 0.22 m right of the centre) at 10 m/s. lanemode's
-- nearest meeting is the lead's; the oncoming car's narrow meeting is
-- planned too (VEH.laneMeetPick). The lead "squeezes past" it: removed
-- once within 12 m of it. o = {world, brakeAt (the oncoming car brakes at
-- 6 m/s^2 once this close ahead of the own car, m; nil: never), maxS}.
-- Records the least speed after the start (vLo) until 30 m past the
-- oncoming car, the least side gap beside it (gapLo), the own lateral
-- there (latLo: the left, rhd), the lateral 60 m past it (backLat), the
-- first narrow stop (ns: its s, the oncoming car's face distance then),
-- the first stop below 0.3 m/s (stop: its face gap to the oncoming car).
local LEAD_ID, ONC_ID, LEAD_W, LEAD_HW = 691, 692, 2.14, 1.6
local function leadRun(o)
  local brake = {}
  local onc = {id = ONC_ID, speed = function(t)
    if not brake.t then return 10 end
    return max(0, 10 - 6 * (t - brake.t))
  end, offset = -1.23, len = 4.5, wid = 2.02}
  local lead = {id = LEAD_ID, speed = 20, offset = -0.48, len = 4.5, wid = 1.9}
  local hwO = LEAD_W / 2
  return run({segments = {{len = 900}}, hw = LEAD_HW, links = true, rhd = true, speed = 20, ownW = LEAD_W,
    maxS = o.maxS or 45, world = o.world,
    cars = function(game, back, Lb)
      lead.path, lead.s0 = routeLine(game), 30
      onc.path, onc.s0 = back, Lb - 330
      return {lead, onc}
    end,
    onFrame = function(g, st, rr, sOwn)
      rr.line = rr.line or routeLine(g)
      rr.S = rr.S or arcs(rr.line)
      local boxes = FT.boxes(rr.F)
      local bo, bl = boxes[ONC_ID], boxes[LEAD_ID]
      local own = ownBox(g, hwO)
      local _, latOwn = onRoute(rr.line, rr.S, own.x, own.y)
      local v = FC.speed(g.car)
      if bo then
        local sO, latO = onRoute(rr.line, rr.S, bo.x, bo.y)
        local face = sO - bo.hl - (sOwn + OWN_HL)
        if bl and not rr.leadGone then
          local sL = onRoute(rr.line, rr.S, bl.x, bl.y)
          if sO - sL < 12 then
            FT.remove(rr.F, LEAD_ID)
            rr.leadGone = g.t
          end
        end
        if o.brakeAt and not brake.t and sO - sOwn < o.brakeAt then brake.t = g.t end
        if g.t > 1 and not (rr.meets[ONC_ID] and sOwn > rr.meets[ONC_ID].s + 30) then
          rr.vLo = min(rr.vLo or huge, v)
          if v < 0.3 and not rr.stop then rr.stop = {t = g.t, face = face, lat = latOwn} end
          if v < 0.3 then rr.standS = (rr.standS or 0) + (g.t - (rr.lastT or g.t)) end
        end
        if st and st.narrowStop and st.narrowStop.id == ONC_ID and not rr.ns then
          rr.ns = {t = g.t, face = face, v = v}
        end
        if st and st.meetLane and st.meetLane.id == ONC_ID and not rr.mlT then rr.mlT, rr.mlFace = g.t, face end
        if abs(sO - sOwn) < OWN_HL + bo.hl then
          rr.gapLo = min(rr.gapLo or huge, abs(latO - latOwn) - hwO - bo.hw)
          rr.latLo = min(rr.latLo or huge, latOwn)
        end
        rr.faceLo = face > 0 and min(rr.faceLo or huge, face) or rr.faceLo
        rr.lastT = g.t
        if rr.meets[ONC_ID] and not rr.backLat and sOwn > rr.meets[ONC_ID].s + 60 then rr.backLat = latOwn end
        if rr.meets[ONC_ID] and not rr.back100 and sOwn > rr.meets[ONC_ID].s + 100 then rr.back100 = latOwn end
      end
      if os.getenv("P1A_DEBUG") and st and (rr.dbgT or -1) + 0.5 <= g.t then
        rr.dbgT = g.t
        local m, ml = st.laneMeet, st.meetLane
        if os.getenv("P1A_DEBUG") == "2" and st.path and st.path.pts then
          local nm, nn, nb, nw, ex = 0, 0, 0, 0, {}
          for _, p in ipairs(st.path.pts) do
            if p.meet then nm = nm + 1 end
            if p.mneed then nn = nn + 1 end
            if p.blocked then nb = nb + 1 end
            if p.mwide then nw = nw + 1 end
            if p.meet and #ex < 3 then ex[#ex + 1] = string.format("[s %.0f blo %s bhi %s mroad %s]", p.s,
              tostring(p.blo), tostring(p.bhi), tostring(p.mroad)) end
          end
          io.write(string.format("  pts meet %d mneed %d blocked %d mwide %d inner %s built %s ex %s %s\n", nm, nn, nb,
            nw, tostring(ml and ml.inner), tostring(ml and ml.built), tostring(st.edgeRun and st.edgeRun.extra
            and st.edgeRun.extra.left), table.concat(ex, " ")))
        end
        io.write(string.format("dbg t %.1f v %.1f lat %.2f key %s meet %s/%s ds %s lead %s ns %s ml %s/%s face %s\n",
          g.t, v, latOwn, tostring(st.path and st.path.laneKey), tostring(m and m.id), tostring(m and m.class),
          tostring(m and num(m.ds) and math.floor(m.ds)), tostring(st.laneLead and st.laneLead.id),
          tostring(st.narrowStop ~= nil), tostring(ml and ml.state), tostring(ml and ml.strip ~= nil),
          tostring(bo and math.floor(onRoute(rr.line, rr.S, bo.x, bo.y) - sOwn))))
      end
    end})
end

local function leadTrail(r)
  local _, trailM = meetEvents(r)
  return trailM
end

local function leadReport(r, label)
  io.write(string.format("vown lane %s: hw 1.6, a lead at 24 m, an oncoming 2.02 m car at d +1.23: lead gone at %.1f, "
    .. "meet record at %.1f (face %.1f m), narrow stop at %.1f (face %.1f m at %.1f m/s), the least speed %.2f, "
    .. "stopped with the face gap %.1f m, the least face gap %.1f, beside at lat %.2f (gap %.2f), back at lat %.2f, "
    .. "guard brakes %d, standing %.1f s; meet: %s\n", label, r.leadGone or -1, r.mlT or -1, r.mlFace or -1, r.ns and r.ns.t or -1,
    r.ns and r.ns.face or -1, r.ns and r.ns.v or -1, r.vLo or -1, r.stop and r.stop.face or -1, r.faceLo or -1,
    r.latLo or -1, r.gapLo or -1, r.backLat or -1, #guardBrakes(r.game, r.ev0), r.standS or 0, leadTrail(r)))
  T.eq(r.hit, nil, label .. ": no contact")
end

T.test("vown lane lead A: a narrow road behind a lead, an oncoming car, a flat shoulder -> the shoulder meeting "
  .. "planned behind the lead and driven without a stop, back on the road (0.4.4 P1a)", function()
  local r = leadRun({})
  leadReport(r, "lead A")
  local by = meetEvents(r)
  local m = r.meets[ONC_ID]
  T.ok(m ~= nil, "met it: " .. trail(r.game))
  T.ok(r.mlT and (not r.leadGone or r.mlT < r.leadGone), string.format("the meeting record while the lead was there: "
    .. "%.1f (lead gone %.1f)", r.mlT or -1, r.leadGone or -1))
  T.ok((by.ok or 0) >= 1, "the strip accepted: " .. leadTrail(r))
  T.ok(r.vLo and r.vLo > 3, string.format("no stop: the least speed %.2f", r.vLo or -1))
  T.ok(r.latLo and r.latLo - LEAD_W / 2 < -LEAD_HW, string.format("on the shoulder beside it: lat %.2f", r.latLo or -1))
  T.ok(r.latLo and r.latLo - LEAD_W / 2 >= -LEAD_HW - 2.5, string.format("within the probed shoulder: lat %.2f",
    r.latLo or -1))
  T.ok(r.backLat and r.backLat - LEAD_W / 2 > -LEAD_HW, string.format("back on the road: lat %.2f", r.backLat or -1))
  T.eq(#guardBrakes(r.game, r.ev0), 0, "no guard brake")
end)

T.test("vown lane lead B: as lead A, a ditch beside the road -> the strip rejected, the narrow stop made early, "
  .. ">= 10 m to the oncoming car's face (0.4.4 P1a)", function()
  local world = R.newWorld({ground = function(x) return x < -(LEAD_HW + 0.3) and -0.6 or 0 end})
  local r = leadRun({world = world, brakeAt = 30, maxS = 30})
  leadReport(r, "lead B")
  local by = meetEvents(r)
  T.ok((by.ok or 0) == 0, "no strip accepted: " .. leadTrail(r))
  T.ok(r.ns ~= nil, "the narrow stop for the oncoming car")
  T.ok(r.ns and (not r.leadGone or r.ns.t < r.leadGone + 0.5), string.format("made in time: at %.1f, the lead gone "
    .. "%.1f", r.ns and r.ns.t or -1, r.leadGone or -1))
  T.ok(r.stop and r.stop.face >= 10, string.format("stopped >= 10 m from its face: %.1f m", r.stop and r.stop.face
    or -1))
  T.ok(r.latLo == nil or r.latLo - LEAD_W / 2 >= -LEAD_HW - 0.05, "never on the shoulder")
end)

T.test("vown lane lead C: as lead A, the oncoming car brakes to a stop 45 m ahead -> the shoulder plan kept, "
  .. "passed over the probed shoulder, no contact (0.4.4 P1a)", function()
  local r = leadRun({brakeAt = 45, maxS = 60})
  leadReport(r, "lead C")
  local m = r.meets[ONC_ID]
  T.ok(m ~= nil, "passed it: " .. trail(r.game))
  T.ok(r.latLo and r.latLo - LEAD_W / 2 < -LEAD_HW, string.format("on the shoulder beside it: lat %.2f", r.latLo or -1))
  T.ok(r.latLo and r.latLo - LEAD_W / 2 >= -LEAD_HW - 2.5, string.format("within the probed shoulder: lat %.2f",
    r.latLo or -1))
  T.ok(r.gapLo and r.gapLo > 0.3, string.format("the least side gap %.2f", r.gapLo or -1))
  T.ok(r.stop == nil or r.stop.face >= 10, string.format("a stop >= 10 m from its face: %.1f m", r.stop and r.stop.face
    or -1))
  -- (the evader's pass at squeezeV returns over its ramp: 100 m, not 60 m, after it)
  T.ok(r.back100 and r.back100 - LEAD_W / 2 > -LEAD_HW, string.format("back on the road 100 m after it: lat %.2f",
    r.back100 or -1))
end)

-- 8e. A standing face-off (0.4.4 P1b, the 28.11. play test: the own car
-- stood 7.9 m centre to centre from an oncoming car standing in its
-- corridor, face gap 2.9 m, on a 3.2 m road; a ~1 m sidestep in < 3 m is
-- impossible, so every evader retry failed "edge"). The own car follows a
-- lead (FACE_LEAD) that brakes to a stop; once the own car stands, the lead
-- leaves and the oncoming 2.02 m car (FACE_ONC, d +1.23) appears standing
-- 7.9 m ahead (centre to centre). o = {world, behind (a car standing this
-- far behind the own car, m), wallBehind (a post this far behind the own
-- body, in o.world, m), beforeInput (sim phase hook), gearbox (fake_car),
-- maxS, onc (speed function of the time since it appeared)}. Records the own car's
-- least s after the swap (sLo), the highest backwards speed (vBack), the
-- swap's own s (s0) and the backoff events.
local FACE_LEAD, FACE_ONC, FACE_BEHIND = 693, 694, 695
-- 0.4.7 (d2 fix 2, the 163-165 s log case): a 5.6 m road without lane
-- counts, a lead 24 m ahead, an oncoming car coming from 400 m. The lead's
-- meeting is the nearest one, so before 0.4.7 st.twoWay was never set (it
-- came only from a picked oncoming meeting), the road never lane-eligible
-- and the line stayed "full" (whole-road, over the centre) until the
-- oncoming car was nearer than the lead: lane mode 0.66 s before the
-- meeting, the guard braking fully (here: 2.1 s, a guard brake). Now
-- lanemode's nearest oncoming meeting sets st.twoWay: the own lane once
-- the oncoming car is within laneSight, no guard brake.
-- (0.4.7 int-047, the merge with pass-047) The bold pass now starts here at
-- 1.25 s (the oncoming car 296 m away); its return on this road without
-- lane counts went onto the full road's line over the centre with the
-- oncoming car 1.1 s ahead at 38 m/s: the guard's full brake, the own lane
-- only 2.4 s before the meeting (the evader's "returned"). Now the way back
-- takes the own lane once the oncoming car is in sight (vown VEH.laneStep on
-- the evader's way back): the 4 s became 2.5 s, the customer's level for
-- the bold pass's return; the no-pass meaning (>= 4 s) stays with a lead too
-- fast to pass before the meeting (twoWayRun's leadV 27 m/s).
local function twoWayRun(leadV)
  -- (right-hand traffic: both cars at their own lane's centre)
  local lead = {id = LEAD_ID, speed = leadV, offset = 1.4, len = 4.5, wid = 1.9}
  -- (a slow oncoming car: laneSight 120 m at 20 m/s is ~4.8 s of closing)
  local onc = {id = ONC_ID, speed = 5, offset = 1.4, len = 4.5, wid = 1.9}
  local r = run({segments = {{len = 1200}}, hw = 2.8, speed = 20, maxS = 30,
    cars = function(game, back, Lb)
      lead.path, lead.s0 = routeLine(game), 30
      onc.path, onc.s0 = back, Lb - 330
      return {lead, onc}
    end,
    onFrame = function(g, st, rr)
      if st and st.twoWay and not rr.twoWayT then rr.twoWayT = g.t end
    end})
  local m = r.meets[ONC_ID]
  local start = nil
  for _, e in ipairs(events(r.game, "pass", r.ev0)) do
    if e.rec.phase == "start" and not start then start = e.rec.ge_t end
  end
  io.write(string.format("vown lane two-way (lead %d m/s): twoWay at %.1f, lane at %.1f, met at %.1f (lead %.1f s), "
    .. "lat %.2f, gap %.2f, guard brakes %d, pass start %.1f\n", leadV, r.twoWayT or -1, r.laneT or -1, m and m.t or -1,
    m and r.laneT and m.t - r.laneT or -1, m and m.lat or -1, m and m.gap or -1, #guardBrakes(r.game, r.ev0),
    start or -1))
  T.eq(r.hit, nil, "no contact")
  T.ok(m ~= nil, "met it")
  T.ok(r.twoWayT ~= nil, "the road assumed two-way")
  T.eq(m and m.line, "lane", "in the lane at the meeting")
  T.eq(#guardBrakes(r.game, r.ev0), 0, "no guard brake")
  return r, m, start
end

T.test("vown lane two-way: a road without lane counts behind a lead, an oncoming car -> the bold pass's return "
  .. "into the own lane >= 2.5 s before the meeting, no guard brake (0.4.7 int-047)", function()
  local r, m = twoWayRun(20)
  T.ok(m and r.laneT and m.t - r.laneT >= 2.5, string.format("the own lane >= 2.5 s before the meeting: %.1f s",
    m and r.laneT and m.t - r.laneT or -1))
end)

T.test("vown lane two-way: as above, a lead too fast to pass -> no pass before the meeting, the own lane >= 4 s before the meeting, "
  .. "no guard brake (0.4.7)", function()
  local r, m, start = twoWayRun(27)
  T.ok(m and (start == nil or start > m.t), "no pass before the meeting: start " .. tostring(start))
  T.ok(m and r.laneT and m.t - r.laneT >= 4, string.format("the own lane >= 4 s before the meeting: %.1f s",
    m and r.laneT and m.t - r.laneT or -1))
end)

-- (int-047) As two-way, the oncoming car 150 m farther -> the bold pass
-- starts, passes the lead and meets the oncoming car in the own lane, no
-- contact, no guard brake (the skip log's tm: validate's time to the
-- oncoming car's meeting after the return).
T.test("vown lane two-way pass: as two-way, the oncoming car farther -> the bold pass of the lead, the own lane "
  .. "at the meeting, no guard brake (0.4.7 int-047)", function()
  local lead = {id = LEAD_ID, speed = 20, offset = 1.4, len = 4.5, wid = 1.9}
  local onc = {id = ONC_ID, speed = 5, offset = 1.4, len = 4.5, wid = 1.9}
  local r = run({segments = {{len = 1200}}, hw = 2.8, speed = 20, maxS = 30,
    cars = function(game, back, Lb)
      lead.path, lead.s0 = routeLine(game), 30
      onc.path, onc.s0 = back, Lb - 480
      return {lead, onc}
    end})
  local m, ml = r.meets[ONC_ID], r.meets[LEAD_ID]
  local start, tm = nil, nil
  for _, e in ipairs(events(r.game, "pass", r.ev0)) do
    if e.rec.phase == "start" and not start then start = e.rec.ge_t end
    if e.rec.phase == "skip" and e.rec.tm then tm = e.rec.tm end
  end
  io.write(string.format("vown lane two-way pass: start %.1f, lead passed %.1f, met %.1f, lane %.1f, lat %.2f, "
    .. "gap %.2f, guard brakes %d, last skip tm %s\n", start or -1, ml and ml.t or -1, m and m.t or -1, r.laneT or -1,
    m and m.lat or -1, m and m.gap or -1, #guardBrakes(r.game, r.ev0), tostring(tm)))
  T.eq(r.hit, nil, "no contact")
  T.ok(start ~= nil, "the pass started")
  T.ok(ml ~= nil and m ~= nil and ml.t < m.t, "the lead passed before the meeting")
  T.eq(m and m.line, "lane", "in the lane at the meeting")
  T.eq(#guardBrakes(r.game, r.ev0), 0, "no guard brake")
end)

local function faceRun(o)
  local lead = {id = FACE_LEAD, speed = function(t) return t < 5 and 8 or max(0, 8 - 4 * (t - 5)) end,
    offset = -0.48, len = 4.5, wid = 1.9}
  local onc = {id = FACE_ONC, speed = 0, offset = -1.23, len = 4.5, wid = 2.02, gone = true}
  local bh = {id = FACE_BEHIND, speed = 0, offset = 0.48, len = 4.5, wid = 1.9, gone = true}
  local hwO = LEAD_W / 2
  o.oncCar = onc
  return run({segments = {{len = 600}}, hw = LEAD_HW, links = true, rhd = true, speed = 8, ownW = LEAD_W,
    maxS = o.maxS or 60, world = o.world, beforeInput = o.beforeInput, gearbox = o.gearbox, nodeZ = o.nodeZ,
    tail = o.tail,
    cars = function(game, back, Lb)
      lead.path, lead.s0 = routeLine(game), 30
      onc.path, bh.path = back, routeLine(game)
      if o.onc then onc.speed = function(t) return o.onc(t - (onc.t0 or t)) end end
      local list = {lead, onc, bh}
      for _, x in ipairs(o.extra and o.extra(game, back) or {}) do list[#list + 1] = x end
      return list
    end,
    onFrame = function(g, st, rr, sOwn)
      rr.line = rr.line or routeLine(g)
      rr.S = rr.S or arcs(rr.line)
      local v = FC.speed(g.car)
      local u = g.car.vx * cos(g.car.th) + g.car.vy * sin(g.car.th)
      if not rr.swap and g.t > 6 and v < 0.05 then
        rr.swap, rr.s0 = g.t, sOwn
        FT.remove(rr.F, FACE_LEAD)
        onc.t0 = g.t
        FT.respawn(rr.F, FACE_ONC, rr.S[#rr.S] - (sOwn + 7.9))
        if o.behind then FT.respawn(rr.F, FACE_BEHIND, sOwn - o.behind) end
        if o.wallBehind then
          -- a 0.4 m post on the own line, its near face wallBehind behind the own body
          local c = g.car
          local dx, dy = cos(c.th), sin(c.th)
          local b = OWN_OFF - OWN_HL - o.wallBehind - 0.2
          local x, y = c.x + dx * b, c.y + dy * b
          R.addBox(o.world, {min = {x = x - 0.2, y = y - 0.2, z = -1}, max = {x = x + 0.2, y = y + 0.2, z = 1.2}})
        end
      end
      if o.onFrame then o.onFrame(g, st, rr, sOwn) end
      if rr.swap then
        rr.sLo = min(rr.sLo or huge, sOwn)
        if u < 0 then rr.vBack = max(rr.vBack or 0, -u) end
        local bo = FT.boxes(rr.F)[FACE_ONC]
        if bo then
          local sO, latO = onRoute(rr.line, rr.S, bo.x, bo.y)
          local _, latOwn = onRoute(rr.line, rr.S, g.car.x, g.car.y)
          if abs(sO - sOwn) < OWN_HL + bo.hl then
            rr.gapLo = min(rr.gapLo or huge, abs(latO - latOwn) - hwO - bo.hw)
            rr.latLo = min(rr.latLo or huge, latOwn)
          end
        end
      end
      if os.getenv("BO_DEBUG") and st and (rr.dbgT or -1) + 0.5 <= g.t then
        rr.dbgT = g.t
        local p1 = st.path and st.path.pts and st.path.pts[1]
        io.write(string.format("dbg t %.1f s %.2f u %.2f p0 %s ns %s bo %s vb %s tw %s gear %s\n", g.t, sOwn, u,
          tostring(p1 and p1.s), tostring(st.narrowStop and st.narrowStop.blocker), tostring(st.bo and st.bo.phase),
          tostring(st.vehBrake ~= nil), tostring(st.trafficWait ~= nil), tostring(g.car.gear)))
      end
    end})
end

local function boEvents(r)
  local list = {}
  for _, e in ipairs(events(r.game, "backoff", r.ev0)) do
    list[#list + 1] = tostring(e.rec.phase) .. "(" .. tostring(e.rec.why) .. ")"
  end
  return events(r.game, "backoff", r.ev0), table.concat(list, " ")
end

local function evRejects(r)
  local n, last = 0, nil
  for _, e in ipairs(events(r.game, "evade", r.ev0)) do
    if e.rec.phase == "reject" then n, last = n + 1, tostring(e.rec.reason) .. "|" .. tostring(e.rec.reasons) end
  end
  return n, last
end

local function faceReport(r, label)
  local _, bl = boEvents(r)
  local n, last = evRejects(r)
  io.write(string.format("vown lane %s: swap at %.1f (s %.1f), backed to s %.1f (%.1f m) at most %.2f m/s, met %s "
    .. "(gap %.2f, lat %.2f), rejects %d (last %s); backoff: %s\n", label, r.swap or -1, r.s0 or -1, r.sLo or -1,
    (r.s0 or 0) - (r.sLo or 0), r.vBack or 0, tostring(r.meets[FACE_ONC] ~= nil), r.gapLo or -1, r.latLo or -1, n,
    tostring(last), bl))
  T.eq(r.hit, nil, label .. ": no contact")
  T.ok(r.swap ~= nil, label .. ": the face-off set up")
end

local function boStarts(r)
  local out = {}
  for _, e in ipairs(boEvents(r)) do if e.rec.phase == "start" then out[#out + 1] = e.rec end end
  return out
end

-- No back-off: no start, the car never went backwards, not past the oncoming car.
local function checkNoBackoff(r, label)
  local _, bl = boEvents(r)
  T.eq(#boStarts(r), 0, label .. ": no back-off: " .. bl)
  T.ok((r.vBack or 0) < 0.3, string.format("%s: never backwards: %.2f m/s", label, r.vBack or 0))
  T.ok(r.sLo and r.sLo >= r.s0 - 0.3, string.format("%s: stayed: s %.2f (from %.2f)", label, r.sLo or -1, r.s0 or -1))
  T.eq(r.meets[FACE_ONC], nil, label .. ": still waits for it")
end

-- Backed off (<= 10 m at <= 1.5 m/s), then past over the probed shoulder.
local function checkBackoffPass(r, label, gmode)
  local _, bl = boEvents(r)
  local s1 = boStarts(r)[1]
  T.ok(s1 ~= nil, label .. ": a back-off: " .. bl)
  if not s1 then return end
  T.eq(#boStarts(r), 1, label .. ": one back-off")
  if gmode then T.eq(s1.gmode, gmode, label .. ": the gear mode") end
  T.ok(s1.d <= 10 and s1.gap < 11, string.format("%s: planned %.2f m at the face gap %.2f", label, s1.d, s1.gap))
  local back = r.s0 - r.sLo
  T.ok(back >= 2 and back <= 10.3, string.format("%s: backed %.2f m", label, back))
  T.ok(r.vBack and r.vBack <= 1.5, string.format("%s: at most %.2f m/s backwards", label, r.vBack or -1))
  T.ok(r.meets[FACE_ONC] ~= nil, label .. ": then past it: " .. trail(r.game))
  T.ok(r.latLo and r.latLo - LEAD_W / 2 >= -LEAD_HW - 2.5, string.format("%s: within the probed shoulder: lat %.2f",
    label, r.latLo or -1))
  T.ok(r.gapLo and r.gapLo > 0.3, string.format("%s: the least side gap %.2f", label, r.gapLo or -1))
end

T.test("vown lane face A: a standing face-off 2.9 m face gap on a 3.2 m road, a flat shoulder -> a slow back-off "
  .. "<= 10 m, then past via the probed shoulder (0.4.4 P1b)", function()
  local r = faceRun({})
  faceReport(r, "face A")
  checkBackoffPass(r, "face A", "arcade")
end)

T.test("vown lane face B: as face A, a car standing 15 m behind -> no back-off, waits (0.4.4 P1b)", function()
  local r = faceRun({behind = 15, maxS = 30})
  faceReport(r, "face B")
  checkNoBackoff(r, "face B")
  local _, bl = boEvents(r)
  T.ok(bl:find("skip(rear_car", 1, true) ~= nil, "face B: skipped for the car behind: " .. bl)
end)

T.test("vown lane face C: as face A, a solid post on the road 3.6 m behind the car -> no back-off (0.4.4 P1b)",
  function()
  -- (q117: 3.6, was 4: the car stands 0.1 m differently now, and a post whose face lies exactly on a whole step of the
  -- 1 m ray sweep (BO.RAY_STEP) is no hit on the step that ends on it, nor on the next, which starts in the face)
  local r = faceRun({world = R.newWorld(), wallBehind = 3.6, maxS = 30})
  faceReport(r, "face C")
  checkNoBackoff(r, "face C")
  local _, bl = boEvents(r)
  T.ok(bl:find("skip(rear_static)", 1, true) ~= nil, "face C: skipped for the static rays: " .. bl)
end)

T.test("vown lane face D: as face A, a ditch on both sides -> no way past, no back-off, waits (0.4.4 P1b)", function()
  local world = R.newWorld({ground = function(x) return abs(x) > LEAD_HW + 0.3 and -0.6 or 0 end})
  local r = faceRun({world = world, maxS = 30})
  faceReport(r, "face D")
  checkNoBackoff(r, "face D")
end)

T.test("vown lane face E: as face A, the driver's throttle during the back-off -> handed over (0.4.4 P1b)", function()
  local FI = require("fake_input")
  local injected = nil
  local r = faceRun({maxS = 30, beforeInput = function(g)
    local st = vown(g).debugState()
    if not injected and st and st.bo and st.bo.phase == "back" and (st.bo.back or 0) > 1 then
      injected = g.t
      SIM.inject(g, "throttle", 0.6, FI.FILTER_PAD)
    end
  end})
  faceReport(r, "face E")
  T.ok(injected ~= nil, "face E: the back-off drove")
  T.ok(msg(r.game, "override") ~= nil, "face E: override: " .. trail(r.game))
  T.ok(r.ended, "face E: the run ended")
  T.eq(vown(r.game).debugState(), nil, "face E: the own driver stopped")
end)

T.test("vown lane face F: as face A with a DCT (auto gears) and with a manual box (own gears) -> the back-off in R, "
  .. "then past (0.4.4 P1b)", function()
  local r = faceRun({gearbox = FC.gearbox({type = "dctGearbox"})})
  faceReport(r, "face F dct")
  checkBackoffPass(r, "face F dct", "auto")
  r = faceRun({gearbox = FC.MANUAL6})
  faceReport(r, "face F manual")
  checkBackoffPass(r, "face F manual", "own")
end)

T.test("vown lane face F2: as face A with an electric car (auto: the electric selector) -> the back-off in R, "
  .. "then past, back in D (PE 28.11.)", function()
  local r = faceRun({gearbox = {type = "electric", selector = "D"}})
  faceReport(r, "face F2 ev")
  checkBackoffPass(r, "face F2 ev", "auto")
  local ev = r.game.car.ev
  local seenR, dAfter = false, false
  for _, idx in ipairs(ev.selects) do
    if idx == -1 then seenR = true elseif seenR and idx == 2 then dAfter = true end
  end
  T.ok(seenR and dAfter, "face F2 ev: R through the selector, then D: " .. table.concat(ev.selects, ","))
end)

-- P1d (Codex's safety review of P1b): the back-off's rear, rays, trace, speed and gears.

-- fn(VEH, st, k) once on a live own run's frame (its st.traffic / st.boTrace
-- are put back afterwards): the back-off helpers on made-up inputs.
local function liveVeh(fn, world)
  local done = false
  run({segments = {{len = 300}}, hw = 2, speed = 5, maxS = 2, world = world, cars = function() return {} end,
    beforeInput = function(g)
      local st = vown(g).debugState()
      if done or not (st and st.dims and st.traffic) then return end
      done = true
      local tr0, bt0 = st.traffic, st.boTrace
      local ok, err = pcall(fn, vown(g).debugVeh(), st)
      st.traffic, st.boTrace = tr0, bt0
      if not ok then error(err, 0) end
    end})
  T.ok(done, "live own run")
end

T.test("vown lane face G: the rear traffic unknown is no free rear (an old or failed picture, a car without ds "
  .. "or projection) (0.4.4 P1d #1)", function()
  liveVeh(function(V, st)
    local k = {x = 0, y = 0, rx = 0, ry = -1.3, fx = 0, fy = 1}
    local function pic(tracks, age, bad)
      st.traffic = {clock = 100, okT = 100 - (age or 0), readBad = bad, tracks = tracks}
    end
    local good = {ds = -60, speed = 0, x = 0, y = -60, pr = {d = 0, hw = 1.6}}
    pic({[1] = good})
    T.eq(V.boRearTraffic(0, k), nil, "a known car 60 m behind standing: clear")
    pic({[1] = good}, 0, true)
    T.eq(V.boRearTraffic(0, k), "rear_unknown", "a failed sample: unknown")
    pic({[1] = good}, 5)
    T.eq(V.boRearTraffic(0, k), "rear_unknown", "an old picture: unknown")
    pic({[1] = {speed = 0, x = 0, y = -20, pr = {d = 0, hw = 1.6}}})
    T.eq(V.boRearTraffic(0, k), "rear_unknown", "a car 20 m away without ds: unknown")
    pic({[1] = {ds = -20, speed = 0, x = 0, y = -20}})
    T.eq(V.boRearTraffic(0, k), "rear_unknown", "a car 20 m away without a projection: unknown")
    pic({[1] = {ds = -20, speed = 0, x = 0, y = -20, pr = {d = 0 / 0, hw = 1.6}}})
    T.eq(V.boRearTraffic(0, k), "rear_unknown", "a NaN lateral: unknown")
    pic({[1] = {ds = 0 / 0, speed = 0}})
    T.eq(V.boRearTraffic(0, k), "rear_unknown", "a car with no position: unknown")
    pic({[1] = {speed = 0, x = 0, y = -200}})
    T.eq(V.boRearTraffic(0, k), nil, "a car without a projection 200 m away: ignored")
    st.traffic = nil
    T.eq(V.boRearTraffic(0, k), "rear_unknown", "no picture: unknown")
  end)
  -- the scenario: once the face-off stands every sample holds a car that
  -- cannot be read (no position: vtraffic's readBad, the others still tracked)
  local broke = nil
  local r = faceRun({maxS = 30, beforeInput = function(g)
    local st = vown(g).debugState()
    if not broke and st and (st.boStand or 0) > 0.5 and st.boEdge then
      broke = g.t
      local mm = g.venv.mapmgr
      local get = mm.getObjects
      rawset(g.venv, "mapmgr", {rules = mm.rules, getObjects = function()
        local out = get()
        out[999] = {id = 999, active = false}
        return out
      end})
    end
  end})
  faceReport(r, "face G")
  T.ok(broke ~= nil, "face G: the picture failed in the face-off")
  checkNoBackoff(r, "face G")
  local _, bl = boEvents(r)
  T.ok(bl:find("skip(rear_unknown:picture)", 1, true) ~= nil, "face G: skipped for the unknown rear: " .. bl)
end)

-- 0.4.4 P6 (d): as face G, but getObjects itself fails for good once the
-- face-off stands (no sample at all, not one bad car): no back-off start on
-- the bad picture (the shared VEH.picHold / VEH.picOk), the car held, no
-- contact; the picture hold's log starts.
T.test("vown lane face T: getObjects failing for good in the face-off -> no back-off start, held, no contact "
  .. "(0.4.4 P6 d)", function()
  local broke = nil
  local r = faceRun({maxS = 30, beforeInput = function(g)
    local st = vown(g).debugState()
    if not broke and st and (st.boStand or 0) > 0.5 and st.boEdge then
      broke = g.t
      local mm = g.venv.mapmgr
      rawset(g.venv, "mapmgr", {rules = mm.rules, getObjects = function() error("getObjects failed") end})
    end
  end})
  faceReport(r, "face T")
  T.ok(broke ~= nil, "face T: the picture failed in the face-off")
  T.eq(r.hit, nil, "face T: no contact")
  -- (no sample at all: the guard's rounds on the last tracks own the stand,
  -- so the decision may not even reach the rear check as face G's does)
  checkNoBackoff(r, "face T")
  local starts = 0
  for _, e in ipairs(events(r.game, "pic_bad", r.ev0)) do
    if e.rec.phase == "start" then starts = starts + 1 end
  end
  T.eq(starts, 1, "face T: one pic_bad start")
end)

-- 0.4.4 P1i item 1 (Codex review 3 of 041e65b): the faced car moves to
-- offset 1.25 as the settle starts and getObjects fails from then on: no
-- evade commits on the bad picture (the base committed into it, contact
-- 25.82 s); the car stays held.
T.test("vown lane face U: the picture failing as the back-off settles and the faced car moving -> no forward plan "
  .. "on the bad picture, no contact (0.4.4 P1i 1)", function()
  local broke, o = nil, {maxS = 60}
  o.beforeInput = function(g)
    local st = vown(g).debugState()
    if not broke and st and st.bo and st.bo.phase == "settle" then
      broke = g.frame
      o.oncCar.offset = 1.25
      local mm = g.venv.mapmgr
      rawset(g.venv, "mapmgr", {rules = mm.rules, getObjects = function() error("getObjects failed") end})
    end
  end
  local r = faceRun(o)
  faceReport(r, "face U")
  T.ok(broke ~= nil, "face U: the picture failed as the back-off settled")
  local commits = 0
  for _, e in ipairs(events(r.game, "evade", r.ev0)) do
    if e.rec.phase == "start" and broke and e.frame >= broke then commits = commits + 1 end
  end
  T.eq(commits, 0, "face U: no evade commit on the bad picture")
end)

-- 0.4.4 P1i item 2 (Codex review 3 of 041e65b): a 12 m truck standing across
-- the road appears 5.5 m behind the rear bumper, its centre 5.5 m aside
-- (its body over the reverse path, its centre beside the road) once 0.3 m
-- are backed: the back-off stops for its body (the base drove into it).
T.test("vown lane face V: a 12 m truck across the reverse path, its centre beside the road -> the back-off stops "
  .. "for its body, no contact (0.4.4 P1i 2)", function()
  local truck, shown = {id = 4711, speed = 0, len = 12, wid = 2.5, yaw = math.pi / 2, gone = true}, nil
  local r = faceRun({maxS = 30,
    extra = function(game)
      truck.path = routeLine(game)
      truck.offset = -0.48 + 5.5
      return {truck}
    end,
    onFrame = function(g, st, rr, sOwn)
      if not shown and st and st.bo and st.bo.phase == "back" and (st.bo.back or 0) > 0.3 then
        shown = sOwn
        FT.respawn(rr.F, 4711, sOwn - OWN_HL - 5.5)
      end
    end})
  faceReport(r, "face V")
  local _, bl = boEvents(r)
  T.ok(shown ~= nil, "face V: the truck appeared during the back-off: " .. bl)
  T.ok(bl:find("stop(rear_path", 1, true) ~= nil, "face V: stopped for the truck's body: " .. bl)
end)

-- 0.4.4 P6b item 3 (Codex review A of c8f9311): as face V, but the truck's
-- length lookup failing (fearless/traffic's 4.5 m default: the base backed
-- into it at 18.52 s): a body of unknown size is the 12 x 2.5 m box.
T.test("vown lane face V2: as face V, the truck's length lookup failing -> the back-off stops for its body all "
  .. "the same, no contact (0.4.4 P6b 3)", function()
  local truck, shown, hooked = {id = 4712, speed = 0, len = 12, wid = 2.5, yaw = math.pi / 2, gone = true}, nil, false
  local r = faceRun({maxS = 30,
    extra = function(game)
      truck.path = routeLine(game)
      truck.offset = -0.48 + 5.5
      return {truck}
    end,
    onFrame = function(g, st, rr, sOwn)
      if not hooked then
        hooked = true
        local o = g.venv.obj
        local get = o.getObjectInitialLength
        o.getObjectInitialLength = function(self, id)
          if id == 4712 then error("no length for 4712") end
          return get(self, id)
        end
      end
      if not shown and st and st.bo and st.bo.phase == "back" and (st.bo.back or 0) > 0.3 then
        shown = sOwn
        FT.respawn(rr.F, 4712, sOwn - OWN_HL - 5.5)
      end
    end})
  faceReport(r, "face V2")
  local _, bl = boEvents(r)
  local tr = vown(r.game).debugState().traffic.tracks[4712]
  T.ok(shown ~= nil, "face V2: the truck appeared during the back-off: " .. bl)
  T.ok(tr and tr.dimsKnown == false, "face V2: its length unknown to the tracking")
  T.ok(bl:find("stop(rear_path", 1, true) ~= nil, "face V2: stopped for the truck's body: " .. bl)
end)

-- Codex review C of 0.4.4 (P1l item 3): as face V2, also the centre lookup
-- missing and the truck's heading pointing away from the reverse path: its
-- centre estimated from its front with the 4.5 m default lies 3.75 m off the
-- body's (away from the path; fd56729 backed into it at 18.52 s). A body of
-- unknown size is covered whichever way it extends from the reported point.
T.test("vown lane face V3: as face V2, the centre lookup missing too and the truck facing away from the reverse "
  .. "path -> the back-off stops for its body, no contact (0.4.4 P1l 3)", function()
  local truck = {id = 4713, speed = 0, len = 12, wid = 2.5, yaw = -math.pi / 2, gone = true, noCenter = true}
  local shown, hooked = nil, false
  local r = faceRun({maxS = 30,
    extra = function(game)
      truck.path = routeLine(game)
      truck.offset = -0.48 + 5.5
      return {truck}
    end,
    onFrame = function(g, st, rr, sOwn)
      if not hooked then
        hooked = true
        local o = g.venv.obj
        local get = o.getObjectInitialLength
        o.getObjectInitialLength = function(self, id)
          if id == 4713 then error("no length for 4713") end
          return get(self, id)
        end
        -- (its front: the body's centre 6 m on along its heading)
        o.getObjectFrontPositionXYZ = function(self, id)
          local p = truck.last
          if id ~= 4713 or truck.gone or not p then error("no front for " .. tostring(id)) end
          return p.x + p.bx * 6, p.y + p.by * 6, p.z
        end
      end
      if not shown and st and st.bo and st.bo.phase == "back" and (st.bo.back or 0) > 0.3 then
        shown = sOwn
        FT.respawn(rr.F, 4713, sOwn - OWN_HL - 5.5)
      end
    end})
  faceReport(r, "face V3")
  local _, bl = boEvents(r)
  local tr = vown(r.game).debugState().traffic.tracks[4713]
  T.ok(shown ~= nil, "face V3: the truck appeared during the back-off: " .. bl)
  T.ok(tr and tr.dimsKnown == false, "face V3: its length unknown to the tracking")
  T.ok(bl:find("stop(rear_path", 1, true) ~= nil, "face V3: stopped for the truck's body: " .. bl)
end)

T.test("vown lane face H: a post appearing 1 m behind the rear bumper after the start -> the back-off stops "
  .. "before it (0.4.4 P1d #2)", function()
  local world = R.newWorld()
  local post, gapLo = nil, huge
  local r = faceRun({world = world, maxS = 30, beforeInput = function(g)
    local st = vown(g).debugState()
    local c = g.car
    local dx, dy = cos(c.th), sin(c.th)
    local bx, by = c.x + dx * (OWN_OFF - OWN_HL), c.y + dy * (OWN_OFF - OWN_HL)
    if not post and st and st.bo and st.bo.phase == "back" and (st.bo.back or 0) > 0.3 then
      post = {x = bx - dx * 1.2, y = by - dy * 1.2}
      R.addBox(world, {min = {x = post.x - 0.2, y = post.y - 0.2, z = -1},
        max = {x = post.x + 0.2, y = post.y + 0.2, z = 1.2}})
    end
    if post then gapLo = min(gapLo, (bx - post.x) * dx + (by - post.y) * dy - 0.2) end
  end})
  faceReport(r, "face H")
  local _, bl = boEvents(r)
  T.ok(post ~= nil, "face H: the post appeared during the back-off: " .. bl)
  io.write(string.format("face H: the least gap rear bumper to post %.2f m\n", gapLo))
  T.ok(gapLo > 0.1, string.format("face H: stopped before the post: gap %.2f m", gapLo))
  T.ok(bl:find("stop(ray)", 1, true) ~= nil, "face H: stopped for the rays: " .. bl)
end)

-- 0.4.4 P1i item 2: as face H with a 0.22 m stone (under the old lowest
-- 0.25 m ray: the base backed into it) -> stopped before it by the rays.
T.test("vown lane face W: a 0.22 m stone appearing 1 m behind the rear bumper -> the back-off stops before it "
  .. "(0.4.4 P1i 2)", function()
  local world = R.newWorld()
  local post, gapLo = nil, huge
  local r = faceRun({world = world, maxS = 30, beforeInput = function(g)
    local st = vown(g).debugState()
    local c = g.car
    local dx, dy = cos(c.th), sin(c.th)
    local bx, by = c.x + dx * (OWN_OFF - OWN_HL), c.y + dy * (OWN_OFF - OWN_HL)
    if not post and st and st.bo and st.bo.phase == "back" and (st.bo.back or 0) > 0.3 then
      post = {x = bx - dx * 1.2, y = by - dy * 1.2}
      R.addBox(world, {min = {x = post.x - 0.2, y = post.y - 0.2, z = -1},
        max = {x = post.x + 0.2, y = post.y + 0.2, z = 0.22}})
    end
    if post then gapLo = min(gapLo, (bx - post.x) * dx + (by - post.y) * dy - 0.2) end
  end})
  faceReport(r, "face W")
  local _, bl = boEvents(r)
  T.ok(post ~= nil, "face W: the stone appeared during the back-off: " .. bl)
  io.write(string.format("face W: the least gap rear bumper to stone %.2f m\n", gapLo))
  T.ok(gapLo > 0.1, string.format("face W: stopped before the stone: gap %.2f m", gapLo))
  T.ok(bl:find("stop(ray)", 1, true) ~= nil, "face W: stopped for the rays: " .. bl)
end)

-- 0.4.4 P1i item 2: reversing, a new obstacle stop or hard stop stops the
-- back-off (VEH.boEmerg; the base ignored them at u <= 0.1); the faced
-- car's own stop from the start does not.
T.test("vown lane face X: VEH.boEmerg while reversing (0.4.4 P1i 2)", function()
  liveVeh(function(V, st)
    local bo0, h0, s0 = st.bo, st.obsHard, st.obsStopS
    st.bo = {phase = "back", obsS0 = false, hard0 = false}
    st.obsHard, st.obsStopS = true, 5
    T.eq(V.boEmerg(-3, -0.5), true, "a new hard obstacle stop while reversing: emergency")
    st.obsHard = false
    T.eq(V.boEmerg(0, -0.5), true, "a new obstacle stop point while reversing: emergency")
    st.bo.obsS0, st.bo.hard0, st.obsHard = true, true, true
    T.eq(V.boEmerg(-3, -0.5), false, "the stops there at the start (the faced car): no emergency")
    st.bo, st.obsHard, st.obsStopS = bo0, h0, s0
  end)
end)

T.test("vown lane face I: the swept rays cover the body (a low stone and a post at the body's side), the trace "
  .. "behind a reversing car, a trace with a jump (0.4.4 P1d #2, #3)", function()
  liveVeh(function(V, st)
    local tr = {}
    for i = 0, 20 do tr[#tr + 1] = {x = 0, y = i, z = 0} end
    st.boTrace = tr
    -- the rear axle 3 m back from the newest point: the 4 m look-back is 4 m behind it
    local k = {x = 0, y = 18.3, rx = 0, ry = 17, fx = 0, fy = 1, z = 0}
    local p, len = V.boTraceAt(k, 4)
    T.ok(abs(p.y - 13) < 1e-6 and abs(p.x) < 1e-6, string.format("the look-back point at y %.2f (want 13)", p.y))
    T.ok(abs(len - 17) < 1e-6, string.format("the trace behind %.2f (want 17)", len))
    -- standing 0.6 m past the newest point: projected beyond it
    local s0, off = V.boTraceProj({rx = 0, ry = 20.6})
    T.ok(abs(s0 - 20.6) < 1e-6 and off < 1e-6, string.format("past the end: s %.2f off %.2f", s0, off))
    tr[11] = {x = 0, y = 40, z = 0}
    local sj, why = V.boTraceProj(k)
    T.eq(sj, nil, "a jump in the trace: not trusted")
    T.eq(why, "jump", "the reason")
  end)
  local world = R.newWorld()
  liveVeh(function(V, st)
    local tr = {}
    for i = 0, 20 do tr[#tr + 1] = {x = 0, y = i, z = 0} end
    st.boTrace = tr
    local k = {x = 0, y = 21.3, rx = 0, ry = 20, fx = 0, fy = 1, z = 0}
    local by, hw = 20 - st.dims.rear, st.dims.halfWidth
    local function with(label, box, want)
      world.boxes = {}
      if box then R.addBox(world, box) end
      local res = V.boRays(k, 6)
      T.eq(res == true, want, label)
    end
    with("clear", nil, true)
    -- the old check's gaps: under its 0.35 m line, between its centre and side lines
    -- (the lines are at most BO.RAY_LAT apart: obstacles from ~0.3 m wide)
    with("a 0.3 m stone 3 m behind on the centre", {min = {x = -0.15, y = by - 3.15, z = -1},
      max = {x = 0.15, y = by - 2.85, z = 0.3}}, false)
    with("a 0.3 m post 4 m behind at lateral 0.45", {min = {x = 0.3, y = by - 4.05, z = -1},
      max = {x = 0.6, y = by - 3.95, z = 2}}, false)
    with("a 0.3 m post at the body's edge", {min = {x = hw - 0.25, y = by - 2.05, z = -1},
      max = {x = hw + 0.05, y = by - 1.95, z = 2}}, false)
    with("a 0.2 m bar at 1.0-1.2 m (a rail)", {min = {x = -1.5, y = by - 5.05, z = 1.0},
      max = {x = 1.5, y = by - 4.95, z = 1.2}}, false)
    with("a 0.1 m beam at 1.35-1.45 m (the roof edge)", {min = {x = -1.5, y = by - 5.05, z = 1.35},
      max = {x = 1.5, y = by - 4.95, z = 1.45}}, false)
    with("a post 0.7 m beyond the body's side", {min = {x = hw + 0.7, y = by - 3.05, z = -1},
      max = {x = hw + 0.8, y = by - 2.95, z = 2}}, true)
    with("a post past the distance + margin", {min = {x = -0.1, y = by - 9.1, z = -1},
      max = {x = 0.1, y = by - 8.9, z = 2}}, true)
  end, world)
end)

T.test("vown lane face J: as face A on a 12 % grade (the back-off downhill) -> braked, never over 1.5 m/s "
  .. "(0.4.4 P1d #4)", function()
  local SL = 0.12
  local function z(_, y) return SL * y end
  local th = nil
  local r = faceRun({world = R.newWorld({ground = z}), nodeZ = z, beforeInput = function(g) th = th or g.car.th end})
  faceReport(r, "face J")
  io.write(string.format("face J: heading %.2f, the highest backwards speed %.2f m/s\n", th or -9, r.vBack or -1))
  local _, bl = boEvents(r)
  T.ok(#boStarts(r) >= 1, "face J: a back-off: " .. bl)
  T.ok(r.vBack and r.vBack <= 1.5, string.format("face J: at most %.2f m/s backwards", r.vBack or -1))
end)

-- 0.4.4 P1i item 4a (Codex review 3 of 041e65b): as face P's 10 m plan,
-- the brakes weak from the back-off's start (1 m/s^2 at full pedal, the
-- parking brake 0.5) -> the stop within the 10 m (the base: 10.51 m).
T.test("vown lane face AA: weak brakes in a 10 m back-off -> stopped within the 10 m (0.4.4 P1i 4a)", function()
  local set, weak = false, nil
  local r = faceRun({beforeInput = function(g)
    if not set then set = true vown(g).debugVeh().BO.FACE_NEED = 14 end
  end, onFrame = function(g, st)
    local p = g.car.p
    if st and st.bo and (st.bo.phase == "select" or st.bo.phase == "back") and not weak then
      weak = {p.brakeMax, p.parkingMax}
      p.brakeMax, p.parkingMax = 0.5, 0.3
    elseif weak and weak ~= true and st and (not st.bo or st.bo.phase == "settle") then
      p.brakeMax, p.parkingMax = weak[1], weak[2]
      weak = true
    end
  end})
  faceReport(r, "face AA")
  local _, bl = boEvents(r)
  local s1 = boStarts(r)[1]
  io.write(string.format("face AA: planned %.2f m, backed %.2f m at most %.2f m/s\n", s1 and s1.d or -1,
    (r.s0 or 0) - (r.sLo or 0), r.vBack or -1))
  T.ok(s1 ~= nil, "face AA: a back-off: " .. bl)
  T.ok(weak ~= nil, "face AA: the brakes weakened")
  T.ok(r.s0 - r.sLo <= 10, string.format("face AA: backed %.2f m", r.s0 - r.sLo))
  T.ok(r.vBack and r.vBack <= 1.5, string.format("face AA: at most %.2f m/s backwards", r.vBack or -1))
end)

-- 0.4.4 P1i item 4b: as face J (12 % downhill backwards) on ice from the
-- face-off: the grip less the grade holds no stop (the base started and
-- reversed 8.2 m on it) -> no back-off ("grip"), the car waits.
T.test("vown lane face AB: as face J on ice -> no back-off the grip cannot stop, waits (0.4.4 P1i 4b)", function()
  local SL = 0.12
  local function z(_, y) return SL * y end
  local r = faceRun({world = R.newWorld({ground = z}), nodeZ = z, onFrame = function(g, _, rr)
    if rr.swap and not rr.ice then rr.ice = true g.car.surfaceAt = function() return FC.ICE end end
  end})
  faceReport(r, "face AB")
  checkNoBackoff(r, "face AB")
  local _, bl = boEvents(r)
  T.ok(bl:find("skip(grip)", 1, true) ~= nil, "face AB: skipped for the grip: " .. bl)
end)

-- 0.4.4 P1i item 4b: as face J (12 % downhill backwards), the brakes
-- weak from the back-off's start for good (2 m/s^2 at full pedal, unknown
-- to stopCap): the speed must not run away (the base: 5.35 m/s backwards).
T.test("vown lane face AC: as face J, the brakes weak from the back-off's start -> stopped, never over 1.35 m/s "
  .. "(0.4.4 P1i 4b)", function()
  local SL = 0.12
  local function z(_, y) return SL * y end
  local r = faceRun({world = R.newWorld({ground = z}), nodeZ = z, onFrame = function(g, st)
    if st and st.bo then g.car.p.brakeMax = 2 end
  end})
  faceReport(r, "face AC")
  local _, bl = boEvents(r)
  io.write(string.format("face AC: the highest backwards speed %.2f m/s; backoff: %s\n", r.vBack or -1, bl))
  T.ok(#boStarts(r) >= 1, "face AC: a back-off: " .. bl)
  T.ok(r.vBack and r.vBack <= 1.35, string.format("face AC: at most %.2f m/s backwards", r.vBack or -1))
end)

-- 0.4.4 P1i item 4d: as face J on a 25 % grade, the pedals lagging 0.6 s
-- from the back-off's start: the hard brake ahead of the 1.5 m/s cap, not
-- after the overshoot (the base: 1.37 m/s, over BO.V_STOP).
T.test("vown lane face AD: as face J on a 25 % grade, lagging pedals -> braked ahead of the cap, never over "
  .. "1.35 m/s (0.4.4 P1i 4d)", function()
  local SL = 0.25
  local function z(_, y) return SL * y end
  local r = faceRun({world = R.newWorld({ground = z}), nodeZ = z, onFrame = function(g, st)
    if st and st.bo then g.car.p.pedalTau = 0.6 end
  end})
  faceReport(r, "face AD")
  local _, bl = boEvents(r)
  io.write(string.format("face AD: the highest backwards speed %.2f m/s; backoff: %s\n", r.vBack or -1, bl))
  T.ok(#boStarts(r) >= 1, "face AD: a back-off: " .. bl)
  T.ok(r.vBack and r.vBack <= 1.35, string.format("face AD: at most %.2f m/s backwards", r.vBack or -1))
end)

-- The driver's throttle during the back-off with a gearbox (gb): after the
-- override no backwards acceleration, the car out of R; returns the record.
local function takeoverRun(gb, label)
  local FI = require("fake_input")
  local o = {injected = nil, vAt = nil, vHi = 0, sHi = 0, x0 = nil}
  local r = faceRun({maxS = 30, tail = 5, gearbox = gb, beforeInput = function(g)
    local st = vown(g).debugState()
    local c = g.car
    local u = c.vx * cos(c.th) + c.vy * sin(c.th)
    if not o.injected and st and st.bo and st.bo.phase == "back" and (st.bo.back or 0) > 1 then
      o.injected, o.vAt, o.x0, o.y0 = g.t, max(-u, 0), c.x, c.y
      SIM.inject(g, "throttle", 0.6, FI.FILTER_PAD)
    elseif o.injected then
      -- (after the override: the backwards speed and the way back since)
      o.vHi = max(o.vHi, -u)
      local back = -((c.x - o.x0) * cos(c.th) + (c.y - o.y0) * sin(c.th))
      o.sHi = max(o.sHi, back)
      o.gear = g.car.electrics.values.gearIndex
    end
  end})
  faceReport(r, label)
  io.write(string.format("%s: override at %.1f at %.2f m/s back; after it at most %.2f m/s and %.2f m back, gear %s\n",
    label, o.injected or -1, o.vAt or -1, o.vHi, o.sHi, tostring(o.gear)))
  T.ok(o.injected ~= nil, label .. ": the back-off drove")
  T.ok(msg(r.game, "override") ~= nil, label .. ": override: " .. trail(r.game))
  T.ok(o.vHi <= (o.vAt or 0) + 0.05, string.format("%s: no backwards acceleration after the override: %.2f m/s "
    .. "(%.2f at it)", label, o.vHi, o.vAt or -1))
  T.ok(o.sHi < 1, string.format("%s: at most %.2f m further back", label, o.sHi))
  T.ok(num(o.gear) and o.gear >= 1, label .. ": a forward gear again: " .. tostring(o.gear))
  return r, o
end

T.test("vown lane face K: the driver's throttle during the back-off (own gears, a DCT) -> out of R at once, "
  .. "never driven backwards by the driver's throttle (0.4.4 P1d #5)", function()
  takeoverRun(FC.MANUAL6, "face K manual")
  takeoverRun(FC.gearbox({type = "dctGearbox"}), "face K dct")
end)

-- 0.4.4 P1i item 3 (Codex review 3 of 041e65b): as face K's DCT, but its
-- selector refusing every request from the throttle on (R stays in): no
-- throttle through and the brake held while R is in (the base reversed
-- 1.06 -> 7.80 m/s on the player's 60 %).
T.test("vown lane face Y: the driver's throttle during the back-off, a DCT refusing to leave R -> no backwards "
  .. "drive (0.4.4 P1i 3)", function()
  local FI = require("fake_input")
  local o = {injected = nil, vAt = nil, vHi = 0, sHi = 0}
  local r = faceRun({maxS = 30, tail = 5, gearbox = FC.gearbox({type = "dctGearbox"}), beforeInput = function(g)
    local st = vown(g).debugState()
    local c = g.car
    local u = c.vx * cos(c.th) + c.vy * sin(c.th)
    if not o.injected and st and st.bo and st.bo.phase == "back" and (st.bo.back or 0) > 1 then
      o.injected, o.vAt, o.x0, o.y0 = g.t, max(-u, 0), c.x, c.y
      g.venv.controller.mainController.shiftToGearIndex = function() return false end
      SIM.inject(g, "throttle", 0.6, FI.FILTER_PAD)
    elseif o.injected then
      o.vHi = max(o.vHi, -u)
      o.sHi = max(o.sHi, -((c.x - o.x0) * cos(c.th) + (c.y - o.y0) * sin(c.th)))
      o.gear = c.electrics.values.gearIndex
    end
  end})
  faceReport(r, "face Y")
  io.write(string.format("face Y: override at %.1f at %.2f m/s back; after it at most %.2f m/s and %.2f m back, "
    .. "gear %s\n", o.injected or -1, o.vAt or -1, o.vHi, o.sHi, tostring(o.gear)))
  T.ok(o.injected ~= nil, "face Y: the back-off drove")
  T.ok(msg(r.game, "override") ~= nil, "face Y: override: " .. trail(r.game))
  T.ok(o.vHi <= (o.vAt or 0) + 0.05, string.format("face Y: no backwards acceleration: %.2f m/s (%.2f at it)",
    o.vHi, o.vAt or -1))
  T.ok(o.sHi < 1, string.format("face Y: at most %.2f m further back", o.sHi))
end)

-- 0.4.4 P6b item 4 (Codex review A of c8f9311): as face Y with the player's
-- 90 % throttle, the DCT taking shifts again 3 s after the override (N seen:
-- the R hold ends). The base restored the recorded 90 % at once (the car
-- off forwards on it in the forward gear); the throttle stays 0 until the
-- player's input changes, the held 90 % moves nothing.
T.test("vown lane face Y2: the R hold ends (N seen) with the player's throttle held -> no recorded throttle "
  .. "restored, the car stays (0.4.4 P6b 4)", function()
  local FI = require("fake_input")
  local o = {injected = nil, thrHi = 0, fwd = 0}
  local r = faceRun({maxS = 30, tail = 8, gearbox = FC.gearbox({type = "dctGearbox"}), beforeInput = function(g)
    local st = vown(g).debugState()
    local c = g.car
    local mc = g.venv.controller.mainController
    if not o.injected and st and st.bo and st.bo.phase == "back" and (st.bo.back or 0) > 1 then
      o.injected = g.t
      o.shift = mc.shiftToGearIndex
      mc.shiftToGearIndex = function() return false end
      SIM.inject(g, "throttle", 0.9, FI.FILTER_PAD)
    elseif o.injected then
      if o.shift and g.t > o.injected + 3 then mc.shiftToGearIndex, o.shift = o.shift, nil end
      local gi = c.electrics.values.gearIndex
      if not o.free and o.shift == nil and type(gi) == "number" and gi >= 0 then o.free = {t = g.t, x = c.x, y = c.y} end
      if o.free and g.t > o.free.t + 0.1 then
        local thr = g.venv.input.state.throttle
        o.thrHi = max(o.thrHi, thr and thr.val or 0)
        o.fwd = max(o.fwd, (c.x - o.free.x) * cos(c.th) + (c.y - o.free.y) * sin(c.th))
        o.gear = gi
      end
    end
  end})
  io.write(string.format("face Y2: override at %s, out of R at %s; after it throttle at most %.2f, %.2f m forwards, "
    .. "gear %s\n", tostring(o.injected), tostring(o.free and o.free.t), o.thrHi, o.fwd, tostring(o.gear)))
  T.ok(o.injected ~= nil, "face Y2: the back-off drove")
  T.ok(o.free ~= nil, "face Y2: out of R")
  T.ok(o.thrHi < 0.05, string.format("face Y2: no throttle restored: %.2f", o.thrHi))
  T.ok(o.fwd < 0.5, string.format("face Y2: %.2f m forwards", o.fwd))
  T.eq(r.hit, nil, "face Y2: no contact")
end)

-- 0.4.4 P6b item 6 (Codex review A of c8f9311): VEH.boBrakeLearn fed a
-- brake command of 0.5 whose response comes 0.30 s late (2 m/s^2 at the full
-- pedal, linear): the base measured the lag (aFull 0); measured once the
-- brake has been on for 0.3 s, ~2. A part pedal of 0.3 under ABS giving 3 m/s^2
-- (scaled: 10) is never rated above stopCap.
T.test("vown lane face AE: the back-off's brake learning with a 0.30 s pedal lag and under ABS (0.4.4 P6b 6)",
  function()
  liveVeh(function(V, st)
    local dt = 1 / 60
    local function feed(bo, cmd, decel, lag, tEnd, v0)
      local v, hist = v0, {}
      for i = 1, math.floor(tEnd / dt) do
        local t = i * dt
        bo.brkCmd = cmd
        hist[#hist + 1] = cmd
        local lagged = hist[#hist - math.floor(lag / dt + 0.5)] or 0
        v = v - decel(lagged) * dt
        V.boBrakeLearn(bo, v, 0, dt)
        if t >= tEnd then break end
      end
      return v
    end
    local bo = {}
    local v = feed(bo, 0.5, function(b) return 2 * b end, 0.3, 1.0, 1.2)
    io.write(string.format("face AE: lag 0.30 s: aFull %s (v %.2f)\n", tostring(bo.aFull), v))
    T.ok(type(bo.aFull) == "number" and bo.aFull >= 1.5, "face AE: the lag not read as no brakes: "
      .. tostring(bo.aFull))
    local cap = V.stopCap()
    local bo2 = {}
    feed(bo2, 0.3, function(b) return b > 0 and 3 or 0 end, 0, 0.7, 2.5)
    io.write(string.format("face AE: ABS at 0.3: aFull %s, stopCap %.2f\n", tostring(bo2.aFull), cap))
    T.ok(type(bo2.aFull) == "number" and bo2.aFull <= cap + 1e-9, string.format("face AE: at most stopCap %.2f: %s",
      cap, tostring(bo2.aFull)))
  end)
end)

-- 0.4.4 P1i item 4c: the lock after a back-off counts the net way forwards
-- (the base cleared it with +1 m / -1 m alternating, none net).
T.test("vown lane face Z: the next back-off's lock counts the net way forwards (0.4.4 P1i 4c)", function()
  liveVeh(function(V, st)
    local bo0, n0, f0 = st.bo, st.boFwdNeed, st.boFwd
    st.bo, st.boFwdNeed, st.boFwd = nil, 10, 0
    local c = {send = function() end}
    for i = 1, 24 do V.backoffStep(c, {u = (i % 2 == 1) and 1 or -1, speed = 1}, nil, 1) end
    T.ok(st.boFwdNeed == 10, "+1 / -1 m alternating: still locked")
    for _ = 1, 11 do V.backoffStep(c, {u = 1, speed = 1}, nil, 1) end
    T.eq(st.boFwdNeed, nil, "11 m net forwards: free")
    st.bo, st.boFwdNeed, st.boFwd = bo0, n0, f0
  end)
end)

-- The junction mouth's standoff (queue 57): the faced car moves 0.6 s as the back-off runs
-- (stop "other_moves"), then stands again; the own car stands too -> after BO.RETRY_S a new
-- back-off (retry 1, 2, 3), then no more ("used") while nobody drives forwards.
T.test("vown lane face standoff: a back-off ended by other_moves, both standing BO.RETRY_S -> a retry, at most "
  .. "BO.RETRY_MAX, the log's retry = n (queue 57)", function()
  local now, movedAt, moves = 0, nil, 0
  local r = faceRun({maxS = 90, onc = function() return movedAt and now - movedAt < 0.6 and 1 or 0 end,
    beforeInput = function(g)
      now = g.t
      local st = vown(g).debugState()
      -- (each back-off: the faced car drives 0.6 s once it is backing)
      if st and st.bo and st.bo.phase == "back" and not movedAt then movedAt, moves = g.t, moves + 1 end
      if not (st and st.bo) and movedAt and g.t - movedAt > 1 then movedAt = nil end
    end})
  local evs, bl = boEvents(r)
  io.write("face standoff: " .. bl .. "\n")
  local starts, stops = {}, {}
  for _, e in ipairs(evs) do
    if e.rec.phase == "start" then starts[#starts + 1] = e.rec end
    if e.rec.phase == "stop" then stops[#stops + 1] = e.rec end
  end
  T.eq(#starts, 4, "the first back-off and BO.RETRY_MAX retries, no more: " .. bl)
  T.eq(starts[1] and starts[1].retry, nil, "the first back-off has no retry field")
  for i = 2, 4 do T.eq(starts[i] and starts[i].retry, i - 1, "back-off " .. i .. " is retry " .. (i - 1)) end
  -- (q134b: after stuckWait + 15 s the escalation lets the shoulder candidate past validate "edge", so the evader's
  -- last reject may become "moved" and a later skip "no_way:moved" may follow; the lock holds all the same)
  local lastStart = bl:match(".*()start%(faceoff%)")
  T.ok(lastStart and bl:find("skip(used)", lastStart, true) ~= nil,
    "after the last retry the lock holds (skip used): " .. bl)
  T.eq(stops[1] and stops[1].why, "other_moves", "the first back-off ended by other_moves")
end)

-- The retry's gate on made-up state (VEH.boDecide's lock, BO.RETRY_S / BO.RETRY_MAX, the forwards reset).
T.test("vown lane face standoff: the lock after a back-off, the retry clock and the forwards reset (queue 57)", function()
  liveVeh(function(V, st)
    local B = V.BO
    T.eq(B.RETRY_S, 6, "RETRY_S")
    T.eq(B.RETRY_MAX, 3, "RETRY_MAX")
    local bo0, n0, f0, r0 = st.bo, st.boFwdNeed, st.boFwd, st.boRet
    st.bo, st.boFwdNeed, st.boFwd = nil, 10, 0
    st.boRet = {id = 1, gen = 1, n = 2}
    local c = {send = function() end}
    V.backoffStep(c, {u = 0, speed = 0}, nil, 1)
    T.ok(st.boFwdNeed == 10 and st.boRet ~= nil, "still locked: the count kept")
    for _ = 1, 11 do V.backoffStep(c, {u = 1, speed = 1}, nil, 1) end
    T.eq(st.boFwdNeed, nil, "11 m net forwards: free")
    T.eq(st.boRet, nil, "the retry count reset")
    st.bo, st.boFwdNeed, st.boFwd, st.boRet = bo0, n0, f0, r0
  end)
end)

T.test("vown lane face L: a DCT whose D request fails after the back-off -> no forward gear, the back-off ends "
  .. "standing in neutral on the brakes, logged stuck (0.4.4 P1d #6)", function()
  local broke, uHi, stuckT = nil, 0, nil
  local r = faceRun({maxS = 30, gearbox = FC.gearbox({type = "dctGearbox"}), beforeInput = function(g)
    local st = vown(g).debugState()
    local mc = g.venv.controller.mainController
    if not broke and st and st.bo and st.bo.phase == "stop" then
      broke = g.t
      local shift = mc.shiftToGearIndex
      mc.shiftToGearIndex = function(i) if i == 2 then return false end return shift(i) end
    end
    if st and st.bo and st.bo.phase == "held" then
      stuckT = stuckT or g.t
      local c = g.car
      uHi = max(uHi, abs(c.vx * cos(c.th) + c.vy * sin(c.th)))
    end
  end})
  faceReport(r, "face L")
  local _, bl = boEvents(r)
  T.ok(broke ~= nil and stuckT ~= nil, "face L: held after the failed D: " .. bl)
  T.ok(bl:find("stuck(no_forward)", 1, true) ~= nil, "face L: logged stuck: " .. bl)
  T.ok(uHi < 0.2, string.format("face L: standing while held: %.2f m/s", uHi))
  T.eq(r.game.car.electrics.values.gearIndex, 0, "face L: in neutral")
end)

T.test("vown lane face M: a forward gear mid-back (a DCT's D) -> the back-off stops on the brakes, never driven "
  .. "forwards (0.4.4 P1d #7)", function()
  local forced, uFwd = nil, 0
  local r = faceRun({maxS = 30, gearbox = FC.gearbox({type = "dctGearbox"}), beforeInput = function(g)
    local st = vown(g).debugState()
    local c = g.car
    if not forced and st and st.bo and st.bo.phase == "back" and (st.bo.back or 0) > 1 then
      forced = g.t
      g.venv.controller.mainController.shiftToGearIndex(2)
    elseif forced and st and st.bo then
      uFwd = max(uFwd, c.vx * cos(c.th) + c.vy * sin(c.th))
    end
  end})
  faceReport(r, "face M")
  local _, bl = boEvents(r)
  T.ok(forced ~= nil, "face M: the gear changed mid-back")
  T.ok(bl:find("stop(gear)", 1, true) ~= nil, "face M: stopped for the gear: " .. bl)
  T.ok(uFwd < 0.1, string.format("face M: not driven forwards during the back-off: %.2f m/s", uFwd))
end)

-- P1e (Codex's remaining majors and the minor of the P1b review).

local function boEnd(r)
  for _, e in ipairs(boEvents(r)) do if e.rec.phase == "end" then return e.rec end end
  return nil
end

-- A crossing stop (st.crossStop, as fearless/cross sets it) from a phase
-- (o.phase, o.back: the way backed by then) of the back-off on.
local function crossRun(o)
  local at = nil
  local r = faceRun({maxS = 30, gearbox = o.gearbox, beforeInput = function(g)
    local st = vown(g).debugState()
    local c = g.car
    if not at and st and st.bo and st.bo.phase == o.phase and (st.bo.back or 0) >= (o.back or 0) then
      at = {t = g.t, x = c.x, y = c.y}
      local V = vown(g).debugVeh()
      V.crossStep = function() st.crossStop = {stopS = 1e9, id = 9} end
      st.crossStop = {stopS = 1e9, id = 9}
    end
    if at then
      local u = c.vx * cos(c.th) + c.vy * sin(c.th)
      at.uLo = min(at.uLo or 0, u)
      at.back = max(at.back or 0, -((c.x - at.x) * cos(c.th) + (c.y - at.y) * sin(c.th)))
    end
  end})
  return r, at
end

T.test("vown lane face N: a crossing stop appearing mid-back or during select -> the back-off stops at once on the "
  .. "brakes, never the other way round (0.4.4 P1e #1)", function()
  local r, at = crossRun({phase = "back", back = 1})
  faceReport(r, "face N back")
  local _, bl = boEvents(r)
  T.ok(at ~= nil, "face N back: the crossing stop came mid-back: " .. bl)
  io.write(string.format("face N back: %.2f m further back after the crossing stop\n", at and at.back or -1))
  T.ok(bl:find("stop(cross)", 1, true) ~= nil, "face N back: stopped for the crossing: " .. bl)
  T.ok(at and at.back < 0.6, string.format("face N back: stopped within %.2f m", at and at.back or -1))
  r, at = crossRun({phase = "select", gearbox = FC.MANUAL6})
  faceReport(r, "face N select")
  _, bl = boEvents(r)
  T.ok(at ~= nil, "face N select: the crossing stop came during select: " .. bl)
  T.ok(bl:find("stop(cross)", 1, true) ~= nil, "face N select: stopped for the crossing: " .. bl)
  T.ok(at and at.uLo > -0.1, string.format("face N select: never backwards: %.2f m/s", at and at.uLo or -1))
end)

T.test("vown lane face O: a car beside the own car or closing from the side-rear off the road -> no free rear "
  .. "(0.4.4 P1e #1)", function()
  liveVeh(function(V, st)
    local k = {x = 0, y = 0, rx = 0, ry = -1.3, fx = 0, fy = 1}
    local function pic(tr) st.traffic = {clock = 100, okT = 100, tracks = {[1] = tr}} end
    pic({ds = 1, speed = 0, x = -2, y = 1, vx = 0, vy = 0, len = 4.5, pr = {d = -2, hw = 1.6}})
    T.eq(V.boRearTraffic(0, k), "rear_car", "a car standing beside on the road")
    pic({ds = -8, speed = 3, x = 7, y = -8, vx = -3, vy = 0, len = 4.5, pr = {d = 7, hw = 1.6}})
    T.eq(V.boRearTraffic(0, k), "rear_closing", "a car off the road closing from the side-rear")
    pic({ds = -8, speed = 3, x = 7, y = -8, vx = 3, vy = 0, len = 4.5, pr = {d = 7, hw = 1.6}})
    T.eq(V.boRearTraffic(0, k), nil, "the same car leaving")
    pic({ds = 30, speed = 5, x = 0, y = 30, vx = 0, vy = -5, len = 4.5, pr = {d = 0, hw = 1.6}})
    T.eq(V.boRearTraffic(0, k), nil, "a car ahead (the face-off's side) is no rear")
  end)
end)

T.test("vown lane face P: the planners hold during the back-off, the plan's 10 m holds the stop too, one back-off "
  .. "per face-off (0.4.4 P1e #1, #2)", function()
  local r = faceRun({})
  faceReport(r, "face P")
  local _, bl = boEvents(r)
  local s1, en = boStarts(r)[1], boEnd(r)
  T.ok(s1 ~= nil and en ~= nil, "face P: a back-off that ended: " .. bl)
  if not (s1 and en) then return end
  T.ok(bl:find("stop(done)", 1, true) ~= nil or bl:find("stop(gap)", 1, true) ~= nil,
    "face P: ended by its plan, no forward plan mid-back: " .. bl)
  T.ok(r.s0 - r.sLo <= s1.d + 0.05, string.format("face P: backed %.2f m within the plan %.2f", r.s0 - r.sLo, s1.d))
  T.ok(en.d <= s1.d + 0.05 and en.drift <= 0.25, string.format("face P: end d %.2f drift %.2f", en.d, en.drift))
  T.ok(r.meets[FACE_ONC] ~= nil, "face P: then past it")
  -- a face need beyond 10 m: the plan is the 10 m, the whole travel within it
  local set = false
  r = faceRun({beforeInput = function(g)
    if not set then set = true vown(g).debugVeh().BO.FACE_NEED = 14 end
  end})
  faceReport(r, "face P 10 m")
  _, bl = boEvents(r)
  s1 = boStarts(r)[1]
  T.ok(s1 ~= nil and abs(s1.d - 10) < 1e-6, "face P 10 m: planned 10 m: " .. bl)
  T.ok(r.s0 - r.sLo <= 10, string.format("face P 10 m: backed %.2f m", r.s0 - r.sLo))
  T.ok(bl:find("stop(done)", 1, true) ~= nil, "face P 10 m: stopped by the plan: " .. bl)
  T.eq(#boStarts(r), 1, "face P 10 m: one back-off")
end)

T.test("vown lane face Q: the evader's reject recent and of the obstacle now, the face gap bumper to bumper, the "
  .. "oncoming car stopped >= 1 s (0.4.4 P1e #3)", function()
  liveVeh(function(V, st)
    local ev0 = st.ev
    local pid = V.PK.PREFIX .. "7"
    st.ev = {clock = 100, retries = {[pid] = {at = 99.5, reason = "edge"}}}
    T.eq(V.boRetry(), 7, "a recent reject")
    st.ev = {clock = 100, retries = {[pid] = {at = 90, reason = "edge"}}}
    T.eq(V.boRetry(), nil, "a stale reject")
    st.ev = {clock = 100, cur = {id = pid}, retries = {[pid] = {at = 99.5, reason = "edge"}}}
    local id, _, busy = V.boRetry()
    T.ok(id == nil and busy == true, "a decision under way")
    st.ev = ev0
    local d = st.dims
    local face = V.boFace({ds = 10, len = 4})
    T.ok(abs(face - (10 - 2 - (d.front + d.rear) / 2)) < 1e-9, string.format("bumper to bumper: %.2f", face))
  end)
  -- the oncoming car crawls 0.3 m/s for 4 s, then stands: no start before 1 s after it stood
  local startT = nil
  local r = faceRun({maxS = 40, onc = function(t) return t < 4 and 0.3 or 0 end, beforeInput = function(g)
    local st = vown(g).debugState()
    if not startT and st and st.bo then startT = g.t end
  end})
  faceReport(r, "face Q crawl")
  io.write(string.format("face Q crawl: the back-off started %.2f s after the swap\n", startT and r.swap
    and startT - r.swap or -1))
  T.ok(startT == nil or startT - r.swap >= 5, string.format("face Q crawl: not before the car stood 1 s: %.2f",
    startT and startT - r.swap or -1))
end)

T.test("vown lane face R: the shoulder pre-check on the driving line at the car (its own s) with stations "
  .. "<= 1 m apart (0.4.4 P1e #4)", function()
  local ditch = nil
  local world = R.newWorld({ground = function(x, y) return ditch and ditch(x, y) and -0.6 or 0 end})
  liveVeh(function(V, st)
    local pts = st.win.pts
    local i = math.floor(#pts / 2)
    local m, q = pts[i], pts[i + 1]
    local l = sqrt((q.x - m.x) ^ 2 + (q.y - m.y) ^ 2)
    local tx, ty = (q.x - m.x) / l, (q.y - m.y) / l
    local function at(x, y) return (x - m.x) * tx + (y - m.y) * ty, (x - m.x) * ty - (y - m.y) * tx end
    local function car(sOff)
      return {x = m.x, y = m.y, d = 0, len = 4.5, wid = 2, dpsi = math.pi, gen = 1,
        pr = {s = m.s + (sOff or 0), hw = 2, yaw = 0}}
    end
    ditch = nil
    T.eq(V.boShoulder(car()), true, "flat: ok")
    ditch = function(x, y) local a, b = at(x, y) return abs(b) > 2.1 and abs(a) < 6 end
    local ok, why = V.boShoulder(car(-40))
    T.ok(ok == false and why == "ditch", "the route's s 40 m off: the ditch at the car still found: "
      .. tostring(ok) .. " " .. tostring(why))
    ditch = function(x, y) local a, b = at(x, y) return abs(b) > 2.1 and abs(a - 2) < 0.3 end
    ok, why = V.boShoulder(car())
    T.ok(ok == false and why == "ditch", "a 0.6 m transverse ditch 2 m ahead of its centre: " .. tostring(ok)
      .. " " .. tostring(why))
  end, world)
end)

T.test("vown lane face S: the forward speed loop does not integrate during the back-off (0.4.4 P1e #5)", function()
  local iHi, n = 0, 0
  local r = faceRun({maxS = 30, beforeInput = function(g)
    local st = vown(g).debugState()
    if st and st.bo and st.bo.phase == "back" and (st.bo.back or 0) > 0.5 then
      n = n + 1
      iHi = max(iHi, abs(st.long.I or 0))
    end
  end})
  faceReport(r, "face S")
  io.write(string.format("face S: %d back frames, the largest |I| %.4f\n", n, iHi))
  T.ok(n > 10, "face S: the back-off drove")
  T.ok(iHi < 1e-9, string.format("face S: the integrator held at 0: %.4f", iHi))
end)

T.test("vown lane: a one-way road without lane counts and no traffic -> the full road", function()
  local r = run({segments = {{len = 300}}, hw = 2.8, oneWay = true, speed = 20, maxS = 30,
    cars = function() return {} end})
  T.eq(r.lineSeen.lane, nil, "never the lane")
  T.ok(r.lineSeen.full, "the full road")
end)

-- 9. The 0.4.2 play test's 5.2 m road (docs/briefs/v0.4.2-playtest-narrow.md) --------------------

-- Earth's two-way road of hw 2.6 without lane data (main guesses "-+" from
-- the node radius: counted lanes), a luxsedan (getInitialWidth 1.95 m) and
-- an oncoming car (1.9 m) at 8 m/s in its lane's middle. The side gaps and
-- the contact are measured with the mirrors (EARTH_MIRROR per side of both
-- bodies: the node box leaves them out). o = {id, offset (the oncoming
-- car's, right-positive along its way), world, maxS}. Records as meetRun
-- (vLo, vBeside, gapLo, latHi, stillMax) plus the mirror contact (mHit), the
-- longest run of lane_slow late caps (slowN) and the meet events.
local EARTH_HW, EARTH_W, EARTH_MIRROR = 2.6, 1.95, 0.1
local function earthRun(o)
  local car = {id = o.id, speed = 8, offset = o.offset or EARTH_HW / 2, len = 4.5, wid = 1.9}
  local hwM = EARTH_W / 2 + EARTH_MIRROR
  local r = run({segments = {{len = 800}}, hw = EARTH_HW, links = true, ownW = EARTH_W, speed = 20,
    maxS = o.maxS or 60, world = o.world,
    cars = function(_, back, Lb)
      car.path, car.s0 = back, Lb - 350
      return {car}
    end,
    onFrame = function(g, st, rr, sOwn)
      local v = FC.speed(g.car)
      if v < 0.3 then
        rr.stillT0 = rr.stillT0 or g.t
        rr.stillMax = max(rr.stillMax or 0, g.t - rr.stillT0)
      else
        rr.stillT0 = nil
      end
      local m = rr.meets[car.id]
      if g.t > 1 and not (m and sOwn > m.s + 30) then rr.vLo = min(rr.vLo or huge, v) end
      local b = FT.boxes(rr.F)[car.id]
      if b then
        rr.line = rr.line or routeLine(g)
        rr.S = rr.S or arcs(rr.line)
        local own = ownBox(g, hwM)
        local sO, latO = onRoute(rr.line, rr.S, b.x, b.y)
        local _, latOwn = onRoute(rr.line, rr.S, own.x, own.y)
        local TRm = g.venv.require("fearless/traffic")
        local bm = {x = b.x, y = b.y, yaw = b.yaw, hl = b.hl, hw = b.hw + EARTH_MIRROR}
        if not rr.mHit and TRm.overlap(own, bm, 0) then rr.mHit = g.t end
        if abs(sO - sOwn) < OWN_HL + b.hl then
          rr.gapLo = min(rr.gapLo or huge, abs(latO - latOwn) - hwM - bm.hw)
          rr.latHi = max(rr.latHi or -huge, latOwn)
          rr.vBeside = max(rr.vBeside or 0, v)
        end
      end
    end})
  local by, list = {}, {}
  for _, e in ipairs(events(r.game, "meet", r.ev0)) do
    local ph = e.rec.phase or "?"
    by[ph] = (by[ph] or 0) + 1
    list[#list + 1] = ph .. (e.rec.reason and ("(" .. tostring(e.rec.reason) .. ")") or "")
  end
  r.meetBy, r.meetTrail = by, table.concat(list, " ")
  r.slowLate = 0
  for _, e in ipairs(events(r.game, "lane_slow", r.ev0)) do
    if e.rec.why == "late" then r.slowLate = r.slowLate + 1 end
  end
  r.id = car.id
  return r
end

local function earthReport(r, label)
  local m = r.meets[r.id]
  io.write(string.format("vown lane %s: hw 2.6 (lanes from the radius), luxsedan 1.95 m, a 1.9 m car at 8 m/s: met at "
    .. "%.2f m/s, the least speed %.2f, beside it at most %.2f m/s, the least side gap with mirrors %.2f m, lat %.2f "
    .. "beside it, the longest stop %.2f s, lane_slow late %d, guard brakes %d, mirror contact %s; meet: %s\n", label,
    m and m.v or -1, r.vLo or -1, r.vBeside or -1, r.gapLo or -1, r.latHi or -1, r.stillMax or 0, r.slowLate,
    #guardBrakes(r.game, r.ev0), tostring(r.mHit), r.meetTrail))
end

T.test("vown lane Earth 5.2 m: a flat shoulder, the oncoming car in its lane -> the meeting under its graded cap "
  .. "in the own lane, no stop, no crawl, no contact, the side gap with mirrors >= meetGap", function()
  local r = earthRun({id = 691})
  earthReport(r, "Earth flat")
  local m = r.meets[r.id]
  local sty = vown(r.game).debugVeh().STYLE.fearless
  T.eq(r.hit, nil, "no contact")
  T.eq(r.mHit, nil, "no mirror contact")
  T.ok(m ~= nil, "met it: " .. trail(r.game))
  if not m then return end
  T.ok(r.lineSeen.lane, "the lane bounds")
  -- (0.4.3 L1: the car holds its lane, 0.52 m between the bodies at the own lane's bound: B1's room with
  -- style.narrowSpare fits, no shoulder strip; before, the guard's uncertainty sent it onto the shoulder)
  T.eq(r.meetBy.probe, nil, "no shoulder probe: " .. r.meetTrail)
  T.ok(r.latHi and r.latHi + EARTH_W / 2 <= EARTH_HW, string.format("on the road beside it: lat %.2f", r.latHi or -1))
  T.ok(r.vLo and r.vLo > 5, string.format("no stop, no crawl: the least speed %.2f m/s", r.vLo or -1))
  -- (0.4.3 L3: the cap graded by the body gap, VEH.meetCapV; was narrowMeet, 11.81 m/s)
  local cap = capCheck(r, r.id, {v = max(m.v, r.vBeside or 0)}, "Earth flat, at the meeting and beside it")
  io.write("vown lane Earth flat: " .. cap .. "\n")
  T.ok(r.gapLo and r.gapLo >= sty.meetGap, string.format("the least side gap with mirrors %.2f m", r.gapLo or -1))
  T.eq(r.slowLate, 0, "no lane_slow late")
end)

T.test("vown lane Earth 5.2 m: a ditch beside the road -> the strip rejected: B1's stop at the edge or a meeting "
  .. "with the side gap with mirrors >= meetGap, never contact, no endless lane_slow late crawl", function()
  -- (the ground drops 0.6 m from 0.1 m beyond the own edge: no strip is accepted)
  local world = R.newWorld({ground = function(x) return x > EARTH_HW + 0.1 and -0.6 or 0 end})
  local r = earthRun({id = 692, world = world, maxS = 90})
  earthReport(r, "Earth ditch")
  local m = r.meets[r.id]
  local sty = vown(r.game).debugVeh().STYLE.fearless
  T.eq(r.hit, nil, "no contact")
  T.eq(r.mHit, nil, "no mirror contact")
  T.ok(m ~= nil, "met it: " .. trail(r.game))
  if not m then return end
  T.eq(r.meetBy.ok, nil, "no strip accepted over the ditch: " .. r.meetTrail)
  T.ok(m.v < 0.5 or (r.gapLo and r.gapLo >= sty.meetGap), string.format("stopped (%.2f m/s) or the side gap with "
    .. "mirrors %.2f m >= meetGap", m.v, r.gapLo or -1))
  T.ok(r.slowLate <= 1, "no lane_slow late crawl: " .. r.slowLate)
end)

-- 0.4.3 L1. Oncoming cars holding their lane on a 5.6 m road ----------------------------------------

-- The game's traffic meets at ~1 m between the bodies without slowing. A
-- two-way road hw 2.8 with lane counts ("-+", one lane each way; rhd: the
-- mirror), the own car from 15 m/s, the oncoming car from 350 m ahead at
-- o.offset (its own route, right-positive; mirrored with rhd) with o.wid,
-- o.speed, o.vlat (fake_traffic: a sideways speed in its vel), o.world,
-- o.untested (no edge is ever accepted), o.badAt (the own side's edge records
-- bad at x = o.badAt) and o.onFrame(g, st, rr, sOwn, car). Records (the own lateral sign-corrected:
-- + on the own side) the least speed after 1 s until 30 m past the meeting
-- (vLo), the longest stop (stillMax), while beside the other the least body
-- gap (gapLo) and the own body's inner and outer sides (inLo, outHi), and the
-- veh_guard narrow waits (waits).
local function holdRun(o)
  local sg = o.rhd and -1 or 1
  local car = {id = o.id, speed = o.speed, offset = sg * o.offset, len = 4.5, wid = o.wid, vlat = o.vlat}
  local r = run({segments = {{len = 800}}, hw = 2.8, lanes = "-+", rhd = o.rhd, speed = 15, maxS = o.maxS or 45,
    world = o.world,
    cars = function(_, back, Lb)
      car.path, car.s0 = back, Lb - 350
      return {car}
    end,
    onFrame = function(g, st, rr, sOwn)
      local v = FC.speed(g.car)
      -- (after the start's first second, before the route's end stops the car)
      local inRun = g.t > 1 and not (rr.meets[o.id] and sOwn > rr.meets[o.id].s + 30)
      if inRun then rr.vLo = min(rr.vLo or huge, v) end
      if v < 0.3 and inRun then
        rr.stillT0 = rr.stillT0 or g.t
        rr.stillMax = max(rr.stillMax or 0, g.t - rr.stillT0)
      else
        rr.stillT0 = nil
      end
      local b = FT.boxes(rr.F)[o.id]
      if b then
        rr.line = rr.line or routeLine(g)
        rr.S = rr.S or arcs(rr.line)
        local sO, latO = onRoute(rr.line, rr.S, b.x, b.y)
        local own = ownBox(g)
        local _, latOwn = onRoute(rr.line, rr.S, own.x, own.y)
        if abs(sO - sOwn) < OWN_HL + b.hl then
          rr.gapLo = min(rr.gapLo or huge, abs(latO - latOwn) - OWN_HW - b.hw)
          rr.inLo = min(rr.inLo or huge, sg * latOwn - OWN_HW)
          rr.outHi = max(rr.outHi or -huge, sg * latOwn + OWN_HW)
        end
        rr.sO = sO
      end
      if (o.untested or o.badAt) and not rr.untested then
        -- the edges untested: the vown env's fearless/edge keeps no ok record (a bad one still counts);
        -- o.badAt: every record on the own (right, +x) side becomes a bad one ("ditch") at x = o.badAt
        local EDGE = rawget(g.venv, "package").loaded["fearless/edge"]
        if EDGE then
          local rec = EDGE.record
          EDGE.record = function(map, x, y, nx, ny, ok, reason, ...)
            if o.badAt and nx > 0.5 then return rec(map, o.badAt, y, nx, ny, false, "ditch", ...) end
            if ok and o.untested then return false end
            return rec(map, x, y, nx, ny, ok, reason, ...)
          end
          rr.untested = rec
        end
      end
      if o.onFrame then o.onFrame(g, st, rr, sOwn, car) end
    end})
  if r.untested then rawget(r.game.venv, "package").loaded["fearless/edge"].record = r.untested end
  r.waits = 0
  for _, e in ipairs(events(r.game, "veh_guard", r.ev0)) do
    if e.rec.action == "wait" and e.rec.reason == "narrow" then r.waits = r.waits + 1 end
  end
  r.brakes = #guardBrakes(r.game, r.ev0)
  return r
end

local function holdReport(r, id, label)
  local m = r.meets[id]
  io.write(string.format("vown lane %s: met at %.2f m/s, the least speed %.2f, the least body gap %.2f m, the own "
    .. "body %.2f .. %.2f beside it, the longest stop %.2f s, narrow waits %d, guard brakes %d, contact %s\n", label,
    m and m.v or -1, r.vLo or -1, r.gapLo or -1, r.inLo or -1, r.outHi or -1, r.stillMax or 0, r.waits, r.brakes,
    tostring(r.hit)))
  return m
end

T.test("vown lane 739: hw 2.8, an oncoming 1.94 m car holding its lane at 11.6 m/s (d 1.37) -> no guard brake, no "
  .. "narrow wait, no stop, >= narrowMeet - 0.5, body gap >= 0.8, no contact (both sides of the road)", function()
  for _, rhd in ipairs({false, true}) do
    local label = rhd and "739 rhd" or "739"
    local id = rhd and 742 or 739
    local r = holdRun({id = id, rhd = rhd, offset = 1.37, wid = 1.94, speed = 11.6})
    local m = holdReport(r, id, label)
    T.eq(r.hit, nil, label .. ": no contact")
    T.ok(m ~= nil, label .. ": met it: " .. trail(r.game))
    local sty = vown(r.game).debugVeh().STYLE.fearless
    T.eq(r.brakes, 0, label .. ": no guard brake")
    T.eq(r.waits, 0, label .. ": no narrow wait")
    T.ok((r.stillMax or 0) == 0, string.format("%s: no stop: %.2f s", label, r.stillMax or 0))
    T.ok(r.vLo and r.vLo >= sty.narrowMeet - 0.5, string.format("%s: the least speed %.2f", label, r.vLo or -1))
    T.ok(r.gapLo and r.gapLo >= 0.8, string.format("%s: the least body gap %.2f m", label, r.gapLo or -1))
    -- (0.4.3 review: the body gap under meetFreeGap caps the meeting, narrow road or not; 0.4.3 L3: graded by
    -- the gap, VEH.meetCapV, was narrowMeet: 11.59 m/s)
    if m then io.write(string.format("vown lane %s: %s\n", label, capCheck(r, id, m, label))) end
  end
end)

T.test("vown lane 507: hw 2.8, the edges untested, an oncoming 2.41 m van holding its lane at 12 m/s (d 1.41) -> the "
  .. "own body >= 0.1 m inside its side of the divider, passes without stopping, no contact", function()
  local r = holdRun({id = 507, offset = 1.41, wid = 2.41, speed = 12, untested = true})
  local m = holdReport(r, 507, "507 untested")
  T.ok(r.untested ~= nil, "the edge records patched")
  T.eq(r.hit, nil, "no contact")
  T.ok(m ~= nil, "met it: " .. trail(r.game))
  T.ok(r.inLo and r.inLo >= 0.1, string.format("the own body's inner side %.2f m inside the divider", r.inLo or -1))
  T.ok(r.vLo and r.vLo > 3, string.format("no stop: the least speed %.2f m/s", r.vLo or -1))
  -- (0.4.3 L3: the cap graded by the body gap, VEH.meetCapV; was narrowMeet: 11.59 m/s)
  if m then io.write(string.format("vown lane 507 untested: %s\n", capCheck(r, 507, m, "507"))) end
end)

T.test("vown lane hold controls: the 739 car drifting towards us at 1 m/s, or its near side over the divider -> "
  .. "today's caution (slower than the holding car's meeting), no contact", function()
  local base = holdRun({id = 760, offset = 1.37, wid = 1.94, speed = 11.6})
  holdReport(base, 760, "control base")
  -- drifting: from 120 m ahead its offset falls at 1 m/s (its vel says so) down to 0.8 (near side 0.17 over)
  local dr = holdRun({id = 761, offset = 1.37, wid = 1.94, speed = 11.6, onFrame = function(g, _, rr, sOwn, car)
    if rr.sO and rr.sO - sOwn < 120 then rr.driftT = rr.driftT or g.t end
    if rr.driftT then
      car.offset = max(0.8, 1.37 - (g.t - rr.driftT))
      car.vlat = car.offset > 0.8 and -1 or 0
    end
  end})
  holdReport(dr, 761, "control drifting")
  T.eq(dr.hit, nil, "drifting: no contact")
  T.ok(dr.meets[761] ~= nil, "drifting: met it: " .. trail(dr.game))
  T.ok(dr.vLo and base.vLo and dr.vLo < base.vLo - 1, string.format("drifting: slower (%.2f vs %.2f m/s)",
    dr.vLo or -1, base.vLo or -1))
  -- over the divider: near side 0.45 m into the own half (q142: a steady car up to GD.LANE_TOL = 0.3 m over keeps
  -- its lane's envelope, the 0.17 m of the log's wide car included)
  local ov = holdRun({id = 762, offset = 0.52, wid = 1.94, speed = 11.6})
  holdReport(ov, 762, "control over the divider")
  T.eq(ov.hit, nil, "over: no contact")
  T.ok(ov.meets[762] ~= nil, "over: met it: " .. trail(ov.game))
  T.ok(ov.vLo and base.vLo and ov.vLo < base.vLo - 1, string.format("over: slower (%.2f vs %.2f m/s)", ov.vLo or -1,
    base.vLo or -1))
end)

T.test("vown lane hold control: bad edge records in the own lane (x 1.8, within the body at its lane centre) beside "
  .. "the 739 car -> they still limit the line (the own body nearer the divider than untested), no contact", function()
  -- (fake_rays records a ditch at the probed edge point, the road's edge: the records are moved in)
  -- (the floor gives way: that side's cap is line.CENTRE as before 0.4.3; the meeting's inner bound beside
  -- the car still holds the line off it, so the body ends ~0.25 m past the records, but not at its lane's
  -- centre as with the edges untested or clean)
  local clean = holdRun({id = 764, offset = 1.37, wid = 1.94, speed = 11.6, untested = true})
  local r = holdRun({id = 763, offset = 1.37, wid = 1.94, speed = 11.6, badAt = 1.8})
  holdReport(r, 763, "control bad at 1.8")
  T.eq(r.hit, nil, "no contact")
  T.ok(r.meets[763] ~= nil, "met it: " .. trail(r.game))
  T.ok(r.outHi and clean.outHi and r.outHi <= clean.outHi - 0.2, string.format("the own body's outer side %.2f m, "
    .. "untested %.2f m: limited", r.outHi or -1, clean.outHi or -1))
end)

T.test("vown lane narrowStop: A'2's stop that remains -> pulled to the outer bound, the own front >= minGap + 3 m "
  .. "from the oncoming front seen at the decision, released when the car's rear is past the own front", function()
  local world = R.newWorld({ground = function(x) return x > 2.9 and -0.6 or 0 end})
  local car = {id = 653, speed = 8, offset = 0.6, len = 4.5, wid = 2.0}
  local r = narrowNoLanes(car, function(g, st, rr, sOwn)
    local b = FT.boxes(rr.F)[653]
    if not (b and st) then return end
    rr.line = rr.line or routeLine(g)
    rr.S = rr.S or arcs(rr.line)
    local sO = onRoute(rr.line, rr.S, b.x, b.y)
    local ownFront = sOwn + OWN_HL
    if st.narrowStop ~= nil and not rr.dec then rr.dec = {t = g.t, oFront = sO - b.hl, ownFront = ownFront} end
    if rr.stop and not rr.stopFront then rr.stopFront = ownFront end
    if not rr.passT and sO + b.hl < ownFront then rr.passT = g.t end
    if rr.dec and not rr.relT and st.narrowStop == nil then rr.relT = g.t end
  end, {world = world})
  local sty = vown(r.game).debugVeh().STYLE.fearless
  local need = sty.minGap + vown(r.game).debugVeh().MEET_STOP_PAD
  local dec, sp = r.dec, r.stop
  io.write(string.format("vown lane narrowStop: decided at t %.2f, the oncoming front then %.1f m ahead of the own "
    .. "front, stopped with the own front %.1f m before it (need %.1f), lat %.2f (bound %.2f), the car's rear past "
    .. "at t %.2f, released at t %.2f, contact %s\n", dec and dec.t or -1, dec and dec.oFront - dec.ownFront or -1,
    dec and r.stopFront and dec.oFront - r.stopFront or -1, need, sp and sp.lat or -1, sp and sp.bhi or -1,
    r.passT or -1, r.relT or -1, tostring(r.hit)))
  T.eq(r.hit, nil, "no contact")
  T.ok(dec ~= nil and sp ~= nil and sp.ns, "a narrow road's stop: " .. trail(r.game))
  if not (dec and sp) then return end
  T.ok(sp.bhi and sp.lat >= sp.bhi - 0.2, string.format("at the outer bound: lat %.2f, the bound %.2f", sp.lat,
    sp.bhi or -1))
  T.ok(r.stopFront and dec.oFront - r.stopFront >= need - 0.2, string.format("the stop %.1f m before the oncoming "
    .. "front at the decision (need %.1f)", dec.oFront - (r.stopFront or huge), need))
  T.ok(r.passT and r.relT and r.relT >= r.passT - 0.15 and r.relT <= r.passT + 0.5, string.format("released as its "
    .. "rear passes: %.2f / %.2f", r.relT or -1, r.passT or -1))
end)


-- 0.4.3 L3. Meeting an oncoming car on an ordinary two-way country road -----------------------------

-- The play test of 26.11. (scintilla, ge 297-301): hw 3.3 (6.6 m, one lane
-- each way), the own car at ~35-40 m/s centred in its lane (an oncoming
-- car met just before kept it in the lane mode), an oncoming truck (wid
-- 2.41, len 5.83) or van (wid 2.21, len 5.37) holding its lane at d +1.67
-- at 20 m/s fell the car to ~11 m/s: the narrowMeet cliff of 44c4a77, a
-- body gap just under meetFreeGap 1.0 (the body a little turned from the
-- route, o.yaw, as Earth's polyline route vs its lanes). o = {id, wid, len,
-- offset, speed, yaw, ahead (m: where it starts from the own car), ownW,
-- first (false: no car met first; the switch from the full road happens
-- for this car), onFrame}; o.id nil: the run without it. The first car (id
-- 601, 1.9 m at d 1.75, 20 m/s) starts within the lane sight. Records the
-- speed by the own s (vAt) and for this car the least meeting cap seen
-- (capLo, st.meetCap), meetBodyGap's values (gapLo / gapHi), the lane_slow
-- events (slow) and the meet_cap ones (mcaps); veh_guard brakes.
local L3_OWN_W = 2.1 -- m: about the scintilla's width (getInitialWidth)
local function meetFast(o)
  local VEHref
  local first = o.first ~= false
  local r = run({segments = {{len = 1600}}, hw = 3.3, lanes = "-+", speed = 30, maxS = 30, ownW = o.ownW or L3_OWN_W,
    cars = function(_, back, Lb)
      local out = {}
      if first then out[1] = {id = 601, path = back, s0 = Lb - 170, speed = 20, offset = 1.75, len = 4.5, wid = 1.9} end
      if o.id then
        out[#out + 1] = {id = o.id, path = back, s0 = Lb - (o.ahead or (first and 520 or 330)), speed = o.speed or 20,
          offset = o.offset or 1.67, len = o.len or 5.83, wid = o.wid or 2.41, yaw = o.yaw}
      end
      return out
    end,
    onFrame = function(g, st, rr, sOwn)
      if not VEHref then
        VEHref = vown(g).debugVeh()
        local orig = VEHref.meetBodyGap
        rr.gapOrig = orig
        VEHref.meetBodyGap = function(m, ...)
          local gap = orig(m, ...)
          if num(gap) and m and m.id == o.id then
            rr.gapLo = min(rr.gapLo or huge, gap)
            rr.gapHi = max(rr.gapHi or -huge, gap)
          end
          return gap
        end
      end
      local v = FC.speed(g.car)
      rr.vAt = rr.vAt or {}
      rr.vAt[#rr.vAt + 1] = {s = sOwn, v = v}
      local mc = st and st.meetCap
      if mc and mc.id == o.id then
        rr.capLo = min(rr.capLo or huge, mc.v)
        local meet = rr.meets[o.id]
        if meet and meet.t == g.t then meet.cap = mc.v end
      end
      if o.onFrame then o.onFrame(g, st, rr, sOwn) end
    end})
  if VEHref then VEHref.meetBodyGap = r.gapOrig end
  r.slow, r.mcaps = 0, {}
  for _, e in ipairs(events(r.game, "lane_slow", r.ev0)) do if e.rec.id == o.id then r.slow = r.slow + 1 end end
  for _, e in ipairs(events(r.game, "meet_cap", r.ev0)) do if e.rec.id == o.id then r.mcaps[#r.mcaps + 1] = e.rec end end
  r.brakes = #guardBrakes(r.game, r.ev0)
  return r
end

-- The speed of run b at the own s (linear between its records), nil off them.
local function vAtS(b, s)
  local list = b.vAt or {}
  for i = 2, #list do
    local p, q = list[i - 1], list[i]
    if q.s >= s and p.s <= s then
      return q.s > p.s and p.v + (q.v - p.v) * (s - p.s) / (q.s - p.s) or q.v
    end
  end
  return nil
end

-- The meeting run r against the run without the car (free): over the own
-- s from sFrom (the car about to come into the lane sight: laneSightT v +
-- 3 s of closing at 20 m/s) to 30 m past the meeting, the least speed (lo;
-- free: the other run's least speed there) and the least ratio of the
-- speeds at the same place (ratio, at s).
local function meetFastCompare(r, free, id)
  local m = r.meets[id]
  local sightT = vown(r.game).debugVeh().STYLE.fearless.laneSightT
  local out = {lo = huge, free = huge, ratio = huge}
  local sFrom = nil
  for _, e in ipairs(r.vAt) do
    if not sFrom and e.s > 0 then
      local gapAt = (m.s - e.s) * (e.v + 20) / max(e.v, 1)
      if gapAt <= sightT * e.v + 3 * (e.v + 20) then sFrom = e.s end
    end
    if sFrom and e.s >= sFrom and e.s <= m.s + 30 then
      local vf = vAtS(free, e.s)
      out.lo = min(out.lo, e.v)
      if vf then
        out.free = min(out.free, vf)
        if e.v / vf < out.ratio then out.ratio, out.s = e.v / vf, e.s end
      end
    end
  end
  out.sFrom = sFrom
  return out
end

local function meetFastCheck(label, o, minRatio)
  local r = meetFast(o)
  local free = meetFast({first = o.first})
  local m = r.meets[o.id]
  T.eq(r.hit, nil, label .. ": no contact")
  T.ok(m ~= nil, label .. ": met it: " .. trail(r.game))
  if not m then return r end
  local cmp = meetFastCompare(r, free, o.id)
  io.write(string.format("vown lane L3 %s: met at %.2f m/s (lat %.2f, body gap %.2f m); from s %.0f to 30 m past it "
    .. "the least speed %.2f, the run without it %.2f (%.0f %%), the least ratio at one place %.3f at s %.0f (the "
    .. "meeting at s %.0f); meetBodyGap %.2f .. %.2f, the least lane cap %s, lane_slow %d, guard brakes %d, "
    .. "meet_cap events %d\n", label, m.v, m.lat, m.gap, cmp.sFrom or -1, cmp.lo, cmp.free, 100 * cmp.lo / cmp.free,
    cmp.ratio, cmp.s or -1, m.s, r.gapLo or -1, r.gapHi or -1, tostring(r.capLo), r.slow, r.brakes, #r.mcaps))
  T.eq(m.line, "lane", label .. ": the lane at the meeting")
  minRatio = minRatio or 0.95
  T.ok(cmp.lo >= minRatio * cmp.free, string.format("%s: the least speed %.2f >= %.0f %% of the run without it %.2f",
    label, cmp.lo, 100 * minRatio, cmp.free))
  T.ok(cmp.ratio >= minRatio, string.format("%s: the speed at every place >= %.0f %% of the run without it: %.3f at "
    .. "s %.0f", label, 100 * minRatio, cmp.ratio, cmp.s or -1))
  T.eq(r.slow, 0, label .. ": no lane_slow for it")
  if o.ramp then
    local VEH = vown(r.game).debugVeh()
    local sty = VEH.STYLE.fearless
    local cap = r.caps[o.id]
    T.ok(cap and cap.gap >= sty.meetFreeGap and cap.gap < sty.meetFreeGapHi, label .. ": cap on the upper ramp")
    T.near(cap.v, VEH.meetCapV(cap.gap, sty, sty.narrowMeet), 1e-9, label .. ": upper ramp's cap")
    T.ok(r.mcaps[#r.mcaps] and r.mcaps[#r.mcaps].free, label .. ": the cap was released")
  else
    T.eq(r.capLo, nil, label .. ": no meeting cap for it")
    T.eq(#r.mcaps, 0, label .. ": no meet_cap event for it")
  end
  T.eq(r.brakes, 0, label .. ": no guard brake")
  return r, cmp
end

T.test("vown lane L3: hw 3.3, own ~35 m/s in its lane, an oncoming truck 2.41 m holding its lane (d 1.67, 20 m/s) -> "
  .. "the upper ramp before the gap frees it, the speed >= 95 % of the run without it, no contact", function()
  meetFastCheck("truck 2.41", {id = 32440, wid = 2.41, len = 5.83, offset = 1.67, yaw = 0.05, ramp = true})
end)

T.test("vown lane L3: hw 3.3, own ~35 m/s in its lane, an oncoming van 2.21 m holding its lane (d 1.65, 20 m/s) -> "
  .. "no meeting cap, the speed >= 95 % of the run without it, no contact", function()
  meetFastCheck("van 2.21", {id = 31885, wid = 2.21, len = 5.37, offset = 1.65, yaw = 0.07})
end)

T.test("vown lane L3: VEH.meetCapV grades both ramps up to the free gap", function()
  local game = newGame({segments = {{len = 200}}})
  local VEH = vown(game).debugVeh()
  local sty = VEH.STYLE.fearless
  local nm = sty.narrowMeet
  local function near(a, b) return num(a) and abs(a - b) < 1e-9 end
  T.ok(near(VEH.meetCapV(0.25, sty, nm), 12), "0.25 m: narrowMeet")
  T.ok(near(VEH.meetCapV(0.3, sty, nm), 12), "at 2 narrowSpare: narrowMeet")
  T.ok(near(VEH.meetCapV(0.45, sty, nm), 21), "0.45 m: halfway up the first ramp")
  T.ok(near(VEH.meetCapV(0.6, sty, nm), 30), "0.6 m: meetFastV")
  T.ok(near(VEH.meetCapV(0.7, sty, nm), 55), "0.7 m: halfway up the second ramp")
  T.eq(VEH.meetCapV(0.8, sty, nm), nil, "at meetFreeGapHi: free")
  T.eq(VEH.meetCapV(0.85, sty, nm), nil, "0.85 m: free")
  T.ok(near(VEH.meetCapV(nil, sty, nm), nm), "no body gap (not holding its lane): narrowMeet")
  T.ok(near(VEH.meetCapV(0.45, {narrowSpare = sty.narrowSpare, meetFreeGap = sty.meetFreeGap}, nm), nm),
    "without meetFastV: narrowMeet")
end)

T.test("vown lane Q53: a higher meeting cap places the near end farther ahead", function()
  local game = newGame({segments = {{len = 700}}})
  startOwn(game)
  local VEH = vown(game).debugVeh()
  local v, vO, gap = 80, 25, 500
  local m = {class = "oncoming", gap = gap, vO = vO, ds = gap * v / (v + vO)}
  local a12, z12 = VEH.meetRange(m, 12, v)
  local a30, z30 = VEH.meetRange(m, 30, v)
  T.ok(abs((a30 - a12) - gap * (30 / (30 + vO) - 12 / (12 + vO))) < 1e-9, "near end at 30 m/s")
  T.eq(z30, z12, "far end stays at the current speed's meeting")
  T.eq(VEH.meetRange(m), a12, "default is narrowMeet")
  T.eq(VEH.meetRange(m, 3, v), a12, "floor is narrowMeet")
  T.eq(VEH.meetRange(m, 90, v), (VEH.meetRange(m, v, v)), "ceiling is the current speed")
end)

-- The truck's near side 0.25 m closer (d 1.42, still on its side of the divider) and the own body 0.3 m
-- wider: the bodies' gap ~0.45 m, between 2 narrowSpare and meetFreeGap.
T.test("vown lane L3: hw 3.3, an oncoming truck holding its lane ~0.45 m from the own body -> the graded cap "
  .. "(VEH.meetCapV of the gap), above narrowMeet, no contact", function()
  local id = 32441
  local r = meetFast({id = id, wid = 2.41, len = 5.83, offset = 1.42, yaw = 0.05, ownW = 2.4})
  local VEH = vown(r.game).debugVeh()
  local sty = VEH.STYLE.fearless
  local m = r.meets[id]
  T.eq(r.hit, nil, "no contact")
  T.ok(m ~= nil, "met it: " .. trail(r.game))
  if not m then return end
  local c = r.caps[id]
  io.write(string.format("vown lane L3 graded: met at %.2f m/s (lat %.2f, body gap %.2f m), meetBodyGap %.2f .. %.2f, "
    .. "the least cap %s at gap %s, meet_cap events %d, lane_slow %d, guard brakes %d\n", m.v, m.lat, m.gap,
    r.gapLo or -1, r.gapHi or -1, c and string.format("%.2f", c.v) or "nil",
    c and num(c.gap) and string.format("%.2f", c.gap) or "nil", #r.mcaps, r.slow, r.brakes))
  T.ok(c ~= nil, "a meeting cap")
  if not c then return end
  T.ok(num(c.gap) and c.gap >= 2 * sty.narrowSpare and c.gap < sty.meetFreeGap, string.format("its gap between 2 "
    .. "narrowSpare and meetFreeGap: %s", tostring(c.gap)))
  T.ok(abs(c.v - VEH.meetCapV(c.gap, sty, sty.narrowMeet)) < 1e-6, string.format("the cap is meetCapV of its gap: "
    .. "%.2f", c.v))
  T.ok(c.v > sty.narrowMeet + 1, string.format("above narrowMeet: %.2f", c.v))
  T.ok(m.cap and m.v <= m.cap + 0.5, string.format("met at %.2f m/s <= the cap in force %.2f + 0.5",
    m.v, m.cap or -1))
  T.ok(#r.mcaps >= 1, "logged meet_cap")
end)

-- The way in (log ge 266.27, 277.62): the car on the full road's line (no car met first) when the oncoming
-- truck comes into the lane sight. Until the lane's window is built the driving path is still the full
-- road's line (here at the road's centre; Earth's at dev -0.82): meetBodyGap read the bodies' gap on it (-0.73
-- m here, ~0.1 m in the log) and capped the meeting although the car meets it in its lane. No lane build: no
-- body gap. (The way in's own curve limit, line.lua's entry slope, costs up to ~9 % here: a separate package.)
T.test("vown lane L3: hw 3.3, the car on the full road's line when an oncoming truck holding its lane appears -> "
  .. "no meeting cap on the way into the lane, the speed >= 90 % of the run without it, no contact", function()
  local r = meetFastCheck("way in", {id = 32442, wid = 2.41, len = 5.83, offset = 1.67, yaw = 0.05, first = false,
    onFrame = function(_, st, rr)
      local lm = st and st.laneMeet
      if lm and lm.id == 32442 and not rr.devSeen and st.plan and num(st.plan.dev) then rr.devSeen = st.plan.dev end
    end}, 0.9)
  io.write(string.format("vown lane L3 way in: the plan's dev when the truck became the lane's meeting %s\n",
    tostring(r and r.devSeen)))
  T.ok(r and num(r.devSeen) and abs(r.devSeen) < 0.5, string.format("on the full road's line then: dev %s",
    tostring(r and r.devSeen)))
  T.ok(r and num(r.gapLo) and r.gapLo >= vown(r.game).debugVeh().STYLE.fearless.meetFreeGap, string.format("the "
    .. "body gap only on the lane's line: from %s m", tostring(r and r.gapLo)))
end)

local function shortSightRun(speed)
  local id, appear = 27582, 187
  local routeLen = 1800
  return run({segments = {{len = routeLen}}, hw = 3.3, lanes = "-+", speed = speed, ownW = 2.23, maxS = 7,
    setup = function(game)
      game.car.p.powerAccel, game.car.p.drag = FC.FAST.powerAccel, FC.FAST.drag
      local ray = game.venv.obj.castRayStatic
      game.venv.obj.castRayStatic = function(obj, origin, dir, len)
        -- Limit the forward sight rays over the flat road to the reveal distance.
        if abs(origin.z - 1.2) < 1e-6 and dir.y > 0.99 then return min(len, appear) end
        return ray(obj, origin, dir, len)
      end
    end,
    cars = function(_, back)
      return {{id = id, path = back, speed = 20, offset = 1.68, len = 5.13, wid = 2, gone = true}}
    end,
    onFrame = function(game, st, r, sOwn)
      r.t0 = r.t0 or game.t
      if not r.reveal and game.t - r.t0 >= 3 then
        r.reveal = {line = st.lineNow, d = r.latLog[#r.latLog].lat, speed = FC.speed(game.car)}
        FT.respawn(r.F, id, routeLen - sOwn - appear)
      end
      local m = st and st.laneMeet
      if speed == 72 and not r.entryGap and m and m.id == id and m.gap >= 35 and m.gap <= 50 then
        -- Put the measured pose back near the divider while keeping the solved lane path.
        local veh = vown(game).debugVeh()
        local k = {rx = 0.22, ry = game.car.y, z = 0, fx = 0, fy = 1, u = FC.speed(game.car)}
        local half = (st.dims.front + st.dims.rear + m.len) / 2
        local entering = st.laneEntry
        st.laneEntry = false
        r.plannedGap = veh.meetBodyGap(m, k, veh.style().narrowMeet, half)
        st.laneEntry = true
        r.entryGap = veh.meetBodyGap(m, k, veh.style().narrowMeet, half)
        st.laneEntry = entering
      end
    end})
end

T.test("vown lane sight gate: near 72 m/s, lane entry precedes an oncoming car revealed at 187 m", function()
  local r = shortSightRun(72)
  T.ok(r.reveal and r.reveal.speed >= 68, "still at high speed at reveal")
  T.eq(r.reveal.line, "lane", "the sight gate already holds the lane")
  T.ok(r.reveal.d > 2.23 / 2 + 2 / 2 - 1.68, "the bodies already have lateral clearance")
  local gate
  for _, e in ipairs(lineEvents(r.game, r.ev0)) do
    if e.rec.why == "sight_gate" then gate = e.rec break end
  end
  T.ok(gate and gate.gate > gate.clear, "the line event records insufficient clearance")
  T.ok(r.meets[27582] and not r.hit, r.hit or "passed the oncoming car without overlap")
  T.ok(r.plannedGap and r.plannedGap > 0, "the planned lane has clearance")
  T.ok(r.entryGap and r.entryGap < 0, "an unfinished return near the divider still predicts overlap")
end)

T.test("vown lane sight gate: at 25 m/s the same sight lets the car use the full line", function()
  local r = shortSightRun(25)
  T.ok(r.reveal and r.reveal.speed >= 25, "ordinary-speed run reached the reveal")
  T.eq(r.reveal.line, "full", "the available sight covers the return before traffic appears")
end)

-- 0.4.7 d2 fix 7 drives: the lane mode's empty corner (vown VEH.cornerClear,
-- VEH.cornerOpenOpts, path openCorners). A two-lane road (hw 3.5, lanes
-- "-+") north 150 m, a ~90 deg left turn at a junction node J (0, 150) (a
-- third link north), 250 m west. A left turn with right-hand traffic: the
-- turn's inside is the oncoming lane, so the open corner's line cuts it.
local JX, JY, JOUT = 0, 150, 151.11 -- JOUT: the out leg's centre y (the kink node's)
local OPEN_SEG = {{len = 150}, {r = 1, deg = 90}, {len = 250}}
local J_LB = 150 + math.pi / 2 + 250 -- the route's length
local function junctionSetup(g)
  local jn = g.names[31]
  g.mapNodes.jx = {pos = FW.vec3(0, 200, 0), radius = 3.5, links = {}}
  local e = {drivability = 1, oneWay = false, lanes = "-+", inNode = jn, outNode = "jx"}
  g.mapNodes[jn].links.jx, g.mapNodes.jx.links[jn] = e, e
end

-- How far a disc of radius pad at (x, y) lies beyond the road: the two
-- legs' rectangles (the in leg x within +-3.5 up to the out leg's far
-- edge; the out leg y within +-3.5 of JOUT, x up to 3.5).
local function overRoad(x, y, pad)
  local e1 = max(abs(x) + pad - 3.5, y + pad - (JOUT + 3.5), 0)
  local e2 = max(abs(y - JOUT) + pad - 3.5, x + pad - 3.5, 0)
  return min(e1, e2)
end

-- One drive of the junction turn: cars(game, back, Lb) as run's, close:
-- the corner kept shut (VEH.cornerClear false from the first frame on: the
-- windows after the first second) and no wait for it (VEH.cornerWaitStep
-- off: the lane line driven through, as before stop-047 L), segments
-- (default OPEN_SEG), waitK (VEH.CORNER_WAIT_K for this run), onFrame2(game,
-- st, r, sOwn, c). r.c:
-- inner (the least lateral, right-positive, of the car within 20 m of J),
-- out (the most a body corner went beyond the road), lineOut (the most a
-- driven window's line from the car on, the car's half-width around it,
-- went beyond the road from 10 m before J to 25 m after it), kMax (those
-- windows' |k| within 15 m of J, built before the car reached J), vMin (the car's least
-- speed from 30 m before J to 20 m after it), open (a window after the
-- first second had copen points), wins ({t, s, open} per driven window),
-- corners (the corner events' open values), lane (the lane mode seen),
-- guards (guard brakes), kLim (the car's kMax), waitT / waitS / waitMaxS /
-- goT (a stand within 35 m before J: its time, own s, the most own s
-- before the go, the go's time), openAfter (the first window with copen
-- points after the wait began).
local function cornerDrive(o)
  local c = {inner = huge, out = 0, lineOut = 0, kMax = 0, vMin = huge, open = false, corners = {}, lane = false,
    wins = {}}
  local route, rS
  local r = run({segments = o.segments or OPEN_SEG, hw = 3.5, lanes = "-+", speed = o.speed or 14,
    maxS = o.maxS or 45, setup = o.setup or junctionSetup, nodeZ = o.nodeZ, cars = o.cars,
    onFrame = function(g, st, rr, sOwn)
      if not route then
        route = routeLine(g)
        rS = arcs(route)
        local V = vown(g).debugVeh()
        if o.close then
          V.cornerClear = function() return false end
          V.cornerWaitStep = function() return false end
        end
        if o.waitK then V.CORNER_WAIT_K = o.waitK end
      end
      if not st then return end
      -- (the car's kMax, the lane line's k against it: VEH.cornerWaitStep)
      if num(st.G0) and g.car.y < JY - 2 then c.kLim = vown(g).debugVeh().CORNER_WAIT_K * st.G0 end
      -- (a wait before J: standing within 35 m before it; its go: > 1 m/s)
      local v = FC.speed(g.car)
      if not c.waitT and v < 0.3 and sOwn > JY - (o.waitFrom or 35) and sOwn < JY - 1 then c.waitT, c.waitS = g.t, sOwn end
      if c.waitT and not c.goT then
        c.waitMaxS = max(c.waitMaxS or sOwn, sOwn)
        if v > 1 then c.goT = g.t end
      end
      local e = rr.latLog[#rr.latLog]
      if st.lineNow == "lane" then c.lane = true end
      if sqrt((g.car.x - JX) ^ 2 + (g.car.y - JY) ^ 2) < 20 then c.inner = min(c.inner, e.lat) end
      if e.s > 120 and e.s < 170 then c.vMin = min(c.vMin, FC.speed(g.car)) end
      local b = ownBox(g)
      local ct, sn = cos(b.yaw), sin(b.yaw)
      for _, al in ipairs({b.hl, -b.hl}) do
        for _, sd in ipairs({b.hw, -b.hw}) do
          c.out = max(c.out, overRoad(b.x + al * ct - sd * sn, b.y + al * sn + sd * ct, 0))
        end
      end
      local p = st.path
      if p and p.pts and p ~= c.lastPath then
        c.lastPath = p
        local any = false
        -- (the line from the car on: a window's first points behind the car
        -- may lie off the road, GE's cut extends the car's leg backwards)
        local iCar, dCar = 1, huge
        for iq, q in ipairs(p.pts) do
          local d = (q.x - g.car.x) ^ 2 + (q.y - g.car.y) ^ 2
          if d < dCar then iCar, dCar = iq, d end
        end
        for iq, q in ipairs(p.pts) do
          if q.copen then any = true end
          local qs = onRoute(route, rS, q.x, q.y)
          if qs > JY - 10 and qs < JY + 25 and iq >= iCar then
            c.lineOut = max(c.lineOut, overRoad(q.x, q.y, OWN_HW))
          end
          if g.car.y < JY - 2 and sqrt((q.x - JX) ^ 2 + (q.y - JY) ^ 2) < 15 then
            c.kMax = max(c.kMax, abs(q.k or 0))
          end
        end
        if any and g.t > 1 then c.open = true end
        if any and c.waitT and not c.openAfter then c.openAfter = g.t end
        c.wins[#c.wins + 1] = {t = g.t, s = sOwn, open = any}
        -- (the window's id and its corners' raw s, for the corner events' win)
        c.seqS = c.seqS or {}
        c.seqS[st.seq] = c.seqS[st.seq] or {}
        for _, cr in ipairs(p.corners or {}) do table.insert(c.seqS[st.seq], cr.sA) end
      end
      if o.onFrame2 then o.onFrame2(g, st, rr, sOwn, c) end
    end})
  -- (a corner event whose win is a driven window's id without that corner: c.badWin)
  c.badWin, c.winChecked = 0, 0
  for _, m in ipairs(r.game.msgs) do
    if m.kind == "corner" then
      local f = m.fields or m
      c.corners[#c.corners + 1] = f.open == true
      local list = c.seqS and c.seqS[f.win]
      if list and num(f.s) then
        c.winChecked = c.winChecked + 1
        local hit = false
        for _, sA in ipairs(list) do if math.abs(sA - f.s) < 0.02 then hit = true end end
        if not hit then c.badWin = c.badWin + 1 end
      end
    end
  end
  c.guards = #guardBrakes(r.game, r.ev0)
  r.c = c
  return r
end

local function cornerTxt(label, r)
  local c = r.c
  local nOpen = 0
  for _, v in ipairs(c.corners) do if v then nOpen = nOpen + 1 end end
  local s = string.format("%s: inner lat %.2f, body beyond the road %.2f m, line %.2f m, k max %.3f, v min %.2f, "
    .. "copen %s, corner events %d (%d open), lane %s, guard brakes %d, hit %s", label, c.inner, c.out, c.lineOut,
    c.kMax, c.vMin, tostring(c.open), #c.corners, nOpen, tostring(c.lane), c.guards, tostring(r.hit))
  io.write("vown lane corner: " .. s .. "\n")
  return s
end

-- A lead car ahead in the own lane (the lane mode on) and no oncoming or
-- crossing car: nothing can reach the corner.
local function leadCar(game)
  return {id = 701, path = routeLine(game), s0 = 60, speed = 11, offset = 1.75, len = 4.5, wid = 1.9}
end

-- The fake car runs wide out of this kink in every mode (its tracking: the
-- full mode's drive of the same turn without traffic, unchanged by fix 7,
-- has its body ~0.7 m beyond the out leg's outer edge); the line itself
-- stays on the road. The body's excess is held to the full mode's + 0.15.
T.test("vown lane corner 1: an empty junction turn, a lead car (the lane mode) -> the open span, a wider line than "
  .. "the lane's, on the road, no contact, no guard brake, not slower", function()
  local ro = cornerDrive({cars = function(g) return {leadCar(g)} end})
  local rc = cornerDrive({cars = function(g) return {leadCar(g)} end, close = true})
  local rf = cornerDrive({cars = function() return {} end})
  local so, sc, sf = cornerTxt("open", ro), cornerTxt("closed", rc), cornerTxt("full (no traffic)", rf)
  for _, x in ipairs({{ro, so}, {rc, sc}}) do
    local r, s = x[1], x[2]
    T.eq(r.hit, nil, "no contact: " .. s)
    T.ok(r.c.lane, "the lane mode: " .. s)
    T.ok(r.ended and msg(r.game, "parked", "arrived"), "arrived: " .. trail(r.game))
    T.eq(r.c.guards, 0, "no guard brake: " .. s)
    T.ok(r.c.lineOut <= 0.01, "the line on the road: " .. s)
  end
  T.ok(not rf.c.lane, "the full mode without traffic: " .. sf)
  T.ok(ro.c.open, "the open run's windows have copen points: " .. so)
  local anyOpen = false
  for _, v in ipairs(ro.c.corners) do anyOpen = anyOpen or v end
  T.ok(anyOpen, "a corner event with open: " .. so)
  T.ok(not rc.c.open, "the closed run: no copen: " .. sc)
  T.ok(ro.c.inner < rc.c.inner - 1, string.format("the open line cuts the inside: %.2f vs %.2f", ro.c.inner,
    rc.c.inner))
  T.ok(ro.c.kMax < rc.c.kMax * 0.6, string.format("a wider line: k max %.3f vs %.3f", ro.c.kMax, rc.c.kMax))
  T.ok(ro.c.vMin >= rc.c.vMin - 0.1, string.format("driven at least as fast: %.2f vs %.2f", ro.c.vMin, rc.c.vMin))
  T.ok(ro.c.out <= rf.c.out + 0.15, string.format("the body within the full mode's tracking: %.2f vs %.2f m",
    ro.c.out, rf.c.out))
  T.ok(ro.c.out < rc.c.out, string.format("and less wide than the lane's line: %.2f vs %.2f m", ro.c.out, rc.c.out))
  -- (Codex review m3) a corner event carries its own window's id
  T.ok(ro.c.winChecked > 0 and ro.c.badWin == 0, string.format("corner events' win: %d of %d not their window's",
    ro.c.badWin, ro.c.winChecked))
end)

-- The windows' open state while car id is tracked (st.traffic.tracks) and
-- before the meeting: {n, open} (the driven windows built then; open: how
-- many had copen points).
local function openWhileTracked(id)
  return function(g, st, rr, _, c)
    local T2 = st.traffic and st.traffic.tracks
    local w = c.wins[#c.wins]
    if T2 and T2[id] and not rr.meets[id] and w and w ~= c.seenWin then
      c.seenWin = w
      c.tracked = c.tracked or {n = 0, open = 0, t0 = g.t}
      c.tracked.n = c.tracked.n + 1
      if w.open then c.tracked.open = c.tracked.open + 1 end
    end
  end
end

T.test("vown lane corner 2: an oncoming car reaching the junction with the own car -> the lane bounds, no contact",
  function()
  -- (at 8 m/s from 90 m past J: at J about when the own car is)
  local r = cornerDrive({cars = function(_, back)
      return {{id = 702, path = back, s0 = J_LB - 150 - 90, speed = 8, offset = 1.75, len = 4.5, wid = 1.9}}
    end, onFrame2 = openWhileTracked(702)})
  local s = cornerTxt("oncoming in reach", r)
  local m, tr = r.meets[702], r.c.tracked
  T.eq(r.hit, nil, "no contact: " .. s)
  T.ok(m ~= nil, "met it: " .. trail(r.game))
  T.ok(tr and tr.n > 0, "windows built while it was tracked")
  if not (m and tr) then return end
  io.write(string.format("vown lane corner: met at s %.1f (J %d), lat %.2f, side gap %.2f m, v %.2f; %d windows "
    .. "while tracked, %d open\n", m.s, JY, m.lat, m.gap, m.v, tr.n, tr.open))
  T.eq(tr.open, 0, "no window with an open corner while it was tracked: " .. s)
  T.ok(m.lat > 0.5, string.format("the own lane at the meeting: lat %.2f", m.lat))
  T.ok(m.gap > 0.5, string.format("side gap %.2f m", m.gap))
  T.ok(r.c.lineOut <= 0.01, "the line on the road: " .. s)
end)

-- The lead car (the lane mode, the corner open) and an oncoming car that
-- appears (fake_traffic respawn) 45 m past J at 10 m/s as the own car is
-- 25 m before J, its window open; close: as cornerDrive's.
local function lateOncoming(close)
  local spawnAt = 125
  return cornerDrive({close = close, cars = function(g, back)
      return {leadCar(g), {id = 703, path = back, s0 = 0, speed = 10, offset = 1.75, len = 4.5, wid = 1.9, gone = true}}
    end,
    onFrame2 = function(g, _, rr, sOwn, c)
      if not rr.spawned and sOwn >= spawnAt then
        local w = c.wins[#c.wins]
        rr.spawned, c.spawnT, c.spawnOpen = true, g.t, w and w.open
        FT.respawn(rr.F, 703, J_LB - 150 - 45)
      end
      if c.spawnT and not c.closeT then
        local w = c.wins[#c.wins]
        if w and w.t > c.spawnT and not w.open then c.closeT, c.closeS = w.t, w.s end
      end
    end})
end

T.test("vown lane corner 3: an oncoming car appearing after the window was built open -> the next window closes "
  .. "the corner before the meeting, no contact, as if it had never been open", function()
  local r, rc = lateOncoming(false), lateOncoming(true)
  local s, sc = cornerTxt("late oncoming", r), cornerTxt("late oncoming, never open", rc)
  local c, m, mc = r.c, r.meets[703], rc.meets[703]
  T.eq(r.hit, nil, "no contact: " .. s)
  T.eq(rc.hit, nil, "no contact: " .. sc)
  T.ok(c.spawnT and c.spawnOpen, "the window was open when the car appeared")
  T.ok(m ~= nil and mc ~= nil, "met it: " .. trail(r.game))
  T.ok(c.closeT ~= nil, "a later window closed the corner")
  if not (m and mc and c.closeT) then return end
  io.write(string.format("vown lane corner: appeared at t %.2f, the corner closed at t %.2f (s %.1f, +%.2f s), met at "
    .. "t %.2f s %.1f, lat %.2f, side gap %.2f m, v %.2f; never open: met at t %.2f s %.1f, lat %.2f, side gap %.2f m, "
    .. "v %.2f\n", c.spawnT, c.closeT, c.closeS, c.closeT - c.spawnT, m.t, m.s, m.lat, m.gap, m.v, mc.t, mc.s, mc.lat,
    mc.gap, mc.v))
  T.ok(c.closeT < m.t, "closed before the meeting")
  T.ok(c.closeT - c.spawnT <= 0.6, string.format("closed within a window round: %.2f s", c.closeT - c.spawnT))
  T.ok(m.gap > 0.5, string.format("side gap %.2f m", m.gap))
  T.ok(m.gap >= mc.gap - 0.2, string.format("the side gap as the never-open run's: %.2f vs %.2f m", m.gap, mc.gap))
  -- (both runs brake for it with the guard: the oncoming car 45 m past J)
  T.ok(c.guards <= rc.c.guards + 1, string.format("guard brakes as the never-open run's: %d vs %d", c.guards,
    rc.c.guards))
  T.ok(c.lineOut <= 0.01, "the line on the road: " .. s)
end)

-- Codex review M1 of 0.4.7: a crossing car (on the junction's third link,
-- heading south towards J at 8 m/s, standing 9 m short of the out leg's
-- centre: tracked "crossing" at once, its prediction on the road within
-- traffic CROSS_T; at 5 m/s from 50 m it was "off") appearing 50 m north of J after the
-- window was built open (the own car 25 m before J, a lead ahead): the lane
-- key stays as it was, so the open span is re-checked at every observation
-- (VEH.cornerShut) and the window rebuilt at once, back in the own lane.
T.test("vown lane corner 4: a crossing car appearing after the window was built open -> rebuilt at the next "
  .. "observation, the line off the oncoming side, no contact", function()
  local spawnAt = 125
  local r = cornerDrive({cars = function(g)
      return {leadCar(g), {id = 704, path = {{0, 200, 0}, {0, 160, 0}}, s0 = 0, speed = 8, len = 4.5, wid = 1.9,
        gone = true}}
    end,
    onFrame2 = function(g, st, rr, sOwn, c)
      if not rr.spawned and sOwn >= spawnAt then
        local w = c.wins[#c.wins]
        rr.spawned, c.spawnT, c.spawnOpen = true, g.t, w and w.open
        FT.respawn(rr.F, 704, 0)
      end
      local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[704]
      if c.spawnT and tr and not c.seenT then c.seenT, c.seenClass = g.t, tr.class end
      -- (the line near J while it is a crossing car: it stops 9 m short of
      -- the out leg's centre, "off" then, and the corner may open again)
      if tr and tr.class == "crossing" and sqrt((g.car.x - JX) ^ 2 + (g.car.y - JY) ^ 2) < 20 then
        c.innerX = min(c.innerX or huge, rr.latLog[#rr.latLog].lat)
      end
      if c.spawnT and not c.closeT then
        local w = c.wins[#c.wins]
        if w and w.t > c.spawnT and not w.open then c.closeT, c.closeS = w.t, w.s end
      end
    end})
  local c = r.c
  local s = cornerTxt("late crossing", r)
  io.write(string.format("vown lane corner: crossing appeared at t %s, tracked at t %s as %s, the corner closed at t %s\n",
    tostring(c.spawnT), tostring(c.seenT), tostring(c.seenClass), tostring(c.closeT)))
  T.eq(r.hit, nil, "no contact: " .. s)
  T.ok(c.spawnT and c.spawnOpen, "the window was open when the car appeared")
  T.ok(c.seenT ~= nil and c.seenClass == "crossing", "tracked as crossing: " .. tostring(c.seenClass))
  T.ok(c.closeT ~= nil, "a rebuilt window closed the corner")
  if not (c.seenT and c.closeT) then return end
  T.ok(c.closeT - c.seenT <= 0.15, string.format("rebuilt at the next observation: %.2f s after it was tracked",
    c.closeT - c.seenT))
  T.ok(c.innerX ~= nil and c.innerX > -0.5, string.format("the line off the oncoming side at J while it crosses: "
    .. "inner lat %s", tostring(c.innerX)))
  T.ok(c.lineOut <= 0.01, "the line on the road: " .. s)
end)

-- stop-047 L (senior's option b): a closed corner whose lane line asks
-- more than the car's kMax (CORNER_WAIT_K * G0, the full mode's turn
-- records' TURN_K) is not driven: the car waits before the turn (the
-- profile's hard stop, VEH.cornerWaitStep) until VEH.cornerClear finds it
-- clear from standing (a launch profile), then takes the open corner. This
-- kink's closed lane line asks k 0.231 and the fake car steers ~0.232 at
-- full lock (5 m/s), but its default G0 0.265 puts TURN_K * G0 at 0.239: the
-- car's limit share CORNER_WAIT_K 0.8 here (kMax 0.212, round 3's 0.209),
-- so that the line is over it (the open corner's, k ~0.09, within it). A
-- sharper junction (110 deg) is no test: its open corner (k 0.265, no turn
-- record in the lane mode) is beyond the car too.
local WAIT_K = 0.8
T.test("vown lane corner 5: an oncoming car reaching the junction with the own car, the lane line over kMax -> the "
  .. "car waits before J, then turns after it on the open corner, no contact", function()
  local r = cornerDrive({waitK = WAIT_K, maxS = 60, cars = function(_, back)
      return {{id = 702, path = back, s0 = J_LB - 150 - 90, speed = 8, offset = 1.75, len = 4.5, wid = 1.9}}
    end})
  local rf = cornerDrive({cars = function() return {} end})
  local s = cornerTxt("oncoming in reach, the wait", r)
  local c, m = r.c, r.meets[702]
  io.write(string.format("vown lane corner: waited at t %s s %s (most s %s), went at t %s, met at t %s, open after "
    .. "the wait at t %s, kLim %s\n", tostring(c.waitT), tostring(c.waitS), tostring(c.waitMaxS), tostring(c.goT),
    tostring(m and m.t), tostring(c.openAfter), tostring(c.kLim)))
  T.eq(r.hit, nil, "no contact: " .. s)
  T.ok(num(c.kLim) and c.kMax > c.kLim, string.format("the closed lane line over kMax before J: %.3f vs %s", c.kMax,
    tostring(c.kLim)))
  T.ok(m ~= nil and c.waitT ~= nil and c.goT ~= nil, "waited before J and went: " .. trail(r.game))
  if not (m and c.waitT and c.goT) then return end
  T.ok(c.goT > m.t, string.format("went after the oncoming car passed: %.2f vs %.2f", c.goT, m.t))
  T.ok(c.goT - m.t <= 3, string.format("no needless wait after it: %.2f s", c.goT - m.t))
  T.ok(m.lat > 0.5, string.format("in the own lane at the meeting: lat %.2f", m.lat))
  T.ok(c.openAfter ~= nil, "the open corner after the wait")
  -- (from standing at the mouth the open arc's tangent point, ~11 m before
  -- J, lies behind the car: its line joins the arc sharper than the full
  -- mode's, 1.12 vs 0.69 m; the closed lane line's 2.95 m without the wait)
  -- (q160 fades the rear-axle slip angle out of the steering below 6 m/s; the launch from standing at the
  -- mouth now tracks 1.20 m instead of 1.12 m off the line, so the margin is 0.6 m, was 0.5 m)
  T.ok(c.out <= rf.c.out + 0.6, string.format("the body within the full mode's tracking + 0.6: %.2f vs %.2f m",
    c.out, rf.c.out))
  T.ok(r.ended and msg(r.game, "parked", "arrived"), "arrived: " .. trail(r.game))
end)

T.test("vown lane corner 6: a steady oncoming stream through the junction, the lane line over kMax -> the car "
  .. "waits without creeping, goes once the gap comes, no contact", function()
  -- (six cars 35 m apart at 8 m/s, 4.4 s: the clearing time from standing
  -- + CORNER_CLEAR_T is ~7 s; behind the last one nothing)
  local ids = {}
  local r = cornerDrive({waitK = WAIT_K, maxS = 75, cars = function(_, back)
      local list = {}
      for i = 0, 5 do
        list[#list + 1] = {id = 710 + i, path = back, s0 = J_LB - 150 - 40 - 35 * i, speed = 8, offset = 1.75,
          len = 4.5, wid = 1.9}
        ids[#ids + 1] = 710 + i
      end
      return list
    end})
  local s = cornerTxt("oncoming stream", r)
  local c = r.c
  T.ok(num(c.kLim) and c.kMax > c.kLim, string.format("the closed lane line over kMax before J: %.3f vs %s", c.kMax,
    tostring(c.kLim)))
  local lastT, nMet = nil, 0
  for _, id in ipairs(ids) do
    local m = r.meets[id]
    if m then
      nMet = nMet + 1
      lastT = max(lastT or m.t, m.t)
      T.ok(m.lat > 0.5, string.format("car %d met in the own lane: lat %.2f", id, m.lat))
    end
  end
  io.write(string.format("vown lane corner: stream met %d, the last at t %s; waited at t %s s %s (most s %s), went "
    .. "at t %s\n", nMet, tostring(lastT), tostring(c.waitT), tostring(c.waitS), tostring(c.waitMaxS),
    tostring(c.goT)))
  T.eq(r.hit, nil, "no contact: " .. s)
  T.eq(nMet, #ids, "met the whole stream: " .. trail(r.game))
  T.ok(c.waitT ~= nil and c.goT ~= nil and lastT ~= nil, "waited before J and went")
  if not (c.waitT and c.goT and lastT) then return end
  T.ok(c.waitMaxS - c.waitS <= 0.5, string.format("no creeping while waiting: %.2f m", c.waitMaxS - c.waitS))
  T.ok(c.goT > lastT, string.format("went after the stream: %.2f vs the last car at %.2f", c.goT, lastT))
  T.ok(c.goT - lastT <= 3, string.format("went once the gap came: %.2f s after the last car", c.goT - lastT))
  T.ok(c.openAfter ~= nil, "the open corner after the wait")
  T.ok(r.ended and msg(r.game, "parked", "arrived"), "arrived: " .. trail(r.game))
end)

T.test("vown lane corner 7: a junction turn the lane line takes within kMax, an oncoming car in reach -> no wait",
  function()
  local r = cornerDrive({waitK = WAIT_K, segments = {{len = 150}, {r = 1, deg = 40}, {len = 250}},
    cars = function(_, back, Lb)
      return {{id = 721, path = back, s0 = Lb - 150 - 90, speed = 8, offset = 1.75, len = 4.5, wid = 1.9}}
    end})
  local s = cornerTxt("40 deg, oncoming in reach", r)
  local c = r.c
  T.eq(r.hit, nil, "no contact: " .. s)
  T.ok(r.meets[721] ~= nil, "met it: " .. trail(r.game))
  T.ok(num(c.kLim) and c.kMax > 0 and c.kMax < c.kLim, string.format("the lane line within kMax: %.3f vs %s",
    c.kMax, tostring(c.kLim)))
  T.eq(c.waitT, nil, "no wait before J: " .. s)
  T.ok(c.vMin > 3, string.format("not slowed to a stop: v min %.2f", c.vMin))
end)

-- stop-047 round 4 (Codex re-check of L). The wait's place by the car's
-- front (the own box's front on the route, at the first stand of the wait).
local function waitFront(r) return r.c.waitS and r.c.waitS + OWN_HL + OWN_OFF or nil end
local SEG110 = {{len = 150}, {r = 1, deg = 110}, {len = 250}}
local function oncomingIn(id)
  return function(_, back, Lb)
    return {{id = id, path = back, s0 = Lb - 150 - 90, speed = 8, offset = 1.75, len = 4.5, wid = 1.9}}
  end
end

-- L-C1: a 110 deg junction turn (default CORNER_WAIT_K), the oncoming car
-- of corner 5; a side road crossing the in leg 1.7 m before the computed
-- wait's front (the track's node there moved onto it, two links east and
-- west: a junction node of hw 3.5), and a crossing car on it from the east
-- at 8 m/s, appearing as the car first stands. The wait's place keeps the
-- whole body out of the side road's room, so the crossing car passes in
-- front of it.
T.test("vown lane corner 8: a side road just before the wait's place, a crossing car on it -> the car waits "
  .. "before the side road, no contact", function()
  local r0 = cornerDrive({segments = SEG110, maxS = 30, cars = oncomingIn(741)})
  local f0 = waitFront(r0)
  T.ok(f0 ~= nil, "the computed wait without the side road: " .. trail(r0.game))
  if not f0 then return end
  local sideY = f0 - 1.7
  local r = cornerDrive({segments = SEG110, maxS = 30,
    setup = function(g)
      junctionSetup(g)
      local jn = g.names[29]
      g.mapNodes[jn].pos.y = sideY
      for _, nm in ipairs({"sx", "sw"}) do
        g.mapNodes[nm] = {pos = FW.vec3(nm == "sx" and 40 or -40, sideY, 0), radius = 3.5, links = {}}
        local e = {drivability = 1, oneWay = false, lanes = "-+", inNode = jn, outNode = nm}
        g.mapNodes[jn].links[nm], g.mapNodes[nm].links[jn] = e, e
      end
    end,
    cars = function(g, back, Lb)
      local list = oncomingIn(741)(g, back, Lb)
      list[2] = {id = 742, path = {{22, sideY, 0}, {-40, sideY, 0}}, s0 = 0, speed = 8, len = 4.5, wid = 1.9,
        gone = true}
      return list
    end,
    onFrame2 = function(_, _, rr, _, c)
      if c.waitT and not rr.spawned then
        rr.spawned = true
        FT.respawn(rr.F, 742, 0)
      end
    end})
  local s = cornerTxt("side road before the wait", r)
  local f = waitFront(r)
  io.write(string.format("vown lane corner: 110 deg wait front %.2f without the side road; with it at y %.2f: front "
    .. "%s, went at %s\n", f0, sideY, tostring(f), tostring(r.c.goT)))
  T.eq(r.hit, nil, "no contact: " .. s)
  T.ok(f ~= nil, "waited: " .. trail(r.game))
  if not f then return end
  T.ok(f <= sideY - 3.5, string.format("the front out of the side road: %.2f vs its edge %.2f", f, sideY - 3.5))
end)

-- L-M1: a car standing in its own lane 22 m past J (class stopped, facing
-- the car) is beyond the open arc's reach: the wait's clearing is timed on
-- the arc the build opens (VEH.cornerReach), no endless wait.
T.test("vown lane corner 9: a car standing in its own lane 22 m past the junction -> no endless wait", function()
  local r = cornerDrive({waitK = WAIT_K, maxS = 45, cars = function(_, back, Lb)
      return {{id = 751, path = back, s0 = Lb - 150 - 22, speed = 0, offset = 1.75, len = 4.5, wid = 1.9}}
    end})
  local s = cornerTxt("standing past J", r)
  local c = r.c
  io.write(string.format("vown lane corner: standing past J: waited at t %s, went at t %s, open after at %s\n",
    tostring(c.waitT), tostring(c.goT), tostring(c.openAfter)))
  T.eq(r.hit, nil, "no contact: " .. s)
  T.ok(c.waitT == nil or c.goT ~= nil, "no endless wait: " .. trail(r.game))
  T.ok(c.waitT == nil or (c.goT - c.waitT) <= 2, string.format("no needless wait: %s s",
    tostring(c.goT and c.goT - c.waitT)))
  T.ok(r.ended and msg(r.game, "parked", "arrived"), "arrived: " .. trail(r.game))
end)

-- L-M2: corner 5's wait with a second car standing in the next (oncoming)
-- lane beside the waiting car, its centre ~2.66 m behind the car's centre:
-- it cannot reach the span from its direction of travel, so the wait ends
-- once the moving oncoming car has passed.
T.test("vown lane corner 10: a car standing beside the waiting car in the next lane -> the wait ends after the "
  .. "moving oncoming car", function()
  local r = cornerDrive({waitK = WAIT_K, maxS = 60, cars = function(g, back, Lb)
      local list = oncomingIn(702)(g, back, Lb)
      list[2] = {id = 752, path = back, s0 = Lb - (140.73 - 2.66), speed = 0, offset = 1.75, len = 4.5, wid = 1.9}
      return list
    end,
    onFrame2 = function(_, st, rr, _, c)
      local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[752]
      if c.waitT and not c.dsAt and tr then c.dsAt, c.clsAt = tr.ds, tr.class end
    end})
  local s = cornerTxt("standing beside", r)
  local c, m = r.c, r.meets[702]
  io.write(string.format("vown lane corner: standing beside: ds %s (%s) at the wait at t %s, met the moving car at "
    .. "t %s, went at t %s\n", tostring(c.dsAt), tostring(c.clsAt), tostring(c.waitT), tostring(m and m.t),
    tostring(c.goT)))
  T.eq(r.hit, nil, "no contact: " .. s)
  T.ok(c.waitT ~= nil and m ~= nil and c.goT ~= nil, "waited and went: " .. trail(r.game))
  if not (c.waitT and m and c.goT) then return end
  T.ok(num(c.dsAt) and c.dsAt < 0, string.format("beside, behind the centre: ds %s", tostring(c.dsAt)))
  T.ok(c.goT - m.t <= 3, string.format("went after the moving car: %.2f s", c.goT - m.t))
  T.ok(r.ended and msg(r.game, "parked", "arrived"), "arrived: " .. trail(r.game))
end)

-- L-M3: another corner's open flag (a far span, open, put into every
-- window the wait checks) does not block the waited corner's
-- rebuild: at the step of its "go" the window is rebuilt for it, and the
-- car goes on the open line. (During the wait only the wait's own rebuild,
-- VEH.laneRebuild right after VEH.cornerWaitStep asked for it, may build the
-- corner open: every other build's VEH.cornerOpenOpts is off then, so the
-- line opens through that rebuild alone.)
T.test("vown lane corner 11: another corner built open during the wait -> the waited corner opens on its go",
  function()
  local r = cornerDrive({waitK = WAIT_K, maxS = 60, cars = oncomingIn(702),
    onFrame2 = function(g, st, _, _, c)
      local V = vown(g).debugVeh()
      if not c.wrapped then
        c.wrapped = true
        local origO, origR, inR, pend = V.cornerOpenOpts, V.laneRebuild, false, false
        V.cornerOpenOpts = function(...)
          if vown(g).debugState().cornerWait and not inR then return end
          return origO(...)
        end
        V.laneRebuild = function(...)
          inR, pend = pend, false
          local a2, b2, c2 = origR(...)
          inR = false
          return a2, b2, c2
        end
        local orig = V.cornerWaitStep
        V.cornerWaitStep = function(...)
          local s1 = vown(g).debugState()
          local w1 = s1.win
          if s1.cornerWait and w1 and w1.fake == nil then
            w1.fake = true
            w1.corners = w1.corners or {}
            table.insert(w1.corners, {open = true, sA = -200, sB = -180})
          end
          local res = orig(...)
          pend = res == true
          local s2 = vown(g).debugState()
          local w = s2.cornerWait
          if w and w.go and not c.goSeen then
            local open = false
            for _, q in ipairs(s2.win and s2.win.pts or {}) do open = open or q.copen == true end
            c.goSeen, c.goRebuild, c.goOpen = true, res == true, open
          end
          return res
        end
      end
    end})
  local s = cornerTxt("another open corner", r)
  local c = r.c
  io.write(string.format("vown lane corner: another open corner: waited at t %s, go seen %s (rebuild %s, open %s), "
    .. "went at t %s, open after at %s\n", tostring(c.waitT), tostring(c.goSeen), tostring(c.goRebuild),
    tostring(c.goOpen), tostring(c.goT), tostring(c.openAfter)))
  T.eq(r.hit, nil, "no contact: " .. s)
  T.ok(c.waitT ~= nil and c.goSeen and c.goT ~= nil, "waited, go: " .. trail(r.game))
  if not (c.waitT and c.goT) then return end
  T.ok(c.goRebuild, "rebuilt for the waited corner at its go")
  T.ok(c.openAfter ~= nil and c.openAfter <= c.goT + 1, string.format("the open line on the go: %s vs went %.2f",
    tostring(c.openAfter), c.goT))
end)

-- L-M4: the clearing time from standing, low grip (static friction 0.35)
-- on a ~14 % climb to J: an oncoming
-- car arriving 0.5 s after the flat launch model's clearing + CORNER_CLEAR_T
-- (VEH.launchTime) keeps the corner closed: the wait's clearing (st.cornerWait
-- set, from v 0, 25 m before J) is the drive profile's own with the climb.
T.test("vown lane corner 12: the clearing from standing on a ~14 % climb -> a car the flat launch model lets "
  .. "through keeps the corner closed", function()
  local zJ = 0.14 * 50
  local res = {}
  local r = cornerDrive({waitK = WAIT_K, maxS = 30, cars = oncomingIn(702),
    nodeZ = function(_, y) return 0.14 * max(0, min(y, 150) - 100) end,
    setup = function(g)
      junctionSetup(g)
      g.mapNodes.jx.pos.z = zJ
    end,
    onFrame2 = function(g, st, _, sOwn, c)
      if not res.mu then
        res.mu = true
        g.venv.obj.getStaticFrictionCoef = function() return 0.35 end
      end
      if sOwn > JY - 25 and not res.done and st.dims and st.prof and st.traffic and st.traffic.tracks then
        res.done = true
        local V = vown(g).debugVeh()
        local len = st.dims.front + st.dims.rear
        local dZ = 20
        res.tL = V.launchTime(dZ + len, 0)
        local arr = res.tL + V.CORNER_CLEAR_T + 0.5
        local T2 = st.traffic.tracks
        local saved = {}
        for id, tr in pairs(T2) do saved[id] = tr end
        for id in pairs(saved) do T2[id] = nil end
        T2[-9] = {class = "oncoming", ds = dZ + 2.25 + 8 * arr, speed = 8, cosPsi = -1, len = 4.5}
        local cw = st.cornerWait
        st.cornerWait = cw or {x = 0, y = 0, t0 = g.t}
        res.clear, res.id, res.tC = V.cornerClear(dZ, 0)
        st.cornerWait = cw
        T2[-9] = nil
        for id, tr in pairs(saved) do T2[id] = tr end
      end
    end})
  io.write(string.format("vown lane corner: 14 %% climb: launch %s s, the wait's clearing %s s (+ the margin), "
    .. "clear %s\n", tostring(res.tL), tostring(res.tC), tostring(res.clear)))
  T.ok(res.done, "near J on the climb: " .. trail(r.game))
  T.eq(res.clear, false, "the corner kept closed")
end)

-- L-m1: the waited corner by its node and its legs: the same corner, one
-- 4 m aside and 8 m higher, one with other legs.
T.test("vown lane corner 13: the waited corner's identity -> a bend 4 m aside and 8 m higher is another corner",
  function()
  local g = newGame({segments = {{len = 100}}})
  local V = vown(g).debugVeh()
  local cr = {p1x = 0, p1y = 150, p1z = 2, d1x = 0, d1y = 1, d2x = -1, d2y = 0}
  local w = V.cornerKey(cr, 0)
  T.ok(V.cornerSame(w, cr), "the same corner")
  T.ok(V.cornerSame(w, {p1x = 1, p1y = 150.5, p1z = 2.5, d1x = 0, d1y = 1, d2x = -1, d2y = 0}), "the same, re-sampled")
  T.ok(not V.cornerSame(w, {p1x = 4, p1y = 150, p1z = 10, d1x = 0, d1y = 1, d2x = -1, d2y = 0}),
    "4 m aside and 8 m higher: another")
  T.ok(not V.cornerSame(w, {p1x = 0, p1y = 150, p1z = 2, d1x = 0, d1y = 1, d2x = 1, d2y = 0}), "other legs: another")
end)

-- stop-047 round 4b (Codex re-check of round 4).
-- N-M1: the lane corner arc's tracking margin (VEH.cornerArc's trackAt
-- floored at CW_MARGIN m) drops to the run's own as the car first stands in
-- corner 5's wait: the arc's span grows (the conflict room's end dZs ->
-- dZb). A car standing facing the car in its own lane past J appears with
-- its nearest edge between the two. The wait times its corner on the same
-- current span as the build: no "go" while the build would keep the corner
-- closed, the go once that car has left (no endless wait).
local CW_MARGIN = 1.2
T.test("vown lane corner 14: the tracking margin drops during the wait, a car standing in the grown room -> no go "
  .. "while the build keeps the corner closed, the go once it leaves", function()
  local res = {}
  local r = cornerDrive({waitK = WAIT_K, maxS = 70, cars = function(g, back, Lb)
      local list = oncomingIn(702)(g, back, Lb)
      list[2] = {id = 753, path = back, s0 = 0, speed = 0, offset = 1.75, len = 4.5, wid = 1.9, gone = true}
      res.Lb = Lb
      return list
    end,
    onFrame2 = function(g, st, rr, sOwn, c)
      local V = vown(g).debugVeh()
      if not res.wrapped then
        res.wrapped = true
        -- (no new window for 1.5 s after the margin drops: the driven
        -- window's spans were found with the old margin)
        local M, origSet = vown(g), vown(g).setPath
        M.setPath = function(...)
          if res.restore and g.t < res.restore + 1.5 then return nil end
          return origSet(...)
        end
        -- (the wait's own place on the raw route: its call without a trackAt)
        local oR = V.cornerReach
        V.cornerReach = function(src, cr, carS, trackAt)
          if trackAt == nil then res.waitCarS = carS end
          return oR(src, cr, carS, trackAt)
        end
        local orig = V.cornerArc
        V.cornerArc = function(trackAt, lane)
          if lane and not (res.restore or res.raw) then return orig(function() return CW_MARGIN end, lane) end
          return orig(trackAt, lane)
        end
      end
      -- (at the wait: the two rooms; the standing car within the margin's room)
      if c.waitT and not res.dZs and st.win and st.win.srcPts then
        local src = st.win.srcPts
        local mk = require("fearless/path").widthMarks(src)
        local cr = mk and mk.corners[1]
        local carS = res.waitCarS
        if cr and carS then
          local old = src.cwSpans
          src.cwSpans = nil
          res.dZs = V.cornerReach(src, cr, carS, function() return CW_MARGIN end)
          src.cwSpans = nil
          res.raw = true
          res.dZb = V.cornerReach(src, cr, carS, V.trackAtFn(true))
          res.raw = nil
          src.cwSpans = old
          res.sAt = sOwn
          FT.respawn(rr.F, 753, res.Lb - (sOwn + res.dZs - 3 + 2.25))
        end
      end
      -- (the first window adopted 1 s after the moving car passed: the margin
      -- drops and the standing car stands between the two rooms' ends)
      local m = rr.meets[702]
      local src = st.win and st.win.srcPts
      if m and res.dZs and not res.restore and g.t > m.t + 1 and src and src ~= res.lastSrc and res.lastSrc then
        res.restore = g.t
        res.dsWant = (res.dZs + res.dZb) / 2 + 2.25
        FT.respawn(rr.F, 753, res.Lb - (res.sAt + res.dsWant))
      end
      res.lastSrc = src
      local tr = st.traffic and st.traffic.tracks and st.traffic.tracks[753]
      if res.restore and tr and not res.dsAt and g.t > res.restore + 0.2 then res.dsAt, res.cls = tr.ds, tr.class end
      if res.restore and not res.leaveT and g.t > res.restore + 3 then
        res.leaveT = g.t
        FT.remove(rr.F, 753)
      end
    end})
  local s = cornerTxt("margin drops", r)
  local c, m = r.c, r.meets[702]
  io.write(string.format("vown lane corner: margin drops: room end %s -> %s m, the standing car's ds %s (want %s, "
    .. "%s), met 702 at t %s, it left at t %s, went at t %s\n", tostring(res.dZs), tostring(res.dZb),
    tostring(res.dsAt), tostring(res.dsWant), tostring(res.cls), tostring(m and m.t), tostring(res.leaveT),
    tostring(c.goT)))
  T.eq(r.hit, nil, "no contact: " .. s)
  T.ok(num(res.dZs) and num(res.dZb) and res.dZb > res.dZs + 1, "the room grew")
  T.ok(c.waitT ~= nil and m ~= nil and res.leaveT ~= nil, "waited, met, the standing car left: " .. trail(r.game))
  T.ok(num(res.dsAt) and res.dsAt - 2.25 > res.dZs and res.dsAt - 2.25 < res.dZb, string.format("its nearest edge "
    .. "between the rooms' ends: %s", tostring(res.dsAt and res.dsAt - 2.25)))
  if not (c.waitT and m and res.leaveT) then return end
  T.ok(c.goT ~= nil and c.goT >= res.leaveT, string.format("no go while it stood in the room: went %s, it left %.2f",
    tostring(c.goT), res.leaveT))
  T.ok(c.goT ~= nil and c.goT - res.leaveT <= 3, "the go once it left (no endless wait)")
  T.ok(r.ended and msg(r.game, "parked", "arrived"), "arrived: " .. trail(r.game))
end)

-- N-C1: corner 8 with a side road joining the in leg at ~14 deg: its
-- junction node 1.7 m before the computed wait's front, the side road
-- leaving it backwards on the car's own side (its centre line under the
-- own lane ~7 m back) and a west link across the route; a crossing car
-- drives the side road into the junction and across, appearing as the car
-- first stands. The wait's place keeps the whole body out of the oblique
-- leg's real room (not moved onto its line): no contact.
local SIDE_DEG = 14
T.test("vown lane corner 15: a side road joining at ~14 deg before the wait's place, a crossing car on it -> no "
  .. "contact", function()
  local r0 = cornerDrive({segments = SEG110, maxS = 30, cars = oncomingIn(741)})
  local f0 = waitFront(r0)
  T.ok(f0 ~= nil, "the computed wait without the side road: " .. trail(r0.game))
  if not f0 then return end
  local sideY = f0 - 1.7
  local ux, uy = math.sin(math.rad(SIDE_DEG)), -math.cos(math.rad(SIDE_DEG))
  local sx, sy = 40 * ux, sideY + 40 * uy
  local r = cornerDrive({segments = SEG110, maxS = 30, waitFrom = 60,
    setup = function(g)
      junctionSetup(g)
      local jn = g.names[29]
      g.mapNodes[jn].pos.y = sideY
      for _, nm in ipairs({"sx", "sw"}) do
        g.mapNodes[nm] = {pos = nm == "sx" and FW.vec3(sx, sy, 0) or FW.vec3(-40, sideY, 0), radius = 3.5, links = {}}
        local e = {drivability = 1, oneWay = false, lanes = "-+", inNode = jn, outNode = nm}
        g.mapNodes[jn].links[nm], g.mapNodes[nm].links[jn] = e, e
      end
    end,
    cars = function(g, back, Lb)
      local list = oncomingIn(741)(g, back, Lb)
      list[2] = {id = 743, path = {{sx, sy, 0}, {0, sideY, 0}, {-40, sideY, 0}}, s0 = 0, speed = 8, len = 4.5,
        wid = 1.9, gone = true}
      return list
    end,
    onFrame2 = function(g, _, rr, _, c)
      if c.waitT and not rr.spawned then
        rr.spawned = true
        rr.waitX = g.car.x
        FT.respawn(rr.F, 743, 0)
      end
    end})
  local s = cornerTxt("side road at 14 deg before the wait", r)
  local f = waitFront(r)
  io.write(string.format("vown lane corner: 110 deg wait front %.2f without the side road; with it at %d deg, node y "
    .. "%.2f: front %s, went at %s\n", f0, SIDE_DEG, sideY, tostring(f), tostring(r.c.goT)))
  T.eq(r.hit, nil, "no contact: " .. s)
  T.ok(f ~= nil and num(r.waitX), "waited: " .. trail(r.game))
  if not (f and num(r.waitX)) then return end
  -- (the body's front corners off the side road's centre line by its hw at least)
  local dMin = huge
  for _, sd in ipairs({-OWN_HW, OWN_HW}) do
    dMin = min(dMin, abs((r.waitX + sd) * uy - (f - sideY) * ux))
  end
  T.ok(dMin >= 3.5, string.format("the front out of the side road: %.2f m off its centre line", dMin))
end)

-- P-C1: corner 15 with a second junction 0.30 m past the first (the next
-- route node, a perpendicular link east), both thinned out of the window's
-- points (the node before them 0.5 m back): and the first junction's legs (the 14 deg side road)
-- must survive beside the second's. The crossing car on the side road: no
-- contact; the front out of the side road.
T.test("vown lane corner 16: two side-road junctions 0.30 m apart (14 deg and perpendicular), a crossing car on the "
  .. "oblique one -> no contact", function()
  local r0 = cornerDrive({segments = SEG110, maxS = 30, cars = oncomingIn(741)})
  local f0 = waitFront(r0)
  T.ok(f0 ~= nil, "the computed wait without the side roads: " .. trail(r0.game))
  if not f0 then return end
  local sideY = f0 - 1.7
  local ux, uy = math.sin(math.rad(SIDE_DEG)), -math.cos(math.rad(SIDE_DEG))
  local sx, sy = 40 * ux, sideY + 40 * uy
  local r = cornerDrive({segments = SEG110, maxS = 30, waitFrom = 60,
    setup = function(g)
      junctionSetup(g)
      -- (nodes 28, 29, 30 at sideY - 0.5, sideY, sideY + 0.3: both junctions
      -- within MIN_SPACING of the kept node 28, thinned into a later point)
      local j1, j2 = g.names[29], g.names[30]
      g.mapNodes[g.names[28]].pos.y = sideY - 0.5
      g.mapNodes[j1].pos.y, g.mapNodes[j2].pos.y = sideY, sideY + 0.3
      local function link(jn, nm, x, y)
        g.mapNodes[nm] = {pos = FW.vec3(x, y, 0), radius = 3.5, links = {}}
        local e = {drivability = 1, oneWay = false, lanes = "-+", inNode = jn, outNode = nm}
        g.mapNodes[jn].links[nm], g.mapNodes[nm].links[jn] = e, e
      end
      link(j1, "sx", sx, sy)
      link(j1, "sw", -40, sideY)
      link(j2, "se", 40, sideY + 0.3)
      FW.setGpsRoute(g, g.names)
    end,
    cars = function(g, back, Lb)
      local list = oncomingIn(741)(g, back, Lb)
      list[2] = {id = 743, path = {{sx, sy, 0}, {0, sideY, 0}, {-40, sideY, 0}}, s0 = 0, speed = 8, len = 4.5,
        wid = 1.9, gone = true}
      return list
    end,
    onFrame2 = function(g, _, rr, _, c)
      if c.waitT and not rr.spawned then
        rr.spawned = true
        rr.waitX = g.car.x
        FT.respawn(rr.F, 743, 0)
      end
    end})
  local s = cornerTxt("two junctions 0.30 m apart", r)
  local f = waitFront(r)
  io.write(string.format("vown lane corner: two junctions 0.30 m apart at y %.2f: front %s (without them %.2f), went "
    .. "at %s\n", sideY, tostring(f), f0, tostring(r.c.goT)))
  T.eq(r.hit, nil, "no contact: " .. s)
  T.ok(f ~= nil and num(r.waitX), "waited: " .. trail(r.game))
  if not (f and num(r.waitX)) then return end
  local dMin = huge
  for _, sd in ipairs({-OWN_HW, OWN_HW}) do
    dMin = min(dMin, abs((r.waitX + sd) * uy - (f - sideY) * ux))
  end
  T.ok(dMin >= 3.5, string.format("the front out of the side road: %.2f m off its centre line", dMin))
end)

-- P-m1: the corner wait's span cache (VEH.cornerSpan, src.cwKey) drops on
-- an edge-mark update that keeps the map's record count: at the wait, an ok
-- record turned bad by a merge (EDGE.record into it: map.n the same) gives
-- a new key, and the spans are computed again.
T.test("vown lane corner 17: an edge-mark merge with the same record count drops the corner span cache", function()
  local res = {}
  cornerDrive({segments = SEG110, maxS = 30, cars = oncomingIn(741),
    onFrame2 = function(g, st, _, _, c)
      if not (c.waitT and not res.done and st.win and st.win.srcPts and st.edgeMap) then return end
      res.done = true
      local V = vown(g).debugVeh()
      local src = st.win.srcPts
      local mk = require("fearless/path").widthMarks(src)
      local cr = mk and mk.corners[1]
      local map, rec = st.edgeMap, nil
      for _, list in pairs(map.cells) do
        for _, r in ipairs(list) do if r.ok and not rec then rec = r end end
      end
      if not (cr and rec) then return end
      V.cornerSpan(src, cr)
      res.key0, res.n0, res.spans0 = src.cwKey, map.n, src.cwSpans
      require("fearless/edge").record(map, rec.x, rec.y, rec.nx, rec.ny, false, "kerb", 0, 1, nil, rec.z)
      res.n1, res.bad = map.n, not rec.ok
      V.cornerSpan(src, cr)
      res.key1, res.spans1 = src.cwKey, src.cwSpans
    end})
  T.ok(res.key0 ~= nil, "the span cached at the wait")
  if not res.key0 then return end
  T.ok(res.bad and res.n1 == res.n0, "the merge turned the record bad, the count kept: " .. tostring(res.n1) .. " / "
    .. tostring(res.n0))
  T.ok(res.key1 ~= res.key0, "a new cache key: " .. tostring(res.key1))
  T.ok(res.spans1 ~= res.spans0 or res.spans1 == false, "the spans computed again")
end)

-- 0.4.8 N2 item 2 (drive 3, 30.11. 18:50:09): a 6.4 m two-way road (3.2 m lanes, left-hand traffic), the own car at
-- 23 m/s in its lane, an oncoming car from 143 m at 15.5 m/s in its own lane: meet judged the lane 3.2 m against
-- need 2.92 (wide), yet narrow_stop was made with room 0 (14 blocked samples, need 2.32) and held 1.41 s, braking the
-- car from 23.7 to 21.3 m/s for nothing. A lane that fits the car beside an oncoming car in its own lane is no
-- narrow stop: none made, no braking under ~18 m/s, the meeting in the lane, no contact.
do
  T.test("vown lane N2: a 6.4 m two-way road, an oncoming car in its lane from 143 m -> no narrow stop, no braking, "
    .. "met in the lane", function()
    local made, vLo = {}, nil
    local r = run({segments = {{len = 1200}}, hw = 3.2, lanes = "-+", rhd = true, speed = 23, maxS = 14, ownW = 2.02,
      cars = function(_, back, Lb)
        return {{id = 631, path = back, s0 = Lb - 180, speed = 15.5, offset = -1.6, len = 4.6, wid = 1.95}}
      end,
      onFrame = function(g, _, rr)
        if g.t > 1 and not rr.meets[631] then
          local v = FC.speed(g.car)
          vLo = vLo and min(vLo, v) or v
        end
      end})
    for _, e in ipairs(events(r.game, "narrow_stop", r.ev0)) do
      if e.rec.phase == "made" then made[#made + 1] = string.format("room %s blk %s rs %s rb %s ex %s", tostring(e.rec.room),
        tostring(e.rec.blk), tostring(e.rec.rs), tostring(e.rec.rb), tostring(e.rec.ex)) end
    end
    local m = r.meets[631]
    io.write(string.format("vown lane N2: narrow stops %d (%s), least speed before the meeting %.2f, met %s at %.2f "
      .. "m/s gap %.2f\n", #made, table.concat(made, "; "), vLo or -1, tostring(m ~= nil), m and m.v or -1,
      m and m.gap or -1))
    T.eq(r.hit, nil, "no contact")
    T.ok(m ~= nil, "met it")
    T.eq(#made, 0, "no narrow stop made: " .. table.concat(made, "; "))
    T.ok(vLo and vLo >= 18, "no braking for it: " .. tostring(vLo))
  end)
end

