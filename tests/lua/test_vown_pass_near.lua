-- The near side's pass over the shoulder (q124c, docs/briefs/q124b_hookup.md): fearless_main with the real vehicle
-- side on the fake car and scripted cars. A slower car ahead on a two-way road whose oncoming lane is blocked all
-- the time is passed on the near side over the surveyed paved shoulder (fearless/shoulder plans it; the pass record
-- carries it as mode "near"), held on its line, returned to the lane; any contact between the bodies fails a test.
local T = require("testlib")
local FC = require("fake_car")
local FT = require("fake_traffic")
local H = require("ge_drive")
local vown, newGame, step, events, trail, startOwn =
  H.vown, H.newGame, H.step, H.events, H.trail, H.startOwn

local abs, min, max, cos, sin, sqrt, huge = math.abs, math.min, math.max, math.cos, math.sin, math.sqrt, math.huge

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
local function sideGap(own, b)
  local fx, fy = cos(b.yaw), sin(b.yaw)
  if abs((own.x - b.x) * fx + (own.y - b.y) * fy) > own.hl + b.hl then return nil end
  local lo, hi = huge, -huge
  for _, q in ipairs(corners(own)) do
    local l = (q[1] - b.x) * fy - (q[2] - b.y) * fx
    lo, hi = min(lo, l), max(hi, l)
  end
  return max(lo - b.hw, -hi - b.hw)
end
local function laneTrack(g)
  local names = g.names
  for i = 1, #names - 1 do
    local a, b = names[i], names[i + 1]
    local edge = {drivability = 1, oneWay = false, lanes = "-+", inNode = a, outNode = b}
    g.mapNodes[a].links[b], g.mapNodes[b].links[a] = edge, edge
  end
end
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
local function passes(game, from, phase, why)
  local out = {}
  for _, e in ipairs(events(game, "pass", from)) do
    if (phase == nil or e.rec.phase == phase) and (why == nil or e.rec.why == why) then out[#out + 1] = e.rec end
  end
  return out
end

-- o = {hw, paved (m of paved ground beyond hw, default 3), v0, vL, lead = {gap, wid}, onc = {first, every, n} (a
-- stream of oncoming cars in the left lane), cars (more fake_traffic cars), rhd (left-hand traffic: the own lane is
-- the left one, the near side the left, everything mirrored), blind (function(game) -> true: the traffic picture is
-- missing, getObjects returns nothing), maxS, onFrame, until, shoulder (q136: m of flat grass
-- beyond hw that GE's shoulder extents carry, beside paved = 0: the material's own proof ends at hw)}
local function run(o)
  local hw = o.hw or 3.3
  local sg = o.rhd and -1 or 1 -- (the own lane's side of the centre line: +1 right)
  local game = newGame({segments = {{len = 3000}}, car = {speed = o.v0 or 25, world = o.world, x = sg * hw / 2}, setup = function(g)
    laneTrack(g)
    if o.rhd then g.genv.map.getRoadRules = function() return {rightHandDrive = true} end end
    for _, n in pairs(g.mapNodes) do n.radius = hw end
  end})
  rawset(game.venv, "HighPerfTimer", function()
    local t0 = os.clock()
    return {stop = function() return (os.clock() - t0) * 1000 end}
  end)
  -- the paved shoulder: GE's material extents (none in the fake world) as the survey's proof
  local paved = o.paved == nil and 3 or o.paved
  local MX = game.venv.require("fearless/matext")
  MX.unpack = function(pts)
    for _, p in ipairs(pts) do
      if type(p) == "table" and p.hw and p.hwGiven ~= false then
        -- (paved: a number, or a function of the point: the ground changing while the car drives)
        local pv = type(paved) == "function" and paved(p) or paved
        p.mxL = pv and p.hw + pv or nil
        p.mxR = pv and p.hw + pv or nil
      end
    end
    return pts
  end
  if o.shoulder then
    MX.unpackShoulder = function(pts)
      for _, p in ipairs(pts) do
        if type(p) == "table" and p.hw and p.hwGiven ~= false then p.sxL, p.sxR = p.hw + o.shoulder, p.hw + o.shoulder end
      end
      return pts
    end
  end
  local line, back = routeLine(game), routeLine(game, true)
  local S = arcs(line)
  local cars = {}
  local lead = o.lead or {}
  local c = {id = 601, path = line, s0 = lead.gap or 80, speed = o.vL or 12, offset = sg * hw / 2, len = 4.5, wid = lead.wid or 1.9}
  cars[1] = c
  if o.onc then
    for i = 1, o.onc.n or 12 do
      cars[#cars + 1] = {id = 700 + i, path = back, s0 = S[#S] - (o.onc.first or 150) - (i - 1) * (o.onc.every or 90),
        speed = o.onc.v or 20, offset = sg * hw / 2, len = 4.5, wid = 1.9}
    end
  end
  for _, x in ipairs(o.cars and o.cars(line, back, S[#S]) or {}) do cars[#cars + 1] = x end
  local F = FT.install(game, cars, {rhd = o.rhd})
  if o.blind then
    local mm = game.venv.mapmgr
    local objects = mm.getObjects
    mm.getObjects = function() if o.blind(game) then return nil end return objects() end
  end
  local r = {game = game, F = F, lead = c, ev0 = #game.events + 1, gap = {}, maxX = -huge, vMax = 0, vSide = nil, vMin = huge}
  startOwn(game)
  r.t0 = game.t
  local t1 = game.t + (o.maxS or 40)
  while game.t < t1 do
    step(game)
    r.vMax = max(r.vMax, r.p0 and 0 or FC.speed(game.car))
    local own = ownBox(game)
    local ids = FT.touching(F, own)
    if #ids > 0 and not r.hit then r.hit = string.format("contact with %s at t %.2f", tostring(ids[1]), game.t) end
    local st = vown(game).debugState()
    if st then
      local ps = st.pass
      if ps and not r.p0 then r.p0 = {t = game.t, x = game.car.x, y = game.car.y, v = FC.speed(game.car)} end
      local lb = FT.boxes(F)[601]
      -- (until the own centre is 5 m past the passed car: the speed the pass is made at)
      if ps and lb and lb.y - game.car.y > -5 then r.vMin = min(r.vMin, FC.speed(game.car)) end
      if ps and ps.done and not r.p1 then r.p1 = {t = game.t, y = game.car.y} end
      -- (the least speed over the whole pass, from its start to its done)
      if ps and not r.p1 then r.vAll = min(r.vAll or huge, FC.speed(game.car)) end
    end
    local boxes = FT.boxes(F)
    for _, cc in ipairs(F.cars) do
      local b = not cc.gone and boxes[cc.id]
      local g = b and sideGap(own, b)
      if g then
        r.gap[cc.id] = min(r.gap[cc.id] or huge, g)
        if cc.id == 601 then r.vSide = r.vSide or FC.speed(game.car) end
      end
    end
    for _, q in ipairs(corners(own)) do r.maxX = max(r.maxX, sg * q[1] - hw) end -- body beyond the paved road's edge
    if o.onFrame then o.onFrame(game, st, r) end
    if o["until"] and o["until"](game, st, r) then break end
  end
  return r
end

local function skips(r)
  local n, order = {}, {}
  for _, e in ipairs(events(r.game, "pass", r.ev0)) do
    local rec = e.rec
    if rec.phase == "skip" or rec.phase == "abort" or rec.phase == "back" then
      local k = rec.phase .. ":" .. tostring(rec.why) .. (rec.sub and ("/" .. tostring(rec.sub)) or "")
      if not n[k] then n[k] = 0 order[#order + 1] = k end
      n[k] = n[k] + 1
    end
  end
  for i, k in ipairs(order) do order[i] = k .. "x" .. n[k] end
  return table.concat(order, " ")
end

local function report(label, r)
  local s = passes(r.game, r.ev0, "start")[1]
  local d = passes(r.game, r.ev0, "done")[1]
  io.write(string.format("vown pass near %s: start %s at t %.2f (v %.1f), mode %s, done %s t %.2f, side gap %.2f m, "
    .. "speed beside %.1f, body beyond the edge at most %.2f m, aborts %d; %s\n", label, tostring(r.p0 ~= nil),
    r.p0 and r.p0.t - r.t0 or -1, r.p0 and r.p0.v or -1, tostring(s and s.mode), tostring(d ~= nil),
    d and d.t or -1, r.gap[601] or -1, r.vSide or -1, r.maxX, #passes(r.game, r.ev0, "abort"), skips(r)))
end

T.test("vown pass near: a slow car ahead, the oncoming lane busy, a paved shoulder -> passed on the near side, "
  .. "back in the lane, no contact", function()
  local r = run({vL = 8, v0 = 27, lead = {gap = 200}, onc = {first = 400}, maxS = 40,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 3 end})
  report("paved 3 m", r)
  local s = passes(r.game, r.ev0, "start")[1]
  T.eq(r.hit, nil, "no contact")
  T.ok(s ~= nil, "a pass started: " .. skips(r))
  T.eq(s and s.mode, "near", "mode near")
  T.ok(r.p1 ~= nil, "the pass done: " .. trail(r.game))
  T.eq(#passes(r.game, r.ev0, "abort"), 0, "no abort")
  T.ok(r.gap[601] and r.gap[601] >= 0.2, string.format("the side gap %.2f m", r.gap[601] or -1))
  T.ok(r.maxX <= 3.0, string.format("the body within the paved shoulder: %.2f m beyond the edge", r.maxX))
  -- the log rows the side's head is trained on
  T.eq(s and s.side, "near", "start row: side near")
  T.ok(s and s.uOut and s.vNeed and s.surplus and s.gapStart and s.tIn and s.tOut, "start row: the planner's numbers")
  local d = passes(r.game, r.ev0, "done")[1]
  T.ok(d and d.side == "near" and d.sideGap and d.sideGap > 0 and d.sideGap < 3, "done row: the least side gap " .. tostring(d and d.sideGap))
  T.ok(r.p0 and r.vMin >= 0.9 * r.vMax, string.format("the speed kept: %.1f of the approach's %.1f m/s (%.1f at the start)", r.vMin, r.vMax, r.p0 and r.p0.v or -1))
  T.ok(ownBox(r.game).x < 0.5 + 3.3 and ownBox(r.game).x > 0.8, string.format("back in the own lane: x %.2f", ownBox(r.game).x))
end)

T.test("vown pass near: from 34 m/s behind a 12 m/s car at 260 m, the oncoming lane busy -> passed on the shoulder", function()
  local r = run({vL = 12, v0 = 34, lead = {gap = 260}, onc = {first = 500}, maxS = 40,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 3 end})
  report("34 m/s", r)
  local s = passes(r.game, r.ev0, "start")[1]
  T.eq(r.hit, nil, "no contact")
  T.ok(s ~= nil, "a pass started: " .. skips(r))
  T.eq(s and s.mode, "near", "mode near")
  T.ok(r.p1 ~= nil, "the pass done: " .. trail(r.game))
  T.ok(r.p0 and r.vAll and r.vAll >= 0.9 * r.p0.v, string.format("the speed over the whole pass: least %.1f of the start's %.1f m/s", r.vAll or -1, r.p0 and r.p0.v or -1))
end)

T.test("vown pass near: from 40 m/s behind a 15 m/s car at 320 m, the oncoming lane busy -> passed on the shoulder, "
  .. "the speed kept", function()
  local r = run({vL = 15, v0 = 40, lead = {gap = 320}, onc = {first = 650}, maxS = 40,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 3 end})
  report("40 m/s", r)
  local s = passes(r.game, r.ev0, "start")[1]
  T.eq(r.hit, nil, "no contact")
  T.ok(s ~= nil, "a pass started: " .. skips(r))
  T.eq(s and s.mode, "near", "mode near")
  T.ok(r.p1 ~= nil, "the pass done: " .. trail(r.game))
  T.eq(#passes(r.game, r.ev0, "abort"), 0, "no abort")
  T.ok(r.gap[601] and r.gap[601] >= 0.2, string.format("the side gap %.2f m", r.gap[601] or -1))
  T.ok(r.p0 and r.vAll and r.vAll >= 0.9 * r.p0.v, string.format("the speed over the whole pass: least %.1f of the start's %.1f m/s", r.vAll or -1, r.p0 and r.p0.v or -1))
end)

T.test("vown pass near: a shoulder too narrow for the car -> no near pass, no contact", function()
  local r = run({vL = 8, v0 = 27, lead = {gap = 200}, onc = {first = 400}, paved = 1.2, maxS = 25})
  report("paved 1.2 m", r)
  local s = passes(r.game, r.ev0, "start")[1]
  T.eq(r.hit, nil, "no contact")
  T.ok(s == nil or s.mode ~= "near", "no near pass started: " .. skips(r))
  T.ok(r.maxX <= 1.3, string.format("the body stayed on the road and its 1.2 m: %.2f m beyond the edge", r.maxX))
end)

T.test("vown pass near: the paved shoulder ends before the way back would be done -> no near pass, no contact", function()
  -- (the window of a running pass is held, so a ground change under way never reaches it in this rig: the
  -- re-plan's abort (VEH.nearStep) is unit-covered by the planner's refusals, not driven here)
  local r = run({vL = 8, v0 = 27, lead = {gap = 200}, onc = {first = 400}, maxS = 25,
    paved = function(p) if p.y > 150 then return 0 end return 3 end})
  report("shoulder ends at 150 m", r)
  local s = passes(r.game, r.ev0, "start")[1]
  T.eq(r.hit, nil, "no contact")
  T.ok(s == nil or s.mode ~= "near", "no near pass started: " .. skips(r))
  T.ok(r.maxX <= 1.3, string.format("the body stayed on the road: %.2f m beyond the edge", r.maxX))
end)

-- ---------------------------------------------------------------------------------------------------------------
-- The review's fixes (left-hand traffic, drift, a missing picture, the lateral frame)

T.test("vown pass near: left-hand traffic, the mirror of the first case -> passed on the left shoulder, back in the lane, "
  .. "no contact", function()
  local r = run({rhd = true, vL = 8, v0 = 27, lead = {gap = 200}, onc = {first = 400}, maxS = 40,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 3 end})
  report("left-hand traffic", r)
  local s = passes(r.game, r.ev0, "start")[1]
  T.eq(r.hit, nil, "no contact")
  T.ok(s ~= nil, "a pass started: " .. skips(r))
  T.eq(s and s.mode, "near", "mode near")
  T.ok(r.p1 ~= nil, "the pass done: " .. trail(r.game))
  T.eq(#passes(r.game, r.ev0, "abort"), 0, "no abort")
  T.ok(r.gap[601] and r.gap[601] >= 0.2, string.format("the side gap %.2f m", r.gap[601] or -1))
  T.ok(r.maxX <= 3.0, string.format("the body within the paved shoulder: %.2f m beyond the edge", r.maxX))
  T.ok(r.p0 and r.vMin >= 0.9 * r.vMax, string.format("the speed kept: %.1f of the approach's %.1f m/s", r.vMin, r.vMax))
  T.ok(ownBox(r.game).x > -0.5 - 3.3 and ownBox(r.game).x < -0.8, string.format("back in the own lane: x %.2f", ownBox(r.game).x))
end)

-- The passed car moves towards the near side faster than the planner's drift limit once the pass is under way. The
-- committed check reads its sideways speed from its velocity (before: a field that no track has, always 0), so the
-- guard's skip for the passed car ends and the pass gives way: no contact whatever it does.
T.test("vown pass near: the passed car drifts towards the near side under way -> no contact", function()
  local r = run({vL = 8, v0 = 27, lead = {gap = 200}, onc = {first = 400}, maxS = 40,
    onFrame = function(game, st, rr)
      local ld, dt = rr.lead, rr.tPrev and game.t - rr.tPrev or 0
      rr.tPrev = game.t
      -- (the pass is committed and the car comes up to it: the drift starts 90 m before it)
      local lb = FT.boxes(rr.F)[601]
      if st and st.pass and lb and lb.y - game.car.y < 90 and not rr.d0 then rr.d0 = game.t end
      if rr.d0 and game.t - rr.d0 < 1.5 then
        ld.offset, ld.vlat = ld.offset + 1.0 * dt, 1.0
      else
        ld.vlat = 0
      end
    end,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 3 end})
  report("drifting lead", r)
  T.ok(r.p0 ~= nil, "a pass started: " .. skips(r))
  T.eq(r.hit, nil, "no contact")
  T.ok(r.gap[601] == nil or r.gap[601] >= 0, string.format("the side gap %.2f m", r.gap[601] or -1))
end)

-- No traffic picture (getObjects returns nothing) while the car is beside the passed one: whatever the abort
-- paths do, the side line is not given up beside it.
T.test("vown pass near: the traffic picture is missing while beside the passed car -> no contact", function()
  local rr_
  local r = run({vL = 8, v0 = 27, lead = {gap = 200}, onc = {first = 400}, maxS = 40,
    blind = function(g)
      local lb = rr_ and FT.boxes(rr_.F)[601]
      return lb ~= nil and lb.y - g.car.y < 25 and lb.y - g.car.y > -12
    end,
    onFrame = function(_, _, r) rr_ = r end,
    ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 3 or g.car.y > 700 end})
  report("blind beside the lead", r)
  T.ok(r.p0 ~= nil, "a pass started: " .. skips(r))
  T.eq(r.hit, nil, "no contact")
  T.ok(r.gap[601] == nil or r.gap[601] >= 0, string.format("the side gap %.2f m", r.gap[601] or -1))
end)

-- (q136) A flat grass shoulder beside a road whose paved part ends at hw: GE's shoulder extents (sx) give the room, the
-- plan is "level" ground. The 11.12. case (hw 3.8, the lead in its lane at d 1.9, grass beyond): the flat extent's
-- hw + 1.0 is 1 m short of what the pass needs, the shoulder's hw + 3.0 is enough.
T.test("vown pass near: a flat grass shoulder (sx) is room for the pass: hw 3.8, lead at d 1.9 -> near plan on level ground; "
  .. "without sx near_narrow (q136)", function()
  local function try(shoulder)
    return run({hw = 3.8, paved = 0, shoulder = shoulder, vL = 8, v0 = 27, lead = {gap = 200}, onc = {first = 400}, maxS = 40,
      onFrame = function(_, st, rr)
        local pn = st and st.pass and st.pass.plan and st.pass.plan.near
        if pn then rr.nearKind = pn.kind end
      end,
      ["until"] = function(g, _, rr) return rr.p1 ~= nil and g.t > rr.p1.t + 3 end})
  end
  local r = try(3.0)
  report("grass shoulder", r)
  local s = passes(r.game, r.ev0, "start")[1]
  T.eq(r.hit, nil, "no contact")
  T.ok(s ~= nil, "a pass started: " .. skips(r))
  T.eq(s and s.mode, "near", "mode near")
  T.eq(r.nearKind, "level", "the shoulder is level ground (its own lateral grip)")
  T.ok(r.p1 ~= nil, "the pass done: " .. trail(r.game))
  T.eq(#passes(r.game, r.ev0, "abort"), 0, "no abort")
  T.ok(r.maxX > 1.0 and r.maxX <= 3.0, string.format("the body went onto the grass, not beyond it: %.2f m beyond the edge", r.maxX))
  -- the same road without the shoulder extents: today's refusal, with the numbers of the q136 log
  local n = try(nil)
  report("no sx", n)
  T.eq(passes(n.game, n.ev0, "start")[1], nil, "no pass without sx")
  local skip
  for _, rec in ipairs(passes(n.game, n.ev0, "skip")) do
    if rec.side == "near" and rec.why == "near_narrow" then skip = rec break end
  end
  T.ok(skip ~= nil, "near_narrow: " .. skips(n))
  if skip then
    T.ok(skip.e and skip.eP and skip.need and skip.uCar, "the planner's numbers: e, eP, need, uCar")
    T.ok(skip.need > skip.e, string.format("the room %.2f is short of the need %.2f", skip.e or -1, skip.need or -1))
    T.near(skip.hw or -1, 3.8, 0.05, "hw")
    T.eq(skip.wide, false, "not widened")
    T.ok(skip.fR ~= nil and skip.fR <= 3.8 + 1.0 + 0.05, "the flat extent is hw + 1.0: " .. tostring(skip.fR))
    T.near(skip.mx or -1, 3.8, 0.05, "mx = hw")
    T.eq(skip.sx, nil, "no sx")
    T.ok(skip.rn and skip.rn > 0, "the room's sample count")
  end
end)

-- (q136) The shoulder extents are the car's: a rejected / missing smats leaves none (the pass room as today), and the
-- grass is not room for a pass when the survey proves a step beyond it.
T.test("vown pass near: the shoulder extents of a window without smats are none; setPath carries smats (q136)", function()
  local game = newGame({})
  startOwn(game)
  local MX = game.venv.require("fearless/matext")
  local pts = {}
  for i = 0, 5 do pts[#pts + 1] = {x = 0, y = 10 * i, z = 0, hw = 3.8, hwGiven = true, sxR = 9} end
  T.eq(MX.unpackShoulder(pts, nil), nil, "no smats: nil")
  T.eq(pts[2].sxR, nil, "no smats: the old window's extents are gone")
  T.eq(MX.unpackShoulder(pts, {6, 0, 6}), pts, "smats")
  T.near(pts[2].sxR, 3.8 + 6 * MX.STEP, 1e-6, "sxR from the runs")
  T.near(pts[2].sxL, 3.8, 1e-6, "sxL at hw")
end)

-- Unit: the planner's inputs on a window whose driving line is 1.75 m right of the raw road centre line, and the
-- sideways speed read on the path's normal.
T.test("vown pass near: nearInputs measures every lateral from the raw road centre line, vlat from the velocity", function()
  local game = newGame({})
  startOwn(game)
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  local P = game.venv.require("fearless/path")
  local keys = {"win", "traffic", "rhd", "edgeMap"}
  local saved = {}
  for _, key in ipairs(keys) do saved[key] = st[key] end
  local ok, err = pcall(function()
    local pts = {}
    for i = 0, 30 do pts[#pts + 1] = {x = 0, y = 10 * i, z = 0, hw = 5} end
    local win = P.build(pts, {smoothIter = 0, smoothZIter = 0})
    for _, p in ipairs(win.pts) do p.dev, p.hw = 1.75, 5 end
    local function tr(id, x, y, vx, vy, class)
      return {id = id, x = x, y = y, z = 0, vx = vx, vy = vy, speed = math.sqrt(vx * vx + vy * vy), cosPsi = 1, len = 4.5,
        wid = 1.9, t = st.t, class = class}
    end
    st.win, st.rhd, st.edgeMap = win, false, nil
    st.traffic = {tracks = {[601] = tr(601, 0.1, 60, 0.5, 8, "lead"), [602] = tr(602, 0, 100, 0, 8, "lead")}}
    local plan = {ids = {601}, sRet = 90, path = win, cars = {{id = 601, s = 60, d = 1.85, v = 8, hl = 2.25, hw = 0.95}}}
    local pw = P.project(win, 0, 10, nil, 0)
    for _, now in ipairs({false, true}) do
      local ego, cars, _, opts = V.nearInputs(plan, pw, 20, now)
      T.near(ego.lat, 1.75, 1e-6, "ego lat on the road's frame (now " .. tostring(now) .. ")")
      T.near(cars[1].lat, 1.85, 0.02, "the passed car's lat (now " .. tostring(now) .. ")")
      T.near(cars[1].vlat, 0.5, 0.02, "its sideways speed, right-positive (now " .. tostring(now) .. ")")
      T.near(opts.others[1].lat, 1.75, 0.02, "another car ahead: lat (now " .. tostring(now) .. ")")
    end
    -- a car that follows its lane through a bend reads about 0 (the path's normal, not the x axis)
    local arc = {}
    for i = 0, 40 do
      local a = i * 0.02
      arc[#arc + 1] = {x = 200 * (1 - math.cos(a)), y = 200 * math.sin(a), z = 0, hw = 5}
    end
    local bend = P.build(arc, {smoothIter = 0, smoothZIter = 0})
    local a = 0.4
    local x, y = 200 * (1 - math.cos(a)), 200 * math.sin(a)
    local follow = {vx = 15 * math.sin(a), vy = 15 * math.cos(a)}
    local pq = P.project(bend, x, y, nil, 0)
    T.near(V.nearVlat(follow, pq), 0, 0.2, "following the bend: ~0")
    local out = {vx = 15 * math.sin(a + 0.05), vy = 15 * math.cos(a + 0.05)}
    T.near(V.nearVlat(out, pq), 15 * math.sin(0.05), 0.2, "turned 0.05 rad out of the bend: sideways towards the right")
    -- the own line tilted 2 degrees off the road: the tracker's road direction (tr.pr) counts, not the line's
    local tilt = {tx = math.sin(0.035), ty = math.cos(0.035)}
    T.near(V.nearVlat({vx = 0, vy = 15, pr = {yaw = math.pi / 2}}, tilt), 0, 1e-6, "straight ahead on the road: 0")
    T.near(V.nearVlat({vx = 0.6, vy = 15, pr = {yaw = math.pi / 2}}, tilt), 0.6, 1e-6, "drifting right on the road")
  end)
  for _, key in ipairs(keys) do st[key] = saved[key] end
  if not ok then error(err, 0) end
end)

-- Unit: an abort beside a passed car keeps the line (no end), the speed capped below the car's; behind it and
-- ahead of it there is no such hold.
T.test("vown pass near: an abort beside the passed car keeps the side line and caps the speed below the car's", function()
  local game = newGame({})
  startOwn(game)
  local st, V = vown(game).debugState(), vown(game).debugVeh()
  local P = game.venv.require("fearless/path")
  local keys = {"pass", "path", "traffic", "passCaps", "hint"}
  local saved = {}
  for _, key in ipairs(keys) do saved[key] = st[key] end
  local ok, err = pcall(function()
    local pts = {}
    for i = 0, 30 do pts[#pts + 1] = {x = 0, y = 10 * i, z = 0, hw = 3.5} end
    st.path = P.build(pts, {smoothIter = 0, smoothZIter = 0})
    st.traffic = {tracks = {[601] = {id = 601, x = 0, y = 60, z = 0, vx = 0, vy = 8, speed = 8, cosPsi = 1, len = 4.5,
      wid = 1.9, t = st.t, class = "lead"}}}
    st.pass = {id = "pass:601", plan = {mode = "near", id = 601, ids = {601}}, t0 = st.t, crossed = false}
    local c = {send = function() end}
    st.hint = nil
    local res = V.passEnd(c, {rx = 0, ry = 58, rz = 0, u = 25}, "abort", "picture", {})
    T.eq(res, false, "the pass goes on")
    T.ok(st.pass ~= nil and st.pass.nearCap, "the pass stays, its cap set")
    T.near(st.pass and st.pass.nearCap[3] or -1, 5, 0.01, "the cap: the car's speed less NEAR_CAP_DV")
    T.eq(V.passEnd(c, {rx = 0, ry = 58, rz = 0, u = 25}, "back", "near_drift", {}), false, "nor does a way back behind")
    T.ok(st.pass ~= nil, "the pass stays")
    st.hint = nil
    T.eq(V.nearBeside(P.project(st.path, 0, 40, nil, 0)), nil, "behind it: no hold")
    T.eq(V.nearBeside(P.project(st.path, 0, 80, nil, 0)), nil, "ahead of it: no hold")
    T.near(V.nearBeside(P.project(st.path, 0, 58, nil, 0)) or -1, 8, 1e-6, "beside it: the car's speed")
  end)
  for _, key in ipairs(keys) do st[key] = saved[key] end
  if not ok then error(err, 0) end
end)
