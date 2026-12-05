-- A stale or failing traffic picture (0.4.4 P6, vown VEH.picStep / picCap):
-- never driven as an empty road. fearless_main with the real vehicle side
-- on the fake car and scripted cars (tests/lua/fake_traffic.lua); the
-- picture is broken by replacing mapmgr.getObjects with one that fails.
-- Any contact between the own body and another car's, checked every frame,
-- fails the test.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end
local T = require("testlib")
local FC = require("fake_car")
local FT = require("fake_traffic")
local H = require("ge_drive")
local SIM = require("sim")
local FW = require("fake_world")
local vown, newGame, events, trail, startOwn, geState = H.vown, H.newGame, H.events, H.trail, H.startOwn, H.geState

local min, max, cos, sin, sqrt, huge = math.min, math.max, math.cos, math.sin, math.sqrt, math.huge

-- The own body (fake_car: its centre 0.14 m behind the CG; see test_vown_lane).
local OWN_HL, OWN_HW, OWN_OFF = 2.3, 0.925, -0.14
local function ownBox(game)
  local c = game.car
  return {x = c.x + cos(c.th) * OWN_OFF, y = c.y + sin(c.th) * OWN_OFF, yaw = c.th, hl = OWN_HL, hw = OWN_HW}
end

-- Lane counts on every edge of the route (two-way).
local function laneTrack(g, lanes)
  local names = g.names
  for i = 1, #names - 1 do
    local a, b = names[i], names[i + 1]
    local edge = {drivability = 1, oneWay = false, lanes = lanes, inNode = a, outNode = b}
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

local function lineLen(line)
  local L = 0
  for i = 2, #line do L = L + sqrt((line[i][1] - line[i - 1][1]) ^ 2 + (line[i][2] - line[i - 1][2]) ^ 2) end
  return L
end

-- The picture's switch: mapmgr.getObjects replaced by one that fails while
-- r.broken(game) says so (the original otherwise).
local function breaker(r)
  return function(g)
    local mm = g.venv.mapmgr
    if mm and not r.mm then
      r.mm, r.get = mm, mm.getObjects
      rawset(g.venv, "mapmgr", {rules = mm.rules, getObjects = function()
        if r.broken(g) then
          r.fails = r.fails + 1
          r.failT = r.failT or g.t
          error("getObjects failed")
        end
        return r.get()
      end})
    end
  end
end

-- One scenario. o = {segments, hw, lanes, speed, maxS, cars(game, back, Lb), broken(game, r), ctx
-- (ctx.r = r once it exists: the cars' speed programs read it)}.
-- Returns r: hit, gapLo (the least centre distance to any car less both
-- half lengths: a bound, m), frames ({t, v}), fails.
local function run(o)
  local game = newGame({segments = o.segments, car = {speed = o.speed or 0},
    setup = function(g)
      if o.hw then for _, n in pairs(g.mapNodes) do n.radius = o.hw end end
      if o.lanes then laneTrack(g, o.lanes) end
    end})
  local back = routeLine(game, true)
  local F = FT.install(game, o.cars(game, back, lineLen(back)), {})
  local r = {game = game, F = F, ev0 = #game.events + 1, frames = {}, fails = 0, gapLo = huge, ft = {}}
  if o.ctx then o.ctx.r = r end
  r.broken = function(g) return o.broken(g, r) end
  local before = breaker(r)
  -- (o.noGet: mapmgr without getObjects from the start, no breaker)
  if o.noGet then
    game.venv.mapmgr.getObjects = nil
    before = nil
  end
  startOwn(game)
  r.t0 = game.t
  local t1 = game.t + (o.maxS or 30)
  while game.t < t1 do
    FW.trackGpsRoute(game)
    SIM.step(game, {beforeInput = before})
    local box = ownBox(game)
    local ids = FT.touching(F, box)
    if #ids > 0 and not r.hit then r.hit = string.format("contact with %s at t %.2f", tostring(ids[1]), game.t) end
    for _, b in pairs(FT.boxes(F)) do
      local d = sqrt((b.x - box.x) ^ 2 + (b.y - box.y) ^ 2) - b.hl - OWN_HL
      r.gapLo = min(r.gapLo, d)
    end
    local st = vown(game).debugState()
    r.ft[game.frame] = r.ft[game.frame] or game.t
    r.frames[#r.frames + 1] = {t = game.t, v = FC.speed(game.car), brk = st and st.lastBrk, pic = st and st.pic ~= nil}
    if o.onFrame then o.onFrame(game, st, r) end
    local gs = geState(game)
    if gs == "parked" or gs == "manual" then
      r.ended = gs
      break
    end
  end
  return r
end

local function picEvents(r)
  local out, txt = {}, {}
  for _, ev in ipairs(events(r.game, "pic_bad", r.ev0)) do
    local e = {rec = ev.rec, t = r.ft[ev.frame] or r.ft[(ev.frame or 0) + 1]}
    out[#out + 1] = e
    txt[#txt + 1] = string.format("%s(%s, age %s, cap %s) at %.2f", tostring(e.rec.phase), tostring(e.rec.why),
      tostring(e.rec.age), tostring(e.rec.cap), e.t or -1)
  end
  return out, table.concat(txt, " ")
end

local function firstEvent(r, phase)
  for _, e in ipairs(picEvents(r)) do if e.rec.phase == phase then return e end end
  return nil
end

-- The least and greatest own speed over [t0, t1].
local function speedRange(r, t0, t1)
  local lo, hi = huge, 0
  for _, f in ipairs(r.frames) do
    if f.t >= t0 and f.t <= t1 then lo, hi = min(lo, f.v), max(hi, f.v) end
  end
  return lo, hi
end

-- (a) ---------------------------------------------------------------------------------------------

-- A narrow two-way road (hw 2.8, lane counts), the own car at 15 m/s, an
-- oncoming 1.9 m car holding its lane (d 1.41) at 12 m/s 260 m ahead; the
-- picture fails for good once the cars are 150 m apart.
T.test("vown pic (a, tracked): the picture failing for good while an oncoming car approaches on a narrow road -> slowed "
  .. "and stopped, no contact", function()
  local r = run({segments = {{len = 900}}, hw = 2.8, lanes = "-+", speed = 15, maxS = 30,
    cars = function(_, back, Lb)
      return {{id = 801, path = back, s0 = Lb - 260, speed = 12, offset = 1.41, len = 4.5, wid = 1.9}}
    end,
    broken = function(_, rr) return rr.failT ~= nil or rr.gapLo < 150 end})
  local _, txt = picEvents(r)
  io.write(string.format("vown pic (a, tracked): failT %s, fails %d, least gap %.2f m, %s; pic_bad: %s\n",
    tostring(r.failT), r.fails, r.gapLo, tostring(r.hit), txt))
  T.eq(r.hit, nil, "no contact (least gap " .. string.format("%.2f", r.gapLo) .. " m)")
  local s, p = firstEvent(r, "start"), firstEvent(r, "stop")
  T.ok(s ~= nil and r.failT and s.t - r.failT >= 0.3 and s.t - r.failT <= 0.6,
    "the cap started 0.3-0.6 s after the failure: " .. txt)
  T.ok(p ~= nil, "the stop phase: " .. txt)
  T.eq(firstEvent(r, "end"), nil, "never released (the picture never came back)")
  -- slowed at a comfortable rate, then standing
  local tStop = nil
  for _, f in ipairs(r.frames) do
    if r.failT and f.t > r.failT and f.v < 0.3 then tStop = f.t break end
  end
  local vFail = r.failT and select(2, speedRange(r, r.failT - 0.05, r.failT + 0.05)) or 0
  local due = 0.4 + 2 + vFail / 2.5 + 1
  T.ok(tStop ~= nil and tStop - r.failT <= due, string.format("standing within %.1f s of the failure at %.1f m/s: %s",
    due, vFail, tostring(tStop and tStop - r.failT)))
  if tStop then
    local _, hi = speedRange(r, tStop + 0.5, huge)
    T.ok(hi < 0.3, string.format("held standing after: at most %.2f m/s", hi))
  end
end)

-- (a) the same before the oncoming car is in the picture: getObjects fails
-- from 1 s into the run with the oncoming car 500 m ahead (15 m/s, d 1.41),
-- so the own car never leaves the full road's line. The oncoming driver
-- stops (5 m/s^2) once the bodies are 40 m apart, as a driver does for a
-- car standing in the way; a car driven on into it is a contact.
T.test("vown pic (a): the picture failing for good before an oncoming car is seen on a narrow road -> stopped "
  .. "on the line it had, the oncoming car stops short of it, no contact", function()
  local ctx = {}
  local r = run({segments = {{len = 1200}}, hw = 2.8, lanes = "-+", speed = 15, maxS = 40, ctx = ctx,
    cars = function(_, back, Lb)
      local tb = nil
      local function speed(t)
        local rr = ctx.r
        if not tb and rr and rr.gapLo < 40 then tb = t end
        return tb and max(0, 15 - 5 * (t - tb)) or 15
      end
      return {{id = 802, path = back, s0 = Lb - 500, speed = speed, offset = 1.41, len = 4.5, wid = 1.9}}
    end,
    broken = function(g, rr) return g.t - rr.t0 >= 1 end})
  local _, txt = picEvents(r)
  io.write(string.format("vown pic (a) unseen: failT %s, least gap %.2f m, %s; pic_bad: %s\n",
    tostring(r.failT), r.gapLo, tostring(r.hit), txt))
  T.eq(r.hit, nil, string.format("no contact (least gap %.2f m)", r.gapLo))
  T.ok(firstEvent(r, "start") ~= nil and firstEvent(r, "stop") ~= nil, "capped, then the stop phase: " .. txt)
  local tStop = nil
  for _, f in ipairs(r.frames) do
    if r.failT and f.t > r.failT and f.v < 0.3 then tStop = f.t break end
  end
  T.ok(tStop ~= nil, "standing: " .. tostring(tStop and tStop - r.failT))
  if tStop then
    local _, hi = speedRange(r, tStop + 0.5, huge)
    T.ok(hi < 0.3, string.format("held standing after: at most %.2f m/s", hi))
  end
end)

-- (b) ---------------------------------------------------------------------------------------------

-- An empty two-way road at 20 m/s; one getObjects call fails at t 5.
T.test("vown pic (b): one missed sample at speed -> no cap, no brake", function()
  local r = run({segments = {{len = 1200}}, lanes = "-+", speed = 20, maxS = 12,
    cars = function() return {} end,
    broken = function(g, rr) return g.t - rr.t0 >= 5 and rr.fails == 0 end})
  local _, txt = picEvents(r)
  local lo0 = speedRange(r, r.t0 + 4, r.t0 + 4.9)
  local lo, _ = speedRange(r, r.t0 + 5, r.t0 + 7)
  local brk = 0
  for _, f in ipairs(r.frames) do
    if f.t >= r.t0 + 5 and f.t <= r.t0 + 7 and f.brk then brk = max(brk, f.brk) end
  end
  io.write(string.format("vown pic (b): fails %d at %s, v before %.2f, least after %.2f, brake %.2f; pic_bad: %s\n",
    r.fails, tostring(r.failT), lo0, lo, brk, txt))
  T.eq(r.fails, 1, "one failed sample")
  T.eq(#picEvents(r), 0, "no pic_bad: " .. txt)
  T.ok(lo >= lo0 - 0.3, string.format("no slowing: %.2f -> %.2f m/s", lo0, lo))
  T.ok(brk <= 0, string.format("no brake: %.2f", brk))
  T.eq(r.hit, nil, "no contact")
end)

-- (c) ---------------------------------------------------------------------------------------------

-- An empty two-way road from a standstill; the picture fails from 2 s to 5 s into the run (standing by then).
T.test("vown pic (c): the picture back after 3 s -> stopped meanwhile, resumes within 1 s of the hold's end",
  function()
  local r = run({segments = {{len = 1200}}, lanes = "-+", speed = 0, maxS = 16,
    cars = function() return {} end,
    broken = function(g, rr) return g.t - rr.t0 >= 2 and g.t - rr.t0 < 5 end})
  local _, txt = picEvents(r)
  local e = firstEvent(r, "end")
  local lo = speedRange(r, r.t0 + 2, r.t0 + 5.4)
  local _, vFail = speedRange(r, r.t0 + 1.9, r.t0 + 2)
  local tGo = nil
  if e then
    for _, f in ipairs(r.frames) do
      if f.t >= e.t and f.v > 1 then tGo = f.t break end
    end
  end
  T.ok(vFail > 2, string.format("moving when the picture failed: %.2f m/s", vFail))
  io.write(string.format("vown pic (c): %.2f m/s at the failure, least %.2f m/s while bad, end at %s, moving (> 1 m/s) at %s; pic_bad: %s\n",
    vFail, lo, tostring(e and e.t), tostring(tGo), txt))
  T.ok(firstEvent(r, "start") ~= nil and firstEvent(r, "stop") ~= nil, "capped, then the stop phase: " .. txt)
  T.ok(e ~= nil and e.t - r.t0 >= 5.45 and e.t - r.t0 <= 5.8, "released 0.5 s after the picture came back: " .. txt)
  T.ok(lo < 0.3, string.format("standing while bad: %.2f m/s", lo))
  T.ok(tGo ~= nil and e and tGo - e.t <= 1, string.format("moving within 1 s of the release: %s",
    tostring(tGo and e and tGo - e.t)))
  T.eq(r.hit, nil, "no contact")
  T.ok(r.ended == nil or r.ended == "parked", "the run went on: " .. trail(r.game))
end)

-- (d) ---------------------------------------------------------------------------------------------

-- 0.4.4 P6b item 1 (Codex review A of c8f9311): a pass over the oncoming
-- lane (a 2000 m straight, a lane each way, the own car at 20 m/s, a lead at
-- 15 m/s 80 m ahead); getObjects fails for good WHEN after the crossing, and
-- an oncoming 12 m truck (2.5 m wide, d 1.5) at 20 m/s comes in 430 m ahead
-- then (unseen: no picture). The base's cap braked the car beside the lead on the oncoming
-- lane (contact with the truck); the cap holds the speed while the body is
-- over the centre line, the line brings it back, the cap stops it there.
-- The lead's driver brakes (4 m/s^2) once the own car is back in the lane
-- ahead of it (a car slowing ahead: the scripted car would drive into it).
local function passCut(when, label)
  local Lb, fwd
  local ctx = {}
  local tb = nil
  local function leadV(t)
    local rr = ctx.r
    if not tb and rr and rr.home then tb = t end
    return tb and max(0, 15 - 4 * (t - tb)) or 15
  end
  local r = run({segments = {{len = 2000}}, lanes = "-+", speed = 20, maxS = 30, ctx = ctx,
    cars = function(game, back, L)
      Lb, fwd = L, routeLine(game)
      return {{id = 601, path = fwd, s0 = 80, speed = leadV, offset = 1.75, len = 4.5, wid = 1.9},
        {id = 602, path = back, s0 = 0, speed = 20, offset = 1.5, len = 12, wid = 2.5, gone = true}}
    end,
    onFrame = function(game, st, rr)
      local ps = st and st.pass
      if not rr.cut and ps and ps.crossed and game.t >= (ps.tCross or game.t) + when then
        rr.cut = {t = game.t, x = ownBox(game).x}
        FT.respawn(rr.F, 602, Lb - (game.car.y + 430))
      end
      if rr.cut and st then
        local x = ownBox(game).x
        rr.xLo = min(rr.xLo or huge, x)
        local b = FT.boxes(rr.F)[602]
        if b then rr.truck = {x = b.x, y = b.y, own = game.car.y, ox = x, v = FC.speed(game.car), t = game.t} end
        if x > 0.8 and rr.xLo < 0 and not rr.home then rr.home = {t = game.t, v = FC.speed(game.car)} end
      end
    end,
    broken = function(_, rr) return rr.cut ~= nil end})
  local _, txt = picEvents(r)
  io.write(string.format("vown pic (d) %s: cut at %s (x %.2f), back in the own lane at %s (%.2f m/s), least gap %.2f m, "
    .. "%s; pic_bad: %s\n", label, tostring(r.cut and r.cut.t), r.cut and r.cut.x or -9, tostring(r.home and r.home.t),
    r.home and r.home.v or -1, r.gapLo, tostring(r.hit), txt))
  local tk = r.truck or {}
  io.write(string.format("  end: truck y %s x %s, own y %s x %s v %s at %s\n", tostring(tk.y), tostring(tk.x),
    tostring(tk.own), tostring(tk.ox), tostring(tk.v), tostring(tk.t)))
  T.ok(r.cut ~= nil, label .. ": a pass crossed: " .. trail(r.game))
  T.eq(r.hit, nil, label .. ": no contact")
  T.ok(firstEvent(r, "over") ~= nil, label .. ": the cap held over the centre line: " .. txt)
  T.ok(r.home ~= nil, label .. ": back in the own lane")
  T.ok(firstEvent(r, "side") ~= nil and firstEvent(r, "stop") ~= nil, label .. ": then capped to a stop: " .. txt)
  local own = ownBox(r.game)
  T.ok(own.x - OWN_HW >= 0 and FC.speed(r.game.car) < 0.3, string.format("%s: standing with the whole body on its "
    .. "own side at the end: x %.2f, %.2f m/s", label, own.x, FC.speed(r.game.car)))
end

T.test("vown pic (d): the picture failing for good just after a pass's crossing, an unseen truck coming -> the "
  .. "speed held over the centre line, back in the own lane, stopped there, no contact (0.4.4 P6b 1)", function()
  passCut(0.3, "just after the crossing")
end)

T.test("vown pic (d): the picture failing for good 2 s into the crossed pass -> the same (0.4.4 P6b 1)", function()
  passCut(2, "2 s into it")
end)

-- (e) ---------------------------------------------------------------------------------------------

-- 0.4.4 P6b item 2 (Codex review A of c8f9311): mapmgr there but getObjects
-- missing from the run's start (before any faultless sample) read as a run
-- without traffic (T.noMap): the base drove into a standing car at 30.5 m/s.
-- A car standing in the own lane 300 m ahead, the own car at 25 m/s: a bad
-- picture from the start (capped and stopped), one "pic_bad" api record.
T.test("vown pic (e): getObjects missing from the run's start, a car standing 300 m ahead -> a bad picture, "
  .. "stopped, no contact, the missing API logged once (0.4.4 P6b 2)", function()
  local r = run({segments = {{len = 1200}}, lanes = "-+", speed = 25, maxS = 30, noGet = true,
    cars = function(game)
      return {{id = 803, path = routeLine(game), s0 = 300, speed = 0, offset = 1.75, len = 4.5, wid = 1.9}}
    end,
    broken = function() return false end})
  local ev, txt = picEvents(r)
  local api = 0
  for _, e in ipairs(ev) do if e.rec.phase == "api" then api = api + 1 end end
  local _, hi = speedRange(r, r.t0 + 12, huge)
  io.write(string.format("vown pic (e): least gap %.2f m, %s, at most %.2f m/s from 12 s; pic_bad: %s\n", r.gapLo,
    tostring(r.hit), hi, txt))
  T.eq(r.hit, nil, string.format("no contact (least gap %.2f m)", r.gapLo))
  T.eq(api, 1, "one api record: " .. txt)
  T.ok(firstEvent(r, "start") ~= nil and firstEvent(r, "stop") ~= nil, "capped, then the stop phase: " .. txt)
  T.ok(hi < 0.3, string.format("standing from 12 s: at most %.2f m/s", hi))
end)
