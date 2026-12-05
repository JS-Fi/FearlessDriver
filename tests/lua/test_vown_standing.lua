-- The fearless mode's standing car (0.4.3, docs/briefs/v0.4.3-fearless-standing.md; Earth log
-- 20261126_173830, the motorway play test: the own car stood 53 s behind a wreck with 8.6 m free beside
-- it and never passed on a 3-lane carriageway whose window had no lane counts): fearless_main with the
-- real vehicle side on the fake car, a wide road (node radius 6) without lane counts and scripted cars
-- (tests/lua/fake_traffic.lua). A car facing the own way that stands style.stuckWait in the own corridor
-- is gone round like a parked car (fearless/parked opts.stuckWait) once the pass had its chance; a slower
-- lead is passed without lane counts where the passing side fits (0.4.3 5f VEH.passFits). Any contact between the own body
-- and another car's, checked every frame, fails the test.
local T = require("testlib")
local FC = require("fake_car")
local FT = require("fake_traffic")
local H = require("ge_drive")
local STY = require("env").newEnv({}).require("fearless/style")
local vown, newGame, step, events, trail, startOwn, geState =
  H.vown, H.newGame, H.step, H.events, H.trail, H.startOwn, H.geState

local abs, min, max, cos, sin, huge = math.abs, math.min, math.max, math.cos, math.sin, math.huge

local STYLE = STY.fearless
-- The own body (fake_car: 2.16 m ahead of the CG, 2.44 m behind it): its centre 0.14 m behind the CG.
local OWN_HL, OWN_HW, OWN_OFF, OWN_FRONT = 2.3, 0.925, -0.14, 2.16
local function ownBox(game)
  local c = game.car
  return {x = c.x + cos(c.th) * OWN_OFF, y = c.y + sin(c.th) * OWN_OFF, yaw = c.th, hl = OWN_HL, hw = OWN_HW}
end

-- The side gap (m) between the own body and a car's on the north-south straight while they overlap along it.
local function sideGap(own, b)
  if abs(own.y - b.y) > own.hl + b.hl + 0.3 then return nil end
  local ext = abs(sin(own.yaw - math.pi / 2)) * own.hl + own.hw
  if b.x > own.x then return (b.x - b.hw) - (own.x + ext) end
  return (own.x - ext) - (b.x + b.hw)
end

local function routeLine(game, reversed)
  local out = {}
  for i = 1, #game.names do
    local p = game.mapNodes[game.names[reversed and #game.names + 1 - i or i]].pos
    out[#out + 1] = {p.x, p.y, p.z}
  end
  return out
end

local function passes(game, from, phase, why)
  local out = {}
  for _, e in ipairs(events(game, "pass", from)) do
    if (phase == nil or e.rec.phase == phase) and (why == nil or e.rec.why == why) then out[#out + 1] = e.rec end
  end
  return out
end

local function skipLine(game, from)
  local out, seen = {}, {}
  for _, e in ipairs(passes(game, from)) do
    local key = tostring(e.phase) .. ":" .. tostring(e.why) .. (e.sub and ("/" .. e.sub) or "")
      .. (e.mode and ("/" .. e.mode) or "")
    if not seen[key] then
      seen[key] = true
      out[#out + 1] = key
    end
  end
  return table.concat(out, " ")
end

-- One scenario on a straight (len m, node radius hw, no lane counts). o = {len, hw, speed, maxS, cars =
-- function(line, back, Lb), onFrame, until}. Returns r: contact, the least side gap per car, the least own
-- speed, the first parked probe of a standing car (pk), the first committed manoeuvre (rec: t, id), the
-- longest stop (stillMax, s below 0.3 m/s), the own x samples.
local function run(o)
  local game = newGame({segments = {{len = o.len or 2000}}, car = {speed = o.speed or 0, world = o.world, x = o.x, y = o.y},
    setup = function(g)
    for _, n in pairs(g.mapNodes) do n.radius = o.hw or 6 end
  end})
  rawset(game.venv, "HighPerfTimer", function()
    local t0 = os.clock()
    return {stop = function() return (os.clock() - t0) * 1000 end}
  end)
  local line, back = routeLine(game), routeLine(game, true)
  local Lb = (#line - 1) * 5
  local F = FT.install(game, o.cars(line, back, Lb))
  local r = {game = game, F = F, ev0 = #game.events + 1, gap = {}, vMin = huge, vehMs = 0, stillMax = 0}
  -- Let GE send the start option; a nil value models an older GE without it.
  rawset(game.genv, "fearless_tunestore", {values = function() return o.tune end})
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
      r.vehMs = max(r.vehMs, st.vehMs or 0)
      if st.pkObs and not r.pk then r.pk = {t = game.t - r.t0, id = st.pkObs.id, y = game.car.y} end
      local rec = st.ev and st.ev.rec
      if rec and not r.rec then r.rec = {t = game.t - r.t0, id = rec.id, y = game.car.y} end
    end
    local boxes = FT.boxes(F)
    for _, c in ipairs(F.cars) do
      local b = not c.gone and boxes[c.id]
      local g = b and sideGap(own, b)
      if g then r.gap[c.id] = min(r.gap[c.id] or huge, g) end
    end
    local v = FC.speed(game.car)
    r.vMin = min(r.vMin, v)
    if v < 0.3 then
      r.stillT0 = r.stillT0 or game.t
      r.stillMax = max(r.stillMax, game.t - r.stillT0)
    else
      r.stillT0 = nil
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

-- A car standing on the route at s, offset m right of the centre (facing the own way, not isParked).
local function standing(id, line, s, offset)
  return {id = id, path = line, s0 = s, speed = 0, offset = offset, len = 4.5, wid = 1.9}
end

-- (a) A car standing in the own driving corridor (offset 1.5: the own car drives the centre of a road without
-- lane counts) 330 m ahead (tracked within parkRange 400 m), the own car at 30 m/s, the left half free: gone
-- round at speed, back on its line ahead of it. The speed trace (every 0.5 s: d to its near face, v, whether
-- the lead stop binds, the parked probe, the commit) is printed.
T.test("vown standing: a car standing in the own corridor 330 m ahead of the own car at 30 m/s, the left half "
  .. "free -> gone round without stopping, side gap >= sideGap, back on its line ahead of it", function()
  local S, ID, V0 = 330, 901, 30
  local trace = {}
  local r = run({speed = V0, maxS = 40,
    cars = function(line) return {standing(ID, line, S, 1.5)} end,
    onFrame = function(g, st, rr)
      local own = ownBox(g)
      local d = S - 2.25 - (own.y + OWN_HL)
      local v = FC.speed(g.car)
      if not rr.vA and d <= 250 then rr.vA, rr.x0 = v, own.x end
      if rr.vA and d < 250 then rr.vMinA = min(rr.vMinA or huge, v) end
      if not rr.past and own.y - OWN_HL > S + 2.25 then rr.past = g.t end
      rr.vTop = max(rr.vTop or 0, v)
      if not rr.brakeD and rr.vA and v < rr.vTop - 0.5 then rr.brakeD, rr.brakeT = d, g.t - rr.t0 end
      if not rr.bindD and st and st.leadStopS and not rr.past then rr.bindD = d end
      if not rr.recD and st and st.ev and st.ev.rec then rr.recD = d end
      if not rr.pkD and st and st.pkObs then rr.pkD = d end
      if g.t - (rr.lastTr or -1) >= 0.5 and not rr.past then
        rr.lastTr = g.t
        trace[#trace + 1] = string.format("%.0f:%.1f%s%s%s", d, v, st and st.leadStopS and "L" or "",
          st and st.pkObs and "P" or "", st and st.ev and st.ev.rec and "C" or "")
      end
    end,
    ["until"] = function(g, _, rr) return rr.past ~= nil and g.t > rr.past + 4 end})
  local vA, own = r.vA or 0, ownBox(r.game)
  io.write(string.format("vown standing (a): start %.1f m/s, at 250 m %.1f m/s, least %.1f m/s (%.0f %%), side gap %.2f m, first "
    .. "probe at %.0f m, commit %s at %.1f s (%.0f m before it), the lead stop first binds at %s m, braking from "
    .. "%s m, past at %.1f s, x %.2f -> %.2f; pass %s, veh_ms %.3f\n", V0, vA, r.vMinA or -1,
    100 * (r.vMinA or 0) / V0, r.gap[ID] or -1, r.pkD or -1, r.rec and r.rec.id or "-",
    r.rec and r.rec.t or -1, r.recD or -1, r.bindD and string.format("%.0f", r.bindD) or "-",
    r.brakeD and string.format("%.0f", r.brakeD) or "-", (r.past or 0) - r.t0, r.x0 or -9, own.x,
    skipLine(r.game, r.ev0), r.vehMs))
  io.write("vown standing (a) trace d:v (L lead stop, P probe, C committed): " .. table.concat(trace, " ") .. "\n")
  T.eq(r.hit, nil, "no contact")
  T.ok(r.past ~= nil, "past it: " .. trail(r.game))
  T.ok(r.vMinA and r.vMinA >= 0.7 * V0, string.format("the least speed %.1f m/s >= 70 %% of the start's %.1f",
    r.vMinA or -1, V0))
  T.ok(r.gap[ID] and r.gap[ID] >= STYLE.sideGap - 1e-6, string.format("side gap %.2f m", r.gap[ID] or -1))
  -- (on a road without lane counts the full road's line drifts back to the centre over some 400 m at this speed)
  local back = false
  for _, e in ipairs(events(r.game, "evade", r.ev0)) do
    if e.rec.phase == "returned" and e.rec.id == "veh:" .. ID then back = true end
  end
  T.ok(back, "the evasion returned to the driving path: " .. trail(r.game))
  T.ok(abs(own.x) < 2, string.format("within the own half's reach: x %.2f", own.x))
  T.ok(own.y - OWN_HL > S + 2.25, "ahead of it")
end)

-- (b) The play test's scene (ge 1566): the own car standing 7.5 m behind a car standing at d +2, the left
-- free: an evasion committed within stuckWait + ~5 s, the car got past it.
T.test("vown standing: the play test - standing 7.5 m behind a standing car, the left free -> committed within "
  .. "stuckWait + 5 s and past it", function()
  local ID = 902
  local S = OWN_FRONT + 7.5 + 2.25
  local r = run({speed = 0, maxS = 40,
    cars = function(line) return {standing(ID, line, S, 2)} end,
    onFrame = function(g, _, rr)
      if not rr.past and ownBox(g).y - OWN_HL > S + 2.25 then rr.past = g.t end
    end,
    ["until"] = function(g, _, rr) return rr.past ~= nil and g.t > rr.past + 3 end})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.rec ~= nil and r.rec.t <= STYLE.stuckWait + 5, string.format("committed at %.2f s (%s): %s",
    r.rec and r.rec.t or -1, r.rec and r.rec.id or "-", skipLine(r.game, r.ev0)))
  T.ok(r.past ~= nil, "past it: " .. trail(r.game))
  T.ok(r.gap[ID] and r.gap[ID] >= STYLE.sideGap - 1e-6, string.format("side gap %.2f m", r.gap[ID] or -1))
  io.write(string.format("vown standing (b): probe %s at %.2f s, commit %s at %.2f s, past at %.2f s, side gap "
    .. "%.2f m; pass %s\n", r.pk and r.pk.id or "-", r.pk and r.pk.t or -1, r.rec and r.rec.id or "-",
    r.rec and r.rec.t or -1, r.past and r.past - r.t0 or -1, r.gap[ID] or -1, skipLine(r.game, r.ev0)))
end)

-- (c) Control: the lead 12 m ahead stands 1.5 s (under stuckWait) and drives on: no evasion.
T.test("vown standing: a lead that stands 1.5 s and drives on -> no parked probe, no evasion", function()
  local ID = 903
  local r = run({speed = 0, maxS = 10,
    cars = function(line)
      return {{id = ID, path = line, s0 = OWN_FRONT + 7.5 + 2.25, offset = 2, len = 4.5, wid = 1.9,
        speed = function(t) return t < 1.5 and 0 or min(20, 2 * (t - 1.5)) end}}
    end})
  T.eq(r.hit, nil, "no contact")
  T.eq(r.pk, nil, "no parked probe: " .. (r.pk and (r.pk.id .. " at " .. r.pk.t) or ""))
  T.ok(r.rec == nil or r.rec.id ~= "veh:" .. ID, "no evasion round it: " .. (r.rec and r.rec.id or ""))
  io.write(string.format("vown standing (c): lead stood 1.5 s: probe %s, commit %s; pass %s\n",
    r.pk and r.pk.id or "-", r.rec and r.rec.id or "-", skipLine(r.game, r.ev0)))
end)

-- (d) As (b) (the car standing at offset 1.5 in the corridor) with a second car standing at offset 5.2 (the
-- right side too narrow, its shoulder too) and a car coming the other way in the left half (offset 3 on the
-- way back, 12 m/s, 60 m ahead): trapped until it has gone by, then round, no contact.
T.test("vown standing: the left half taken by an oncoming car, no room on the right -> waits until it has gone "
  .. "by, no contact", function()
  local ID, OC = 904, 905
  local S = OWN_FRONT + 7.5 + 2.25
  local r = run({speed = 0, maxS = 40,
    cars = function(line, back, Lb)
      return {standing(ID, line, S, 1.5), standing(907, line, S, 5.2),
        {id = OC, path = back, s0 = Lb - 60, speed = 12, offset = 3, len = 4.5, wid = 1.9}}
    end,
    onFrame = function(g, _, rr)
      local b = FT.boxes(rr.F)[OC]
      if not rr.metT and b and b.y + b.hl < ownBox(g).y - OWN_HL then rr.metT = g.t end
      if not rr.past and ownBox(g).y - OWN_HL > S + 2.25 then rr.past = g.t end
      if not rr.metT then rr.maxLeft = max(rr.maxLeft or -huge, -ownBox(g).x) end
    end,
    ["until"] = function(g, _, rr) return rr.past ~= nil and rr.metT ~= nil and g.t > rr.past + 3 end})
  T.eq(r.hit, nil, "no contact")
  T.ok(r.metT ~= nil, "the oncoming car went by: " .. skipLine(r.game, r.ev0))
  T.ok((r.maxLeft or 0) < 0.5, string.format("not in the left half before it went by: %.2f", r.maxLeft or -9))
  T.ok(r.gap[907] == nil or r.gap[907] >= STYLE.sideGap - 1e-6, string.format("the right car clear: %.2f",
    r.gap[907] or -1))
  T.ok(r.gap[OC] == nil or r.gap[OC] >= STYLE.oncomingGap - 0.1, string.format("the oncoming car met clear: %.2f",
    r.gap[OC] or -1))
  io.write(string.format("vown standing (d): oncoming car by at %.2f s, commit %s at %.2f s, past at %.2f s, the "
    .. "longest stop %.2f s, left before it %.2f m; pass %s\n", r.metT and r.metT - r.t0 or -1,
    r.rec and r.rec.id or "-", r.rec and r.rec.t or -1, r.past and r.past - r.t0 or -1, r.stillMax,
    r.maxLeft or -9, skipLine(r.game, r.ev0)))
end)

-- (e) A lead at 15 m/s 80 m ahead in the own corridor (offset 1.5), the own car at 25 m/s (its wish far
-- higher): on the wide road a pass is planned as fearless/pass's lf = nil ("oncoming"), no "fit" skip, and
-- it commits and completes (the own car ahead of the lead, back on its line); on a narrow road (hw 2.3) with
-- the lead near the centre (offset 0.3: 1.65 m beside it for 2.35) the "fit" skip (0.4.3 5f: the half-width
-- gate passUnknownHw went), its half-width and room logged.
local LEAD = 906
local function slowLead(hw, full, offset)
  return run({speed = 25, hw = hw, maxS = full and 40 or 12,
    cars = function(line)
      return {{id = LEAD, path = line, s0 = 80, speed = 15, offset = offset or 1.5, len = 4.5, wid = 1.9}}
    end,
    onFrame = function(g, st, rr)
      local b = FT.boxes(rr.F)[LEAD]
      if not rr.x0 then rr.x0 = ownBox(g).x end
      if not rr.ahead and b and ownBox(g).y - OWN_HL > b.y + b.hl + 2 then rr.ahead = g.t end
      if rr.ahead and not rr.done and st and st.pass == nil then rr.done = g.t end
    end,
    ["until"] = function(g, _, rr)
      if not full then return #passes(g, rr.ev0, "prep") > 0 end
      -- (the done is "late" there, the car still ~1 m out: it drifts back at ~0.2-0.3 m/s; 0.4.3 Q2's
      -- passSideGap line ends 0.1 m less out but returns slower: 3 s, not 2)
      return rr.done ~= nil and g.t > rr.done + 3
    end})
end

T.test("vown standing: a lead at 15 m/s without lane counts -> a pass planned (mode oncoming), committed and "
  .. "completed on hw 6, the fit skip on hw 2.3 with the lead near the centre", function()
  local r = slowLead(6, true)
  T.eq(r.hit, nil, "no contact")
  local prep = passes(r.game, r.ev0, "prep")[1]
  T.ok(prep ~= nil, "a pass planned: " .. skipLine(r.game, r.ev0))
  T.eq(prep and prep.mode, "oncoming", "mode oncoming")
  T.eq(#passes(r.game, r.ev0, "skip", "fit"), 0, "no fit skip")
  local start, startT = passes(r.game, r.ev0, "start")[1], nil
  for _, e in ipairs(events(r.game, "pass", r.ev0)) do
    if not startT and e.rec.phase == "start" then startT = (e.rec.ge_t or r.t0) - r.t0 end
  end
  T.ok(start ~= nil, "the pass committed: " .. skipLine(r.game, r.ev0))
  T.ok(r.ahead ~= nil, "ahead of the lead: " .. trail(r.game))
  T.ok(r.done ~= nil, "the pass completed: " .. skipLine(r.game, r.ev0))
  local own = ownBox(r.game)
  T.ok(abs(own.x - (r.x0 or 0)) < 0.6, string.format("back on its line: x %.2f (before %.2f)", own.x, r.x0 or -9))
  T.ok(r.gap[LEAD] and r.gap[LEAD] >= STYLE.sideGap - 1e-6, string.format("side gap %.2f m", r.gap[LEAD] or -1))
  local n = slowLead(2.3, false, 0.3)
  T.eq(n.hit, nil, "no contact (narrow)")
  local sk = passes(n.game, n.ev0, "skip", "fit")[1]
  T.ok(sk ~= nil, "narrow: the fit skip: " .. skipLine(n.game, n.ev0))
  T.ok(sk and sk.hw and abs(sk.hw - 2.3) < 0.05, "its half-width logged: " .. tostring(sk and sk.hw))
  T.ok(sk and sk.room and abs(sk.room - 1.65) < 0.05, "its room logged: " .. tostring(sk and sk.room))
  T.eq(#passes(n.game, n.ev0, "prep"), 0, "narrow: no pass planned")
  io.write(string.format("vown standing (e): hw 6: prep mode %s dPass %s vWish %s, committed at %.2f s, ahead at "
    .. "%.2f s, done at %.2f s, side gap %.2f m, x %.2f -> %.2f; %s; hw 2.3: %s (hw %s)\n", tostring(prep and prep.mode),
    tostring(prep and prep.dPass), tostring(prep and prep.vWish), startT or -1,
    r.ahead and r.ahead - r.t0 or -1, r.done and r.done - r.t0 or -1, r.gap[LEAD] or -1, r.x0 or -9, own.x,
    skipLine(r.game, r.ev0), skipLine(n.game, n.ev0), tostring(sk and sk.hw)))
end)

-- 0.4.3 L2: the squeeze (docs/briefs/v0.4.3-squeeze.md; Earth log 20261126_195647 ge 507-691: a van stood in
-- its own lane on a narrow two-way road, hw 2.8, ~3.0 m free beside it, and the evader failed "L:empty" by
-- ~0.3 m with the full margin and never tried the shoulder: the car waited 121 s). A standing car is squeezed
-- past at style.squeezeGap / squeezeV when the full margin does not fit; a flat shoulder is used when the road
-- has no room; the swept ground probe still rejects a ditch or a kerb.
local R = require("fake_rays")
local NARROW, VAN_WID, VAN_LEN = 2.8, 2.41, 5.5

-- A van standing facing the other way, its centre at s on the own route, offset m right of the route's centre.
local function van(id, back, Lb, s, offset)
  return {id = id, path = back, s0 = Lb - s, speed = 0, offset = -offset, len = VAN_LEN, wid = VAN_WID}
end

-- The ground beside the narrow road: flat (nil), a ditch 0.4 m deep from 0.05 m beyond the edges, or a kerb
-- 0.15 m high from there.
local GROUND = {
  ditch = function(x)
    local ax = abs(x)
    if ax >= NARROW + 0.05 and ax <= NARROW + 0.6 then return -0.4 end
    return 0
  end,
  kerb = function(x) return abs(x) >= NARROW + 0.05 and 0.15 or 0 end,
}

local function evadeStarts(game, from, id)
  local out = {}
  for _, e in ipairs(events(game, "evade", from)) do
    if e.rec.phase == "start" and e.rec.id == "veh:" .. id then out[#out + 1] = e.rec end
  end
  return out
end

-- The van at offset off S m ahead, the own car at speed (x0 its offset), the ground kind: run until past it.
local function squeezeRun(o)
  local S, ID = o.S, o.id
  return run({speed = o.speed, x = o.x0, hw = NARROW, maxS = o.maxS or 40,
    world = o.ground and R.newWorld({ground = GROUND[o.ground]}) or nil,
    cars = function(_, back, Lb)
      local cars = {van(ID, back, Lb, S, o.off)}
      for _, c in ipairs(o.more and o.more(back, Lb) or {}) do cars[#cars + 1] = c end
      return cars
    end,
    onFrame = function(g, _, rr)
      local own = ownBox(g)
      if not rr.past and own.y - OWN_HL > S + VAN_LEN / 2 then rr.past = g.t end
      if not rr.past then rr.vNear = min(rr.vNear or huge, FC.speed(g.car)) end
      rr.xMin = min(rr.xMin or huge, own.x)
    end,
    ["until"] = function(g, _, rr) return rr.past ~= nil and g.t > rr.past + 2 end})
end

local function squeezeNote(tag, r, id)
  local st = evadeStarts(r.game, r.ev0, id)[1]
  io.write(string.format("vown squeeze %s: commit %s at %.2f s (squeeze %s, shoulder %s, reasons %s), past %s, the "
    .. "least speed %.2f m/s, the longest stop %.2f s, side gap %.2f m, x min %.2f\n", tag, r.rec and r.rec.id or "-",
    r.rec and r.rec.t or -1, tostring(st and st.squeeze), tostring(st and st.shoulder), tostring(st and st.reasons),
    r.past and string.format("at %.2f s", r.past - r.t0) or "never", r.vMin, r.stillMax, r.gap[id] or -1,
    r.xMin or -9))
end

-- (a) The van at d +1.41 on hw 2.8 200 m ahead, the own car at 15 m/s: squeezed past (the full margin does not
-- fit beside it), side gap >= squeezeGap, no contact, no long stop.
T.test("vown squeeze: a van standing at d +1.41 on a narrow road (hw 2.8), the own car at 15 m/s -> squeezed "
  .. "past at squeezeV or over the flat shoulder, side gap >= squeezeGap, no contact", function()
  local ID = 921
  local r = squeezeRun({id = ID, S = 200, off = 1.41, speed = 15})
  squeezeNote("(a)", r, ID)
  T.eq(r.hit, nil, "no contact")
  T.ok(r.past ~= nil, "past it: " .. trail(r.game))
  local st = evadeStarts(r.game, r.ev0, ID)[1]
  -- (0.4.3 review: the road's squeeze refused for its sight need no longer vetoes the shoulder: the full-margin
  -- pass over the flat shoulder passes its own check, ~15 m/s, side gap ~1.0 m)
  T.ok(st and ((st.squeeze == true and not st.shoulder) or st.shoulder == true),
    "a squeeze on the road or a shoulder pass: " .. trail(r.game))
  T.ok(r.gap[ID] and r.gap[ID] >= STYLE.squeezeGap - 1e-6, string.format("side gap %.2f m", r.gap[ID] or -1))
  T.ok(r.stillMax < 1, string.format("no long stop: %.2f s", r.stillMax))
  if st and not st.shoulder then
    T.ok(r.vNear and r.vNear <= STYLE.squeezeV + 0.5, string.format("at squeezeV beside it: %.2f", r.vNear or -1))
  end
end)

-- (b) The own car standing 6 m behind it at d -1.0: committed within stuckWait + ~3 s (the other-way branch
-- takes it after parked.BLOCK_STILL_S), past it.
T.test("vown squeeze: standing 6 m behind the van at d -1.0 -> committed within stuckWait + 3 s (after the "
  .. "other-way branch's BLOCK_STILL_S), past it", function()
  local ID = 922
  local PK = require("env").newEnv({}).require("fearless/parked")
  local r = squeezeRun({id = ID, S = OWN_FRONT + 6 + VAN_LEN / 2, off = 1.41, speed = 0, x0 = -1.0})
  squeezeNote("(b)", r, ID)
  T.eq(r.hit, nil, "no contact")
  local due = max(STYLE.stuckWait, PK.BLOCK_STILL_S) + 3
  T.ok(r.rec ~= nil and r.rec.t <= due, string.format("committed at %.2f s <= %.1f", r.rec and r.rec.t or -1, due))
  T.ok(r.past ~= nil, "past it: " .. trail(r.game))
  T.ok(r.gap[ID] and r.gap[ID] >= STYLE.squeezeGap - 1e-6, string.format("side gap %.2f m", r.gap[ID] or -1))
end)

-- (c) The own half taken too (a car standing beside the van in the own half) and a ditch beside the road:
-- trapped, it waits, no contact.
T.test("vown squeeze: the own half taken as well, a ditch beside the road -> waits, no contact", function()
  local ID = 923
  local r = squeezeRun({id = ID, S = 120, off = 1.41, speed = 15, ground = "ditch", maxS = 20,
    more = function(back, Lb) return {van(924, back, Lb, 120, -1.4)} end})
  squeezeNote("(c)", r, ID)
  T.eq(r.hit, nil, "no contact")
  T.eq(r.rec, nil, "no evasion committed: " .. trail(r.game))
  T.eq(r.past, nil, "not past it")
end)

-- (d) The van 0.3 m farther into the own half (the road gap 0.2 m too narrow for the squeeze): a flat shoulder
-- -> the shoulder candidate commits and the car gets past; a ditch or a kerb there -> no commitment.
for _, case in ipairs({{nil, true}, {"ditch", false}, {"kerb", false}}) do
  local ground, pass = case[1], case[2]
  T.test("vown squeeze: the road gap 0.2 m too narrow for the squeeze, " .. (ground or "a flat") .. " shoulder -> "
    .. (pass and "the shoulder commits, past it" or "no commitment, no contact"), function()
    local ID = 925
    local r = squeezeRun({id = ID, S = 150, off = 1.11, speed = 15, ground = ground, maxS = pass and 40 or 20})
    squeezeNote("(d " .. (ground or "flat") .. ")", r, ID)
    T.eq(r.hit, nil, "no contact")
    if pass then
      local st = evadeStarts(r.game, r.ev0, ID)[1]
      T.ok(st and st.shoulder == true, "a shoulder pass: " .. trail(r.game))
      T.ok(r.past ~= nil, "past it: " .. trail(r.game))
    else
      T.eq(r.rec, nil, "no evasion committed: " .. trail(r.game))
    end
  end)
end

-- A held two-car queue, with only the opposing side wide enough to go round it.
local function heldQueue(oncoming, moveAt, maxS, tune)
  local first, last, opposite = 931, 932, 933
  local y = 50
  local s = y + OWN_FRONT + 5 + 2.25
  local movingAt
  local r = run({x = 0, y = y, hw = 4.3, len = 900, maxS = maxS or 12, tune = tune,
    cars = function(line, back, Lb)
      local tail = standing(last, line, s + 9, 2.2)
      if moveAt then tail.speed = function(t) return movingAt and t >= movingAt and 4 or 0 end end
      return {standing(first, line, s, 2.2), tail,
        {id = opposite, path = back, s0 = Lb - (oncoming == 0 and s + 9 + 85 or y + 40),
          speed = oncoming, offset = 1.4, len = 4.5, wid = 1.9}}
    end,
    onFrame = function(g, st, result)
      local wait = st and st.trafficWait
      if wait and (wait.by or wait.id) == first and not result.waitAt then
        result.waitAt = g.t
        if moveAt then movingAt = g.t + moveAt end
      end
      local q = st and st.standQueue
      if q and q.why == "queue_moving" then result.queueMoved = true end
      if q and q.ready and not result.readyAt then result.readyAt = g.t end
    end})
  T.ok(r.waitAt, "held behind the first car")
  T.eq(r.hit, nil, "no contact")
  return r
end

T.test("vown held queue: both cars passed after three seconds with a distant standing oncoming car", function()
  local r = heldQueue(0, nil, 25)
  local waited = r.rec and r.rec.t + r.t0 - r.waitAt
  T.ok(waited and waited >= 3 and waited <= 5, "committed in 3–5 s: " .. tostring(waited)
    .. " " .. skipLine(r.game, r.ev0))
  T.ok(r.game.car.y > 75, "cleared both cars")
  local samples = events(r.game, "stand_sample", r.ev0)
  T.eq(#samples, 1, "one sample for the queue")
  local sample = samples[1] and samples[1].rec or {}
  T.eq(sample.queue_len, 2, "both cars in the sample")
  T.eq(sample.oncoming, "standing", "oncoming state")
  T.eq(sample.decision, "pass", "used the opposing lane")
  T.eq(sample.outcome, "done", "completed")
  T.ok(sample.min_gap and sample.min_gap > 0, "positive measured clearance")
  -- (self-tune (a)) passed while the queue still stood: its standing time censored, at least the own wait
  T.eq(sample.cens, true, "standing time censored")
  T.eq(sample.cens_why, "passed", "censored by the pass")
  T.ok(sample.stood_s and sample.stood_s >= (sample.wait_s or 0), "stood_s at least the wait: "
    .. tostring(sample.stood_s) .. " / " .. tostring(sample.wait_s))
  T.eq(sample.k_wait, 3.0, "default stand wait in force")

  local tuned = heldQueue(0, nil, 25, {stand_wait_s = 1.5})
  local tunedSamples = events(tuned.game, "stand_sample", tuned.ev0)
  T.eq(#tunedSamples, 1, "one sample for the tuned wait")
  T.eq(tunedSamples[1].rec.k_wait, 1.5, "tuned stand wait in force")
  T.eq(tunedSamples[1].rec.outcome, "done", "passed the queue")
  T.ok(r.readyAt and tuned.readyAt and tuned.readyAt - tuned.waitAt < r.readyAt - r.waitAt - 1,
    "the tuned queue became ready over a second earlier")
end)

T.test("vown self-tune (c): an out-of-range standing wait is clamped at start", function()
  local r = heldQueue(0, nil, 25, {stand_wait_s = 99})
  local samples = events(r.game, "stand_sample", r.ev0)
  T.eq(#samples, 1, "one sample for the clamped wait")
  T.eq(samples[1].rec.k_wait, 6.0, "clamped stand wait in force")
end)

T.test("vown held queue: a near moving oncoming car prevents commitment while it approaches", function()
  local r = heldQueue(5, nil, 5)
  T.eq(r.rec, nil, "waits for the oncoming car")
end)

T.test("vown held queue: a queue member moving after two seconds resets the wait", function()
  local r = heldQueue(0, 2, 6)
  T.ok(r.queueMoved, "queue movement was observed during the wait")
  T.eq(r.rec, nil, "no manoeuvre while the queue starts moving")
end)
