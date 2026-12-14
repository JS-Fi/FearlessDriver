-- 0.4.5 PG (customer 28.11.): a gravel junction turning ~110 deg in a
-- window of hw 1.8 m, sharper than the car can steer (G0 0.232 1/m, R ~4.3
-- m). The corner planner knows the car's limit (path cornerOf: cornerArc
-- kMax = vown TURN_K * G0): a road-limited arc sharper than kMax gets a turn
-- record; its arc of radius 1 / kMax starts before the corner and cuts the
-- inner wedge; the own driver ground-probes that band (vown VEH.turnStep)
-- and drives it when the probe accepts it (path widenTurns), else stops
-- before it ("turn_room").
local T = require("testlib")
local E = require("env")
local S = require("sim")
local FC = require("fake_car")
local FT = require("fake_traffic")
local CL = require("chain_lib")
local R = require("fake_rays")
local P = require("fearless/path")
local LN = require("fearless/line")
local PR = require("fearless/profile")

local WIN = CL.WIN
local abs, max, min, sqrt, rad, cos, sin = math.abs, math.max, math.min, math.sqrt, math.rad, math.cos, math.sin

local G0 = 0.232
local KMAX = 0.9 * G0
local HALF = 1.0
-- the car's centre beyond the road's own room (hw - HALF): out of the arc
-- (its side at most the probe's swept pad past the edge) and from J + 20 m
local EXIT_PAD, EXIT_TOL = 0.3, 0.15
local J = {x = 0, y = 100}
-- the out leg: 110 deg left of north
local OUT = {x = cos(rad(200)), y = sin(rad(200))}

-- north 100 m (nodes 10 m apart), the junction node J, out 120 m; hw everywhere
local function junction(hw, deg)
  local o = deg and {x = cos(rad(90 + deg)), y = sin(rad(90 + deg))} or OUT
  local out = {}
  for y = 0, 100, 10 do out[#out + 1] = {x = 0, y = y, z = 0, hw = hw} end
  for d = 10, 120, 10 do out[#out + 1] = {x = J.x + o.x * d, y = J.y + o.y * d, z = 0, hw = hw} end
  return out
end

local function copy(pts)
  local o = {}
  for i, p in ipairs(pts) do o[i] = {x = p.x, y = p.y, z = p.z, hw = p.hw} end
  return o
end

local function build(nodes, wide, kMax)
  local bf = LN.bounds("full", {halfWidth = HALF}, {trackMin = LN.TRACK_FLOOR})
  local arc = {inset = HALF + LN.EDGE_MARGIN + LN.TRACK_FLOOR, kMax = kMax, wide = wide}
  return P.build(copy(nodes), {hw = 3, corridor = 0.75, corridorZ = 0.35, bounds = bf, cornerArc = arc})
end

local function kNear(path, c, reach)
  local k = 0
  for _, p in ipairs(path.pts) do
    if sqrt((p.x - c.x) ^ 2 + (p.y - c.y) ^ 2) < reach then k = max(k, abs(p.k or 0)) end
  end
  return k
end

T.test("turn path: a 110 deg junction in hw 1.8 asks k > kMax; its record carries k, kMax and the wide arc",
  function()
  local path = build(junction(1.8), function() return false end, KMAX)
  T.ok(path and path.line and path.line.ok, "the line solves")
  local tw = path.turns and path.turns[1]
  T.ok(tw ~= nil, "a turn record")
  T.ok(tw.k > KMAX and tw.kMax == KMAX and not tw.wide, string.format("k %.3f > kMax %.3f, not wide", tw.k, KMAX))
  T.ok(tw.cNeed < 4 and #tw.line >= 3, string.format("the wide arc's apex offset %.2f m", tw.cNeed))
  -- the arc starts before the corner (an early turn-in over the inner wedge)
  local a = tw.line[1]
  T.ok(J.y - a.y > 5 and abs(a.x) < 0.01, string.format("the arc starts %.1f m before J", J.y - a.y))
  local k = kNear(path, J, 15)
  print(string.format("    road-limited: k %.3f (record %.3f), kMax %.3f, cNeed %.2f", k, tw.k, KMAX, tw.cNeed))
  T.ok(k > KMAX, "the road's own line is sharper than the car")
end)

T.test("turn path: accepted, the line follows the arc at k <= kMax inside the widened inner bound", function()
  local path = build(junction(1.8), function() return true end, KMAX)
  T.ok(path and path.line and path.line.ok, "the line solves: " .. tostring(path and path.line and path.line.why))
  T.ok(path.turns[1].wide == true, "wide")
  local k = kNear(path, J, 25)
  local wide, beyond = 0, 0
  for _, p in ipairs(path.pts) do
    if p.twide then
      wide = wide + 1
      beyond = max(beyond, p.dev - p.bhi, p.blo - p.dev)
      T.ok(p.blo < 0 and -p.blo >= p.twide - 1e-6, "a left turn widens the left bound")
    end
  end
  print(string.format("    wide: k %.3f (kMax %.3f), %d widened samples, beyond the bounds %.3f m", k, KMAX, wide,
    beyond))
  T.ok(wide >= 4, "widened samples")
  T.ok(k <= KMAX * 1.05, string.format("k %.3f <= kMax %.3f", k, KMAX))
  T.ok(beyond <= 0.01, "the line inside its bounds")
  -- back on the road after the turn: 15 m down the out leg the line is within the road's own room
  for _, p in ipairs(path.pts) do
    local dx, dy = p.x - J.x, p.y - J.y
    local along = dx * OUT.x + dy * OUT.y
    if along > 15 and along < 100 and p.x < -10 then
      local lat = abs(dx * OUT.y - dy * OUT.x)
      T.ok(lat <= 1.8 - HALF, string.format("on the exit leg at %.1f m: %.2f m off", along, lat))
    end
  end
end)

T.test("turn path: a 90 deg junction that fits (hw 3.8) and a gentle curve carry no record, bit for bit", function()
  for _, nodes in ipairs({junction(3.8, 90), junction(3.0, 30)}) do
    local a = build(nodes, function() return true end, KMAX)
    local b = build(nodes, nil, nil)
    T.ok(a.turns == nil, "no turn record")
    T.ok(a.n == b.n, "same samples")
    local d = 0
    for i = 1, a.n do d = max(d, abs(a.pts[i].x - b.pts[i].x), abs(a.pts[i].y - b.pts[i].y)) end
    T.ok(d == 0, string.format("bit for bit: %.3g m", d))
  end
end)

-- GE's window for a car at (x, y), v m/s (the route from the car's
-- projection on, a node within 0.5 m of it dropped), joined back to the
-- last window oldPts (WIN.joinBack: GE's continuity anchor) when given.
local function cutAt(nodes, raw, x, y, v, oldPts)
  local pr = P.project(raw, x, y)
  local at = P.pointAt(raw, pr.s)
  local r = {{x = at.x, y = at.y, z = at.z, hw = at.hw}}
  local acc = 0
  for i = 2, #nodes do
    acc = acc + sqrt((nodes[i].x - nodes[i - 1].x) ^ 2 + (nodes[i].y - nodes[i - 1].y) ^ 2)
    if acc > pr.s + 0.5 then r[#r + 1] = nodes[i] end
  end
  local w = WIN.cut(r, WIN.length(v))
  return oldPts and WIN.joinBack(w.pts, oldPts) or w.pts
end

-- The signed offset (right-positive) of (x, y) from the polyline line's
-- nearest segment's line (vown VEH.turnEnv's), that segment and its t.
local function lineOff(line, x, y)
  local best, o, at, tt = math.huge, 0, 1, 0
  for i = 1, #line - 1 do
    local a, b = line[i], line[i + 1]
    local ex, ey = b.x - a.x, b.y - a.y
    local l2 = ex * ex + ey * ey
    if l2 > 1e-12 then
      local t = max(0, min(1, ((x - a.x) * ex + (y - a.y) * ey) / l2))
      local dd = (x - a.x - ex * t) ^ 2 + (y - a.y - ey * t) ^ 2
      if dd < best then best, o, at, tt = dd, ((x - a.x) * ey - (y - a.y) * ex) / sqrt(l2), i, t end
    end
  end
  return o, at, tt
end

-- How far (x, y) lies beyond record r's probed band (0 inside): its line
-- +- the reach per point (bl / br, 0.4.5 PG fix 2), else bandL / bandR.
local function bandOver(r, x, y)
  local off, i, t = lineOff(r.line, x, y)
  local a, b = r.line[i], r.line[i + 1]
  local bl, br = r.bandL, r.bandR
  if a.bl and b and b.bl then bl, br = a.bl + (b.bl - a.bl) * t, a.br + (b.br - a.br) * t end
  return max(0, -bl - off, off - br)
end

-- The drive: GE's 0.5 s windows (test_vown_corner's), g0 G0, obstacles on
-- (the ground probe; o.obstacles false: off), ground(x, y) the world's
-- height field; o.car: the fake car's own params, o.hw the road's (1.8).
-- res.beyond: the farthest a body corner went beyond both the road and the
-- probed band of the turn records (their line +- bandL / bandR).
local function drive(nodes, v0, ground, o)
  o = o or {}
  local saved = CL.HW
  CL.HW = o.hw or 1.8
  local raw = P.build(copy(nodes), {hw = 3, smoothIter = 0, smoothZIter = 0})
  local car = {speed = v0, world = R.newWorld({ground = ground})}
  for key, v in pairs(o.car or {}) do car[key] = v end
  local game = CL.newGame(car)
  if o.setup then o.setup(game) end
  local profile = PR.defaults("test|turn|0", {model = "test", config = "turn", hash = "0"})
  profile.steer.g0, profile.steer.lock = o.g0, o.lock
  local opts = string.format("line = %q, cap = 0.99, obstacles = %s", "full", tostring(o.obstacles ~= false))
  if not o.calibrate then opts = opts .. string.format(", g0 = %.3f", o.g0 or G0) end
  CL.start(game, nodes, raw, v0, profile, opts)
  local res = {kMax = 0, jump = 0, game = game, hole = math.huge, latOut = 0, exitOut = 0, minJ = math.huge, events = {},
    beyond = 0}
  local seq, nextCut, oldPts, lastPath = 1, 0.5, nil, nil
  local jS = P.project(raw, J.x, J.y).s
  while game.t < 60 do
    CL.cmd(game, string.format('fearless_vdrive.heartbeat("r1", %d)', game.frame))
    if game.t >= nextCut then
      seq, nextCut = seq + 1, nextCut + 0.5
      local pts = cutAt(nodes, raw, game.car.x, game.car.y, FC.speed(game.car), oldPts)
      oldPts = pts
      local lanes = o.lanes and string.format("{%d, 1, 1}", #pts) or "nil"
      CL.cmd(game, string.format('fearless_vdrive.setPath("r1", %d, %s, nil, %s, %s)',
        seq, CL.literal(pts), lanes, o.rhd and "true" or "nil"))
    end
    S.step(game)
    local vown = CL.vown(game)
    local st = vown and vown.debugState()
    if not st then
      -- (the run ended: its last messages)
      for _ = 1, 30 do S.step(game) end
      break
    end
    if o.onFrame then o.onFrame(game, vown, st) end
    local plan = vown.plan()
    if st.turns and #st.turns > 0 then res.recs = {unpack(st.turns)} end
    local cp = P.project(raw, game.car.x, game.car.y)
    res.minJ = min(res.minJ, sqrt((game.car.x - J.x) ^ 2 + (game.car.y - J.y) ^ 2))
    if plan and plan.mode == "drive" and game.t > 1.5 then
      -- the driven path's curvature from the car on, near J
      local ps = P.project(st.path, game.car.x, game.car.y).s
      for _, p in ipairs(st.path.pts) do
        if p.s >= ps and p.s <= ps + 8 and sqrt((p.x - J.x) ^ 2 + (p.y - J.y) ^ 2) < 20 then
          res.kMax = max(res.kMax, abs(p.k or 0))
        end
      end
      if lastPath and st.path ~= lastPath then
        local a, b = P.project(lastPath, game.car.x, game.car.y), P.project(st.path, game.car.x, game.car.y)
        res.jump = max(res.jump, abs(a.lat - b.lat))
      end
      lastPath = st.path
    end
    if cp.s > jS + 20 then res.latOut = max(res.latOut, abs(cp.lat)) end
    -- off the exit leg from the wide arc's end (its tangent point ~6.8 m past J) to J + 20 m
    local along = (game.car.x - J.x) * OUT.x + (game.car.y - J.y) * OUT.y
    if cp.s > jS and along > 6.8 and along < 20 then
      res.exitOut = max(res.exitOut, abs((game.car.x - J.x) * OUT.y - (game.car.y - J.y) * OUT.x))
    end
    if ground then
      -- the car's body (a disc of its half-width around the axle line) over the hole
      for _, f in ipairs({0, 1.4, 2.8}) do
        local h = st.dims and st.dims.front or 3.7
        local x, y = game.car.x, game.car.y
        local hd = game.car.th
        x, y = x + cos(hd) * f * h / 3.7, y + sin(hd) * f * h / 3.7
        res.hole = min(res.hole, ground(x, y) < -0.1 and 0 or res.hole)
      end
    end
    -- the body's corners: on the road, or on a record's probed band
    local cpar = game.car.p
    local fw, hwC = cpar.wheelbase * (1 - cpar.frontWeight) + FC.OVERHANG, (cpar.track + 0.25) / 2
    local bk = cpar.wheelbase * cpar.frontWeight + FC.OVERHANG
    local ct, sn = cos(game.car.th), sin(game.car.th)
    for _, al in ipairs({fw, -bk}) do
      for _, sd in ipairs({-hwC, hwC}) do
        local x, y = game.car.x + al * ct + sd * sn, game.car.y + al * sn - sd * ct
        local over = abs(P.project(raw, x, y).lat) - CL.HW
        if o.drop and o.drop(x, y) then res.overDrop = true end
        if over > 0 then
          for _, r in ipairs(st.turns or {}) do
            if r.line and r.bandL and r.state == "ok" then over = min(over, bandOver(r, x, y)) end
          end
          res.beyond = max(res.beyond, over)
        end
      end
    end
    if cp.s >= raw.length - 30 then break end
  end
  for _, m in ipairs(game.vmsgs) do
    if m.kind == "turn" then res.events[#res.events + 1] = m end
  end
  res.s = P.project(raw, game.car.x, game.car.y).s
  res.jS = jS
  res.trail = CL.trail(game)
  res.speed = FC.speed(game.car)
  CL.HW = saved
  return res
end

local function phases(r)
  local out = {}
  for _, m in ipairs(r.events) do
    local f = m.fields or m
    out[#out + 1] = tostring(f.phase) .. (f.turn_room and ":" .. tostring(f.turn_room) or "")
      .. (f.crawl and ":" .. f.crawl or "")
  end
  return table.concat(out, " ")
end

T.test("turn drive: accepted flat ground beside the junction: k <= 0.9 G0, no stop, back on the road, no line jump",
  function()
  local r = drive(junction(1.8), 8, nil)
  print(string.format("    wide turn drive: k max %.3f (kMax %.3f), s %.0f of J %.0f, exit %.2f, out-leg lat %.2f, jump %.3f,"
    .. " %s, beyond the road and band %.3f m", r.kMax, KMAX, r.s, r.jS, r.exitOut, r.latOut, r.jump, phases(r), r.beyond))
  print("    trail: " .. r.trail)
  T.ok(phases(r):find("wide", 1, true) ~= nil, "the probe accepted the band: " .. phases(r))
  T.ok(r.s >= r.jS + 60, "the car drove through the junction: " .. r.trail)
  T.ok(not r.trail:find("lost_control", 1, true) and not r.trail:find("off_road", 1, true)
    and not r.trail:find("turn_room", 1, true), "no stop: " .. r.trail)
  T.ok(r.kMax <= KMAX * 1.05, string.format("driven k %.3f <= kMax %.3f", r.kMax, KMAX))
  -- (the line keeps 0.75 m off the centre on this narrow road; past
  -- J + 20 m only the tracking error is on top of it)
  T.ok(r.exitOut <= 1.8 - HALF + EXIT_PAD, string.format("out of the arc within %.1f m of the road's edge: %.2f m off",
    EXIT_PAD, r.exitOut))
  T.ok(r.latOut <= 1.8 - HALF + EXIT_TOL, string.format("back on the road after the turn: %.2f m off", r.latOut))
  T.ok(r.jump < 0.15, string.format("no line jump: %.3f m", r.jump))
  -- (0.4.5 PG fix: the band runs on along the exit leg; it was ~0.09 m over)
  T.ok(r.beyond <= 0.01, string.format("the body never beyond the road and the probed band: %.3f m", r.beyond))
end)

T.test("turn drive: a ditch in the inner wedge: a controlled stop before the junction, 'turn_room', no contact",
  function()
  -- (the wide arc's apex ~(-2.0, 97.1); the ditch off the road, x < -1.9)
  local function ground(x, y)
    if (x + 2.4) ^ 2 + (y - 96.8) ^ 2 < 0.5 ^ 2 then return -1.5 end
    return 0
  end
  local r = drive(junction(1.8), 8, ground)
  print(string.format("    refused turn: s %.1f (J %.0f), nearest J %.1f m, v %.2f, %s", r.s, r.jS, r.minJ, r.speed,
    phases(r)))
  print("    trail: " .. r.trail)
  T.ok(phases(r):find("room", 1, true) ~= nil, "the probe refused the band: " .. phases(r))
  T.ok(r.trail:find("parked(turn_room)", 1, true) ~= nil, "a named controlled stop: " .. r.trail)
  T.ok(not r.trail:find("lost_control", 1, true) and not r.trail:find("off_road", 1, true)
    and not r.trail:find("crash(", 1, true), "no other stop: " .. r.trail)
  T.ok(r.minJ > 5, string.format("stopped before the junction: %.1f m from J", r.minJ))
  T.ok(r.hole > 0, "never over the ditch")
end)


-- The notes' second worry (pg/notes.md): GE's window after the junction
-- node drops must not set off headingLost. On the wide arc the car crosses
-- the corner's bisector ~3.6 m inside J, mid-turn (~49 deg off the out leg):
-- the cut then starts on the out leg (J dropped, the back extension along
-- the out leg); the window joined back to the last one (WIN.joinBack, GE's
-- continuity anchor) keeps the in leg's tangents behind the car. (The road-
-- limited case, the car 0.3 m before J and 82 deg off, is not joined:
-- the out leg passes 0.28 m from the cut's start > JOIN_LAT 0.15 m. The
-- wide turn keeps the car off it, a refused one stops before it.)
T.test("turn window: J dropped at the wide arc's bisector, the car mid-turn: the joined window is not lost", function()
  local nodes = junction(1.8)
  local raw = P.build(copy(nodes), {hw = 3, smoothIter = 0, smoothZIter = 0})
  local game = CL.newGame({speed = 4})
  CL.start(game, nodes, raw, 4, PR.defaults("test|turn|0", {model = "test", config = "turn", hash = "0"}),
    string.format("line = %q, g0 = %.3f", "full", G0))
  local VEH = CL.vown(game) and CL.vown(game).debugVeh()
  T.ok(VEH and VEH.headingLost, "VEH.headingLost")
  local tw = build(nodes, function() return true end, KMAX).turns[1]
  -- the arc's point just past the bisector and its heading
  local q = math.floor(#tw.line / 2) + 1
  local a, b = tw.line[q], tw.line[q + 1]
  local car = {x = a.x, y = a.y}
  local hl = sqrt((b.x - a.x) ^ 2 + (b.y - a.y) ^ 2)
  local fx, fy = (b.x - a.x) / hl, (b.y - a.y) / hl
  local offOut = math.deg(math.acos(fx * OUT.x + fy * OUT.y))
  local old = cutAt(nodes, raw, J.x, J.y - 8, 4, nil)
  local new = cutAt(nodes, raw, car.x, car.y, 4, old)
  local bare = cutAt(nodes, raw, car.x, car.y, 4, nil)
  local function lost(pts, full)
    local path = full and build(pts, function() return true end, KMAX)
      or P.build(copy(pts), {hw = 3, smoothIter = 0, smoothZIter = 0})
    return VEH.headingLost(path, P.project(path, car.x, car.y), fx, fy, 4)
  end
  print(string.format("    bisector: the car %.1f m from J, %.0f deg off the out leg; bare start (%.2f, %.2f) %s,"
    .. " joined start (%.2f, %.2f)", sqrt((car.x - J.x) ^ 2 + (car.y - J.y) ^ 2), offOut, bare[1].x, bare[1].y,
    lost(bare) and "lost" or "not lost", new[1].x, new[1].y))
  T.ok(bare[2].x < J.x - 1e-3, "the cut starts on the out leg (J dropped)")
  T.ok(abs(new[1].x - J.x) < 0.01 and new[1].y < J.y - 5, "joined back: the window starts on the in leg")
  T.ok(not lost(new), "the joined raw window: not lost")
  T.ok(not lost(new, true), "the joined window's wide-turn line: not lost")
end)

-- 0.4.5 PG fix (Codex's review of 30eacea) -----------------------------------

-- A run started standing at the route's start, its state and VEH for the
-- turn records' unit tests (no frames driven).
local function unit()
  local nodes = junction(1.8)
  local raw = P.build(copy(nodes), {hw = 3, smoothIter = 0, smoothZIter = 0})
  local game = CL.newGame({speed = 0})
  CL.start(game, nodes, raw, 0, PR.defaults("test|turn|0", {model = "test", config = "turn", hash = "0"}),
    string.format("line = %q, g0 = %.3f", "full", G0))
  S.step(game)
  local vown = CL.vown(game)
  local st = vown.debugState()
  st.G0 = G0
  local sent = {}
  local c = {send = function(kind, _, f) if kind == "turn" then sent[#sent + 1] = f.phase end end}
  return vown.debugVeh(), st, c, sent, game
end

T.test("turn fix 1: an accepted arc waits while an evasion owns the line; its stop holds; the arc after it", function()
  local VEH, st, c, sent = unit()
  local wideFn = function(tw) return VEH.turnWide(tw) end
  local path = build(junction(1.8), wideFn, KMAX)
  st.path, st.win, st.turns = path, path, nil
  VEH.turnAfterBuild(c, path)
  local r = st.turns[1]
  T.ok(r and r.line and r.bandR > r.bandL, string.format("a record, its band %.2f / %.2f m", r.bandL, r.bandR))
  r.state, r.tOk = "ok", st.t -- (the delayed probe's result arrives)
  local evSaved = st.ev
  st.ev = {rec = {id = "pole"}}
  local k = {rx = 0, ry = 80, fx = 0, fy = 1, speed = 5}
  local rebuilt = 0
  local function rb() rebuilt = rebuilt + 1 return false end
  VEH.turnStep(c, k, P.project(path, 0, 80), rb)
  T.ok(rebuilt == 0, "no rebuild while the evasion is active")
  T.ok(VEH.turnWide(path.turns[1]) == false, "turnWide false while it owns the line")
  local other = build(junction(1.8), wideFn, KMAX)
  T.ok(other.turns[1].wide ~= true, "a rebuild for another reason keeps the road's arc")
  T.ok(st.turnStopS ~= nil, "the stop before the arc holds (accepted, not driven)")
  T.ok(table.concat(sent, " "):find("held", 1, true) ~= nil, "logged 'held': " .. table.concat(sent, " "))
  st.ev = evSaved
  VEH.turnStep(c, k, P.project(path, 0, 80), rb)
  T.ok(rebuilt == 1, "the evasion over: the rebuild for the wide arc")
  local wide = build(junction(1.8), wideFn, KMAX)
  T.ok(wide.turns[1].wide == true, "the next build drives the wide arc")
  st.path, st.win = wide, wide
  VEH.turnStep(c, k, P.project(wide, 0, 80), rb)
  T.ok(st.turnStopS == nil, "driven: no stop")
  local band = 0
  for _, p in ipairs(wide.pts) do if p.tbL then band = band + 1 end end
  T.ok(band > 0, "the probed band on the samples")
end)

T.test("turn fix 2: another turn at the same crossing has its own record; a dormant one does not stop", function()
  local VEH, st, c = unit()
  local wideFn = function(tw) return VEH.turnWide(tw) end
  local left = build(junction(1.8), wideFn, KMAX)
  st.path, st.win, st.turns = left, left, nil
  VEH.turnAfterBuild(c, left)
  st.turns[1].state = "ok"
  local right = build(junction(1.8, -110), wideFn, KMAX)
  T.ok(right.turns and right.turns[1].wide ~= true, "the right arc does not inherit the left one's 'ok'")
  VEH.turnAfterBuild(c, right)
  T.ok(#st.turns == 2 and st.turns[1].key ~= st.turns[2].key, "its own record (its own probe)")
  local rr = st.turns[1]
  rr.state, rr.why = "rejected", "ground"
  local k = {rx = 0, ry = 80, fx = 0, fy = 1, speed = 5}
  st.path, st.win = right, right
  VEH.turnStep(c, k, P.project(right, 0, 80), nil)
  T.ok(st.turnStopS ~= nil, "the refused right arc stops the car on the right route")
  -- the straight replacement route: both records dormant, no stop
  local straight = {}
  for y = 0, 200, 10 do straight[#straight + 1] = {x = 0, y = y, z = 0, hw = 1.8} end
  local sp = build(straight, wideFn, KMAX)
  st.path, st.win = sp, sp
  k.speed = 0
  VEH.turnStep(c, k, P.project(sp, 0, 80), nil)
  T.ok(st.turnStopS == nil and not st.turnEnd, "the straight route: no stop")
  T.ok(rr.dormant == true and st.turns[2].dormant == true, "dormant")
end)

T.test("turn fix 3: a long car's front corner sweeps beyond the old probe band: a drop there refuses the turn",
  function()
  -- (wheelbase 3.4 m: the front 4.3 m ahead of the rear axle; the outer
  -- front corner reaches ~2.4 m beyond the arc, the old band 1.5 m)
  -- (the drop: 1.8-2.2 m outside the wide arc over its middle; the arc of
  -- radius 1 / kMax turns left from (0, y0) north: its centre (-R, y0))
  local tw = build(junction(1.8), function() return false end, KMAX).turns[1]
  local Rk, y0 = 1 / KMAX, tw.line[1].y
  local function ground(x, y)
    local rr, ang = sqrt((x + Rk) ^ 2 + (y - y0) ^ 2), math.atan2(y - y0, x + Rk)
    if rr > Rk + 1.8 and rr < Rk + 2.2 and ang > rad(30) and ang < rad(80) then return -1.5 end
    return 0
  end
  local r = drive(junction(1.8), 8, ground, {car = {wheelbase = 3.4}})
  local env = ""
  for _, m in ipairs(r.events) do
    local f = m.fields or m
    if f.env_r then env = string.format("env %s / %s m", tostring(f.env_l), tostring(f.env_r)) end
  end
  print(string.format("    long car: a drop 1.8-2.2 m outside the arc; %s; %s", phases(r), env))
  T.ok(phases(r):find("room", 1, true) ~= nil, "the probe refused the band: " .. phases(r))
  -- (74c) a probe's height refusal is retried before the run ends; (73a)
  -- its "room" log names the refusing sample
  local _, retries = phases(r):gsub("retry", "")
  T.eq(retries, 2, "re-probed twice before the stop: " .. phases(r))
  local at = nil
  for _, m in ipairs(r.events) do
    local f = m.fields or m
    if f.turn_room == "height" and f.at_s then at = f end
  end
  T.ok(at and type(at.at_dz) == "number" and type(at.line_len) == "number",
    "the height refusal logs its sample: " .. tostring(at and at.at_s))
  T.ok(r.trail:find("parked(turn_room)", 1, true) ~= nil, "a named controlled stop: " .. r.trail)
  T.ok(not r.trail:find("off_road", 1, true) and not r.trail:find("lost_control", 1, true), "no other stop")
  T.ok(r.minJ > 5, string.format("stopped before the junction: %.1f m from J", r.minJ))
end)

-- (73a) hw 2.72: the road arc's apex at the inset edges' corner (k 0.22;
-- hw 3.1 was k 0.226 by the old apex measure, now 0.167 within kMax)
T.test("turn fix 4: an 85 deg bend within G0 (k 0.22) drives through with detection off, as on f8ee6a6", function()
  local nodes = junction(2.72, 85)
  for _, obs in ipairs({false, true}) do
    local r = drive(nodes, 8, nil, {hw = 2.72, obstacles = obs})
    local f = r.events[1] and (r.events[1].fields or r.events[1])
    print(string.format("    85 deg, detection %s: s %.0f of J %.0f, k %s, %s", tostring(obs), r.s, r.jS,
      tostring(f and f.k), phases(r)))
    T.ok(f and f.k > KMAX and f.k <= G0, "a record, k between kMax and G0: " .. tostring(f and f.k))
    T.ok(r.s >= r.jS + 60, "through the bend: " .. r.trail)
    T.ok(not r.trail:find("turn_room", 1, true) and not r.trail:find("off_road", 1, true)
      and not r.trail:find("lost_control", 1, true), "no stop: " .. r.trail)
  end
end)

T.test("q107: real full lock drives a tight corner from a rolling or standstill start", E.withLockSweep(function()
  local nodes = junction(2.72, 85)
  local function steerAngle(s)
    return math.atan(2.8 * s * (0.18 + 0.10 * max(abs(s) - 0.4, 0) / 0.6))
  end
  local o = {hw = 2.72, obstacles = false, g0 = 0.18, car = {steerAngle = steerAngle}}
  local fallback = drive(nodes, 8, nil, o)
  local k = fallback.recs and fallback.recs[1].k
  T.ok(k and k > o.g0 and k < 0.9 * 0.28, "the corner is between the old gain and the new limit: " .. tostring(k))
  T.ok(fallback.trail:find("parked(turn_room)", 1, true), "without a lock the turn still parks")
  for _, invalid in ipairs({0.15, 0.30}) do
    o.lock = invalid
    local rejected = drive(nodes, 8, nil, o)
    T.ok(rejected.trail:find("parked(turn_room)", 1, true), "implausible lock ignored: " .. invalid)
  end
  o.lock = 0.28
  local rolling = drive(nodes, 8, nil, o)
  T.ok(rolling.s >= rolling.jS + 60 and not rolling.trail:find("turn_room", 1, true), "rolling: " .. rolling.trail)
  o.lock, o.calibrate = nil, true
  local standing = drive(nodes, 0, nil, o)
  T.ok(standing.s >= standing.jS + 60 and not standing.trail:find("turn_room", 1, true), "standstill: " .. standing.trail)
  local calibrated
  for _, m in ipairs(standing.game.vmsgs) do
    if m.kind == "calibrated" then calibrated = m break end
  end
  T.ok(calibrated and calibrated.lock and k < 0.9 * calibrated.lock, "standstill measured a usable lock")
end))

-- (q107: it ended the run there; now the standing car's own line takes it round)
T.test("turn fix 5: a turn refused for its legs (95 deg, a bend 10 m on) stops before the arc, then crawls round",
  function()
  -- 2 m nodes: north 100 m, 95 deg left for 10 m, 60 deg right for 60 m
  local nodes, x, y, h = {{x = 0, y = 0, z = 0, hw = 2.6}}, 0, 0, 90
  for _, lg in ipairs({{100, 0}, {10, 95}, {60, -60}}) do
    h = h + lg[2]
    for _ = 1, lg[1] / 2 do
      x, y = x + 2 * cos(rad(h)), y + 2 * sin(rad(h))
      nodes[#nodes + 1] = {x = x, y = y, z = 0, hw = 2.6}
    end
  end
  local tw = build(nodes, function() return false end, KMAX).turns
  T.ok(tw and tw[1].line == nil and tw[1].k > G0, "a record without a wide arc, k > G0")
  local r = drive(nodes, 8, nil, {hw = 2.6, car = {rearTracks = true}})
  print(string.format("    legs: s %.1f of J %.0f, nearest J %.1f m, v %.2f, %s", r.s, r.jS, r.minJ, r.speed, phases(r)))
  T.ok(phases(r):find("room:legs", 1, true) ~= nil, "refused for its legs: " .. phases(r))
  T.ok(phases(r):find("crawl:start crawl:done", 1, true) ~= nil, "crawled round: " .. phases(r))
  T.ok(not r.trail:find("off_road", 1, true) and not r.trail:find("lost_control", 1, true)
    and not r.trail:find("parked", 1, true), "no stop: " .. r.trail)
  T.ok(r.s >= r.jS + 35, string.format("on down the road: s %.1f, J %.0f", r.s, r.jS))
end)

-- (q88) The approach is northbound, and the 92 degree right turn is followed
-- by the outgoing road's shallow kinks. The road goes beyond the GE window.
T.test("q88: left-hand traffic drives the right turn onto the continuing road", function()
  local nodes = {}
  for y = 0, 100, 5 do nodes[#nodes + 1] = {x = 0, y = y, z = 0, hw = 2.5} end
  local x, y = J.x, J.y
  local function leg(len, deg, hw)
    x, y = x + len * cos(rad(deg)), y + len * sin(rad(deg))
    nodes[#nodes + 1] = {x = x, y = y, z = 0, hw = hw}
  end
  for _, p in ipairs({{8.75, -2}, {5.43, -11.5}, {2.06, -22}, {2.05, -32.8}, {4.48, -47.2},
    {4.89, -59.2}, {3.82, -70}, {4.84, -77.8}, {14.72, -80.7}, {7.41, -76.2},
    {5.46, -66.3}, {5.69, -59.1}}) do leg(p[1], p[2], 2.5) end
  for _ = 1, 38 do leg(10, -59.1, 3.5) end
  local w = WIN.cut(nodes, WIN.length(8))
  T.ok(w.goalDist == nil and w.length < 400, "the route continues beyond the build")
  local r = drive(nodes, 8, nil, {hw = 2.5, rhd = true, car = {x = -1.65, y = 65}})
  T.ok(phases(r):find("wide", 1, true) ~= nil, "the apron was probed: " .. phases(r))
  T.ok(r.s >= r.jS + 60 and not r.trail:find("turn_room", 1, true) and not phases(r):find("room:legs", 1, true),
    string.format("drove through: s %.1f, junction %.1f, %s", r.s, r.jS, r.trail))
end)

T.test("q88: a genuinely short outgoing lane still parks before the turn", function()
  -- The 8.5 m leg ends in a separate bend before this car's 9.7 m tangent.
  local nodes = {}
  for y = 0, 100, 5 do nodes[#nodes + 1] = {x = 0, y = y, z = 0, hw = 2.5} end
  local x, y = 8.5 * cos(rad(-5)), 100 + 8.5 * sin(rad(-5))
  nodes[#nodes + 1] = {x = x, y = y, z = 0, hw = 1.8}
  for d = 2, 60, 2 do
    nodes[#nodes + 1] = {x = x + d * cos(rad(55)), y = y + d * sin(rad(55)), z = 0, hw = 1.8}
  end
  local r = drive(nodes, 5, nil, {hw = 2.5, rhd = true, g0 = 0.125, car = {y = 65}})
  T.ok(phases(r):find("room:legs", 1, true) ~= nil, "refused for its legs: " .. phases(r))
  T.ok(r.s < r.jS and r.trail:find("parked(turn_room)", 1, true) ~= nil, "parked before the junction: " .. r.trail)
end)

T.test("turn fix 6: a standing start 20 m before the junction waits for the probe, then drives the wide arc",
  function()
  local nodes = junction(1.8)
  local from = {}
  for i, p in ipairs(nodes) do if p.y >= 80 or i > 11 then from[#from + 1] = p end end
  local r = drive(from, 0, nil, {car = {x = 0, y = 80}})
  print(string.format("    standing start 20 m: s %.0f of J %.0f, %s", r.s, r.jS, phases(r)))
  T.ok(phases(r):find("wide", 1, true) ~= nil, "the probe accepted the band: " .. phases(r))
  T.ok(not r.trail:find("path_end", 1, true) and not r.trail:find("parked", 1, true), "no park: " .. r.trail)
  T.ok(r.s >= r.jS + 60, "through the junction: " .. r.trail)
end)

T.test("turn fix 6b: a standing start 10 m before the junction re-probes the late entry and drives through",
  function()
  local nodes = junction(1.8)
  local from = {}
  for i, p in ipairs(nodes) do if p.y >= 90 or i > 11 then from[#from + 1] = p end end
  local r = drive(from, 0, nil, {car = {x = 0, y = 90}})
  print(string.format("    standing start 10 m: s %.0f of J %.0f, %s", r.s, r.jS, phases(r)))
  T.ok(phases(r):find("room:close", 1, true) ~= nil, "refused as too close: " .. phases(r))
  T.ok(phases(r):find("retry", 1, true) and r.s >= r.jS + 60, "through the junction after a retry")
  T.ok(not r.trail:find("parked", 1, true) and not r.trail:find("stopping", 1, true), "no stop: " .. r.trail)
  T.ok(r.beyond <= 0.01, string.format("the body within the road and band: %.2f m", r.beyond))
end)

-- 0.4.5 PG fix 2 (Codex's review of 37e9555) ---------------------------------

local function phaseEnv(r, phase)
  local e = nil
  for _, m in ipairs(r.events) do
    local f = m.fields or m
    if f.phase == phase then e = f end
  end
  return e
end

T.test("turn fix2 1: a long car's standing start: no probe before st.dims, its own dims probed, never over the drop",
  function()
  -- (wheelbase 4.5 m: the front 5.4 m ahead of the rear axle; the run's
  -- first build had no st.dims, its probe took the 3.6 m default front and
  -- no runs: the outer front corner went 2.35 m beyond that band)
  local nodes = junction(1.8)
  local tw = build(nodes, function() return false end, KMAX).turns[1]
  local VEH, st = unit()
  local saved = st.dims
  st.dims = nil
  local _, defR = VEH.turnEnv(tw.line)
  local function longEnv(line)
    st.dims = {front = 4.5 + FC.OVERHANG, rear = FC.OVERHANG, halfWidth = saved.halfWidth}
    local _, e = VEH.turnEnv(line)
    st.dims = saved
    return e
  end
  local longR = longEnv(tw.line)
  -- (the drop: beyond the default dims' band, inside the long car's sweep)
  local Rk, y0 = 1 / KMAX, tw.line[1].y
  local lo, hi = defR + 0.6 + 0.1, longR - 0.05
  local function drop(x, y)
    local rr, ang = sqrt((x + Rk) ^ 2 + (y - y0) ^ 2), math.atan2(y - y0, x + Rk)
    return rr > Rk + lo and rr < Rk + hi and ang > rad(30) and ang < rad(120)
  end
  local function ground(x, y) return drop(x, y) and -1.5 or 0 end
  local from = {}
  for i, p in ipairs(nodes) do if p.y >= 90 or i > 11 then from[#from + 1] = p end end
  local r = drive(from, 0, ground, {car = {x = 0, y = 90, wheelbase = 4.5}, drop = drop})
  local pe = phaseEnv(r, "probe")
  print(string.format("    long car: env_r default %.2f, own %.2f, the drop %.2f-%.2f m out; probe env_r %s; %s; beyond %.2f",
    defR, longR, lo, hi, tostring(pe and pe.env_r), phases(r), r.beyond))
  print("    trail: " .. r.trail)
  T.ok(lo < hi, "the case discriminates")
  -- (q107: a car standing long enough, its probes waiting behind the
  -- obstacles' cell probes, learns the long car's own smaller G0: the arc is
  -- probed anew with that kMax, wider and so with a smaller env_r)
  for _, m in ipairs(r.events) do
    local f = m.fields or m
    if f.phase == "probe" then
      local own = longEnv(build(nodes, function() return false end, f.kMax).turns[1].line)
      T.ok(f.env_r >= own - 0.1, string.format("the car's own dims probed: env_r %.2f of %.2f (kMax %.2f)", f.env_r, own,
        f.kMax))
    end
  end
  T.ok(not r.overDrop, "no corner over the drop")
  T.ok(r.beyond <= 0.01, string.format("the body never beyond the road and an accepted band: %.2f m", r.beyond))
  T.ok(not r.trail:find("off_road", 1, true) and not r.trail:find("lost_control", 1, true), "no other stop: " .. r.trail)
end)

-- The car's footprint (st.dims, the rear axle on the line) along path from
-- s0: how far its corners and sides go beyond both the road (hw 1.8 off the
-- raw route) and the record's probed band.
local function envBeyond(path, raw, r, d, s0)
  local worst = 0
  for _, p in ipairs(path.pts) do
    if p.s >= s0 then
      for _, al in ipairs({d.front, d.front / 2, 0, -d.rear}) do
        for _, sd in ipairs({-d.halfWidth, d.halfWidth}) do
          local x, y = p.x + al * p.tx + sd * p.ty, p.y + al * p.ty - sd * p.tx
          local over = abs(P.project(raw, x, y).lat) - 1.8
          if over > 0 then worst = max(worst, min(over, bandOver(r, x, y))) end
        end
      end
    end
  end
  return worst
end

T.test("turn fix2 2a: an anchored 120 deg line keeps the car's envelope on the probed band", function()
  local VEH, st, c = unit()
  local nodes = junction(1.8, 120)
  local raw = P.build(copy(nodes), {hw = 3, smoothIter = 0, smoothZIter = 0})
  local wideFn = function(tw) return VEH.turnWide(tw) end
  local road = build(nodes, wideFn, KMAX)
  st.path, st.win, st.turns = road, road, nil
  VEH.turnAfterBuild(c, road)
  local r = st.turns[1]
  r.state = "ok"
  local worst, at, free = 0, nil, 0
  local bf = LN.bounds("full", {halfWidth = HALF}, {trackMin = LN.TRACK_FLOOR})
  local arc = {inset = HALF + LN.EDGE_MARGIN + LN.TRACK_FLOOR, kMax = KMAX, wide = wideFn}
  -- (the anchors: the road's line driven so far, and vown's start anchor:
  -- the car standing on the in leg, its line straight on, fromS = untilS)
  -- (the start anchor's car stands x m right of the centre: the outer side)
  for _, kind in ipairs({"road", -0.6, 0, 0.3, 0.6}) do
    local sp = nil
    if kind ~= "road" then
      local straight = {}
      for y = 0, 200, 10 do straight[#straight + 1] = {x = kind, y = y, z = 0, hw = 1.8} end
      sp = P.build(straight, {hw = 3, smoothIter = 0, smoothZIter = 0})
    end
    for back = 0, 16, 2 do
      -- (the car back m before the wide arc's start; the anchor 30 m ahead)
      local carS = P.project(raw, r.arc0.x, r.arc0.y).s - back
      local an = kind == "road" and {path = road, untilS = carS + 30, fromS = carS, carS = carS}
        or {path = sp, untilS = carS + 30, fromS = carS + 30, carS = carS}
      local path = P.build(copy(nodes), {hw = 3, corridor = 0.75, corridorZ = 0.35, bounds = bf, cornerArc = arc,
        anchor = an})
      T.ok(path.line and path.line.ok and path.turns[1].wide == true, "the wide line solves: "
        .. tostring(path.line and path.line.why))
      local b = envBeyond(path, raw, r, st.dims, P.project(path, 0, carS).s)
      if b > worst then worst, at = b, tostring(kind) .. " / " .. back end
    end
  end
  free = envBeyond(build(nodes, wideFn, KMAX), raw, r, st.dims, 0)
  print(string.format("    anchored 120 deg: the envelope beyond the band %.2f m (the car %s m before the arc);"
    .. " unanchored %.2f m", worst, tostring(at), free))
  T.ok(worst <= 0.01, string.format("the envelope inside the band: %.2f m beyond", worst))
end)

T.test("turn fix2 2b: a crossing shifted 2.4 m with the same legs: a new probe, the band only from it", function()
  local VEH, st, c, sent = unit()
  local wideFn = function(tw) return VEH.turnWide(tw) end
  local a = build(junction(1.8), wideFn, KMAX)
  st.path, st.win, st.turns = a, a, nil
  VEH.turnAfterBuild(c, a)
  local r = st.turns[1]
  r.state = "ok"
  T.ok(build(junction(1.8), wideFn, KMAX).turns[1].wide == true, "the probed crossing: wide")
  local shifted = junction(1.8)
  for _, p in ipairs(shifted) do p.x = p.x + 2.4 end
  local b = build(shifted, wideFn, KMAX)
  local marked = 0
  for _, p in ipairs(b.pts) do if p.tbL then marked = marked + 1 end end
  T.ok(b.turns[1].wide ~= true and marked == 0, "the shifted crossing does not inherit the acceptance: "
    .. marked .. " band samples")
  st.path, st.win = b, b
  VEH.turnAfterBuild(c, b)
  T.ok(#st.turns == 1 and st.turns[1] == r, "the same record")
  T.ok(r.state ~= "ok", "probed anew: " .. tostring(r.state))
  T.ok(abs(r.arc0.x - b.turns[1].line[1].x) < 1e-6 and abs(r.arc0.y - b.turns[1].line[1].y) < 1e-6,
    "the record's line is the shifted build's")
  T.ok(table.concat(sent, " "):find("reprobe", 1, true) ~= nil, "logged 'reprobe': " .. table.concat(sent, " "))
  r.state = "ok"
  local d = build(shifted, wideFn, KMAX)
  marked = 0
  for _, p in ipairs(d.pts) do if p.tbL then marked = marked + 1 end end
  T.ok(d.turns[1].wide == true and marked > 0, "its own acceptance: wide, the band marked")
end)

T.test("turn fix2 3: a ditch 4.5-6.6 m past the exit tangent, 2.2-2.6 m aside: no stop, the wide arc, on the band",
  function()
  local tw = build(junction(1.8), function() return false end, KMAX).turns[1]
  local t2 = tw.line[#tw.line]
  local function ditch(x, y)
    local dx, dy = x - t2.x, y - t2.y
    local along, lat = dx * OUT.x + dy * OUT.y, dx * OUT.y - dy * OUT.x
    return along > 4.5 and along < 6.6 and lat > 2.2 and lat < 2.6
  end
  local function ground(x, y) return ditch(x, y) and -1.5 or 0 end
  -- (a 360 m in leg: the junction beyond the run's first window, WIN
  -- MIN_LEN 300 m, its record made for the car's dims, with its runs)
  local nodes = junction(1.8)
  for y = -10, -260, -10 do table.insert(nodes, 1, {x = 0, y = y, z = 0, hw = 1.8}) end
  local r = drive(nodes, 8, ground, {drop = ditch})
  print(string.format("    exit ditch: s %.0f of J %.0f, %s, beyond %.3f, exit %.2f", r.s, r.jS, phases(r), r.beyond,
    r.exitOut))
  -- (the probe's reach follows the envelope: wide on the arc, back to the
  -- road's edge + CN.SWEPT_PAD on the exit run; 37e9555: 2.62 m all along)
  local q = r.recs and r.recs[1]
  local top = 0
  for _, p in ipairs(q and q.line or {}) do top = max(top, p.br or 0) end
  local last = q and q.line[#q.line]
  print(string.format("    the record's right reach: %.2f m on the arc, %.2f m at the run's end",
    top, last and last.br or -1))
  T.ok(last and last.br and last.br <= 1.8 + 0.3 + 0.01 and top > last.br + 0.3, "the band tapers on the exit run")
  T.ok(phases(r):find("wide", 1, true) ~= nil, "the probe accepted the band: " .. phases(r))
  T.ok(not r.trail:find("turn_room", 1, true) and not r.trail:find("off_road", 1, true)
    and not r.trail:find("lost_control", 1, true), "no stop: " .. r.trail)
  T.ok(r.s >= r.jS + 60, "through the junction")
  T.ok(not r.overDrop, "never over the ditch")
  T.ok(r.beyond <= 0.01, string.format("the body on the road or the tapered band: %.3f m", r.beyond))
end)

T.test("turn fix2 4: a short exit leg for a while stops for 'legs'; the long route back drives the probed arc",
  function()
  local VEH, st, c, sent = unit()
  local wideFn = function(tw) return VEH.turnWide(tw) end
  local long = build(junction(1.8), wideFn, KMAX)
  st.path, st.win, st.turns = long, long, nil
  VEH.turnAfterBuild(c, long)
  local r = st.turns[1]
  r.state, r.tOk = "ok", st.t - 10
  -- the short route: 10 m out along the same leg, then 60 deg right
  local short = {}
  for y = 0, 100, 10 do short[#short + 1] = {x = 0, y = y, z = 0, hw = 1.8} end
  local x, y, h = J.x, J.y, 200
  for _, lg in ipairs({{10, 0}, {60, -60}}) do
    h = h + lg[2]
    for _ = 1, lg[1] / 2 do
      x, y = x + 2 * cos(rad(h)), y + 2 * sin(rad(h))
      short[#short + 1] = {x = x, y = y, z = 0, hw = 1.8}
    end
  end
  local sp = build(short, wideFn, KMAX)
  T.ok(sp.turns and sp.turns[1].line == nil, "the short leg: no wide arc")
  st.path, st.win = sp, sp
  VEH.turnAfterBuild(c, sp)
  local k = {rx = 0, ry = 80, fx = 0, fy = 1, speed = 5}
  VEH.turnStep(c, k, P.project(sp, 0, 80), nil)
  T.ok(st.turnStopS ~= nil, "a stop before the road's arc")
  T.ok(table.concat(sent, " "):find("room", 1, true) ~= nil, "logged 'room': " .. table.concat(sent, " "))
  -- (the 60 deg bend after it may carry a record of its own)
  T.ok(r.state == "ok" and r.legs == true, "the record keeps its probe result: " .. tostring(r.state))
  local back = build(junction(1.8), wideFn, KMAX)
  T.ok(back.turns[1].wide == true, "the long route back: the probed arc")
  st.path, st.win = back, back
  VEH.turnAfterBuild(c, back)
  VEH.turnStep(c, k, P.project(back, 0, 80), nil)
  T.ok(st.turnStopS == nil and r.state == "ok" and not r.legs, "driven: no stop")
end)

-- 0.4.5 PG fix 3 (Codex's check of 8ee2d2a) ---------------------------------

-- The fake car standing with its rear axle at (0, y) heading north (vown's
-- tracked point, VEH.turnCar; the ref node is not the rear axle).
local function placeRear(VEH, game, y)
  game.car.x, game.car.y, game.car.th = 0, y, rad(90)
  FC.publish(game.car)
  if VEH.turnCar then
    local q = VEH.turnCar()
    game.car.y = game.car.y + (y - q.y)
    game.car.x = game.car.x - q.x
    FC.publish(game.car)
  end
end

-- Codex's anchored line: the front 4.3 m from the rear axle, a straight
-- start anchor x m right of the centre, carS = fromS (86 m), untilS given;
-- the car's rear axle at carS; vown's own cornerArc (the band's runs).
-- Returns the build, its record and how far the body went beyond the road
-- and the band, and VEH.turnMiss's verdict on it.
local function anchoredCase(deg, x, untilS, carS)
  carS = carS or 86
  local VEH, st, c, sent, game = unit()
  local d0 = st.dims
  st.dims = {front = 4.3, rear = FC.OVERHANG, halfWidth = d0.halfWidth}
  local nodes = junction(1.8, deg)
  local raw = P.build(copy(nodes), {hw = 3, smoothIter = 0, smoothZIter = 0})
  local wideFn = function(tw) return VEH.turnWide(tw) end
  local arc = VEH.cornerArc()
  arc.wide = wideFn
  local bf = LN.bounds("full", {halfWidth = HALF}, {trackMin = LN.TRACK_FLOOR})
  local road = P.build(copy(nodes), {hw = 3, corridor = 0.75, corridorZ = 0.35, bounds = bf, cornerArc = arc})
  st.path, st.win, st.turns = road, road, nil
  VEH.turnAfterBuild(c, road)
  local r = st.turns[1]
  r.state, r.tOk = "ok", st.t
  placeRear(VEH, game, carS)
  local straight = {}
  for y = 0, 200, 10 do straight[#straight + 1] = {x = x, y = y, z = 0, hw = 1.8} end
  local sp = P.build(straight, {hw = 3, smoothIter = 0, smoothZIter = 0})
  local path = P.build(copy(nodes), {hw = 3, corridor = 0.75, corridorZ = 0.35, bounds = bf, cornerArc = arc,
    anchor = {path = sp, untilS = untilS, fromS = carS, carS = carS}})
  local b = envBeyond(path, raw, r, st.dims, P.project(path, x, carS).s)
  local miss = VEH.turnMiss and path.turns[1].wide == true and VEH.turnMiss(c, path) or false
  return {VEH = VEH, st = st, c = c, sent = sent, path = path, r = r, beyond = b, game = game, miss = miss,
    carS = carS}
end

-- Not wide: the turn's controlled stop (k > G0) before the arc, or at once.
local function stopsFor(o)
  local st, path = o.st, o.path
  st.path, st.win = path, path
  local k = {rx = 0, ry = o.carS, fx = 0, fy = 1, speed = 3}
  o.VEH.turnStep(o.c, k, P.project(path, 0, o.carS), nil)
  return st.turnStopS
end

T.test("turn fix3 1: 120 deg, a straight start anchor into the band (untilS 96): no corner beyond the band",
  function()
  -- (Codex: x 0 at 86 m, the front corner 0.43 m beyond the band; on
  -- 8ee2d2a x -0.3 at 82 m: 0.28 m beyond, the car 7.8 m before the band)
  for _, cs in ipairs({{0, 86}, {-0.3, 82}, {0.3, 82}, {-0.6, 84}}) do
    local o = anchoredCase(120, cs[1], 96, cs[2])
    local wide = o.path.turns[1].wide == true
    local stopS = not wide and stopsFor(o) or nil
    print(string.format("    120 deg anchored x %.1f at %d: wide %s, beyond %.2f m, miss %s, stop %s, %s", cs[1], cs[2],
      tostring(wide), o.beyond, tostring(o.miss), tostring(stopS), table.concat(o.sent, " ")))
    T.ok(o.r.k > G0, "the road's arc is beyond G0")
    if wide then
      T.ok(o.beyond <= 0.01 or o.miss, string.format("the envelope inside the band (or refused): %.2f m beyond",
        o.beyond))
    else
      T.ok(o.r.close == true, "not wide: the car too close for the blend")
      T.ok(stopS ~= nil and stopS <= P.project(o.path, o.r.arc0.x, o.r.arc0.y).s - o.st.dims.front,
        "not wide: the controlled stop before the arc: " .. tostring(stopS))
      T.ok(table.concat(o.sent, " "):find("room", 1, true) ~= nil, "logged 'room': " .. table.concat(o.sent, " "))
    end
  end
  T.ok(anchoredCase(120, 0, 96).path.turns[1].wide ~= true, "Codex's case: the car 3.8 m before the band, no wide arc")
end)

T.test("turn fix3 2: Codex's 110 deg, anchor x 0.5 at the car (86 m, untilS 89.5): never over the bump beside the band",
  function()
  local o = anchoredCase(110, 0.5, 89.5)
  local bump = {x = -10.639, y = 99.185}
  local near = math.huge
  local d = o.st.dims
  local s0 = P.project(o.path, 0.5, 86).s
  local wide = o.path.turns[1].wide == true
  if wide then
    for _, p in ipairs(o.path.pts) do
      if p.s >= s0 then
        for _, al in ipairs({d.front, d.front / 2, 0, -d.rear}) do
          for _, sd in ipairs({-d.halfWidth, d.halfWidth}) do
            local x, y = p.x + al * p.tx + sd * p.ty, p.y + al * p.ty - sd * p.tx
            near = min(near, sqrt((x - bump.x) ^ 2 + (y - bump.y) ^ 2))
          end
        end
      end
    end
  end
  local stopS = not wide and stopsFor(o) or nil
  print(string.format("    110 deg anchored: wide %s, beyond %.2f m, miss %s, nearest corner to the bump %.2f m, stop %s",
    tostring(wide), o.beyond, tostring(o.miss), near, tostring(stopS)))
  if wide then
    T.ok(o.beyond <= 0.01 and not o.miss, string.format("the envelope inside the band: %.2f m beyond", o.beyond))
    T.ok(near > 0.3, string.format("no corner at the bump: %.2f m", near))
  else
    T.ok(stopS ~= nil, "not wide: the controlled stop")
  end
end)

T.test("turn fix3 3: a build whose envelope leaves the band is refused ('band_miss'): no wide arc, the stop", function()
  local VEH, st, c, sent = unit()
  local wideFn = function(tw) return VEH.turnWide(tw) end
  local nodes = junction(1.8)
  -- (vown's own cornerArc: the band's runs before and after the arc)
  local arc = VEH.cornerArc()
  arc.wide = wideFn
  local bf = LN.bounds("full", {halfWidth = HALF}, {trackMin = LN.TRACK_FLOOR})
  local function vbuild() return P.build(copy(nodes), {hw = 3, corridor = 0.75, corridorZ = 0.35, bounds = bf, cornerArc = arc}) end
  local road = vbuild()
  st.path, st.win, st.turns = road, road, nil
  VEH.turnAfterBuild(c, road)
  local r = st.turns[1]
  r.state, r.tOk = "ok", st.t
  local wide = vbuild()
  T.ok(wide.turns[1].wide == true, "accepted, the car far: wide")
  local m0 = VEH.turnMiss and VEH.turnMiss(c, wide)
  T.ok(m0 == false, "its envelope inside the probed band: no miss")
  -- (the probe's reach cut to the half-width: the same line now leaves it)
  local hw = st.dims.halfWidth
  for _, p in ipairs(r.line) do p.bl, p.br = hw, hw end
  T.ok(VEH.turnMiss(c, wide) == true, "beyond the cut band: a miss")
  T.ok(r.noWide == true and table.concat(sent, " "):find("room", 1, true) ~= nil, "the record refused, logged")
  T.ok(vbuild().turns[1].wide ~= true, "no wide arc for this build's rebuild")
  local k = {rx = 0, ry = 80, fx = 0, fy = 1, speed = 5}
  st.path, st.win = road, road
  VEH.turnStep(c, k, P.project(road, 0, 80), nil)
  T.ok(st.turnStopS ~= nil, "k > G0: the stop before the arc")
  -- (a miss is the build's: buildWindow clears it after its rebuild)
  r.noWide = nil
  T.ok(vbuild().turns[1].wide == true, "a later build may drive it again (its own check)")
end)

-- 0.4.7 d2 fix 7: the lane mode's empty corner (VEH.cornerClear,
-- VEH.cornerOpenOpts): the corner's span takes the whole road's bounds only
-- when no tracked oncoming or crossing car can reach it before the car has
-- cleared it + CORNER_CLEAR_T.
T.test("open corner: an empty junction turn is open; an oncoming or crossing car within reach keeps the lane", function()
  local VEH, st = unit()
  local k = {x = 0, y = 0}
  local function onc(ds, v) return {class = "oncoming", ds = ds, speed = v, cosPsi = -1, len = 4.5} end
  local cases = {
    {"no traffic", {}, true},
    {"an oncoming car at 60 m, 15 m/s", {a = onc(60, 15)}, false},
    {"an oncoming car at 400 m, 10 m/s", {a = onc(400, 10)}, true},
    {"a stopped car facing us beyond the span", {a = {class = "stopped", ds = 80, speed = 0, cosPsi = -1, len = 4.5}}, true},
    {"a stopped car facing us in the span", {a = {class = "stopped", ds = 20, speed = 0, cosPsi = -1, len = 4.5}}, false},
    {"a crossing car near the junction", {a = {class = "crossing", x = k.x + 15, y = k.y + 30, speed = 5}}, false},
    {"a lead car ahead", {a = {class = "lead", ds = 25, speed = 8, cosPsi = 1, len = 4.5}}, true},
  }
  for _, cs in ipairs(cases) do
    st.traffic = {tracks = cs[2]}
    T.eq(VEH.cornerClear(30) == true, cs[3], cs[1])
  end
  -- the window's precheck: the lane mode's opts only with an empty corner ahead
  local pts = copy(junction(1.8))
  st.traffic = {tracks = {}}
  local opts = {anchor = {carS = 0, fromS = 0, untilS = 30}}
  VEH.cornerOpenOpts(opts, pts, 0.2)
  T.ok(type(opts.cornerOpen) == "function" and type(opts.boundsOpen) == "function", "empty: the open corner's opts")
  T.ok(opts.cornerArc and opts.cornerArc.kMax == nil and opts.cornerArc.wide == nil,
    "the lane mode's arc: no turn records")
  st.traffic = {tracks = {a = onc(60, 15)}}
  local shut = {anchor = {carS = 0, fromS = 0, untilS = 30}}
  VEH.cornerOpenOpts(shut, pts, 0.2)
  T.ok(shut.cornerOpen == nil and shut.cornerArc == nil, "an oncoming car within reach: the lane window as before")
  st.traffic = nil
end)

T.test("q90: corner waits build a departure profile only when arrival timing can change the decision", function()
  local VEH, st = unit()
  st.cornerWait = {}
  local builds = 0
  VEH.waitClearTime = function()
    builds = builds + 1
    return 8
  end
  local function check(track, clear, id, dA)
    st.traffic = {tracks = {car = track}}
    local actual, blocker = VEH.cornerClear(30, 0, dA)
    T.eq(actual, clear, "corner clearance")
    T.eq(blocker, id, "blocking car")
  end
  local function oncoming(s, speed)
    return {class = "oncoming", ds = s, speed = speed, cosPsi = -1, len = 4.5}
  end
  for _ = 1, 120 do
    check(oncoming(50, 8), false, "car")
  end
  check(oncoming(20, 0), false, "car")
  check(oncoming(6, 0.5), true, nil, 12)
  check({class = "lead", ds = 20}, true)
  local k = VEH.turnCar()
  check({class = "crossing", x = k.x, y = k.y + 55, speed = 5}, false, "car")
  T.eq(builds, 0, "settled decisions skip the departure profile")
  check(oncoming(85, 8), false, "car")
  check(oncoming(120, 8), true)
  T.eq(builds, 2, "borderline arrivals use the current departure profile")
end)

-- 0.4.10 39b (log 4.12. ge_t ~207.6, x -1106.8 y -162.5): an 89 deg right
-- turn in hw 2.6 (the route's arc R 2.3 m, k 0.43 > kMax) whose wide arc the
-- probe accepted far before; the lane mode (an oncoming car seen) had no
-- turn records, so the turn woke 5 m before it, too close for the wide arc
-- ("room" "close", gap -5.86) and the run parked there.
local EVE = -89
T.test("39b evening turn: 89 deg right in hw 2.6, flat ground inside: the wide arc, through without parking", function()
  local r = drive(junction(2.6, EVE), 8, nil, {hw = 2.6})
  print(string.format("    39b turn: k max %.3f (kMax %.3f), s %.0f of J %.0f, %s", r.kMax, KMAX, r.s, r.jS, phases(r)))
  print("    trail: " .. r.trail)
  T.ok(phases(r):find("wide", 1, true) ~= nil, "the probe accepted the band: " .. phases(r))
  T.ok(r.s >= r.jS + 60 and not r.trail:find("turn_room", 1, true), "drove through, no turn_room: " .. r.trail)
  T.ok(r.kMax <= KMAX * 1.05, string.format("driven k %.3f <= kMax %.3f", r.kMax, KMAX))
end)

-- (q107: the run ended at the stop; the crawl's late turn-in stays on the road)
T.test("39b evening turn without the probe's proof (a ditch inside the turn): a stop, then the crawl round the ditch",
  function()
  local function drop(x, y) return x > 2.8 and x < 9 and y > 86 and y < 97.2 end
  local function ground(x, y) return drop(x, y) and -1.5 or 0 end
  local r = drive(junction(2.6, EVE), 8, ground, {hw = 2.6, drop = drop, car = {rearTracks = true}})
  print(string.format("    39b refused: s %.1f (J %.0f), nearest J %.1f m, %s", r.s, r.jS, r.minJ, phases(r)))
  T.ok(phases(r):find("room:height crawl:start crawl:done", 1, true) ~= nil, "refused, then crawled: " .. phases(r))
  T.ok(r.hole > 0 and not r.overDrop, "no body corner over the ditch")
  T.ok(r.s >= r.jS + 60 and not r.trail:find("parked", 1, true), "drove on: " .. r.trail)
end)

-- (the lane window's case in the drive: the wide arc withheld, as by an
-- oncoming car at the turn, until the car has waited; 0.4.9 stopped the
-- front 1 m before the arc, past the wide arc's blend place: "close", parked)
T.test("39b evening turn withheld until the car waits: the stop leaves the wide arc's blend; then through, no "
  .. "turn_room", function()
  local waited, release, orig, samples = 0, nil, nil, {}
  local r = drive(junction(2.6, EVE), 10, nil, {hw = 2.6, onFrame = function(game, vown, st)
    local VEH = vown.debugVeh()
    if not orig then
      orig = VEH.turnHeld
      VEH.turnHeld = function() return release == nil or orig() end
    end
    if release == nil and FC.speed(game.car) < 0.2 and game.t > 2 then
      waited = waited + 0.05
      if waited > 1.5 then release = game.t end
    end
  end})
  for _, m in ipairs(r.game.vmsgs) do
    if m.kind == "turn_sample" then samples[#samples + 1] = m.fields or m end
  end
  print(string.format("    39b withheld: released at %s, s %.0f of J %.0f, %s", tostring(release), r.s, r.jS, phases(r)))
  print("    trail: " .. r.trail)
  local sm = samples[1]
  if sm then
    print(string.format("    turn_sample: need_r %s need_w %s room %s chosen_r %s drv_r %s lat_max %s v_in %s lane %s %s",
      tostring(sm.need_r), tostring(sm.need_w), tostring(sm.room), tostring(sm.chosen_r), tostring(sm.drv_r),
      tostring(sm.lat_max), tostring(sm.v_in), tostring(sm.lane), tostring(sm.outcome)))
  end
  T.ok(release ~= nil, "the car stopped and waited before the turn")
  T.ok(r.s >= r.jS + 60 and not r.trail:find("turn_room", 1, true), "then drove through, no turn_room: " .. r.trail)
  T.ok(not phases(r):find("close", 1, true), "never too close for the wide arc: " .. phases(r))
  T.ok(sm ~= nil and sm.outcome == "driven" and sm.need_r ~= nil and sm.drv_r ~= nil, "one turn_sample, driven")
end)

-- (D round 3) the lane mode in the drive: an oncoming car at the turn (the
-- lane windows: VEH.laneOn, the corner not clear) until the car has waited;
-- no wide arc of the lane's own (VEH.TURN_LANE_WIDE off): the stop at the
-- planned place, then the full window's wide arc once the car is gone
T.test("39b evening turn in the lane mode: stops at the planned stop, drives once the oncoming car is gone, no close",
  function()
  local waited, release, saved, lanes, at = 0, nil, nil, 0, nil
  local r = drive(junction(2.6, EVE), 10, nil, {hw = 2.6, onFrame = function(game, vown, st)
    local VEH = vown.debugVeh()
    if not saved then
      saved = {laneOn = VEH.laneOn, cornerClear = VEH.cornerClear}
      VEH.laneOn = function(pts) return release == nil or saved.laneOn(pts) end
      VEH.cornerClear = function(...) if release == nil then return false end return saved.cornerClear(...) end
    end
    if release == nil and st.path and st.path.lineMode == "lane" then lanes = lanes + 1 end
    if release == nil and FC.speed(game.car) < 0.2 and game.t > 2 then
      waited = waited + 0.05
      if waited > 1.5 then
        release = game.t
        local q, rec = VEH.turnCar(), st.turns and st.turns[1]
        at = {stop = st.turnStopS, car = q and P.project(st.path, q.x, q.y).s, plan = rec and rec.planStop}
      end
    end
  end})
  print(string.format("    39b lane: released at %s, lane frames %d, s %.0f of J %.0f, %s", tostring(release), lanes,
    r.s, r.jS, phases(r)))
  print(string.format("    39b lane: stood at %s, its stop %s, planned %s", tostring(at and at.car),
    tostring(at and at.stop), tostring(at and at.plan)))
  print("    trail: " .. r.trail)
  T.ok(lanes > 0, "the lane mode's windows before the turn")
  T.ok(release ~= nil, "the car stopped and waited")
  T.ok(at and at.plan == true and at.stop and at.car and abs(at.car - at.stop) < 1.0,
    "at the planned stop (the wide arc's blend place, latched)")
  T.ok(r.s >= r.jS + 60 and not r.trail:find("turn_room", 1, true), "then drove through, no turn_room: " .. r.trail)
  T.ok(not phases(r):find("close", 1, true), "never too close for the wide arc: " .. phases(r))
  T.ok(r.kMax <= KMAX * 1.05, string.format("driven k %.3f <= kMax %.3f", r.kMax, KMAX))
end)

T.test("39b lane window: the turn planned without an arc; its wide arc only while its swept area is clear", function()
  local VEH, st = unit()
  local pts = copy(junction(2.6, EVE))
  local turns = VEH.lanePlanTurns(pts)
  T.ok(turns and #turns == 1 and turns[1].plan == true and turns[1].line ~= nil and turns[1].wide == nil,
    "a closed lane window plans the turn's record and its wide line, never driven by it")
  local tw = turns and turns[1]
  local function onc(ds, v) return {class = "oncoming", ds = ds, speed = v, cosPsi = -1, len = 4.5} end
  st.traffic = {tracks = {}}
  T.ok(VEH.turnLaneClear(tw), "no traffic: the turn is clear")
  st.traffic = {tracks = {a = onc(110, 12)}}
  T.ok(not VEH.turnLaneClear(tw), "an oncoming car reaching the turn during the pass: not clear (today's lane line)")
  st.traffic = {tracks = {a = onc(900, 10)}}
  T.ok(VEH.turnLaneClear(tw), "an oncoming car far beyond the pass: clear")
  -- the open lane window's arc: (D round 3) no wide arc in 0.4.10
  st.traffic = {tracks = {}}
  local opts = {anchor = {carS = 0, fromS = 0, untilS = 30}}
  VEH.cornerOpenOpts(opts, pts, 0.2)
  T.ok(VEH.TURN_LANE_WIDE == false and opts.cornerArc and opts.cornerArc.kMax == nil and opts.cornerArc.wide == nil,
    "the open lane window's arc: no kMax, no wide arc (pre-0.4.10)")
  print("    PENDING 39b lane window's own wide arc behind turnLaneClear: the lane mode's wide arc disabled in 0.4.10")
  st.traffic = nil
end)

-- L3b (learning-plan 3 L3): a junction's inner corner cut onto proven ground.
T.test("L3b junction cut: proven flat material inside both legs -> a larger radius; a kerb or a car there -> none",
  function()
  local VEH, st = unit()
  local nodes = junction(3.0, 90)
  local iJ = nil
  for i, p in ipairs(nodes) do
    if p.x == J.x and p.y == J.y then p.junction, iJ = true, i end
  end
  local function arcR(cut)
    local bf = LN.bounds("full", {halfWidth = HALF}, {trackMin = LN.TRACK_FLOOR})
    local arc = {inset = HALF + LN.EDGE_MARGIN + LN.TRACK_FLOOR, cutExt = cut}
    local ps = copy(nodes)
    ps[iJ].junction = true
    local path = P.build(ps, {hw = 3, corridor = 0.75, corridorZ = 0.35, bounds = bf, cornerArc = arc})
    local c = path.corners and path.corners[1]
    return c and c.R or 0
  end
  local r0, r1 = arcR(nil), arcR(function() return 1.5 end)
  print(string.format("    L3b: R without the cut %.2f m, with 1.5 m proven %.2f m", r0, r1))
  T.ok(r1 > r0 + 0.5, string.format("the cut's arc is wider: R %.2f > %.2f", r1, r0))
  -- vown's proof: the outer survey's flat extents (xL / xR, within the
  -- window's material extent) on the inner side of both legs
  st.edgeMap = {n = 0}
  local savedK = VEH.kerbsFn
  local src = copy(nodes)
  local crn = {d1x = 0, d1y = 1, d2x = -1, d2y = 0, vx = J.x, vy = J.y, f = iJ}
  local function survey(xL)
    VEH.kerbsFn = function() return function() return {}, {}, {xL = xL, xR = {}} end end
  end
  st.traffic = {tracks = {}}
  survey({[iJ - 1] = 4.2, [iJ + 1] = 4.6})
  -- (D round 3) disabled in 0.4.10: route-distance gating pending (Codex re-review)
  T.eq(VEH.junctionCut(src, crn, iJ - 1, iJ + 1), 0, "VEH.L3B_CUT off: no cut even proven")
  print("    PENDING L3b cut 1.2 on proven legs: disabled in 0.4.10: route-distance gating pending (Codex re-review)")
  survey({[iJ - 1] = 4.2})
  T.eq(VEH.junctionCut(src, crn, iJ - 1, iJ + 1), 0, "one leg unproven (a kerb, grass, no material): no cut")
  survey({[iJ - 1] = 4.2, [iJ + 1] = 4.6})
  st.traffic = {tracks = {a = {class = "crossing", x = J.x - 5, y = J.y, speed = 4}}}
  T.eq(VEH.junctionCut(src, crn, iJ - 1, iJ + 1), 0, "a crossing car at the corner: no cut")
  VEH.kerbsFn, st.edgeMap, st.traffic = savedK, nil, nil
end)


-- D fix round (Codex critical review of package D)
local EDGE = require("fearless/edge")
local MX = require("fearless/matext")

-- east along y = 80 from x = -150, a 20 m radius bend north to (0, 100),
-- north to J2 (0, 120), then right (east): a bending approach
local J2 = {x = 0, y = 120}
local function bendApproach(hw)
  local out = {}
  for x = -150, -20, 10 do out[#out + 1] = {x = x, y = 80, z = 0, hw = hw} end
  for a = 15, 90, 15 do
    local th = rad(-90 + a)
    out[#out + 1] = {x = -20 + 20 * cos(th), y = 100 + 20 * sin(th), z = 0, hw = hw}
  end
  out[#out + 1] = {x = 0, y = 110, z = 0, hw = hw}
  out[#out + 1] = {x = J2.x, y = J2.y, z = 0, hw = hw}
  for d = 10, 100, 10 do out[#out + 1] = {x = d, y = 120, z = 0, hw = hw} end
  return out
end
local function mxAll(pts, l, r) for _, p in ipairs(pts) do p.mxL, p.mxR = l, r end return pts end
local function onc(ds, v) return {class = "oncoming", ds = ds, speed = v, cosPsi = -1, len = 4.5} end
-- (D round 3, senior decision) not shipped in 0.4.10: the lane mode's wide
-- arc (VEH.TURN_LANE_WIDE) and the L3b cut (VEH.L3B_CUT); their checks that
-- expect them on are pending
local function pending(what, why) print(string.format("    PENDING %s: %s", what, why)) end
local LANE_WIDE_OFF = "the lane mode's wide arc disabled in 0.4.10 (VEH.TURN_LANE_WIDE)"
local L3B_OFF = "disabled in 0.4.10: route-distance gating pending (Codex re-review)"

T.test("D fix 1: a bending approach, an oncoming car 40 m before the turn along the route: closed, no wide arc",
  function()
  local VEH, st = unit()
  local pts = mxAll(copy(bendApproach(2.6)), 9, 9)
  local tw = nil
  for _, t in ipairs(VEH.lanePlanTurns(pts) or {}) do
    if (t.vx - J2.x) ^ 2 + (t.vy - J2.y) ^ 2 < 4 then tw = t end
  end
  T.ok(tw and tw.line and tw.sA and tw.sB, "the turn's record with its swept area on the route's s")
  if not tw then return end
  local proj = ((tw.lineIn[1] or tw.line[1]).x - pts[1].x) * tw.d1x + ((tw.lineIn[1] or tw.line[1]).y - pts[1].y) * tw.d1y
  print(string.format("    fix 1: swept area s %.1f..%.1f on the route, %.1f by the entry projection", tw.sA, tw.sB, proj))
  st.traffic = {tracks = {}}
  T.ok(VEH.turnLaneClear(tw, 0), "no traffic: clear")
  st.traffic = {tracks = {a = onc(tw.sA - 40, 2)}}
  T.ok(not VEH.turnLaneClear(tw, 0), "an oncoming car 40 m before the turn (route distance): closed")
  -- the open lane window's arc: no wide arc for it
  local saved = VEH.turnWide
  VEH.turnWide = function() return true end
  local opts = {anchor = {carS = 0, fromS = 0, untilS = 30}}
  VEH.cornerOpenOpts(opts, pts, 0.2)
  T.ok(not (opts.cornerArc and opts.cornerArc.wide), "the lane window's wide arc is withheld")
  VEH.turnWide = saved
  -- a window built with the arc open and wide: shut once the area closes
  local raw = P.build(copy(pts), {hw = 3, smoothIter = 0, smoothZIter = 0})
  local win = raw
  win.corners = {{tA = tw.sA, tB = tw.sB}}
  local k = {rx = pts[1].x, ry = pts[1].y, z = 0}
  T.ok(VEH.cornerShut(win, k), "cornerShut: the wide turn's swept area is no longer clear")
  st.traffic = {tracks = {}}
  T.ok(not VEH.cornerShut(win, k), "cornerShut: clear, kept")
  st.traffic = nil
  -- path widenTurns: the lane mode's wide arc only on a span its open check found clear
  local function twides(open)
    local bf = LN.bounds("full", {halfWidth = HALF}, {trackMin = LN.TRACK_FLOOR})
    local arc = {inset = HALF + LN.EDGE_MARGIN + LN.TRACK_FLOOR, kMax = KMAX, wide = function() return true end}
    local o = {hw = 3, corridor = 0.75, corridorZ = 0.35, bounds = bf, cornerArc = arc}
    if open ~= nil then
      o.cornerOpen = function() return open end
      o.boundsOpen = function(ps) return bf(ps) end
    end
    local path = P.build(copy(junction(1.8)), o)
    local n = 0
    for _, p in ipairs(path and path.pts or {}) do if p.twide then n = n + 1 end end
    return n
  end
  local nFull, nShut = twides(nil), twides(false)
  print(string.format("    fix 1: widened samples full %d, lane closed %d", nFull, nShut))
  T.ok(nFull > 0 and nShut == 0, "a closed lane corner: no wide arc's bounds (full mode: as before)")
end)

T.test("D fix 2: L3b through the real survey (material extents, flat outer records): cut > 0; one leg unproven: 0",
  function()
  local VEH, st = unit()
  local nodes = junction(3.0, 90)
  local iJ = nil
  for i, p in ipairs(nodes) do if p.x == J.x and p.y == J.y then iJ = i end end
  local function cutWith(post)
    local pts = copy(nodes)
    pts[iJ].junction = true
    MX.windowExtents(pts, function() return "asphalt" end, function() return true end)
    if post then post(pts) end
    local map = EDGE.newMap({outer = true})
    local w = R.newWorld({ground = function() return 0 end})
    EDGE.probeStart(pts, map, R.caster(w), J.x, J.y - 40, 0)
    st.edgeMap = map
    local crn = {d1x = 0, d1y = 1, d2x = -1, d2y = 0, vx = J.x, vy = J.y}
    st.traffic = {tracks = {}}
    local e = VEH.junctionCut(pts, crn, iJ - 1, iJ + 1)
    st.edgeMap, st.traffic = nil, nil
    return e, pts
  end
  local e1, p1 = cutWith(nil)
  print(string.format("    fix 2: mxL %s / %s, cut %.2f", tostring(p1[iJ - 1].mxL), tostring(p1[iJ + 1].mxL), e1))
  T.eq(e1, 0, "VEH.L3B_CUT off: no cut")
  pending("D fix 2 cut > 0 through mxCap", L3B_OFF)
  local e2 = cutWith(function(pts) pts[iJ + 1].mxL = nil end)
  T.eq(e2, 0, "the out leg without its material extent: no cut")
end)

T.test("D fix 3: the lane mode's wide arc needs the window's material proof over the arc's excursion", function()
  local VEH, st = unit()
  -- (the 110 deg left turn in hw 1.8: its wide arc leaves the given width)
  local base = copy(junction(1.8))
  local tw = (VEH.lanePlanTurns(base) or {})[1]
  T.ok(tw ~= nil and tw.line ~= nil, "the turn's record")
  if not tw then return end
  T.ok(not VEH.turnMatOk(tw, mxAll(copy(base), 1.8, 1.8)), "grass right beyond the road (mx = hw): no wide arc")
  T.ok(not VEH.turnMatOk(tw, copy(base)), "no material proof: no wide arc")
  T.ok(VEH.turnMatOk(tw, mxAll(copy(base), 9, 9)), "the road's material 9 m out: the wide arc")
  T.ok(not VEH.turnMatOk(tw, mxAll(copy(base), 1.8, 9)), "the inner (left) side grass: no wide arc")
  local saved = VEH.turnWide
  VEH.turnWide = function() return true end
  st.traffic = {tracks = {}}
  local opts = {anchor = {carS = 0, fromS = 0, untilS = 30}}
  local grass = mxAll(copy(base), 1.8, 1.8)
  VEH.cornerOpenOpts(opts, grass, 0.2)
  T.ok(opts.cornerArc and opts.cornerArc.wide == nil, "lane window on flat grass: no wide arc")
  local opts2 = {anchor = {carS = 0, fromS = 0, untilS = 30}}
  VEH.cornerOpenOpts(opts2, mxAll(copy(base), 9, 9), 0.2)
  T.ok(opts2.cornerArc and opts2.cornerArc.wide == nil, "lane window on proven road material: still none in 0.4.10")
  pending("D fix 3 lane window's wide arc on proven material", LANE_WIDE_OFF)
  VEH.turnWide, st.traffic = saved, nil
end)

-- a record from a full build of junction(1.8) (110 deg, k > G0)
local function recOf(VEH, st, c)
  local path = build(junction(1.8), nil, KMAX)
  st.path, st.win = path, path
  VEH.turnAfterBuild(c, path)
  return st.turns and st.turns[1], path
end
local function kAt(path, y, v)
  return {rx = 0, ry = y, z = 0, fx = 0, fy = 1, speed = v, u = v, r = 0}, P.project(path, 0, y)
end

T.test("D fix 4: the lane and full windows share a record: its k from every new window's turn", function()
  local VEH, st, c = unit()
  local r, path = recOf(VEH, st, c)
  T.ok(r ~= nil and path.turns[1].k > G0, "a record of a turn sharper than G0")
  r.k = 0.22
  VEH.turnAfterBuild(c, path)
  T.ok(abs(r.k - path.turns[1].k) < 1e-9, string.format("refreshed: k %.3f (was 0.22)", r.k))
  r.k, r.state = 0.22, "rejected"
  local k, pr = kAt(path, 40, 5)
  VEH.turnStep(c, k, pr, nil)
  T.ok(st.turnStopS ~= nil, "the window's k > G0: the stop before the turn")
end)

T.test("D fix 5 (round 3): the hold's clock starts standing at the record's stop; a band miss: no rebuild, "
  .. "its turn_room stop", function()
  local VEH, st, c = unit()
  local r, path = recOf(VEH, st, c)
  r.state, r.tOk = "ok", st.t - 10
  -- (the run's start, standing ~80 m before the stop: held, no clock)
  local k, pr = kAt(path, 2, 0)
  VEH.turnStep(c, k, pr, nil)
  local stopS = st.turnStopS
  T.ok(st.turnHold == true and r.tHold == nil and stopS ~= nil, "standing far before its stop: held, no clock")
  st.t = st.t + VEH.TURN_HOLD_MAX_S + 1
  VEH.turnStep(c, k, pr, nil)
  T.ok(r.state == "ok", "no hold_max far before the stop: " .. tostring(r.why))
  if not stopS then return end
  k, pr = kAt(path, P.pointAt(path, stopS - 1).y, 0)
  st.laneBuild = {}
  st.traffic = {tracks = {[42] = {class = "oncoming", cosPsi = -1, ds = 20, speed = 5}}}
  VEH.turnStep(c, k, pr, nil)
  T.ok(r.tHold == nil and st.turnHold, "a tracked meeting pauses the lane window's clock")
  st.traffic.tracks = {}
  VEH.turnStep(c, k, pr, nil)
  T.ok(r.tHold ~= nil and st.turnHold == true, "the unreleased lane window's clock runs after the car leaves")
  st.t = st.t + VEH.TURN_HOLD_MAX_S + 0.1
  VEH.turnStep(c, k, pr, nil)
  T.ok(r.state == "rejected" and r.why == "hold_max", "after TURN_HOLD_MAX_S there: refused, " .. tostring(r.why))
  T.ok(st.turnStopS ~= nil and abs(st.turnStopS - stopS) < 0.3 and st.turnEnd == r,
    "today's turn_room stop (the same place) and the run's end standing there")
  -- a band miss: the record's for good, no rebuild loop, no hold
  local VEH2, st2, c2 = unit()
  local r2, path2 = recOf(VEH2, st2, c2)
  r2.state, r2.tOk, r2.noWide = "ok", st2.t - 10, true
  local n = 0
  local reb = function() n = n + 1 return false end
  local k2, pr2 = kAt(path2, 40, 5)
  for _ = 1, 4 do
    VEH2.turnStep(c2, k2, pr2, reb)
    st2.t = st2.t + VEH2.TURN_RETRY + 0.01
  end
  T.ok(n == 0 and not st2.turnHold and r2.noWide == true, "a band miss: no rebuild for the same arc, no hold: " .. n)
  local s2 = st2.turnStopS
  T.ok(s2 ~= nil, "its stop before the turn")
  if not s2 then return end
  k2, pr2 = kAt(path2, P.pointAt(path2, s2 - 1).y, 0)
  VEH2.turnStep(c2, k2, pr2, reb)
  T.ok(r2.retries == 1 and not st2.turnEnd and st2.turnHold, "standing at it: the first re-probe holds the car")
end)

T.test("D fix 6: the earlier stop only where the car can brake for it; once adopted it stays", function()
  local VEH, st, c, _, game = unit()
  st.dims = {front = 3.7, rear = 1.0, halfWidth = 0.95, wheelbase = 2.7, track = 1.55}
  local r, path = recOf(VEH, st, c)
  T.ok(r and r.line and r.line[1], "the record's probe line")
  if not (r and r.line) then return end
  r.state, r.tOk = "ok", st.t - 10
  local q0 = P.project(path, r.line[1].x, r.line[1].y)
  local sB = q0.s - VEH.turnBlend() - VEH.TURN_PLAN_GAP
  local yAt = function(s) return P.pointAt(path, s).y end
  local cap = CL.vown(game).stopCap()
  local v = math.sqrt(2 * cap * 3) + 3
  local k, pr = kAt(path, yAt(sB - 3), v)
  VEH.turnStep(c, k, pr, nil)
  T.ok(not r.planStop and st.turnStopS and st.turnStopS > sB + 0.5,
    string.format("%.1f m/s 3 m before it: not adopted (stop %.2f, sB %.2f)", v, st.turnStopS or -1, sB))
  st.turnStopS = nil
  k, pr = kAt(path, yAt(sB - 20), 3)
  VEH.turnStep(c, k, pr, nil)
  T.ok(r.planStop and st.turnStopS and abs(st.turnStopS - sB) < 0.3, "reachable: adopted at " .. tostring(st.turnStopS))
  k, pr = kAt(path, yAt(sB + 0.1), 0.5)
  VEH.turnStep(c, k, pr, nil)
  T.ok(st.turnStopS and abs(st.turnStopS - sB) < 0.3, "10 cm past it: kept, not 2.7 m on: " .. tostring(st.turnStopS))
  -- (D round 3) the arc refused after it was adopted: the latched stop stays
  r.state, r.why = "rejected", "test"
  VEH.turnStep(c, k, pr, nil)
  T.ok(st.turnStopS and abs(st.turnStopS - sB) < 0.3, "refused afterwards: kept, not on: " .. tostring(st.turnStopS))
  -- the wide arc adopted (driven): the latch goes
  r.state, r.why = "ok", nil
  path.turns[1].wide = true
  k, pr = kAt(path, yAt(sB - 3), 3)
  VEH.turnStep(c, k, pr, nil)
  T.ok(not r.planStop and r.wideOn, "driven: the latch cleared")
  -- dropped again at speed 1.5 m before it: not reachable, today's stop, never a 1.5 m stop at 15 m/s
  path.turns[1].wide = nil
  k, pr = kAt(path, yAt(sB - 1.5), 15)
  VEH.turnStep(c, k, pr, nil)
  T.ok(not r.planStop and st.turnStopS and st.turnStopS > sB + 0.5,
    "dropped at 15 m/s: no new planned stop, today's stop " .. tostring(st.turnStopS))
end)

T.test("D fix 7: nine sharp turns in a window: the farthest record goes, the nearest stays", function()
  local VEH, st, c = unit()
  local turns = {}
  for i = 1, 9 do
    turns[i] = {vx = 0, vy = 10 * i + 5, d1x = 0, d1y = 1, d2x = 1, d2y = 0, k = 0.5, kMax = KMAX, c = 0.5, ax = 0,
      ay = 10 * i}
  end
  st.turns = nil
  VEH.turnAfterBuild(c, {turns = turns})
  local near, far = false, false
  for _, r in ipairs(st.turns) do
    if r.vy == 15 then near = true end
    if r.vy == 95 then far = true end
  end
  T.ok(#st.turns == VEH.TURN_MAX and near and not far, string.format("%d kept, nearest %s, farthest %s", #st.turns,
    tostring(near), tostring(far)))
end)

T.test("D fix 7 (round 3): a zigzag of ten turns whose first ones are the farthest in a straight line: the eviction "
  .. "keeps the nearest by route", function()
  local VEH, st, c = unit()
  -- east 100 m from the car, back west, then a tight zigzag beside the start
  local vs = {{100, 0}, {100, 5}, {0, 5}, {0, 10}, {20, 10}, {20, 15}, {0, 15}, {0, 20}, {20, 20}, {20, 25}}
  local nodes = {{x = 0, y = 0, z = 0, hw = 3}}
  for _, v in ipairs(vs) do nodes[#nodes + 1] = {x = v[1], y = v[2], z = 0, hw = 3} end
  nodes[#nodes + 1] = {x = 40, y = 25, z = 0, hw = 3}
  local path = P.build(nodes, {hw = 3, smoothIter = 0, smoothZIter = 0})
  local turns = {}
  for i, v in ipairs(vs) do
    local a, b = nodes[i], nodes[i + 2]
    local l1 = sqrt((v[1] - a.x) ^ 2 + (v[2] - a.y) ^ 2)
    local l2 = sqrt((b.x - v[1]) ^ 2 + (b.y - v[2]) ^ 2)
    turns[i] = {vx = v[1], vy = v[2], d1x = (v[1] - a.x) / l1, d1y = (v[2] - a.y) / l1, d2x = (b.x - v[1]) / l2,
      d2y = (b.y - v[2]) / l2, k = 0.5, kMax = KMAX, c = 0.5, ax = v[1], ay = v[2]}
  end
  path.turns = turns
  st.turns = nil
  VEH.turnAfterBuild(c, path)
  local kept = {}
  for _, r in ipairs(st.turns) do kept[r.vx .. "," .. r.vy] = true end
  T.ok(#st.turns == VEH.TURN_MAX, "kept " .. #st.turns)
  T.ok(kept["100,0"] and kept["100,5"], "the first two by route (the farthest in a straight line) kept")
  T.ok(not kept["20,20"] and not kept["20,25"], "the last two by route go")
end)

T.test("D fix 8 + 9: a closed lane turn is re-checked at the retry's rate; the run's end flushes the samples",
  function()
  local VEH, st, c = unit()
  local r, path = recOf(VEH, st, c)
  r.state, r.tOk = "ok", st.t - 10
  path.lineMode = "lane"
  local n, saved = 0, VEH.turnLaneClear
  VEH.turnLaneClear = function() n = n + 1 return true end
  local k, pr = kAt(path, 40, 5)
  local reb = 0
  local function rebuild() reb = reb + 1 return false end
  for _ = 1, 6 do
    VEH.turnStep(c, k, pr, rebuild)
    st.t = st.t + 0.05
  end
  VEH.turnLaneClear = saved
  -- (D round 3: VEH.TURN_LANE_WIDE off, the lane window's laneKey rebuilds
  -- the full window once the oncoming car is gone)
  T.ok(n == 0 and reb == 0 and r.tReb ~= nil, "a lane window: no rebuild for the arc, its gate not used: " .. n .. "/" .. reb)
  path.lineMode = nil
  st.t = st.t + VEH.TURN_RETRY
  for _ = 1, 6 do
    VEH.turnStep(c, k, pr, rebuild)
    st.t = st.t + 0.05
  end
  T.ok(reb == 1, "a full window: rebuilt once in 0.3 s: " .. reb)
  local got = {}
  local c2 = {send = function(kind, _, f) if kind == "turn_sample" then got[#got + 1] = f.outcome end end}
  r.vIn, r.hits0, r.sampled = 8, 0, nil
  st.hits = {{t = st.t}}
  VEH.turnFlush(c2)
  T.eq(got[1], "contact", "a crash mid-turn: contact")
  r.sampled, st.hits = nil, {}
  VEH.turnFlush(c2)
  T.eq(got[2], "run_end", "the run ends otherwise: run_end")
end)

local Q67_G0 = 0.219
local function blindBend()
  local nodes = junction(3.8, 90)
  for _, p in ipairs(nodes) do if p.x < -1 then p.hw = 2.6 end end
  return nodes
end

local function sbrAt(y)
  return {y = y, track = 1.75, wheelbase = 2.7, maxWheelAngle = math.atan(Q67_G0 * 2.7)}
end

T.test("q67: a blind empty 90 degree bend keeps the full-width arc and its slow cap", function()
  local checked, wide, lane, cap = false, false, false, nil
  local apexV = 0
  local r = drive(blindBend(), 6, nil, {hw = 3.8, g0 = Q67_G0, lanes = true, car = sbrAt(55),
    setup = function(game) FT.install(game, {}) end,
    onFrame = function(game, vown, st)
      local V = vown.debugVeh()
      if game.car.y > 76 then V.sightScan = function() return 17.9 end end
      if game.car.y > 77 and game.car.x > -12 then
        if st.traffic and st.traffic.ego and st.traffic.ego.lb == 1 then
          local gate = V.fullLineGate({u = FC.speed(game.car)}, nil)
          checked = checked or (gate and gate.clear == 17.9)
        end
        local rec = st.turns and st.turns[1]
        if not lane and st.laneMode == "lane" then
          lane = string.format("x %.2f y %.2f (%s)", game.car.x, game.car.y, tostring(st.path.turns ~= nil))
        end
        wide = wide or (rec and rec.wideOn == true)
        local caps = V.turnCaps(st.path)
        if caps then cap = caps[1][3] end
        if game.car.x < -0.5 and game.car.x > -4 then apexV = max(apexV, FC.speed(game.car)) end
      end
    end})
  T.ok(checked, "17.9 m would trigger the sight gate")
  T.ok(wide and not lane, "full-width arc with no lane switch at the bend: " .. tostring(lane) .. " " .. phases(r))
  T.eq(cap, 4, "the wide arc plans for 4 m/s")
  T.ok(apexV > 0 and apexV < 5, "measured speed stays below 5 m/s near the apex: " .. apexV)
  T.ok(r.s >= r.jS + 60 and not r.trail:find("parked", 1, true), "drove through: " .. r.trail)
end)

T.test("q67: a tracked oncoming car still holds the blind bend, then the turn releases the lane hold", function()
  local traffic, meet, waited, released, continued = nil, false, 0, nil, nil
  local car = sbrAt(55)
  local r = drive(blindBend(), 6, nil, {hw = 3.8, g0 = Q67_G0, lanes = true, car = car,
    setup = function(game)
      traffic = FT.install(game, {{id = 25871, path = {{-40, 100, 0}, {0, 100, 0}, {0, 0, 0}},
        s0 = 20, speed = 0.8, offset = 1.4, len = 4.9, wid = 2.04}})
    end,
    onFrame = function(game, vown, st)
      vown.debugVeh().sightScan = function() return 17.9 end
      meet = meet or (st.laneMode == "lane" and st.laneL and st.laneL.meetOnc and st.laneL.meetOnc.id == 25871)
      if not released and st.laneMode == "lane" and st.turnStopS and FC.speed(game.car) < 0.2
        and game.car.y > 68 and game.car.y < J.y then
        waited = waited + 1
        if waited == 25 then FT.remove(traffic, 25871) released = game.t end
      end
      if released and not continued and st.lineNow == "full" and FC.speed(game.car) > 0.5 then continued = game.t end
    end})
  T.ok(meet and released, "lane and meeting stop for the tracked oncoming car: " .. phases(r))
  T.ok(continued and continued - released < 3, "the traffic hold releases promptly: " .. tostring(continued))
  T.ok(r.s >= r.jS + 60 and not r.trail:find("parked", 1, true), "drove through after the meeting: " .. r.trail)
end)

local function retryBlindBend(narrow, backoff)
  local stood, passed, wide
  local nodes = blindBend()
  if narrow then for _, p in ipairs(nodes) do p.hw = 1.6 end end
  local car = sbrAt(73)
  car.rearTracks = narrow -- (the crawl)
  if backoff then car.gearbox = FC.gearbox({type = "dctGearbox"}) end
  local r = drive(nodes, 0, nil, {hw = 3.8, g0 = Q67_G0, car = car,
    setup = function(game) FT.install(game, {}) end,
    onFrame = function(game, vown, st)
      local r = st.turns and st.turns[1]
      if not stood and r and r.state == "probing" then
        local V = vown.debugVeh()
        local rear = V.turnCar()
        FC.place(game.car, backoff and 1.25 or 0, game.car.y + r.line[1].y + 0.92 - rear.y, nil, 0)
        if backoff then
          rear = V.turnCar()
          st.boTrace = {}
          for d = 18, 0, -1 do st.boTrace[#st.boTrace + 1] = {x = rear.x, y = rear.y - d, z = 0} end
        end
        stood = game.t
      end
      if narrow and not wide then
        local V = vown.debugVeh()
        wide = V.turnWide
        V.turnWide = function(tw)
          local rec = V.turnRec(tw)
          if rec and rec.state == "ok" then
            -- The probe provides too little clearance for the swept body.
            rec.bandL, rec.bandR = 0.3, 0.3
            for i = 1, #rec.bands.d do rec.bands.l[i], rec.bands.r[i] = 0.3, 0.3 end
            for _, p in ipairs(rec.line) do p.bl, p.br = 0.3, 0.3 end
          end
          return wide(tw)
        end
      end
      if not passed and game.car.x < -12 then passed = game.t end
    end})
  local n = 0
  for _, m in ipairs(r.events) do if (m.fields or m).phase == "retry" then n = n + 1 end end
  return r, n, stood, passed
end

T.test("q67: a rear axle 0.92 m inside the band re-probes standing and drives on", function()
  local r, n, stood, passed = retryBlindBend(false)
  T.ok(phases(r):find("room:close", 1, true) and n == 1, "late entry and one fresh probe: " .. phases(r))
  T.ok(passed and stood and passed - stood < 15, "past the corner within 15 s")
  T.ok(r.s >= r.jS + 60 and not r.trail:find("parked", 1, true), "drove through: " .. r.trail)
end)

-- (q107: the crawl probes its own line; the ground beside the road is flat)
T.test("q67: a band that is too narrow still misses after two retries; the crawl takes the bend", function()
  local r, n = retryBlindBend(true)
  T.ok(phases(r):find("room:band_miss", 1, true) and n == 2, "two retries and the band still misses: " .. phases(r))
  T.ok(phases(r):find("crawl:start crawl:done", 1, true) and not r.trail:find("parked", 1, true), "crawled: " .. phases(r))
end)

T.test("q67: a late entry that cannot blend backs up on the trace and retries", function()
  local r, n, stood, passed = retryBlindBend(false, true)
  local backed
  for _, m in ipairs(r.game.vmsgs) do
    local f = m.fields or m
    if m.kind == "backoff" and f.phase == "end" then backed = f.d end
  end
  T.ok(n == 2 and backed and backed > 2, "second retry backed up: " .. tostring(backed) .. " " .. phases(r))
  T.ok(passed and stood and passed - stood < 25, "past the corner within 25 s: " .. r.trail)
  T.ok(not r.trail:find("parked", 1, true), "drove through: " .. r.trail)
end)

-- (q107 B) The crawl turn (VEH.crawlTry): the parked places of the logs of
-- 6.-7.12., e.g. (-1718, -932): an 85 deg node, then 10-13 deg nodes every
-- 2-4 m, whose short legs leave no room for the wide arc ("legs").
local Q107_G0 = 0.222
-- side 1: to the left, -1: to the right
local function chainCorner(side, hw)
  local nodes, x, y, h = {}, 0, 0, 90
  for yy = 0, 100, 10 do nodes[#nodes + 1] = {x = 0, y = yy, z = 0, hw = hw} end
  y = 100
  for _, leg in ipairs({{85, 3.6}, {-12, 2.2}, {-10, 3.1}, {-13, 2.6}, {-11, 3.8}, {-10, 2.4}, {0, 10}, {0, 10}, {0, 10},
    {0, 10}, {0, 10}, {0, 10}, {0, 10}, {0, 10}, {0, 10}, {0, 10}}) do
    h = h + side * leg[1]
    x, y = x + leg[2] * cos(rad(h)), y + leg[2] * sin(rad(h))
    nodes[#nodes + 1] = {x = x, y = y, z = 0, hw = hw}
  end
  return nodes
end

-- A standing start 0.3 m aside and 5 deg askew before chainCorner; w: the
-- crawl as driven (frames, vMax, off: the farthest off its line, paths, seq
-- at its start and end), w.touch: a traffic car touched.
local function crawlDrive(side, o)
  local w = {n = 0, v = 0, off = 0, swaps = 0}
  local hw, traffic = o.hw or 2.3, nil
  local car = {x = -0.3 * side, y = 93.5, th = rad(90 - 5 * side), wheelbase = 2.7, maxWheelAngle = math.atan(Q107_G0 * 2.7),
    rearTracks = true}
  local r = drive(chainCorner(side, hw), 0, o.ground, {hw = hw, g0 = Q107_G0, car = car, lanes = o.lanes, rhd = o.rhd, drop = o.drop,
    setup = function(game)
      for _, b in ipairs(o.boxes or {}) do R.addBox(game.car.world or game.world, b) end
      traffic = FT.install(game, o.cars or {}, {rhd = o.rhd})
      w.traffic = traffic
    end,
    onFrame = function(game, vown, st)
      if o.onFrame then o.onFrame(game, vown, st, w) end
      local cr = st.crawl
      if cr and cr.path then
        w.t0, w.t1, w.n = w.t0 or game.t, game.t, w.n + 1
        if w.path and (w.path ~= cr.path or st.path ~= cr.path) then w.swaps = w.swaps + 1 end
        w.path, w.next = cr.path, cr.next or w.next
        local rear = vown.debugVeh().turnCar()
        w.v = max(w.v, FC.speed(game.car))
        w.off = max(w.off, abs(P.project(cr.path, rear.x, rear.y).lat))
      elseif w.path and not w.after then
        w.after = {seq = st.seq, path = st.path}
      end
      local p = game.car.p
      local ct, sn = cos(game.car.th), sin(game.car.th)
      local mid = p.wheelbase * (1 - p.frontWeight) - p.wheelbase / 2
      for _, id in ipairs(FT.touching(traffic, {x = game.car.x + ct * mid, y = game.car.y + sn * mid, z = 0,
        yaw = game.car.th, hl = p.wheelbase / 2 + FC.OVERHANG, hw = (p.track + 0.25) / 2})) do w.touch = id end
    end})
  return r, w
end

local function crawlRow(r, what)
  for _, m in ipairs(r.events) do
    local f = m.fields or m
    if f.crawl == what then return f end
  end
end

local function crawledRound(r, w)
  T.ok(crawlRow(r, "start") and crawlRow(r, "done"), "crawled: " .. phases(r))
  T.ok(r.s >= r.jS + 60 and not r.trail:find("parked", 1, true) and not r.trail:find("stopping", 1, true),
    "on down the road: " .. r.trail)
  T.ok(w.v <= 2.8, string.format("under the crawl's cap: %.2f m/s", w.v))
  T.ok(w.off <= 0.15, string.format("on its probed line: %.2f m off", w.off))
end

T.test("q107 crawl: a corner with a node chain after it, from standing askew, both traffic sides and turn sides", function()
  for _, cs in ipairs({{1, false}, {-1, false}, {1, true}, {-1, true}}) do
    local r, w = crawlDrive(cs[1], {lanes = true, rhd = cs[2]})
    local f = crawlRow(r, "start") or {}
    print(string.format("    crawl side %d rhd %s: len %s R %s off %s, v %.2f, off line %.2f, %s s, out-leg lat %.2f, %s", cs[1],
      tostring(cs[2]), tostring(f.len), tostring(f.radius), tostring(f.off), w.v, w.off, w.t0 and w.t1 - w.t0 or "-",
      r.latOut, phases(r)))
    T.ok(phases(r):find("room:legs", 1, true) ~= nil, "refused for its legs: " .. phases(r))
    crawledRound(r, w)
    T.ok(r.latOut <= 2.3 - HALF + EXIT_TOL, string.format("on the outgoing road: %.2f m off", r.latOut))
  end
end)

T.test("q107 crawl: windows renewed during the crawl leave its line; the newest one drives on after it", function()
  local r, w = crawlDrive(1, {})
  crawledRound(r, w)
  T.ok(w.next and w.t1 - w.t0 > 1, "windows came during the crawl")
  T.eq(w.swaps, 0, "one line all the way")
  T.ok(w.after and w.after.seq >= w.next.seq and w.after.path ~= w.path, "the newest window after it: "
    .. tostring(w.after and w.after.seq) .. " / " .. tostring(w.next and w.next.seq))
end)

T.test("q107 crawl: a car driving through the junction during the crawl is not hit; the crawl goes on", function()
  for _, way in ipairs({{{14, 101, 0}, {-60, 101, 0}}, {{-6, 116, 0}, {-6, 40, 0}}}) do
    local came
    local r, w = crawlDrive(1, {cars = {{id = 7, path = way, len = 4.5, wid = 1.9, gone = true, speed = 5}},
      onFrame = function(game, _, st, w)
        -- (it comes across the turn once the crawl is under way)
        if not came and st.crawl and st.crawl.path and FC.speed(game.car) > 1.5 then
          came = game.t
          FT.respawn(w.traffic, 7, 0)
        end
      end})
    local f = crawlRow(r, "done") or {}
    print(string.format("    crawl, a crossing car: driven %s s, held %s s, %s", tostring(f.t), tostring(f.held), phases(r)))
    T.ok(came and (f.held or 0) > 0.3, "it came during the crawl and held it")
    T.ok(not w.touch, "no contact")
    crawledRound(r, w)
  end
end)

T.test("q107 crawl: a car driving up beside the swinging front corner is not touched", function()
  -- (a car on the outgoing road's far side, beside the crawl: the vehicle guard alone touched all three)
  for _, y in ipairs({102.6, 103.0, 103.4}) do
    local came
    local r, w = crawlDrive(1, {cars = {{id = 7, path = {{14, y, 0}, {-60, y + 3, 0}}, len = 4.5, wid = 1.9, gone = true, speed = 4}},
      onFrame = function(game, _, st, w)
        if not came and st.crawl and st.crawl.path and FC.speed(game.car) > 1 then
          came = game.t
          FT.respawn(w.traffic, 7, 0)
        end
      end})
    local f = crawlRow(r, "done") or {}
    print(string.format("    crawl, a car beside at y %.1f: driven %s s, held %s s, %s", y, tostring(f.t), tostring(f.held), phases(r)))
    T.ok(came and (f.held or 0) > 0.5, "held for it")
    T.ok(not w.touch, "no contact at y " .. y)
    crawledRound(r, w)
  end
end)

T.test("q107 crawl: a car pushed beside its join is not done there", function()
  local pushed
  local r = crawlDrive(1, {onFrame = function(game, vown, st)
    local cr = st.crawl
    if not pushed and cr and cr.path and P.project(cr.path, game.car.x, game.car.y).s > cr.joinS - 1.5 then
      pushed = true
      local p = P.pointAt(cr.path, cr.joinS + 2)
      FC.place(game.car, p.x - 1 * p.ty, p.y + 1 * p.tx, nil, 2)
    end
  end})
  T.eq((crawlRow(r, "abort") or {}).why, "off_line", "given up: " .. phases(r))
  T.eq(crawlRow(r, "done"), nil, "not done")
end)

T.test("q107 crawl: a turn that never clears of traffic is crawled after 15 s", function()
  local r, w = crawlDrive(1, {onFrame = function(_, vown, st)
    if not st.crawl or not st.crawl.path then vown.debugVeh().cornerClear = function() return false end end
  end})
  crawledRound(r, w)
  T.ok(w.t0 >= 15 and w.t0 < 18, "waited first: " .. w.t0)
end)

T.test("q107 crawl: a car pushed off its probed line stops there", function()
  local pushed
  local r = crawlDrive(1, {onFrame = function(game, _, st)
    if not pushed and st.crawl and st.crawl.path and game.car.y > 95 then
      pushed = true
      FC.place(game.car, game.car.x + 0.7, game.car.y, nil, 2)
    end
  end})
  local f = crawlRow(r, "abort") or {}
  T.eq(f.why, "off_line", "given up: " .. phases(r))
  T.ok(r.trail:find("parked(turn_room)", 1, true) ~= nil, "a controlled stop: " .. r.trail)
end)

T.test("q107 crawl: a 0.14 m kerb across the way is crawled over", function()
  -- (a raised plate from x = -3.0 on: its edge across the outgoing way)
  local r, w = crawlDrive(1, {ground = function(x) return x < -3 and 0.14 or 0 end})
  crawledRound(r, w)
end)

T.test("q107 crawl: a wall at the outer front corner, a ditch in the wheel track, a dead end: the car stays stopped", function()
  local function ditch(x, y) return x > -9 and x < -1.2 and y > 90 and y < 110 and x + y < 98 and x + y > 94.5 end
  local cases = {
    {"wall", {boxes = {{min = {x = -12, y = 101.3, z = -1}, max = {x = 6, y = 101.8, z = 3}}}}},
    {"ditch", {drop = ditch, ground = function(x, y) return ditch(x, y) and -1 or 0 end}},
    {"dead end", {boxes = {{min = {x = -7, y = 80, z = -1}, max = {x = -6.5, y = 130, z = 3}}}}},
  }
  for _, cs in ipairs(cases) do
    local r, w = crawlDrive(1, cs[2])
    local f = crawlRow(r, "no") or {}
    print(string.format("    crawl %s: %s, why %s, s %.1f of J %.0f", cs[1], phases(r), tostring(f.why), r.s, r.jS))
    T.ok(crawlRow(r, "no") and w.n == 0, cs[1] .. ": no line: " .. phases(r))
    T.ok(r.trail:find("parked(turn_room)", 1, true) and r.s < r.jS - 4 and not r.overDrop, cs[1] .. ": stopped before it")
  end
end)

return T
