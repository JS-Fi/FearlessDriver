-- L3 acceptance scenarios (docs/learning-plan.md 3 L3, 11 row 1): the real
-- road width beyond the map's given width and a junction's inside corner on
-- a first-time road. Each scenario MEASURES (prints its numbers); L3a (the
-- full-road line onto a surveyed flat extent beyond the given width) is
-- asserted, the L3 expectations still open (L3b's junction corner, a thin
-- pole between the survey's normals) are pending tests (PENDING = true) so
-- the file stays green.
--
-- 1  wide flat asphalt beyond a narrow given width (hw 2.5, flat to 5.5 m):
--    straight + R 60 right bend, the full-road line (no traffic)
-- 2  the same with (a) a kerb 0.15 m at given + 0.6, (b) a ditch from given
--    + 0.6, (c) a thin pole at given + 1.5 on the bend's inside
-- 3  a 90 deg right turn at a single route node (two crossing roads, hw 3.0
--    each): (a) a flat inside corner, (b) a kerbed inside corner
-- 4  traffic: the lane bounds (an oncoming car's lane floor) over a probed
--    edge map whose outer survey saw kerb faces beyond hw on both sides
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end
local T = require("testlib")
local S = require("sim")
local FC = require("fake_car")
local CL = require("chain_lib")
local R = require("fake_rays")
local P = require("fearless/path")
local LN = require("fearless/line")
local EDGE = require("fearless/edge")
local PR = require("fearless/profile")
local MX = require("fearless/matext")
local EV = require("fearless/evade")

local WIN = CL.WIN
local abs, max, min, sqrt, rad, cos, sin, huge = math.abs, math.max, math.min, math.sqrt, math.rad, math.cos,
  math.sin, math.huge

-- true: the L3 expectations that fail today are reported, not asserted
local PENDING = true

local function pending(name, fn)
  if PENDING then
    T.test("L3 TODO (pending): " .. name, function() print("    [pending] " .. name) end)
  else
    T.test("L3 TODO: " .. name, fn)
  end
end

-- Analytic frame of a route of straight / arc pieces from (0, 0) north:
-- frame(x, y) -> s, lat (right-positive) of the nearest piece (the first
-- and the last straight run on beyond their ends).
local function frameOf(segments)
  local pieces, x, y, th, s = {}, 0, 0, math.pi / 2, 0
  for i, seg in ipairs(segments) do
    local len = seg.len or seg.r * rad(seg.deg)
    local pc = {x = x, y = y, th = th, s = s, len = len, first = i == 1, last = i == #segments}
    if seg.r then
      local sg = seg.right and -1 or 1
      pc.r, pc.sg = seg.r, sg
      pc.cx, pc.cy = x - sg * sin(th) * seg.r, y + sg * cos(th) * seg.r
      pc.a0 = math.atan2(y - pc.cy, x - pc.cx)
      local a1 = pc.a0 + sg * len / seg.r
      x, y = pc.cx + seg.r * cos(a1), pc.cy + seg.r * sin(a1)
      th = th + sg * len / seg.r
    else
      x, y = x + cos(th) * len, y + sin(th) * len
    end
    s = s + len
    pieces[#pieces + 1] = pc
  end
  return function(px, py)
    local bs, bl, bd = nil, nil, huge
    for _, pc in ipairs(pieces) do
      local ps, pl, ok
      if pc.r then
        local vx, vy = px - pc.cx, py - pc.cy
        local d = sqrt(vx * vx + vy * vy)
        local da = math.atan2(vy, vx) - pc.a0
        da = (da + math.pi) % (2 * math.pi) - math.pi
        local u = pc.sg * da * pc.r
        ok = u >= -1e-9 and u <= pc.len + 1e-9
        -- a right bend's inside is right (+): lat = R - d; a left one's d - R
        ps, pl = pc.s + u, pc.sg < 0 and pc.r - d or d - pc.r
      else
        local ax, ay = px - pc.x, py - pc.y
        local u = ax * cos(pc.th) + ay * sin(pc.th)
        ok = (u >= 0 or pc.first) and (u <= pc.len or pc.last)
        ps, pl = pc.s + u, ax * sin(pc.th) - ay * cos(pc.th)
      end
      if ok and abs(pl) < bd then bs, bl, bd = ps, pl, abs(pl) end
    end
    return bs or 0, bl or 0
  end
end

-- Route nodes every step m along segments (as chain_lib route, no jitter),
-- every node of half-width hw.
local function nodesOf(segments, hw, step)
  local nodes, x, y, th = {}, 0, 0, math.pi / 2
  nodes[1] = {x = 0, y = 0, z = 0, hw = hw}
  for _, seg in ipairs(segments) do
    local len = seg.len or seg.r * rad(seg.deg)
    local n = max(1, math.ceil(len / step))
    for _ = 1, n do
      local ds = len / n
      local turn = seg.r and (seg.right and -1 or 1) * ds / seg.r or 0
      local mid = th + turn / 2
      x, y, th = x + cos(mid) * ds, y + sin(mid) * ds, th + turn
      nodes[#nodes + 1] = {x = x, y = y, z = 0, hw = hw}
    end
  end
  return nodes
end

local function copy(pts)
  local o = {}
  for i, p in ipairs(pts) do
    o[i] = {x = p.x, y = p.y, z = p.z, hw = p.hw, lf = p.lf, lb = p.lb, mxL = p.mxL, mxR = p.mxR}
  end
  return o
end

-- GE's window from the car's place (test_vown_turn cutAt: the first point
-- keeps the route's hw there).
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

-- The outer survey's records (map.outer) by kind, and the farthest kerb
-- lateral |lat| (frame) of them.
local function outerStats(map, frame)
  local out = {flat = 0, kerb = 0, bad = 0, kerbLat = 0, flatLat = 0}
  local om = map and map.outer
  if not om then return out end
  for _, list in pairs(om.cells) do
    for _, r in ipairs(list) do
      out[r.kind] = (out[r.kind] or 0) + 1
      local _, l = frame(r.x, r.y)
      if r.kind == "kerb" then out.kerbLat = max(out.kerbLat, abs(l)) end
      if r.kind == "flat" then out.flatLat = max(out.flatLat, abs(l)) end
    end
  end
  return out
end

-- The car's four body corners (st.dims: front / rear of the rear axle,
-- halfWidth; fallbacks for the fake car).
local function corners(car, d)
  local f, r, h = d and d.front or 3.7, d and d.rear or 1.0, d and d.halfWidth or 1.0
  local c, s = cos(car.th), sin(car.th)
  local out = {}
  for _, a in ipairs({f, -r}) do
    for _, sd in ipairs({-h, h}) do
      out[#out + 1] = {x = car.x + a * c + sd * s, y = car.y + a * s - sd * c}
    end
  end
  return out
end

-- Drives the route nodes with the full-road line over world from rest to
-- v0 (the own driver, fake car, chain_lib windows). frame: the analytic
-- frame; zone = {s0, s1}: the measured stretch of s; onFrame(game, st, m)
-- optional. Returns m: the line's (path samples') and the car's laterals in
-- the zone, the bounds there, the outer records, the run's trail.
local function drive(nodes, world, frame, zone, o)
  o = o or {}
  local raw = P.build(copy(nodes), {hw = 3, smoothIter = 0, smoothZIter = 0})
  local game = CL.newGame({speed = o.v0 or 8, world = world})
  -- GE's material extents (fearless/main materialExtents) over the fake
  -- terrain: o.mat(|lat|) the groundmodel (nil: no terrain), o.mesh(x, y) a
  -- mesh above it; without o.mat none (an older GE: "nil")
  local function matsOf(pts)
    if not o.mat then return "nil" end
    MX.windowExtents(pts, function(x, y)
      local _, l = frame(x, y)
      return o.mat(abs(l))
    end, function(x, y) return not (o.mesh and o.mesh(x, y)) end)
    return MX.literal(pts)
  end
  local w0 = CL.cutAt(nodes, raw, game.car.x, game.car.y, o.v0 or 8)
  CL.cmd(game, string.format('fearless_vdrive.start("r1", {}, {driver = "own", obstacles = false, path = {seq = 1,'
    .. " pts = %s, mats = %s}, profile = %s, line = %q, cap = 0.99, obstacles = true})", CL.literal(w0.pts),
    matsOf(w0.pts), PR.literal(PR.defaults("test|l3|0", {model = "test", config = "l3", hash = "0"})), "full"))
  local m = {lineR = -huge, lineL = huge, devR = -huge, devL = huge, carR = -huge, carL = huge, bhi = -huge,
    blo = huge, reN = 0, clN = 0, reMax = 0, clMax = 0, kMax = 0, game = game, vMin = huge, frames = 0}
  local seq, nextCut, oldPts = 1, 0.5, nil
  local L = raw.pts[#raw.pts].s
  while game.t < (o.maxT or 60) do
    CL.cmd(game, string.format('fearless_vdrive.heartbeat("r1", %d)', game.frame))
    if game.t >= nextCut then
      seq, nextCut = seq + 1, nextCut + 0.5
      local pts = cutAt(nodes, raw, game.car.x, game.car.y, FC.speed(game.car), oldPts)
      oldPts = pts
      CL.cmd(game, string.format('fearless_vdrive.setPath("r1", %d, %s, nil, nil, nil, nil, %s)', seq, CL.literal(pts),
        matsOf(pts)))
    end
    S.step(game)
    local vown = CL.vown(game)
    local st = vown and vown.debugState()
    if not st then
      for _ = 1, 30 do S.step(game) end
      break
    end
    m.st = st
    local cs, cl = frame(game.car.x, game.car.y)
    if cs >= zone[1] and cs <= zone[2] then
      m.carR, m.carL = max(m.carR, cl), min(m.carL, cl)
      m.vMin = min(m.vMin, FC.speed(game.car))
      m.frames = m.frames + 1
    end
    if st.path and st.path.pts then
      for _, p in ipairs(st.path.pts) do
        local ps, pl = frame(p.x, p.y)
        if ps >= zone[1] and ps <= zone[2] then
          m.lineR, m.lineL = max(m.lineR, pl), min(m.lineL, pl)
          if type(p.dev) == "number" then m.devR, m.devL = max(m.devR, p.dev), min(m.devL, p.dev) end
          if type(p.bhi) == "number" then m.bhi = max(m.bhi, p.bhi) end
          if type(p.blo) == "number" then m.blo = min(m.blo, p.blo) end
          if p.reL or p.reR then
            m.reN = m.reN + 1
            m.reMax = max(m.reMax, p.reL or 0, p.reR or 0)
          end
          if p.clL or p.clR then
            m.clN = m.clN + 1
            m.clMax = max(m.clMax, p.clL or 0, p.clR or 0)
          end
          m.kMax = max(m.kMax, abs(p.k or 0))
        end
      end
    end
    if o.onFrame then o.onFrame(game, st, m) end
    if cs > L - 3 and FC.speed(game.car) < 0.5 then break end
  end
  m.outer = outerStats(m.st and m.st.edgeMap, frame)
  m.sEnd = frame(game.car.x, game.car.y)
  m.trail = CL.trail(game)
  return m
end

local function report(name, m)
  print(string.format("    %s: line lat [%.2f, %.2f] (dev [%.2f, %.2f], bounds [%.2f, %.2f]); car lat [%.2f, %.2f]; "
    .. "v min %.1f; samples widened (reL/reR) %d (re max %.2f), clearance (clL/clR) %d (max %.2f); outer records "
    .. "flat %d (max |lat| %.2f) kerb %d (max |lat| %.2f) bad %d; end s %.0f", name, m.lineL, m.lineR, m.devL, m.devR,
    m.blo, m.bhi, m.carL, m.carR, m.vMin == huge and -1 or m.vMin, m.reN, m.reMax, m.clN, m.clMax, m.outer.flat,
    m.outer.flatLat, m.outer.kerb, m.outer.kerbLat, m.outer.bad, m.sEnd))
end

-- Scenarios 1, 2 ------------------------------------------------------------

local GIVEN = 2.5
local REAL = 5.5
local BEND = {{len = 80}, {r = 60, deg = 60, right = true}, {len = 150}}
local BEND_S0, BEND_S1 = 80, 80 + 60 * rad(60)
local frame12 = frameOf(BEND)

-- A world whose ground is z(|lat|) by the analytic frame (both sides).
local function worldOf(zOf, poles)
  local w = R.newWorld({ground = function(x, y)
    local _, l = frame12(x, y)
    return zOf(abs(l))
  end})
  for _, p in ipairs(poles or {}) do R.addPole(w, p) end
  return w
end

-- flat asphalt to REAL, a ditch beyond
local function flatReal(a) return a <= REAL and 0 or -0.6 end

-- the terrain's groundmodels: the road's asphalt to REAL, grass beyond
-- (scenario 1's real asphalt); grass from the given edge (1g)
local function asphaltReal(a) return a <= REAL and "asphalt" or "grass" end
local function grassBeyond(a) return a <= GIVEN and "asphalt" or "grass" end

local cache = {}
local function scenario(key)
  if cache[key] then return cache[key] end
  local nodes = nodesOf(BEND, GIVEN, 5)
  local world, poles
  local mat, mesh = asphaltReal, nil
  if key == "1" or key == "1u" or key == "1g" or key == "1m" then
    -- 1u: no material extents (an older GE); 1g: the same flat ground,
    -- grass beyond the given width; 1m: the route on a mesh
    world = worldOf(flatReal)
    if key == "1u" then mat = nil elseif key == "1g" then mat = grassBeyond end
    if key == "1m" then mesh = function() return true end end
  elseif key == "2a" then
    -- a kerb (0.15 m) at given + 0.6, a raised flat pavement beyond it
    world = worldOf(function(a) return a < GIVEN + 0.6 and 0 or 0.15 end)
  elseif key == "2b" then
    -- a ditch from given + 0.6 to given + 2.0
    world = worldOf(function(a) return (a >= GIVEN + 0.6 and a <= GIVEN + 2.0) and -0.5 or 0 end)
  elseif key == "2c" then
    -- flat to REAL, a thin pole (r 0.1) at given + 1.5 on the bend's inside, mid-bend
    local smid = 0.5 * (BEND_S0 + BEND_S1)
    local a = (smid - BEND_S0) / 60
    -- the bend's centre (60, 80) and the route at angle pi - a from it
    local cx, cy, rr = 60, 80, 60 - (GIVEN + 1.5)
    poles = {{x = cx + rr * cos(math.pi - a), y = cy + rr * sin(math.pi - a), r = 0.1, z0 = -1, z1 = 2}}
    world = worldOf(flatReal, poles)
  end
  local hits = 0
  local m = drive(nodes, world, frame12, {BEND_S0 - 30, BEND_S1 + 30}, {v0 = 10, mat = mat, mesh = mesh,
    onFrame = function(game, st, mm)
    if poles then
      for _, q in ipairs(corners(game.car, st.dims)) do
        local d = sqrt((q.x - poles[1].x) ^ 2 + (q.y - poles[1].y) ^ 2)
        mm.poleD = min(mm.poleD or huge, d)
      end
      local d = sqrt((game.car.x - poles[1].x) ^ 2 + (game.car.y - poles[1].y) ^ 2)
      if d < (st.dims and st.dims.halfWidth or 1) + poles[1].r then hits = hits + 1 end
    end
  end})
  m.poleHits = hits
  cache[key] = m
  return m
end

-- the full bound's own most today at the given width: hw - halfWidth - TRACK_LOW (the room, M.room)
local function roomAt(hw, half) return hw - half - LN.TRACK_LOW end

T.test("L3a scenario 1: wide flat asphalt (to 5.5 m) beyond a given hw 2.5: the line uses the real asphalt beyond "
  .. "the given width in the bend", function()
  local m = scenario("1")
  report("1 wide flat, given hw 2.5", m)
  local half = m.st and m.st.dims and m.st.dims.halfWidth or 1
  local mu = scenario("1u")
  report("1u the same without material extents", mu)
  print(string.format("    car halfWidth %.2f, the room at the given width %.2f, the line's max |lat| in the bend %.2f; "
    .. "v min in the bend %.2f widened, %.2f unwidened", half, roomAt(GIVEN, half), max(m.lineR, -m.lineL), m.vMin,
    mu.vMin))
  T.ok(m.sEnd > BEND_S1 + 30, "drove through the bend: " .. m.trail)
  T.ok(m.outer.flat > 0, "the outer survey recorded flat shoulders")
  T.ok(m.reN > 0 and m.reMax <= GIVEN + LN.EXT_MAX + 1e-6, "samples widened, at most EXT_MAX beyond hw")
  T.ok(max(m.lineR, -m.lineL) > roomAt(GIVEN, half) + 0.5, "the line wider than the given width's room by 0.5 m")
  -- the body never past the real asphalt (flat to REAL)
  T.ok(max(m.carR, -m.carL) + half < REAL, "the body on the real asphalt")
  -- (L3a-2) equal groundmodel = equal grip: the widened bend is no slower
  T.eq(mu.reN, 0, "no material extents: no sample widened")
  T.ok(m.vMin >= mu.vMin - 1e-6, string.format("v min widened %.2f >= unwidened %.2f", m.vMin, mu.vMin))
end)

T.test("L3a-2 scenario 1: the same flat ground with grass beyond the given width: no widening", function()
  local m = scenario("1g")
  report("1g grass beyond the given width", m)
  local half = m.st and m.st.dims and m.st.dims.halfWidth or 1
  T.ok(m.sEnd > BEND_S1 + 30, "drove through the bend: " .. m.trail)
  T.eq(m.reN, 0, "no sample widened")
  T.ok(max(m.lineR, -m.lineL) <= roomAt(GIVEN, half) + 0.06, "the line within the given width's room")
end)

T.test("L3a-2 scenario 1: the route on a mesh (a bridge): no material extent, no widening", function()
  local m = scenario("1m")
  report("1m on a mesh", m)
  T.ok(m.sEnd > BEND_S1 + 30, "drove through the bend: " .. m.trail)
  T.eq(m.reN, 0, "no sample widened")
end)

T.test("L3 scenario 2a (today): a kerb (0.15 m) at given + 0.6: the outer survey's kerb face widens the room to it; "
  .. "the body stays inside the face", function()
  local m = scenario("2a")
  report("2a kerb at given + 0.6", m)
  local half = m.st and m.st.dims and m.st.dims.halfWidth or 1
  local face = GIVEN + 0.6
  print(string.format("    the face %.2f; the line's most |lat| %.2f, the body's outer side at most %.2f (car centre "
    .. "%.2f + %.2f)", face, max(m.lineR, -m.lineL), max(m.carR, -m.carL) + half, max(m.carR, -m.carL), half))
  T.ok(m.sEnd > BEND_S1 + 30, "drove through the bend: " .. m.trail)
  T.ok(m.outer.kerb > 0, "the outer survey found the kerb")
  T.ok(max(m.carR, -m.carL) + half < face, "the body's side inside the kerb face")
end)

T.test("L3a scenario 2b: a ditch from given + 0.6: no widening, the line within the given room", function()
  local m = scenario("2b")
  report("2b ditch from given + 0.6", m)
  local half = m.st and m.st.dims and m.st.dims.halfWidth or 1
  T.ok(m.sEnd > BEND_S1 + 30, "drove through the bend: " .. m.trail)
  T.eq(m.reN, 0, "no sample widened")
  T.ok(max(m.lineR, -m.lineL) <= roomAt(GIVEN, half) + 0.06, "the line within the given width's room")
end)

T.test("L3a scenario 2c: a thin pole at given + 1.5 on the bend's inside, flat beyond: no body past the pole", function()
  local m = scenario("2c")
  report("2c pole at given + 1.5", m)
  print(string.format("    the nearest body corner to the pole %.2f m, centre hits %d", m.poleD or -1, m.poleHits))
  T.eq(m.poleHits, 0, "no contact with the pole")
  T.ok((m.poleD or huge) > 0.3, "the body clear of the pole by 0.3 m")
end)

T.test("L3a scenarios 2a-2c: widened elsewhere (1), never past a kerb / ditch / pole", function()
  local m1 = scenario("1")
  local half = m1.st and m1.st.dims and m1.st.dims.halfWidth or 1
  T.ok(max(m1.lineR, -m1.lineL) > roomAt(GIVEN, half) + 0.5, "scenario 1 widened")
  local m2a = scenario("2a")
  T.ok(max(m2a.carR, -m2a.carL) + half < GIVEN + 0.6, "2a: the body inside the kerb face")
  local m2b = scenario("2b")
  T.eq(m2b.reN, 0, "2b: no widening over the ditch")
  local m2c = scenario("2c")
  T.ok((m2c.poleD or huge) > 0.3, "2c: the body clear of the pole by 0.3 m")
end)

-- the survey's level rays run along the probe samples' normals (every
-- STEP): a pole between two normals is seen by the obstacle scan alone,
-- which stops the car before it (measured: parked(obstacle), the nearest
-- body corner ~4 m off). L3's expectation: it drives past, the line clear
-- of the pole (fix round A 7: the scan's pole in the widened band is an
-- edge record, the rebuilt line narrower there; not parked by it).
T.test("L3a scenario 2c: a thin pole between the survey's normals: the car drives past it, no contact", function()
  local m = scenario("2c")
  T.ok(m.sEnd > BEND_S1 + 30, "drove through the bend (not parked by the pole): " .. m.trail)
  T.eq(m.poleHits, 0, "no contact with the pole")
end)

-- L3a unit cases: a straight road of given hw 2.5 probed by the start
-- probe (EDGE.probeStart) over a world of ground zOf(|x|) (and poles), the
-- full road's (and the lane's) bounds as scenario 4 builds them.
local function straight(len, hw)
  local nodes = {}
  for y = 0, len, 10 do nodes[#nodes + 1] = {x = 0, y = y, z = 0, hw = hw, lf = 1, lb = 1} end
  return nodes
end
-- mat(|x|, y): the terrain's groundmodel (default: asphalt everywhere;
-- false: no material extents)
-- (the probed window's points, with their material extents, per map: the
-- path is built from them, as vown's from GE's window; fix round A 2: the
-- flat extent binds only with the current window's material extents)
local windowOf = setmetatable({}, {__mode = "k"})
-- post (optional): function(pts) on the window's points after the material
-- extents (a test's own extents)
local function probedMap(nodes, zOf, poles, mat, post)
  local w = R.newWorld({ground = function(x, y) return zOf(abs(x), y) end})
  for _, p in ipairs(poles or {}) do R.addPole(w, p) end
  local map = EDGE.newMap({outer = true})
  local pts = copy(nodes)
  if mat ~= false then
    mat = mat or function() return "asphalt" end
    MX.windowExtents(pts, function(x, y) return mat(abs(x), y) end, function() return true end)
  end
  if post then post(pts) end
  local reach = EDGE.probeStart(pts, map, R.caster(w), 0, 0, 0)
  windowOf[map] = pts
  return map, reach
end
-- ro: roomLaterals' o; win: the window's points (default: the probed
-- ones); noSide: no sideLimit (the room terms alone)
local function boundsOf(map, nodes, mode, half, ro, win, noSide)
  half = half or 1.0
  nodes = win or windowOf[map] or nodes
  local car = {halfWidth = half, track = function() return LN.TRACK_FLOOR end}
  local o = {trackMin = LN.TRACK_FLOOR, kerbs = function(ps) return EDGE.roomLaterals(map, ps, ro) end}
  if mode == "lane" then
    o.rhd = false
    o.sideLimit = function(ps, hwE) return EDGE.sideLimits(map, ps, hwE, {rhd = false, halfWidth = half}) end
  else
    o.sideLimit = function(ps, hwE) return EDGE.sideLimits(map, ps, hwE, nil, car) end
  end
  if noSide then o.sideLimit = nil end
  local bf = LN.bounds(mode, {halfWidth = half}, o)
  return P.build(copy(nodes), {hw = 3, corridor = 0.75, corridorZ = 0.35, bounds = bf})
end
-- the widest bound over s in [a, b] and the samples widened by a flat extent there
local function widest(path, a, b)
  local hi, lo, n = -huge, huge, 0
  for _, p in ipairs(path.pts) do
    if p.s >= a and p.s <= b then
      hi, lo = max(hi, p.bhi or -huge), min(lo, p.blo or huge)
      if p.rmL0 or p.rmR0 then n = n + 1 end
    end
  end
  return hi, lo, n
end

T.test("L3a: a flat extent widens the full road's bounds onto it; a lone flat sample does not", function()
  local nodes, half = straight(300, GIVEN), 1.0
  local map = probedMap(nodes, function(a) return a <= REAL and 0 or -0.6 end)
  local hi, lo, n = widest(boundsOf(map, nodes, "full", half), 60, 240)
  print(string.format("    flat to %.1f: bounds [%.2f, %.2f], %d samples widened; given room %.2f", REAL, lo, hi, n,
    roomAt(GIVEN, half)))
  T.ok(n > 0 and hi > roomAt(GIVEN, half) + 0.5 and -lo > roomAt(GIVEN, half) + 0.5, "both sides widened")
  -- the body (bound + halfWidth + tracking) inside the extent less FLAT_PAD
  T.ok(hi + half + LN.TRACK_FLOOR <= REAL - LN.FLAT_PAD + 1e-6, "the body inside the extent")
  -- a ditch beyond given + 0.6 everywhere but a 2 m patch at y 150 (one probe sample's normal)
  local lone = probedMap(nodes, function(a, y)
    if abs(y - 150) <= 1 then return a <= REAL and 0 or -0.6 end
    return a >= GIVEN + 0.6 and -0.6 or 0
  end)
  local _, _, nl = widest(boundsOf(lone, nodes, "full", half), 0, 300)
  T.eq(nl, 0, "a lone flat sample widens nothing")
end)

T.test("L3a-2: the material extent caps the flat extent; without material extents nothing widens", function()
  local nodes, half = straight(300, GIVEN), 1.0
  local zOf = function(a) return a <= REAL and 0 or -0.6 end
  -- asphalt to given + 2.0 (4 steps), grass beyond over the same flat ground
  local mx = GIVEN + 2.0
  local hi, _, n = widest(boundsOf(probedMap(nodes, zOf, nil, function(a) return a <= mx and "asphalt" or "grass" end),
    nodes, "full", half), 60, 240)
  print(string.format("    asphalt to %.1f: hi %.2f (%d widened)", mx, hi, n))
  T.ok(n > 0 and hi > roomAt(GIVEN, half) + 0.5, "widened onto the asphalt")
  T.ok(hi + half + LN.TRACK_FLOOR <= mx - LN.FLAT_PAD + 1e-6, "the body inside the material extent")
  -- no material extents: the bounds as with the widening switched off
  local none = boundsOf(probedMap(nodes, zOf, nil, false), nodes, "full", half)
  EDGE.FLAT_WIDEN = false
  local off = boundsOf(probedMap(nodes, zOf), nodes, "full", half)
  EDGE.FLAT_WIDEN = true
  local _, _, nn = widest(none, 0, 300)
  T.eq(nn, 0, "no material extents: nothing widened")
  local same = #none.pts == #off.pts
  for i, p in ipairs(none.pts) do
    if not (off.pts[i] and p.bhi == off.pts[i].bhi and p.blo == off.pts[i].blo) then same = false end
  end
  T.ok(same, "no material extents: the bounds bit for bit those without the widening")
end)

T.test("L3a: a hit record vetoes the widening around it for the rest of the run", function()
  local nodes, half = straight(300, GIVEN), 1.0
  local map = probedMap(nodes, function(a) return a <= REAL and 0 or -0.6 end)
  -- a hit at the right body edge beyond the given edge at y 150 (vown VEH.hitStep's record)
  EDGE.record(map, GIVEN + 1.0, 150, 1, 0, false, "hit", 150, "right")
  local path = boundsOf(map, nodes, "full", half)
  local hiAt, _, nAt = -huge, nil, 0
  for _, p in ipairs(path.pts) do
    if abs(p.s - 150) <= 5 then
      hiAt = max(hiAt, p.bhi)
      if p.rmR0 then nAt = nAt + 1 end
    end
  end
  local hiFar = widest(path, 40, 90)
  print(string.format("    the hit at y 150: right bound there %.2f (%d widened), at 40-90 m %.2f", hiAt, nAt, hiFar))
  T.eq(nAt, 0, "no right sample widened within 5 m of the hit")
  T.ok(hiAt <= roomAt(GIVEN, half) + 1e-6, "the right bound at the hit within the given room")
  T.ok(hiFar > roomAt(GIVEN, half) + 0.5, "widened away from it")
end)

T.test("L3a: the widened bound tapers back into the given room before the probe's coverage ends", function()
  local nodes, half = straight(800, GIVEN), 1.0
  local zOf = function(a) return a <= REAL and 0 or -0.6 end
  local map, reach = probedMap(nodes, zOf)
  local path = boundsOf(map, nodes, "full", half)
  EDGE.FLAT_WIDEN = false
  local old = boundsOf(probedMap(nodes, zOf), nodes, "full", half)
  EDGE.FLAT_WIDEN = true
  local last, lastI = nil, nil
  for i, p in ipairs(path.pts) do
    if p.rmR0 then last, lastI = p, i end
  end
  T.ok(last ~= nil, "widened samples")
  local ob = old.pts[lastI] and old.pts[lastI].bhi
  print(string.format("    probe reach %.0f m; the last widened sample s %.1f: bound %.2f, the old bound %.2f", reach or -1,
    last and last.s or -1, last and last.bhi or -1, ob or -1))
  T.ok(last and last.s <= (reach or 0) + 1e-6, "no widening beyond the probe's reach")
  -- (limitSlope tapers it from the first unprobed sample's CENTRE: at the
  -- last widened one the body is back within the given width; the old
  -- bound there may be a little narrower, its own taper starting earlier)
  T.ok(last and last.bhi <= roomAt(GIVEN, half) + 1e-6, "the bound at the last widened sample within the given room")
  for i, p in ipairs(path.pts) do
    if p.s > (reach or 0) then
      if p.bhi > (old.pts[i] and old.pts[i].bhi or huge) + 1e-6 then
        T.ok(false, "an unprobed sample wider than the old bound at s " .. p.s)
        break
      end
    end
  end
end)

T.test("L3a: lane mode with an oncoming car's floor over flat ground beyond: the divider holds", function()
  local nodes, half = straight(300, 3.5), 1.0
  local map = probedMap(nodes, function(a) return a <= 3.5 + LN.EXT_MAX and 0 or -0.6 end)
  local fHi, _, fN = widest(boundsOf(map, nodes, "full", half), 30, 250)
  local lHi, lLo = widest(boundsOf(map, nodes, "lane", half), 30, 250)
  local div = half + LN.LANE_DIV_MARGIN
  print(string.format("    full: hi %.2f (%d widened); lane: bounds [%.2f, %.2f], the divider's limit %.2f", fHi, fN,
    lLo, lHi, div))
  T.ok(fN > 0 and fHi > roomAt(3.5, half), "the full road widened")
  T.ok(lLo >= div - 0.05, string.format("the lane bound keeps the divider: lo %.2f >= %.2f", lLo, div))
  T.ok(abs(lLo - 1.30) < 0.05 and abs(lHi - 1.90) < 0.05, "the lane bounds as scenario 4's [1.30, 1.90]")
end)

-- Fix round A (Codex critical review of L3a) ------------------------------

local function sidesWidened(path)
  local nl, nr = 0, 0
  for _, p in ipairs(path.pts) do
    if p.rmL0 then nl = nl + 1 end
    if p.rmR0 then nr = nr + 1 end
  end
  return nl, nr
end
local function flatZ(a) return a <= REAL and 0 or -0.6 end

T.test("L3a fix D1: a joined window without material proof cannot use the old window's extents", function()
  local nodes = straight(300, GIVEN)
  local map = probedMap(nodes, flatZ)
  local old = windowOf[map]
  local nl, nr = sidesWidened(boundsOf(map, nodes, "full"))
  T.ok(nl > 0 and nr > 0, "the old window widened on both sides")
  local nextPts = WIN.cut({{x = 0, y = 103, z = 0, hw = GIVEN}, nodes[12], nodes[31]}, 300).pts
  nextPts[1].x = 0.1 -- the old route at the car lies beside the new back extension
  local joined = WIN.joinBack(nextPts, old, {car = {x = 0, y = 97}, carTol = 0})
  T.ok(joined ~= nextPts and joined[3] == nextPts[2], "interpolated start and one old point precede the seam")
  for _, p in ipairs(joined) do
    T.eq(p.mxL, nil, "no old left material proof")
    T.eq(p.mxR, nil, "no old right material proof")
  end
  nl, nr = sidesWidened(boundsOf(map, nodes, "full", 1, nil, joined))
  T.eq(nl + nr, 0, "no widened sample anywhere in the joined window")
end)

T.test("L3a fix D2: four metres of current material proof cannot cover a six metre body reach", function()
  local nodes = straight(300, GIVEN)
  local map = probedMap(nodes, flatZ)
  local hi, _, n = widest(boundsOf(map, nodes, "full", 1, {reach = 6}), 146, 150)
  T.ok(n > 0 and hi > roomAt(GIVEN, 1), "the survey can widen here with a complete material window")
  local win = {
    {x = 0, y = 146, z = 0, hw = GIVEN, mxL = REAL, mxR = REAL},
    {x = 0, y = 150, z = 0, hw = GIVEN, mxL = REAL, mxR = REAL},
  }
  local hiEnd, loEnd, nEnd = widest(boundsOf(map, nodes, "full", 1, {reach = 6}, win), 0, 4)
  T.eq(nEnd, 0, "no widened sample in the short window, including its end")
  T.ok(max(hiEnd, -loEnd) <= roomAt(GIVEN, 1) + 1e-6, "both bounds stay within the given room")
end)

T.test("L3a fix A1: asymmetric material (right asphalt, left none): the left never widens", function()
  local nodes, half = straight(300, GIVEN), 1.0
  local map = probedMap(nodes, flatZ, nil, nil, function(pts)
    for _, p in ipairs(pts) do p.mxL = nil end
  end)
  local path = boundsOf(map, nodes, "full", half)
  local nl, nr = sidesWidened(path)
  local hi, lo = widest(path, 60, 240)
  print(string.format("    widened left %d right %d; bounds [%.2f, %.2f], given room %.2f", nl, nr, lo, hi,
    roomAt(GIVEN, half)))
  T.eq(nl, 0, "no left sample widened")
  T.ok(nr > 0, "the right widened")
  T.ok(-lo <= roomAt(GIVEN, half) + 1e-6, "the left bound within the given room")
end)

T.test("L3a fix A2: the current window's material extents bind: removed -> none, another route's records capped",
  function()
  local nodes, half = straight(300, GIVEN), 1.0
  local map = probedMap(nodes, flatZ)
  -- the same route, the right's material extents gone from the window (older records keep theirs)
  local win = copy(windowOf[map])
  for _, p in ipairs(win) do p.mxR = nil end
  local nl, nr = sidesWidened(boundsOf(map, nodes, "full", half, nil, win))
  print(string.format("    mxR removed: widened left %d right %d", nl, nr))
  T.ok(nl > 0, "the left still widened")
  T.eq(nr, 0, "no right sample widened")
  -- a route 6 m to the left over the same records, its own material extents 3.0 m:
  -- the right's records (flat to 5.5 from the first route) lie 11.5 m off it
  local side = {}
  for i, p in ipairs(windowOf[map]) do
    side[i] = {x = p.x - 6, y = p.y, z = p.z, hw = p.hw, lf = p.lf, lb = p.lb, mxL = 3.0, mxR = 3.0}
  end
  local path = boundsOf(map, side, "full", half, nil, side, true)
  local hi = widest(path, 60, 240)
  local _, nr6 = sidesWidened(path)
  print(string.format("    a route 6 m to the side, mx 3.0: right bound %.2f (%d widened; + body %.2f <= %.2f)", hi, nr6,
    hi + half + LN.TRACK_FLOOR, 3.0 - LN.FLAT_PAD))
  T.ok(hi + half + LN.TRACK_FLOOR <= 3.0 - LN.FLAT_PAD + 1e-6, "the body within the route's own material extent")
end)

T.test("L3a fix A3: a long car's front corner stays over proven ground at the end of a widened span", function()
  local nodes, half = straight(300, GIVEN), 1.0
  -- asphalt to 5.5 up to y 150, grass from the given edge beyond (the window points every 10 m:
  -- the path's samples between 140 and 150 take the nearer extent)
  local map = probedMap(nodes, flatZ, nil, function(a, y) return (y < 150 or a <= GIVEN) and "asphalt" or "grass" end)
  local reach = 7.0 -- a 9 m car's front from its reference
  local path = boundsOf(map, nodes, "full", half, {reach = reach})
  local lastS, bad = -huge, 0
  for _, p in ipairs(path.pts) do
    if p.rmR0 and p.s < 200 then
      lastS = max(lastS, p.s)
      if p.s + reach > 140 + 1e-6 then bad = bad + 1 end
    end
  end
  print(string.format("    the last right-widened sample s %.1f (+ front %.1f = %.1f; proven to 140)", lastS, reach,
    lastS + reach))
  T.ok(lastS > 60, "widened before the end")
  T.eq(bad, 0, "no widened sample whose front corner reaches past the proven extent")
end)

T.test("L3a fix A4: the lane mode's empty corner (the whole road without the flat extent): no widening", function()
  local nodes, half = straight(300, 3.5), 1.0
  local map = probedMap(nodes, function(a) return a <= 3.5 + LN.EXT_MAX and 0 or -0.6 end)
  local nl, nr = sidesWidened(boundsOf(map, nodes, "full", half))
  local ol, orr = sidesWidened(boundsOf(map, nodes, "full", half, {noFlat = true}))
  print(string.format("    full: widened %d / %d; noFlat (cornerOpenOpts' boundsOpen): %d / %d", nl, nr, ol, orr))
  T.ok(nl > 0 and nr > 0, "the full road widened")
  T.eq(ol + orr, 0, "the open corner's whole road: nothing widened")
end)

-- A drive of scenario 1's world; at the first frame mid-bend the hit memory
-- and the veto are exercised on the live vown state (VEH, st).
local function hitDrive()
  local nodes = nodesOf(BEND, GIVEN, 5)
  local res = {}
  drive(nodes, worldOf(flatReal), frame12, {BEND_S0 - 30, BEND_S1 + 30}, {v0 = 10, mat = asphaltReal, maxT = 20,
    onFrame = function(game, st)
    local cs = frame12(game.car.x, game.car.y)
    if res.done or cs < BEND_S0 + 15 or not (st.path and st.edgeMap and st.dims) then return end
    res.done = true
    local VEH = CL.vown(game).debugVeh()
    local bs = rawget(game.venv, "beamstate")
    local path, map = st.path, st.edgeMap
    local pr = P.project(path, game.car.x, game.car.y)
    local p = path.pts[pr.i]
    res.wL, res.wR = VEH.widenedAt(p, -1), VEH.widenedAt(p, 1)
    local function hits()
      local n = 0
      for _, list in pairs(map.cells) do
        for _, r in ipairs(list) do if r.reason == "hit" then n = n + 1 end end
      end
      return n
    end
    -- a car at the route's raw point, turned a toward side sg, its ref o off the route
    local tx, ty, dev = pr.tx, pr.ty, p.dev or 0
    local rx, ry = ty, -tx
    local bx, by = p.x - dev * rx, p.y - dev * ry
    local d = st.dims
    local function carAt(sg, o, a)
      local fx, fy = tx * cos(a) + sg * rx * sin(a), ty * cos(a) + sg * ry * sin(a)
      return {rx = bx + sg * o * rx, ry = by + sg * o * ry, fx = fx, fy = fy}
    end
    local function lats(k)
      local out = {}
      for _, q in ipairs(EV.corners(k.rx, k.ry, k.fx, k.fy, d.front, d.rear, d.halfWidth)) do
        local _, l = frame12(q.x, q.y)
        out[#out + 1] = string.format("%.2f", l)
      end
      return out -- front-left, front-right, rear-right, rear-left
    end
    bs.damage = bs.damage or 0
    local function rise() bs.damage = bs.damage + 100 end
    -- the left front corner alone past the given edge (the car turned 10 deg to the left)
    local kL = carAt(-1, GIVEN - d.halfWidth - 0.2, rad(10))
    res.latsL = lats(kL)
    VEH.hitStep(kL, pr, 0, nil, pr.s) -- (the damage baseline)
    -- (a) no widening active: no record
    local saved = {}
    for i, q in ipairs(path.pts) do
      saved[i] = {q.rmL0, q.rmR0}
      q.rmL0, q.rmR0 = nil, nil
    end
    local n0 = hits()
    rise()
    res.noWiden = VEH.hitStep(kL, pr, 0, nil, pr.s)
    res.noWidenN = hits() - n0
    for i, q in ipairs(path.pts) do q.rmL0, q.rmR0 = saved[i][1], saved[i][2] end
    -- (b) the front corner beyond, the side widened: a record
    local t0 = st.t
    st.t = t0 + 0.2
    rise()
    res.front = VEH.hitStep(kL, pr, 0, nil, pr.s)
    res.frontN = hits() - n0
    local raw = P.build(path.srcPts, {smoothIter = 0, smoothZIter = 0})
    local rawI = P.project(raw, bx, by).i
    local ou = EDGE.outerLaterals(map, raw.pts)
    if not ou.xL[rawI] and ou.xR[rawI] then res.veto = "left" end
    -- (c) the right 0.5 s later (a mixed contact): recorded too
    local kR = carAt(1, GIVEN - d.halfWidth - 0.3, rad(8))
    res.latsR = lats(kR)
    st.t = t0 + 0.7
    res.right = VEH.hitStep(kR, pr, 0, "right", pr.s)
    res.bothN = hits() - n0
    st.t = t0
  end})
  return res
end

T.test("L3a fix A5/A6: hits only on an actively widened side, by the body corners, per side; the veto sees them",
  function()
  local r = hitDrive()
  T.ok(r.done, "reached the bend")
  print(string.format("    widened at the car: left %s right %s; left car corners %s; right car corners %s",
    tostring(r.wL), tostring(r.wR), table.concat(r.latsL or {}, " "), table.concat(r.latsR or {}, " ")))
  print(string.format("    no widening: %s (+%d); front corner: %s (+%d); veto %s; right 0.5 s later: %s (+%d)",
    tostring(r.noWiden), r.noWidenN or -1, tostring(r.front), r.frontN or -1, tostring(r.veto), tostring(r.right),
    r.bothN or -1))
  T.ok(r.wL and r.wR, "both sides widened at the car")
  local l = r.latsL or {}
  T.ok(tonumber(l[1] or 0) < -GIVEN and tonumber(l[4] or 0) > -GIVEN, "the left front corner alone past the edge")
  T.eq(r.noWiden, false, "no widening active: no hit")
  T.eq(r.noWidenN, 0, "no widening active: no record")
  T.eq(r.front, true, "the front-corner excursion is a hit")
  T.eq(r.frontN, 1, "one record")
  T.eq(r.veto, "left", "the current line's widening is vetoed on the left")
  T.eq(r.right, true, "the right's hit 0.5 s later is recorded")
  T.eq(r.bothN, 2, "both recorded")
end)

T.test("L3a fix D3: corner hits use the width and route offset at the projected place", function()
  local nodes = straight(100, GIVEN)
  local checked = false
  drive(nodes, worldOf(flatReal), function(x, y) return y, x end, {0, 100}, {maxT = 0.5,
    onFrame = function(game, st)
    if checked or not (st.path and st.dims and st.halfW) then return end
    checked = true
    local VEH = CL.vown(game).debugVeh()
    local savedPath, savedMap, savedDims = st.path, st.edgeMap, st.dims
    local hitTs, hits, hitDmg = st.hitTs, st.hits, st.hitDmg
    local path = P.build({{x = 0, y = 0, hw = 2}, {x = 0, y = 10, hw = 4}}, {step = 10})
    local a, b = path.pts[1], path.pts[2]
    a.dev, b.dev = 0, 1
    a.rmR, a.rmR0, b.rmR, b.rmR0 = 4, 1, 4, 1
    st.path, st.edgeMap, st.dims = path, EDGE.newMap(), {front = 1, rear = 0}
    local k = {rx = 2 - st.halfW, ry = 4, fx = 0, fy = 1}
    local wide = VEH.hitStep(k, nil, nil, "right", 5)
    a.hw, b.hw = 4, 2
    k.rx = k.rx + 0.7
    local narrow = VEH.hitStep(k, nil, nil, "right", 5)
    local bad = st.edgeMap.bad
    st.path, st.edgeMap, st.dims = savedPath, savedMap, savedDims
    st.hitTs, st.hits, st.hitDmg = hitTs, hits, hitDmg
    T.eq(wide, false, "front corner at lat 2.5 lies inside the interpolated hw 3")
    T.eq(narrow, true, "front corner at lat 3.2 lies outside the interpolated hw 3")
    T.eq(bad, 1, "only the real excursion was recorded")
  end})
  T.ok(checked, "exercised the running hit check")
end)

T.test("L3a fix D4: a failed hazard rebuild brakes on the old line and keeps the record pending", function()
  local checked = false
  drive(nodesOf(BEND, GIVEN, 5), worldOf(flatReal), frame12, {BEND_S0, BEND_S1},
    {v0 = 10, mat = asphaltReal, maxT = 20, onFrame = function(game, st)
    local cs = frame12(game.car.x, game.car.y)
    if checked or cs < BEND_S0 + 15 or not (st.path and st.edgeMap and st.edgeRun) then return end
    checked = true
    local path, map, run = st.path, st.edgeMap, st.edgeRun
    local nl, nr = sidesWidened(path)
    T.ok(nl > 0 and nr > 0, "the current line widens on both sides")
    local builtBad = run.buildBad
    T.ok(EDGE.record(map, 1000, 1000, 1, 0, false, "pole", nil, "right"), "a new bad record")
    run.buildT = -huge
    local vp = game.venv.require("fearless/path")
    local build = vp.build
    vp.build = function(pts, opts)
      if pts == path.srcPts and opts and opts.corridorAt then
        if opts.bounds then return {line = {ok = false, why = "test"}} end
        return nil
      end
      return build(pts, opts)
    end
    S.steps(game, 2)
    vp.build = build
    T.eq(st.path, path, "both failed frames kept the old path")
    T.eq(run.buildBad, builtBad, "the bad record is still pending")
    T.eq(st.plan.v, 0, "the whole old line is under a stop")
    T.ok(st.lastBrk > 0 and st.lastThr == 0, "the car brakes while the rebuild fails")
    S.step(game)
    T.ok(st.path ~= path, "the centre fallback took over on the next retry")
    T.eq(st.lineNow, "centre", "the fallback uses the centre")
    nl, nr = sidesWidened(st.path)
    T.eq(nl + nr, 0, "the fallback has no widened samples")
    T.eq(run.buildBad, map.bad, "the successful build consumes the record")
  end})
  T.ok(checked, "exercised the running edge rebuild")
end)

-- Scenario 3: a junction turn ----------------------------------------------

-- the legs' given hw: 3.5 fits the car's own turn (no 0.4.5 PG turn record); the PG case at 3.0 below
local JHW = 3.5
local JY = 100
-- north 100 m to the crossing J (0, 100), then east (a 90 deg right turn at
-- one node; nodes 5 m apart)
local function junctionNodes()
  local out = {}
  for y = 0, JY, 5 do out[#out + 1] = {x = 0, y = y, z = 0, hw = JHW} end
  for x = 5, 120, 5 do out[#out + 1] = {x = x, y = JY, z = 0, hw = JHW} end
  return out
end
-- the frame: the in leg (x = 0 up to y = JY) and the out leg (y = JY from x = 0)
local function frameJ(x, y)
  -- in leg: s = y, lat = x (right +); out leg: s = JY + x, lat = JY - y
  local dIn = y <= JY and abs(x) or huge
  local dOut = x >= 0 and abs(JY - y) or huge
  if dIn == huge and dOut == huge then return JY, x end
  if dIn <= dOut then return y, x end
  return JY + x, JY - y
end

-- the inside corner's quadrant beyond both legs' given edges: x > JHW and y < JY - JHW
local function junctionWorld(kerbed)
  return R.newWorld({ground = function(x, y)
    if kerbed and x > JHW + 0.3 and y < JY - JHW - 0.3 then return 0.15 end
    return 0
  end})
end

local jcache = {}
local function junction(kerbed)
  local key = (kerbed and "b" or "a") .. JHW
  if jcache[key] then return jcache[key] end
  -- cut: how far a body corner got into the inside quadrant beyond both
  -- legs' edges (min(x - JHW, JY - JHW - y) > 0 there); turnIn: the s where
  -- the car's centre first left the in leg's centre by 0.5 m to the right
  local m = drive(junctionNodes(), junctionWorld(kerbed), frameJ, {JY - 40, JY + 40}, {v0 = 6, onFrame =
    function(game, st, mm)
      for _, q in ipairs(corners(game.car, st.dims)) do
        local c = min(q.x - JHW, JY - JHW - q.y)
        mm.cut = max(mm.cut or -huge, c)
        -- off both crossing roads (each runs on through the crossing): > 0
        local off = min(abs(q.x) - JHW, abs(q.y - JY) - JHW)
        if off > (mm.off or -huge) then
          mm.off, mm.offAt = off, string.format("(%.1f, %.1f) at %.1f m/s", q.x, q.y, FC.speed(game.car))
        end
      end
      local d = sqrt((game.car.x - JHW) ^ 2 + (game.car.y - (JY - JHW)) ^ 2)
      mm.cornerD = min(mm.cornerD or huge, d)
      if not mm.turnIn and game.car.y <= JY and game.car.x > 0.5 then mm.turnIn = game.car.y end
      if st.path and st.path.corners then mm.corners = st.path.corners end
      if st.turns and #st.turns > 0 then mm.turnRecs, mm.turn = #st.turns, st.turns[1] end
    end})
  jcache[key] = m
  return m
end

local function jreport(name, m)
  report(name, m)
  local cr = m.corners and m.corners[1]
  print(string.format("    path k max near J %.3f (R %.1f m); body cut into the inside quadrant %.2f m; car centre "
    .. "to the corner point (%.1f, %.1f) %.2f m; a body corner off both roads by %.2f m; turn-in at y %s; corner record: R %s, c %s, mouth %s; turn records %s",
    m.kMax, m.kMax > 0 and 1 / m.kMax or -1, m.cut or -99, JHW, JY - JHW, m.cornerD or -1, m.off or -99, tostring(m.turnIn),
    tostring(cr and cr.R), tostring(cr and cr.c), tostring(cr and cr.mouth), tostring(m.turnRecs)))
  local tr = m.turn
  if tr then
    print(string.format("    turn record: state %s why %s close %s noWide %s k %.3f kMax %.3f cNeed %s c %s bandL %s "
      .. "bandR %s", tostring(tr.state), tostring(tr.why), tostring(tr.close), tostring(tr.noWide), tr.k or -1,
      tr.kMax or -1, tostring(tr.cNeed), tostring(tr.c), tostring(tr.bandL), tostring(tr.bandR)))
  end
end

T.test("L3 scenario 3a (today): a 90 deg turn with a flat inside corner: the arc within the legs' given room, no "
  .. "cut beyond both legs' edges", function()
  local m = junction(false)
  jreport("3a junction, flat inside corner", m)
  T.ok(m.sEnd > JY + 30, "drove through the turn: " .. m.trail)
  T.ok((m.cut or -huge) <= 0, "no body corner in the inside quadrant beyond both legs' edges")
  -- (measured today: a body corner runs ~1.5 m off the out leg's far edge on the exit; a tracking finding, not L3's)
  print("    the farthest off-road body corner " .. tostring(m.offAt))
end)

T.test("L3 scenario 3b (today): a kerbed inside corner: no cut", function()
  local m = junction(true)
  jreport("3b junction, kerbed inside corner", m)
  T.ok(m.sEnd > JY + 30, "drove through the turn: " .. m.trail)
  T.ok((m.cut or -huge) <= 0.3, "no body corner over the kerb")
  T.ok(abs(m.kMax - junction(false).kMax) < 1e-6, "the same line as the flat corner (the kerb changes nothing today)")
end)

pending("scenario 3a after L3b: a drivable flat inside corner -> a larger radius than the kerbed one", function()
  local a, b = junction(false), junction(true)
  T.ok(a.kMax < 0.8 * b.kMax, string.format("the flat corner's k %.3f under 0.8 x the kerbed %.3f", a.kMax, b.kMax))
end)

T.test("L3 scenario 3 (today, info): the same turn at hw 3.0, where the road's arc is sharper than the car steers "
  .. "(0.4.5 PG wide turn: a probed band beyond the legs' room)", function()
  local saved = JHW
  JHW = 3.0
  local a, b = junction(false), junction(true)
  jreport("3a' hw 3.0, flat inside corner", a)
  jreport("3b' hw 3.0, kerbed inside corner", b)
  JHW = saved
  T.ok(a.sEnd > JY + 30 and b.sEnd > JY + 30, "drove through both")
end)

-- Scenario 4: traffic, the lane bounds over a widened edge map -------------

-- A straight two-way road of given hw 3.5 (one lane each way) whose edges
-- were probed with the outer survey over ground with a kerb face at hw +
-- 0.6 on both sides: the full road's bounds widen to the faces; the lane
-- bounds with an oncoming car's floor must keep the divider.
T.test("L3 scenario 4 (today): an oncoming car's lane bounds keep the divider over a map whose kerb faces widen the "
  .. "full road", function()
  local hw, half = 3.5, 1.0
  local nodes = {}
  for y = 0, 300, 10 do nodes[#nodes + 1] = {x = 0, y = y, z = 0, hw = hw, lf = 1, lb = 1} end
  local w = R.newWorld({ground = function(x) return abs(x) < hw + 0.6 and 0 or 0.15 end})
  local cast = R.caster(w)
  local map = EDGE.newMap({outer = true})
  local reach = EDGE.probeStart(copy(nodes), map, cast, 0, 0, 0)
  local ostat = outerStats(map, function(x, y) return y, x end)
  print(string.format("    probe reach %.0f m; outer records flat %d kerb %d (max |lat| %.2f) bad %d", reach or -1,
    ostat.flat, ostat.kerb, ostat.kerbLat, ostat.bad))
  T.ok(ostat.kerb > 0, "the outer survey found the kerb faces")
  local kerbs = function(ps) return EDGE.roomLaterals(map, ps) end
  local car = {halfWidth = half, track = function() return LN.TRACK_FLOOR end}
  local function build(mode, o)
    o.trackMin, o.kerbs = LN.TRACK_FLOOR, kerbs
    local bf = LN.bounds(mode, {halfWidth = half}, o)
    return P.build(copy(nodes), {hw = 3, corridor = 0.75, corridorZ = 0.35, bounds = bf})
  end
  local full = build("full", {sideLimit = function(ps, hwE) return EDGE.sideLimits(map, ps, hwE, nil, car) end})
  local lane = build("lane", {rhd = false, sideLimit = function(ps, hwE)
    return EDGE.sideLimits(map, ps, hwE, {rhd = false, halfWidth = half})
  end})
  local function range(path)
    local lo, hi, re = huge, -huge, 0
    for _, p in ipairs(path.pts) do
      if p.s > 30 and p.s < 250 then
        lo, hi = min(lo, p.blo or huge), max(hi, p.bhi or -huge)
        if p.reL or p.reR then re = re + 1 end
      end
    end
    return lo, hi, re
  end
  local fLo, fHi, fRe = range(full)
  local lLo, lHi, lRe = range(lane)
  local div = half + LN.LANE_DIV_MARGIN
  print(string.format("    full: bounds [%.2f, %.2f], %d samples widened; lane: bounds [%.2f, %.2f], %d widened; "
    .. "the divider's own-lane limit %.2f; given room %.2f, kerb face %.2f", fLo, fHi, fRe, lLo, lHi, lRe, div,
    roomAt(hw, half), hw + 0.6))
  T.ok(fRe > 0 and fHi > roomAt(hw, half), "the full road widened toward the kerb faces (today's 5j-A)")
  T.ok(lLo >= div - 0.05, string.format("the lane bound keeps the body out of the oncoming lane: lo %.2f >= %.2f",
    lLo, div))
end)

return {}
