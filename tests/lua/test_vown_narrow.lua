-- A narrow kerbed street (0.4.3 C1, docs/briefs/v0.4.3-corridor1.md; the
-- play test log 26.11. 22:58, docs/briefs/v0.4.3-diag-kerbs.md): a lane of
-- hw 1.6 with a right bend of R 60 m, house fronts at 2.0 m from the route
-- on both sides and a kerb record at -1.76. The line stays within the road's
-- own room (no CENTRE floor wider than the road), the radar never confirms
-- the walls and the car drives through at the clearance-graded passage cap
-- instead of stopping. A pole on the street's edge still stops the car.
local T = require("testlib")
local FC = require("fake_car")
local H = require("ge_drive")
local LOADER = require("env").newEnv({})
local EDGE = LOADER.require("fearless/edge")
local STY = LOADER.require("fearless/style")
local main, newGame, stepUntil, events, trail, startOwn, geState =
  H.main, H.newGame, H.stepUntil, H.events, H.trail, H.startOwn, H.geState

local FPS = 60
-- m: how far the continuity anchor (fearless/path anchorLine, ANCHOR_REACH)
-- carries the previous windows' line beyond a bound in the bend (measured
-- 0.04 on this street)
local ANCHOR_SLACK = 0.06
-- m: the body centre's tracking error about its line on this street (5k)
local CENTRE_TRACK = 0.05
local rad = math.rad
local WALL_H = 2

-- The street: a 60 m straight, a 47 deg right bend of R 60 and a 120 m
-- straight from (0, 0) heading north (ge_drive's track).
local SEGMENTS = {{len = 60}, {r = 60, deg = 47, right = true}, {len = 120}}

-- The route's centre at arc length s (exact; ge_drive's nodes lie on it):
-- x, y and the heading. Before 0 and beyond the end the straights go on.
local function centre(s)
  local x, y, th = 0, 0, math.pi / 2
  if s < 0 then return x + math.cos(th) * s, y + math.sin(th) * s, th end
  local left = s
  for i, seg in ipairs(SEGMENTS) do
    local len = seg.len or seg.r * rad(seg.deg)
    local ds = i == #SEGMENTS and left or math.min(left, len)
    if seg.r then
      local sg = seg.right and -1 or 1
      local cx, cy = x - sg * math.sin(th) * seg.r, y + sg * math.cos(th) * seg.r
      local a = math.atan2(y - cy, x - cx) + sg * ds / seg.r
      x, y, th = cx + seg.r * math.cos(a), cy + seg.r * math.sin(a), th + sg * ds / seg.r
    else
      x, y = x + math.cos(th) * ds, y + math.sin(th) * ds
    end
    left = left - ds
    if left <= 0 then break end
  end
  return x, y, th
end

local function routeLength()
  local l = 0
  for _, seg in ipairs(SEGMENTS) do l = l + (seg.len or seg.r * rad(seg.deg)) end
  return l
end

-- The walls: polylines at +-off from the route (left = -), 1 m apart, from
-- 15 m behind the start to 15 m beyond the end; each segment with its box.
local function walls(off)
  local segs, L = {}, routeLength()
  for _, side in ipairs({-1, 1}) do
    local px, py
    for s = -15, L + 15, 1 do
      local x, y, th = centre(s)
      -- the right normal of a heading th is (sin th, -cos th)
      local wx, wy = x + side * off * math.sin(th), y - side * off * math.cos(th)
      if px then
        segs[#segs + 1] = {ax = px, ay = py, bx = wx, by = wy, x0 = math.min(px, wx), x1 = math.max(px, wx),
          y0 = math.min(py, wy), y1 = math.max(py, wy)}
      end
      px, py = wx, wy
    end
  end
  return segs
end

-- A castRayStatic over flat ground (z 0), the walls (vertical faces 0 to
-- WALL_H) and the poles {x, y, r} (to 1.2 m).
local function caster(segs, poles)
  return function(o, d, len)
    if len <= 0 then return len end
    local nearest = len
    if d.z < 0 then nearest = math.min(nearest, o.z / -d.z) end
    local ex, ey = o.x + d.x * nearest, o.y + d.y * nearest
    local rx0, rx1, ry0, ry1 = math.min(o.x, ex), math.max(o.x, ex), math.min(o.y, ey), math.max(o.y, ey)
    for _, w in ipairs(segs) do
      if w.x1 >= rx0 and w.x0 <= rx1 and w.y1 >= ry0 and w.y0 <= ry1 then
        local sx, sy = w.bx - w.ax, w.by - w.ay
        local den = d.x * sy - d.y * sx
        if math.abs(den) > 1e-12 then
          local qx, qy = w.ax - o.x, w.ay - o.y
          local t = (qx * sy - qy * sx) / den
          local u = (qx * d.y - qy * d.x) / den
          if t >= 0 and t < nearest and u >= 0 and u <= 1 then
            local z = o.z + d.z * t
            if z >= 0 and z <= WALL_H then nearest = t end
          end
        end
      end
    end
    for _, p in ipairs(poles or {}) do
      local x, y = o.x - p.x, o.y - p.y
      local a, b, c = d.x * d.x + d.y * d.y, x * d.x + y * d.y, x * x + y * y - p.r * p.r
      if a > 0 and c > 0 then
        local disc = b * b - a * c
        if disc >= 0 then
          local t = (-b - math.sqrt(disc)) / a
          local z = o.z + d.z * t
          if t >= 0 and t < nearest and z >= 0 and z <= 1.2 then nearest = t end
        end
      end
    end
    return nearest
  end
end

-- The car's place on the route: s (the nearest of a 0.5 m search) and its
-- lateral offset (right-positive).
local function onRoute(x, y, sHint)
  local best, bs, bl = math.huge, nil, nil
  for s = math.max(-10, sHint - 10), sHint + 10, 0.25 do
    local cx, cy, th = centre(s)
    local d2 = (x - cx) ^ 2 + (y - cy) ^ 2
    if d2 < best then
      best, bs = d2, s
      bl = (x - cx) * math.sin(th) - (y - cy) * math.cos(th)
    end
  end
  return bs, bl
end

local function msg(game, kind, reason)
  for _, m in ipairs(game.msgs) do
    if m.kind == kind and (reason == nil or m.reason == reason) then return m end
  end
  return nil
end

local function vown(game) return rawget(game.venv, "fearless_vown") end

-- Drives the street of half-width hw with walls at wallOff and poles; a
-- kerb record at -1.76 (s 85) when kerb, its located face opts.faceIn
-- inside it (m; nil = a face-less record); opts.refLat: the fake car's ref
-- node that far left of its body centre (5k). Returns the run's measurements.
local function drive(hw, wallOff, opts)
  opts = opts or {}
  local segs = walls(wallOff)
  local cast = caster(segs, opts.poles)
  local game = newGame({car = {track = 1.85, refLat = opts.refLat}, segments = SEGMENTS, setup = function(g)
    for _, n in pairs(g.mapNodes) do n.radius = hw end
  end})
  if opts.noCentre then game.venv.obj.getCenterPosition = nil end -- 5k: the old ref-node driving
  game.car.cast = cast
  game.rayCaster, game.rayCasterWorld = cast, game.car.world
  startOwn(game)
  if opts.kerb then
    local st = vown(game).debugState()
    local x, y, th = centre(85)
    local nx, ny = -math.sin(th), math.cos(th) -- the left (outward) normal
    local kx, ky = x + 1.76 * nx, y + 1.76 * ny
    EDGE.record(st.edgeMap, kx, ky, nx, ny, false, "kerb", 85, "left", {faceIn = opts.faceIn})
    -- a start probe's record within MERGE took the result at its own point:
    -- the kerb at the log's -1.76
    for _, list in pairs(st.edgeMap.cells) do
      for _, rec in ipairs(list) do
        if rec.reason == "kerb" and (rec.x - kx) ^ 2 + (rec.y - ky) ^ 2 <= EDGE.MERGE ^ 2 then
          rec.x, rec.y, rec.faceIn = kx, ky, opts.faceIn
        end
      end
    end
  end
  local m = {devMax = 0, latMax = 0, vMin = math.huge, vSum = 0, n = 0, stops = 0, pcap = nil}
  local sCar, moving, L = 0, false, routeLength()
  local ok = stepUntil(game, function(g)
    local s, lat = onRoute(g.car.x, g.car.y, sCar)
    sCar = s
    local v = FC.speed(g.car)
    local st = vown(g).debugState()
    if st and st.path and st.path.pts then
      -- the driving path's samples from the car to 80 m ahead
      local pts, iCar, best = st.path.pts, 1, math.huge
      for i, p in ipairs(pts) do
        local d2 = (p.x - g.car.x) ^ 2 + (p.y - g.car.y) ^ 2
        if d2 < best then iCar, best = i, d2 end
      end
      for i = iCar, #pts do
        local p = pts[i]
        if p.s - pts[iCar].s > 80 then break end
        if p.hw and p.hw <= hw + 0.01 and math.abs(p.dev or 0) > m.devMax then m.devMax = math.abs(p.dev or 0) end
      end
    end
    local plan = vown(g).plan()
    if plan and plan.pcap then m.pcap = plan.pcap end
    if s > 5 and s < L - 5 and math.abs(lat) > m.latMax then m.latMax = math.abs(lat) end
    -- the body's side gap to a pole beside it (the car 2.1 m wide, ~4.5 m long)
    for _, p in ipairs(opts.poles or {}) do
      if math.abs(s - p.s) <= 2.5 then
        local gap = math.abs(lat - p.lat) - 1.05 - p.r
        if not m.poleGap or gap < m.poleGap then m.poleGap = gap end
      end
    end
    if v > 2 then moving = true end
    if moving and v < 0.5 and s < L - 15 then m.stops = m.stops + 1 moving = false end
    if s >= (opts.s0 or 50) and s <= (opts.s1 or 170) then
      m.vMin, m.vSum, m.n = math.min(m.vMin, v), m.vSum + v, m.n + 1
    end
    local st2 = geState(g)
    return st2 == "parked" or st2 == "manual"
  end, (opts.maxS or 90) * FPS)
  m.ok = ok ~= nil
  m.vMean = m.n > 0 and m.vSum / m.n or 0
  local conf = 0
  for _, e in ipairs(events(game, "obstacle")) do
    if e.rec.phase == "confirmed" then conf = conf + 1 end
  end
  m.confirmed = conf
  m.caps = events(game, "passage_cap")
  m.game = game
  return m
end

local function report(name, m)
  return string.format("%s: dev max %.2f, car lat max %.2f, v min %.1f mean %.1f, stops %d, confirmed %d, "
    .. "pcap %s, passage_cap events %d, pole gap %s | %s", name, m.devMax, m.latMax,
    m.vMin == math.huge and -1 or m.vMin, m.vMean, m.stops, m.confirmed, tostring(m.pcap), #m.caps,
    m.poleGap and string.format("%.2f", m.poleGap) or "-", trail(m.game))
end

-- The passage cap of a side gap g (m) by the fearless style (brief design 2).
local function capOf(g)
  local sty = STY.fearless
  if g <= sty.squeezeGap then return sty.squeezeV end
  if g >= sty.passFreeGap then return nil end
  return sty.squeezeV + (g - sty.squeezeGap) / (sty.passFreeGap - sty.squeezeGap) * (sty.passFastV - sty.squeezeV)
end

T.test("narrow street (hw 1.6, walls at 2.0 m, a kerb record): no stop, the line within the road's room, the "
  .. "passage cap", function()
  -- the record stands for a probed one: the probe locates the face at the
  -- lane's edge 1.6 (0.4.3 C2), 0.16 inside the edge point at 1.76
  local m = drive(1.6, 2.0, {kerb = true, faceIn = 0.16})
  print(report("street hw 1.6", m))
  T.ok(m.ok and msg(m.game, "parked", "arrived"), "drove to the goal: " .. trail(m.game))
  T.eq(msg(m.game, "parked", "obstacle"), nil, "never parked for an obstacle")
  T.eq(m.stops, 0, "no stop on the way")
  T.eq(m.confirmed, 0, "the radar never confirmed the walls")
  local room = 1.6 - 1.05 - 0.1
  -- (+ ANCHOR_SLACK: the continuity anchor keeps the previous line a few cm beyond)
  T.ok(m.devMax <= room + ANCHOR_SLACK, "the path within the road's room " .. room .. ": " .. m.devMax)
  local cap = capOf(room)
  T.ok(cap and m.vMin >= cap - 1, string.format("the speed no lower than the cap %.1f - 1: %.2f", cap, m.vMin))
  T.ok(m.vMean <= cap + 1, string.format("the speed about the cap %.1f: mean %.2f", cap, m.vMean))
  T.ok(#m.caps >= 1 and m.caps[1].rec.cap, "a passage_cap event")
  T.ok(m.pcap, "plan.pcap")
end)

T.test("narrow street with the ref node 0.3 m left of the body centre (5k): the body's sides within the road's "
  .. "room", function()
  local m = drive(1.6, 2.0, {kerb = true, faceIn = 0.16, refLat = 0.3})
  print(report("street hw 1.6, ref node 0.3 left", m))
  T.ok(m.ok and msg(m.game, "parked", "arrived"), "drove to the goal: " .. trail(m.game))
  T.eq(m.stops, 0, "no stop on the way")
  T.eq(m.confirmed, 0, "the radar never confirmed the walls")
  local room = 1.6 - 1.05 - 0.1
  T.ok(m.devMax <= room + ANCHOR_SLACK, "the path within the road's room " .. room .. ": " .. m.devMax)
  -- the body centre (car.x, car.y) on the line: its sides within the room
  -- (+ CENTRE_TRACK: the tracking's own error on the bend)
  T.ok(m.latMax <= room + ANCHOR_SLACK + CENTRE_TRACK, string.format("the body centre within the room %.2f: %.3f",
    room, m.latMax))
end)

T.test("narrow street with a face-less kerb record: the face taken EDGE_BAD_PAD inside, no stop, slower", function()
  local m = drive(1.6, 2.0, {kerb = true})
  print(report("street hw 1.6 face-less", m))
  T.ok(m.ok and msg(m.game, "parked", "arrived"), "drove to the goal: " .. trail(m.game))
  T.eq(m.stops, 0, "no stop on the way")
  T.eq(m.confirmed, 0, "the radar never confirmed the walls")
  -- the room at the record: 1.76 - EDGE_BAD_PAD - 1.05 - 0.1 = 0.31 (the
  -- lane's 0.45 elsewhere)
  T.ok(m.devMax <= 1.6 - 1.05 - 0.1 + ANCHOR_SLACK, "the path within the road's room: " .. m.devMax)
  T.ok(m.vMin >= STY.fearless.squeezeV - 1, string.format("no lower than the squeeze speed - 1: %.2f", m.vMin))
end)

T.test("narrower street (room 0.25): the squeeze speed, no stop", function()
  local hw = 1.05 + 0.1 + 0.25
  local m = drive(hw, hw + 0.4, {s0 = 40, s1 = 170, maxS = 150})
  print(report("street room 0.25", m))
  T.ok(m.ok and msg(m.game, "parked", "arrived"), "drove to the goal: " .. trail(m.game))
  T.eq(m.stops, 0, "no stop on the way")
  T.eq(m.confirmed, 0, "the radar never confirmed the walls")
  T.ok(m.vMin >= STY.fearless.squeezeV - 1 and m.vMean <= STY.fearless.squeezeV + 0.5,
    string.format("at the squeeze speed: %.2f..%.2f", m.vMin, m.vMean))
end)

T.test("wider street (room 0.95): the passage cap graded by the clearance, no stop", function()
  local hw = 1.05 + 0.1 + 0.95
  local m = drive(hw, hw + 0.4)
  print(report("street room 0.95", m))
  T.ok(m.ok and msg(m.game, "parked", "arrived"), "drove to the goal: " .. trail(m.game))
  T.eq(m.stops, 0, "no stop on the way")
  T.eq(m.confirmed, 0, "the radar never confirmed the walls")
  local cap = capOf(0.95)
  T.ok(m.pcap and math.abs(m.pcap - cap) < 0.6, string.format("plan.pcap %s ~ %.1f", tostring(m.pcap), cap))
  T.ok(m.vMean <= cap + 1, string.format("the speed under the cap %.1f: mean %.2f", cap, m.vMean))
end)

T.test("wide street (room 1.6): no passage cap", function()
  local hw = 1.05 + 0.1 + 1.6
  local m = drive(hw, hw + 0.4)
  print(report("street room 1.6", m))
  T.ok(m.ok and msg(m.game, "parked", "arrived"), "drove to the goal: " .. trail(m.game))
  T.eq(m.stops, 0, "no stop on the way")
  T.eq(#m.caps, 0, "no passage_cap event")
  T.eq(m.pcap, nil, "no plan.pcap")
end)

-- A pole of r 0.125 at lateral lat (right-positive) at s 150 of the street.
local function pole(lat)
  local x, y, th = centre(150)
  return {x = x + lat * math.sin(th), y = y - lat * math.cos(th), r = 0.125, s = 150, lat = lat}
end

T.test("narrow street: a pole inside the band of any line in the road's room stops the car", function()
  local m = drive(1.6, 2.0, {poles = {pole(0.8)}, s0 = 1000, s1 = 0, maxS = 60})
  print(report("street hw 1.6 + pole at 0.8", m))
  T.ok(m.confirmed >= 1, "the pole was confirmed")
  T.ok(msg(m.game, "parked", "obstacle"), "parked for the pole: " .. trail(m.game))
  T.ok(not m.poleGap or m.poleGap > 0, "no contact: " .. tostring(m.poleGap))
end)

T.test("narrow street: a pole at the edge (lat 1.2) is stopped for or passed clear", function()
  local m = drive(1.6, 2.0, {poles = {pole(1.2)}, s0 = 1000, s1 = 0, maxS = 60})
  print(report("street hw 1.6 + pole at 1.2", m))
  local parked = msg(m.game, "parked", "obstacle")
  T.ok(parked or (msg(m.game, "parked", "arrived") and m.poleGap and m.poleGap > 0.1),
    "stopped for it or passed clear: " .. tostring(m.poleGap) .. " " .. trail(m.game))
end)
