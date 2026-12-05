-- fearless/snap (docs/briefs/v0.4.2-playtest-route.md, fix A): Earth's GPS
-- route snapped onto the loaded road graph. The map queries are the fake
-- world's findBestRoad / getPointToPointPath (fake_world.lua) on a small
-- graph: a line beside the road with noise gives the road's nodes; a line
-- 15 m off is rejected at the start; the graph's end truncates the chain;
-- another level (a bridge or a road 6 m up) is never taken.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")

local env = E.newEnv({})
local SNAP = env.require("fearless/snap")

local abs = math.abs

-- A graph {mapNodes} of roads: each road a list of {x, y, z} every 5 m,
-- consecutive nodes linked (names prefix .. i). Returns game, the map
-- adapter for SNAP.snap.
local function graph(roads)
  local game = {mapNodes = {}}
  for _, r in ipairs(roads) do
    local prev
    for i, p in ipairs(r.pts) do
      local name = r.prefix .. i
      game.mapNodes[name] = {pos = W.vec3(p[1], p[2], p[3] or 0), radius = r.hw or 3.5, links = {}}
      if prev then
        local e = {drivability = 1, oneWay = false, inNode = prev, outNode = name}
        game.mapNodes[prev].links[name], game.mapNodes[name].links[prev] = e, e
      end
      prev = name
    end
    if r.join then -- link the road's first node to another node
      local e = {drivability = 1, oneWay = false, inNode = r.join, outNode = r.prefix .. 1}
      game.mapNodes[r.join].links[r.prefix .. 1], game.mapNodes[r.prefix .. 1].links[r.join] = e, e
    end
  end
  local map = {
    best = function(x, y, z, dx, dy) return W.findBestRoad(game, W.vec3(x, y, z), W.vec3(dx, dy, 0)) end,
    path = function(p, q) return W.pointToPointPath(game, W.vec3(p.x, p.y, p.z), W.vec3(q.x, q.y, q.z), 1e4) end,
    pos = function(name)
      local n = game.mapNodes[name]
      if not n then return nil end
      return n.pos.x, n.pos.y, n.pos.z
    end,
  }
  return game, map
end

-- Nodes north from y0 to y1 every 5 m at x, height z(y) (default 0).
local function north(y0, y1, x, z)
  local out = {}
  for y = y0, y1, 5 do out[#out + 1] = {x or 0, y, z and z(y) or 0} end
  return out
end

-- Earth's line north along x = 0 from y0 to y1: a point every 15 m, off m to
-- the left, +-noise (deterministic), height z(y) (default 0).
local function line(y0, y1, off, noise, z)
  local out, seed = {}, 4321
  for y = y0, y1, 15 do
    seed = (seed * 1103515245 + 12345) % 2147483648
    local n = (seed / 2147483648 * 2 - 1) * (noise or 0)
    out[#out + 1] = {x = -(off or 0) + n, y = y, z = z and z(y) or 0}
  end
  return out
end

T.test("snap: a line 1.8 m beside the road with +-0.3 m noise -> the road's nodes, in order", function()
  local _, map = graph({{prefix = "r", pts = north(0, 400)}})
  local route = line(0, 390, 1.8, 0.3)
  local chain, why = SNAP.snap(route, 1, map, {car = {x = 0, y = 0, z = 0, dx = 0, dy = 1}})
  T.ok(chain, "snapped: " .. tostring(why))
  local nodes, s, y = 0, -1, -1
  for _, c in ipairs(chain) do
    T.ok(abs(c.x) < 1e-6, "on the road's centre: " .. c.x)
    T.ok(c.s >= s and c.y > y, "in order along the route")
    s, y = c.s, c.y
    if c.name then nodes = nodes + 1 end
  end
  T.ok(nodes >= 70, "the road's nodes: " .. nodes)
  T.ok(chain[#chain].y > 380, "to the route's end: " .. chain[#chain].y)
end)

T.test("snap: a line 15 m from the graph's road -> rejected at the start", function()
  local _, map = graph({{prefix = "r", pts = north(0, 400)}})
  local chain, why = SNAP.snap(line(0, 390, 15, 0), 1, map, {car = {x = -15, y = 0, z = 0, dx = 0, dy = 1}})
  T.eq(chain, nil, "not snapped")
  T.eq(why, "start", "why")
  chain, why = SNAP.snap(line(0, 390, 15, 0), 1, map)
  T.eq(chain, nil, "not snapped from the route's own first point either")
  T.eq(why, "start", "why")
end)

T.test("snap: the graph ends before the route -> the chain ends there", function()
  local _, map = graph({{prefix = "r", pts = north(0, 200)}})
  local chain = SNAP.snap(line(0, 390, 1.5, 0.2), 1, map, {car = {x = 0, y = 0, z = 0, dx = 0, dy = 1}})
  T.ok(chain, "snapped")
  local last = chain[#chain]
  T.ok(last.y <= 200 + 1e-6 and last.y >= 120, "truncated at the graph's end: " .. last.y)
  T.ok(abs(last.x) < 1e-6, "on the road")
end)

T.test("snap: another level -> never taken (start, a bridge's step up, a gentle ramp is)", function()
  -- the car at the ground, the only road 6 m above it
  local _, map = graph({{prefix = "u", pts = north(0, 400, 0, function() return 6 end)}})
  local chain, why = SNAP.snap(line(0, 390, 1.5, 0), 1, map, {car = {x = 0, y = 0, z = 0, dx = 0, dy = 1}})
  T.eq(chain, nil, "a road 6 m above the car is not its road")
  T.eq(why, "start", "why")
  -- the car's road ends at y 200 and steps up 6 m onto a road continuing north; Earth's
  -- line (its height the upper road's) runs on
  _, map = graph({{prefix = "r", pts = north(0, 200)},
    {prefix = "u", pts = north(205, 400, 0, function() return 6 end), join = "r41"}})
  chain = SNAP.snap(line(0, 390, 1.5, 0, function(y) return y > 200 and 6 or 0 end), 1, map,
    {car = {x = 0, y = 0, z = 0, dx = 0, dy = 1}})
  T.ok(chain, "snapped")
  for _, c in ipairs(chain) do T.ok(abs(c.z) < 1e-6, "at the car's level: " .. c.y .. " " .. c.z) end
  T.ok(chain[#chain].y <= 200 + 1e-6, "ends where the level changes: " .. chain[#chain].y)
  -- a ramp up 6 m over 120 m (5 %) is the same road
  _, map = graph({{prefix = "r", pts = north(0, 400, 0, function(y) return math.max(0, math.min(6, (y - 150) * 0.05)) end)}})
  chain = SNAP.snap(line(0, 390, 1.5, 0), 1, map, {car = {x = 0, y = 0, z = 0, dx = 0, dy = 1}})
  T.ok(chain and chain[#chain].y > 380, "the ramp is followed: " .. (chain and chain[#chain].y or -1))
  T.ok(chain and abs(chain[#chain].z - 6) < 1e-6, "up the ramp")
end)

-- The game's getPointToPointPath from a place inside an edge begins with the
-- edge's node behind it (graphpath's start link; the fake does the same). A
-- straight's nodes lie tens of metres apart; the car between two of them.
T.test("snap: the path's start link (the node behind the car) is never a chain point, the chain runs on", function()
  for _, c in ipairs({{every = 20, carY = 27}, {every = 40, carY = 35}}) do
    local _, map = graph({{prefix = "r", pts = (function()
      local out = {}
      for y = 0, 400, c.every do out[#out + 1] = {0, y, 0} end
      return out
    end)()}})
    -- Earth's line from the car's place on it (its path[1])
    local chain, why = SNAP.snap(line(c.carY, 400, 1.5, 0), 1, map, {car = {x = -1.5, y = c.carY, z = 0, dx = 0, dy = 1}})
    local what = string.format("nodes every %d m, the car %d m past one: ", c.every, c.carY % c.every)
    T.ok(chain, what .. "snapped: " .. tostring(why))
    if chain then
      for i = 2, #chain do
        T.ok(chain[i].y > chain[i - 1].y, what .. "never back: " .. chain[i - 1].y .. " -> " .. chain[i].y)
      end
      T.ok(abs(chain[1].y - c.carY) < 1e-6, what .. "from the car's place: " .. chain[1].y)
      T.ok(chain[#chain].y >= 360, what .. "past the first control point to the route's last node: " .. chain[#chain].y)
    end
  end
end)

-- 0.4.2 review 1: a parallel road a few metres off, joined to the car's road
-- only far ahead. The control point lands on the parallel road (the route
-- nearer it); the graph's path runs up the car's road to the junction and
-- back. The walk stops at the first node past the target, and the target
-- joined the chain from there: a short-cut across to the other road without
-- a junction.
T.test("snap: a parallel road 6 m off, joined only far ahead -> no short-cut across, the chain ends on the car's road", function()
  local a, b = {{0, 0, 0}}, {}
  for y = 20, 420, 40 do a[#a + 1] = {0, y, 0} end -- the car's road, nodes 40 m apart
  for y = 400, 0, -40 do b[#b + 1] = {-6, y, 0} end -- the parallel road, from the junction south
  local _, map = graph({{prefix = "a", pts = a}, {prefix = "b", pts = b, join = "a" .. #a}})
  local route = {}
  for y = 0, 390, 15 do route[#route + 1] = {x = -3.4, y = y, z = 0} end
  local chain, why = SNAP.snap(route, 1, map, {car = {x = 0, y = 0, z = 0, dx = 0, dy = 1}})
  T.ok(chain, "snapped: " .. tostring(why))
  if chain then
    for _, c in ipairs(chain) do T.ok(abs(c.x) < 1e-6, "on the car's road: " .. c.x .. ", " .. c.y) end
    T.ok(chain[#chain].y <= 120, "ends before the control point on the other road: " .. chain[#chain].y)
  end
end)

-- 0.4.3 5a: the hysteresis on the snapped -> line fallback. GE passes
-- opts.minLen = MIN_LEN_KEEP while its previous window was snapped; a chain
-- shorter than MIN_LEN is then still used down to MIN_LEN_KEEP. The car's
-- road agrees with Earth's line for `len` m, then the graph's only way on is
-- a detour 15-30 m to the east (a roundabout's other arm): the walk to the
-- first control point leaves the route there and the chain ends.
local function detour(len)
  local n = len / 5 + 1
  return graph({{prefix = "r", pts = north(0, len)},
    {prefix = "d", pts = {{15, len + 5}, {30, len + 10}}, join = "r" .. n},
    {prefix = "q", pts = north(len + 15, 400), join = "d2"}})
end

T.test("snap: a 20 m chain is kept while the previous window was snapped, never under MIN_LEN_KEEP (0.4.3 5a)", function()
  T.ok(SNAP.MIN_LEN_KEEP < SNAP.MIN_LEN, "the keep length is the shorter one")
  local car = {x = 0, y = 0, z = 0, dx = 0, dy = 1}
  local _, map = detour(20)
  local chain, why = SNAP.snap(line(0, 390, 1.5, 0), 1, map, {car = car})
  T.eq(chain, nil, "previous line (default MIN_LEN): a 20 m chain -> the line")
  T.eq(why, "short", "why")
  chain = SNAP.snap(line(0, 390, 1.5, 0), 1, map, {car = car, minLen = SNAP.MIN_LEN_KEEP})
  T.ok(chain and abs(chain[#chain].y - 20) < 1e-6, "previous snapped: the 20 m chain is used: "
    .. tostring(chain and chain[#chain].y))
  _, map = detour(10)
  chain, why = SNAP.snap(line(0, 390, 1.5, 0), 1, map, {car = car, minLen = SNAP.MIN_LEN_KEEP})
  T.eq(chain, nil, "previous snapped: a 10 m chain -> the line")
  T.eq(why, "short", "why (10 m)")
end)

-- 0.4.3 5j-B (docs/briefs/v0.4.3-nohw.md): a line window ("short" snap) has no
-- map node and so no width; SNAP.nearWidths gives its points the width of
-- the map road they run along. The map adapter as GE's snapRoute: radius and
-- edge (oneWay, inNode) besides best and pos.
local function nearMap(game, map)
  map.radius = function(name) return game.mapNodes[name] and game.mapNodes[name].radius end
  map.edge = function(a, b) -- either way round, as GE's (BeamNG keeps an edge on one node only)
    local e = game.mapNodes[a] and game.mapNodes[a].links[b]
    if type(e) ~= "table" then e = game.mapNodes[b] and game.mapNodes[b].links[a] end
    if type(e) == "table" then return e.oneWay == true, e.inNode end
    return nil
  end
  return map
end

T.test("nearWidths: a line 1.5 m beside the road -> each point the road's radius there - 1.5 m (within 5 cm)", function()
  local game, map = graph({{prefix = "r", pts = north(0, 400)}})
  for _, n in pairs(game.mapNodes) do n.radius = 4 + n.pos.y / 400 end -- 4.0 m widening to 5.0 m
  nearMap(game, map)
  local route = line(0, 390, 1.5, 0.3)
  local n = SNAP.nearWidths(route, map)
  T.eq(n, #route, "every point given a width")
  for _, p in ipairs(route) do
    local want = 4 + p.y / 400 - abs(p.x) -- the road's radius there - the point's offset (1.5 +- 0.3 m)
    T.ok(p.hw and abs(p.hw - want) <= 0.05, "both road edges kept at y " .. p.y .. ": " .. tostring(p.hw) .. " " .. want)
    T.eq(p.hwFrom, "graph_near", "marked")
  end
  -- on the centre line: the road's radius
  route = {{x = 0, y = 100, z = 0}, {x = 0, y = 115, z = 0}, {x = 0, y = 130, z = 0}}
  SNAP.nearWidths(route, map)
  T.ok(route[2].hw and abs(route[2].hw - (4 + 115 / 400)) <= 0.05, "on the centre line: r " .. tostring(route[2].hw))
  -- r - 0.5 m off it: recognised as the road, but r - d = 0.5 m is under NEAR_HW_MIN -> no width
  local r = 4 + 115 / 400
  route = {{x = -(r - 0.5), y = 100, z = 0}, {x = -(r - 0.5), y = 115, z = 0}, {x = -(r - 0.5), y = 130, z = 0}}
  SNAP.nearWidths(route, map)
  T.eq(route[2].hw, nil, "0.5 m inside the edge: no width (the centre)")
  -- a point with its own width (a map node's) keeps it, bit for bit
  route = line(0, 390, 1.5, 0)
  route[5].hw = 2.75
  SNAP.nearWidths(route, map)
  T.eq(route[5].hw, 2.75, "an existing width kept")
  T.eq(route[5].hwFrom, nil, "and not marked")
end)

T.test("nearWidths: a route leaving the road (out of reach, heading off, a one-way's wrong way, another level) -> no width", function()
  local game, map = graph({{prefix = "r", pts = north(0, 400), hw = 4}})
  nearMap(game, map)
  -- 5.5 m beside a 4 m road: beyond its radius + NEAR_REACH
  local route = line(0, 390, 5.5, 0)
  T.eq(SNAP.nearWidths(route, map), 0, "out of reach: none")
  for _, p in ipairs(route) do T.eq(p.hw, nil, "no width at y " .. p.y) end
  -- 4.5 m beside it: within reach (the road), but outside its edge: r - d < NEAR_HW_MIN
  route = line(0, 390, 4.5, 0)
  T.eq(SNAP.nearWidths(route, map), 0, "within radius + 1 m, beyond the edge: none")
  -- 1.5 m beside it: all, r - 1.5
  route = line(0, 390, 1.5, 0)
  T.eq(SNAP.nearWidths(route, map), #route, "1.5 m beside: all")
  T.ok(abs(route[3].hw - 2.5) <= 0.05, "r - d: " .. route[3].hw)
  -- crossing the road at 30 degrees (the points near it within reach)
  route = {}
  local c, s = math.cos(math.rad(60)), math.sin(math.rad(60)) -- 30 deg off north
  for k = -6, 6 do route[#route + 1] = {x = c * k * 5, y = 200 + s * k * 5, z = 0} end
  T.eq(SNAP.nearWidths(route, map), 0, "heading 30 deg off the road: none")
  -- a one-way road (driven north): south along it is not its way, north is
  for _, nd in pairs(game.mapNodes) do
    for m, e in pairs(nd.links) do
      e.oneWay = true
      if e.inNode == nil then e.inNode = m end
    end
  end
  route = line(0, 390, 1.5, 0)
  local back = {}
  for i = #route, 1, -1 do back[#back + 1] = {x = route[i].x, y = route[i].y, z = 0} end
  T.eq(SNAP.nearWidths(back, map), 0, "a one-way road's wrong way: none")
  T.eq(SNAP.nearWidths(route, map), #route, "its own way: all")
  -- the only road 6 m above the route
  game, map = graph({{prefix = "u", pts = north(0, 400, 0, function() return 6 end)}})
  nearMap(game, map)
  route = line(0, 390, 1.5, 0, function() return 0.5 end)
  T.eq(SNAP.nearWidths(route, map), 0, "another level: none")
end)

-- 0.4.3 5j-B review round 1 (2): a merged junction node's radius is the
-- junction's: the side road's width beside it is the smaller node radius.
T.test("nearWidths: beside a wide junction node the width is the edge's smaller node radius, not one interpolated towards the junction's", function()
  local game, map = graph({{prefix = "r", pts = north(0, 400), hw = 3}})
  nearMap(game, map)
  for _, nd in pairs(game.mapNodes) do if nd.pos.y == 200 then nd.radius = 8 end end -- the merged junction node
  -- on the centre line 2.5 m from the junction node: r 3 (interpolated: 5.5)
  local route = {{x = 0, y = 187.5, z = 0}, {x = 0, y = 202.5, z = 0}, {x = 0, y = 217.5, z = 0}}
  SNAP.nearWidths(route, map)
  T.ok(route[2].hw and abs(route[2].hw - 3) <= 0.05, "the side road's radius: " .. tostring(route[2].hw))
  -- 1.5 m beside it, 3 m before the junction node: r - d = 1.5 < NEAR_HW_MIN (interpolated: 3.5)
  route = {{x = -1.5, y = 182, z = 0}, {x = -1.5, y = 197, z = 0}, {x = -1.5, y = 212, z = 0}}
  SNAP.nearWidths(route, map)
  T.eq(route[2].hw, nil, "1.5 m beside the side road: none")
  T.eq(route[2].hwFrom, "graph_none", "marked as looked at")
end)

-- 0.4.3 5j-B review round 1 (6): findBestRoad falls back to the closest road,
-- which may end before the point: no width beyond its end by more than NEAR_REACH.
T.test("nearWidths: a point beyond the road's end by more than NEAR_REACH gets none, within it r - d", function()
  local game, map = graph({{prefix = "r", pts = north(0, 100), hw = 4}})
  nearMap(game, map)
  local route = {{x = 0, y = 86.5, z = 0}, {x = 0, y = 101.5, z = 0}, {x = 0, y = 116.5, z = 0}}
  SNAP.nearWidths(route, map)
  T.eq(route[2].hw, nil, "1.5 m past the road's end: none (clamped: 2.5)")
  T.eq(route[2].hwFrom, "graph_none", "marked")
  route = {{x = 0, y = 85.5, z = 0}, {x = 0, y = 100.5, z = 0}, {x = 0, y = 115.5, z = 0}}
  SNAP.nearWidths(route, map)
  T.ok(route[2].hw and abs(route[2].hw - 3.5) <= 0.05, "0.5 m past it: r - d " .. tostring(route[2].hw))
end)

-- 0.4.3 5j-B review round 1 (3): a point without a finite height cannot be
-- checked for another level: no width.
T.test("nearWidths: a point without a finite height gets no width", function()
  local game, map = graph({{prefix = "r", pts = north(0, 400), hw = 4}})
  nearMap(game, map)
  local route = line(0, 90, 1.5, 0)
  route[3].z = 0 / 0
  route[4].z = nil
  SNAP.nearWidths(route, map)
  T.eq(route[3].hw, nil, "NaN height: none")
  T.eq(route[4].hw, nil, "no height: none")
  T.eq(route[3].hwFrom, "graph_none", "marked")
  T.ok(route[2].hw and abs(route[2].hw - 2.5) <= 0.05, "a point with its height: r - d " .. tostring(route[2].hw))
end)

-- 0.4.3 5j-B review round 1 (8): one bad map read does not stop the rest.
T.test("nearWidths: a map read failing at one point leaves the others their widths", function()
  local game, map = graph({{prefix = "r", pts = north(0, 400), hw = 4}})
  nearMap(game, map)
  local best, calls = map.best, 0
  map.best = function(...)
    calls = calls + 1
    if calls == 2 then error("bad map node") end
    return best(...)
  end
  local route = line(0, 30, 1.5, 0)
  local ok, n, failed = pcall(SNAP.nearWidths, route, map)
  T.ok(ok, "no error out of nearWidths: " .. tostring(n))
  T.eq(n, 2, "two of three given")
  T.eq(failed, 1, "one failed")
  T.eq(route[2].hw, nil, "the failed point: none")
  T.eq(route[2].hwFrom, "graph_none", "marked")
  T.ok(route[3].hw and abs(route[3].hw - 2.5) <= 0.05, "the point after it: r - d " .. tostring(route[3].hw))
end)
