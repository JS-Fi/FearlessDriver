-- fearless/snap: BeamNG.Earth's GPS route snapped onto the loaded road graph
-- (docs/briefs/v0.4.2-playtest-route.md, fix A). Pure maths, no game
-- globals: GE passes the map queries in (tests a fake). GE loads it with
-- require("fearless/snap").
--
-- Earth's routePlanner.path switches with the car's speed between the map
-- nodes (below ~23 m/s) and its OSRM polyline (above ~25 m/s: a point every
-- ~15 m, 1-2.5 m beside the road, kinks, no node and no width). The route
-- only says "this way": the driving line's geometry and width come from the
-- road graph, which is loaded in the line mode too. Control points every
-- STEP m along the route are put on their best road (map.findBestRoad with
-- the route's direction) and joined by the graph's shortest paths
-- (map.getPointToPointPath); the chain stands only where every node lies
-- within TOL of the route and runs its way (DOT). Where the graph ends (or
-- stops agreeing) the route's own points continue, shifted by the join's
-- offset (like fearless/farroute's join). Any doubt at the start leaves the
-- route as it is.
local M = {}

M.STEP = 120        -- m of route between control points
M.TOL = 9           -- m: a node or a control point's road at most this far from the route
M.DOT = 0.7         -- direction agreement of the chain's segments with the route
M.DIR_HALF = 10     -- m: the route's direction at s = its chord over s +- DIR_HALF
M.SPAN_MIN = 4      -- m: a chain segment is compared with the route's chord over its own span, at least this long
M.TRY = 20          -- m: a control point without an agreeing road is tried this much before and after
M.MIN_LEN = 40      -- m: a shorter valid chain is not used
-- m: while the previous window was snapped, a chain at least this long is
-- still used (GE snapRoute opts.minLen; 0.4.3 5a): a chain shrinking under
-- MIN_LEN (the graph's agreement ending ahead, a roundabout's ring) flipped
-- the route to Earth's line and back, every flip a window seam
M.MIN_LEN_KEEP = 15
M.MAX_LEN = 1500    -- m of route snapped at most (the graph is loaded ~1 km around the car)
M.BACK = 2          -- m: a node may project this far back along the route (noise)
M.MIN_STEP = 0.5    -- m: a chain point closer to the previous one is dropped
-- Levels (an overpass or an underpass within a few metres in xy): the
-- chain's height continues from the car's, never from Earth's line (its z
-- may be the ground's, a bridge deck's or interpolated). A road point more
-- than Z_TOL + Z_GRADE * (its distance along the route) off the chain's
-- height continued at its grade (at most GRADE_MAX) is another level.
M.Z_TOL = 3         -- m
M.Z_GRADE = 0.03    -- m/m: grade change allowed between two chain points
M.GRADE_MAX = 0.15  -- m/m; also the steepest grade followed beyond the chain (fearless/main)
M.GRADE_LEN = 10    -- m: the chain's grade over at least this much of its end
M.ERR_LEN = 80      -- characters of an error kept for the log

local sqrt, abs, max, min = math.sqrt, math.abs, math.max, math.min

local function finite(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end
local function clamp(x, a, b) return x < a and a or (x > b and b or x) end

-- The route as a 2D polyline: route[i] = {x, y, z}, s = cumulative length.
local function polyline(route)
  local s = {0}
  for i = 2, #route do
    local a, b = route[i - 1], route[i]
    s[i] = s[i - 1] + sqrt((b.x - a.x) ^ 2 + (b.y - a.y) ^ 2)
  end
  return s
end

-- Point at arc length sq: x, y, z.
local function pointAt(route, s, sq)
  local n = #route
  if sq <= 0 then return route[1].x, route[1].y, route[1].z end
  if sq >= s[n] then return route[n].x, route[n].y, route[n].z end
  local lo, hi = 1, n
  while hi - lo > 1 do
    local mid = math.floor((lo + hi) / 2)
    if s[mid] <= sq then lo = mid else hi = mid end
  end
  local a, b = route[lo], route[hi]
  local l = s[hi] - s[lo]
  local t = l > 1e-9 and (sq - s[lo]) / l or 0
  return a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, (a.z or 0) + ((b.z or 0) - (a.z or 0)) * t
end

-- The route's unit direction at sq: its chord over sq +- DIR_HALF.
local function dirAt(route, s, sq)
  local x1, y1 = pointAt(route, s, max(sq - M.DIR_HALF, 0))
  local x2, y2 = pointAt(route, s, min(sq + M.DIR_HALF, s[#route]))
  local dx, dy = x2 - x1, y2 - y1
  local l = sqrt(dx * dx + dy * dy)
  if l < 1e-6 then return nil end
  return dx / l, dy / l
end

-- The route's unit direction over [sa, sb] (a chain segment's span along
-- it), the chord widened symmetrically to at least w m (and SPAN_MIN): a
-- sharp corner of the route is compared piece by piece, not as one 20 m chord.
local function spanDir(route, s, sa, sb, w)
  if sa > sb then sa, sb = sb, sa end
  local h = max(sb - sa, w or 0, M.SPAN_MIN) / 2
  local c = (sa + sb) / 2
  local x1, y1 = pointAt(route, s, max(c - h, 0))
  local x2, y2 = pointAt(route, s, min(c + h, s[#route]))
  local dx, dy = x2 - x1, y2 - y1
  local l = sqrt(dx * dx + dy * dy)
  if l < 1e-6 then return nil end
  return dx / l, dy / l
end

-- (x, y) onto the route from segment `hint` on: s, distance, segment. The
-- search ends 50 m past the best local minimum (the route may come back).
local function project(route, s, x, y, hint)
  local best, bs, bi = math.huge, 0, hint
  for i = max(hint, 1), #route - 1 do
    local a, b = route[i], route[i + 1]
    local ex, ey = b.x - a.x, b.y - a.y
    local l2 = ex * ex + ey * ey
    local t = l2 > 1e-12 and clamp(((x - a.x) * ex + (y - a.y) * ey) / l2, 0, 1) or 0
    local px, py = a.x + ex * t, a.y + ey * t
    local d = sqrt((px - x) ^ 2 + (py - y) ^ 2)
    if d < best then best, bs, bi = d, s[i] + t * (s[i + 1] - s[i]), i end
    if d > best + 50 and i > bi + 3 then break end
  end
  return bs, best, bi
end

-- map: {best = fn(x, y, z, dx, dy) -> a, b, dist (findBestRoad), path =
-- fn(p, q) -> names (getPointToPointPath; p, q {x, y, z}), pos = fn(name) ->
-- x, y, z or nil}. The point (qx, qy) at height zRef on the best road along
-- (dx, dy): {x, y, z, a, b, t}, or nil when no road within TOL agrees with the
-- direction or the road is not at zRef within zTol.
local function onEdge(map, qx, qy, zRef, dx, dy, zTol)
  local a, b = map.best(qx, qy, zRef, dx, dy)
  if a == nil or b == nil then return nil end
  local ax, ay, az = map.pos(a)
  local bx, by, bz = map.pos(b)
  if not (finite(ax) and finite(bx)) then return nil end
  local ex, ey = bx - ax, by - ay
  local l2 = ex * ex + ey * ey
  if l2 < 1e-6 or abs((ex * dx + ey * dy) / sqrt(l2)) < M.DOT then return nil end
  local t = clamp(((qx - ax) * ex + (qy - ay) * ey) / l2, 0, 1)
  local p = {x = ax + ex * t, y = ay + ey * t, z = (az or 0) + ((bz or 0) - (az or 0)) * t, a = a, b = b, t = t}
  if sqrt((p.x - qx) ^ 2 + (p.y - qy) ^ 2) > M.TOL or not finite(p.z) or abs(p.z - zRef) > zTol then return nil end
  return p
end

-- The route (route[i] = {x, y, z}) from route[from] on, snapped onto the
-- road graph: a list of chain points {x, y, z, s} in order, s their place
-- along the route; the first and the last are points on an edge (a, b, t:
-- the edge's nodes and the place between them), the others map nodes
-- (name). Its end is where the route ends, the snapping stops (MAX_LEN) or
-- the graph stops agreeing with the route. nil, why: "short" (route or
-- chain under MIN_LEN), "start" (no agreeing road at the start).
-- opts.car = {x, y, z, dx, dy}: the start is the car's place on its road
-- (findBestRoad with the car's heading), the chain's height reference;
-- opts.node: route[from] is this map node, the start. Without either the
-- start is route[from] on its road at its own height. opts.minLen: the
-- shortest route and chain used (default MIN_LEN; GE: MIN_LEN_KEEP while
-- the previous window was snapped).
function M.snap(route, from, map, opts)
  opts = opts or {}
  local minLen = finite(opts.minLen) and opts.minLen > 0 and opts.minLen or M.MIN_LEN
  if type(route) ~= "table" or not route[from] or not route[from + 1] then return nil, "short" end
  local s = polyline(route)
  local s0, total = s[from], s[#route]
  if total - s0 < minLen then return nil, "short" end
  local start
  local c, r0 = opts.car, route[from]
  if opts.node then
    local x, y, z = map.pos(opts.node)
    if finite(x) then start = {x = x, y = y, z = z, name = opts.node} end
  end
  -- a start on an edge agrees with the route over the edge's span along it
  -- (an edge beside or behind the route's first point: no direction there):
  -- ok, its place along the route, distance, segment
  local function agrees(p)
    if not p then return false end
    local ps, pd, pi = project(route, s, p.x, p.y, from)
    if pd > M.TOL then return false end
    if not p.a then return true, ps, pd, pi end
    local ax, ay = map.pos(p.a)
    local bx, by = map.pos(p.b)
    local ex, ey = bx - ax, by - ay
    local el = sqrt(ex * ex + ey * ey)
    if el < 1e-6 then return false end
    local sa = project(route, s, ax, ay, from)
    local sb = project(route, s, bx, by, from)
    if max(sa, sb) <= s0 + M.MIN_STEP then return true, ps, pd, pi end
    local rx, ry = spanDir(route, s, sa, sb, el)
    return rx ~= nil and abs((ex * rx + ey * ry) / el) >= M.DOT, ps, pd, pi
  end
  local ok, ps, pd, pi
  if not start and c and finite(c.x) and finite(c.z) and finite(c.dx) then
    -- the car's road along its heading or (the car turning in a junction)
    -- the road at the car along the route, the nearer one that agrees
    local l = sqrt(c.dx * c.dx + c.dy * c.dy)
    local rdx, rdy = dirAt(route, s, s0)
    local best = math.huge
    for k = 1, 2 do
      local p
      if k == 1 and l > 1e-6 then p = onEdge(map, c.x, c.y, c.z, c.dx / l, c.dy / l, M.Z_TOL) end
      if k == 2 and rdx then p = onEdge(map, c.x, c.y, c.z, rdx, rdy, M.Z_TOL) end
      local okK, psK, pdK, piK = agrees(p)
      local d = okK and sqrt((p.x - c.x) ^ 2 + (p.y - c.y) ^ 2)
      if d and d < best - 1e-3 then start, best, ok, ps, pd, pi = p, d, okK, psK, pdK, piK end
    end
  else
    if not start then
      local dx, dy = dirAt(route, s, s0)
      if dx then start = onEdge(map, r0.x, r0.y, r0.z or 0, dx, dy, M.Z_TOL) end
    end
    ok, ps, pd, pi = agrees(start)
  end
  if not ok then return nil, "start" end
  start.s = max(ps, s0)
  local chain, hint, last = {start}, max(pi, from), start
  local rdx0, rdy0 = dirAt(route, s, s0) -- the route's direction at its first point
  -- the chain's grade at its end (over GRADE_LEN m), clamped
  local function grade()
    for i = #chain - 1, 1, -1 do
      local d = last.s - chain[i].s
      if d >= M.GRADE_LEN then return clamp((last.z - chain[i].z) / d, -M.GRADE_MAX, M.GRADE_MAX) end
    end
    return 0
  end
  local sEnd = min(total, s0 + M.MAX_LEN)
  local prevT, sq, failed = start, start.s, false
  -- the chain's next point p (a node: name) if it lies on the route, runs its
  -- way and continues the chain's height
  local function add(p)
    local ps2, pd2, pi2 = project(route, s, p.x, p.y, max(hint - 1, from))
    if pd2 > M.TOL or ps2 < last.s - M.BACK then return false end
    local dx, dy = p.x - last.x, p.y - last.y
    local l = sqrt(dx * dx + dy * dy)
    if l < M.MIN_STEP then return true end
    -- (a segment beside or behind the route's first point: no direction
    -- there, but never back against the route: a point behind the start
    -- projects onto the route's first point too)
    if max(last.s, ps2) > s0 + M.MIN_STEP then
      local ex, ey = spanDir(route, s, last.s, ps2, l)
      if not ex or (dx * ex + dy * ey) / l < M.DOT then return false end
    elseif rdx0 and dx * rdx0 + dy * rdy0 < 0 then
      return false
    end
    if not finite(p.z) or abs(p.z - last.z - grade() * l) > M.Z_TOL + M.Z_GRADE * l then return false end
    p.s, hint, last = max(ps2, last.s), pi2, p
    chain[#chain + 1] = p
    return true
  end
  while sq < sEnd - 1e-6 and not failed do
    sq = sq + M.STEP
    if sq > sEnd - M.STEP / 3 then sq = sEnd end
    -- (a control point in a sharp corner of the route: its chord agrees
    -- with neither road, so a little before or after it)
    local tgt
    for _, o in ipairs({0, -M.TRY, M.TRY}) do
      local sq2 = min(sq + o, sEnd)
      local qx, qy = pointAt(route, s, sq2)
      local dx, dy = dirAt(route, s, sq2)
      local d = sq2 - last.s
      tgt = d > M.MIN_STEP and dx and onEdge(map, qx, qy, last.z + grade() * d, dx, dy, M.Z_TOL + M.Z_GRADE * d)
      if tgt then tgt.s, sq = sq2, sq2 break end
    end
    if not tgt then break end
    local names = map.path(prevT, tgt)
    if type(names) ~= "table" or names[1] == nil then break end
    -- The game's path from a place inside an edge begins with that edge's
    -- node it does not leave by (graphpath's start link): the node behind
    -- prevT, prevT between the first two nodes. Never a chain point: next
    -- to the car's start it folded the driving line back under the car
    -- (projected onto the route's first point it passed every test: lost
    -- control in the 0.4.2 play test), a stretch later it ended the chain.
    local skip = nil
    if names[2] ~= nil then
      local x1, y1 = map.pos(names[1])
      local x2, y2 = map.pos(names[2])
      if finite(x1) and finite(x2) and (x1 - prevT.x) * (x2 - prevT.x) + (y1 - prevT.y) * (y2 - prevT.y) < 0 then
        skip = names[1]
      end
    end
    -- the stretch's last place on the graph: a node walked (kept or too
    -- close to keep) or the edge the chain ends inside
    local reach, ra, rb = last.name, last.a, last.b
    for k, name in ipairs(names) do
      local x, y, z = map.pos(name)
      if not finite(x) then failed = true break end
      if name ~= last.name and not (k == 1 and name == skip) then
        local ps2 = project(route, s, x, y, max(hint - 1, from))
        -- the node beyond the target on its edge belongs to the next stretch
        -- (the path's last node: its other end, ahead or behind)
        if ps2 > tgt.s + M.MIN_STEP or (k == #names and ps2 < last.s - M.BACK) then break end
        if not add({x = x, y = y, z = z, name = name}) then failed = true break end
        reach = name
      end
    end
    -- The target joins the chain only from its own edge: a node of it, or
    -- the same edge. A path that passes the target elsewhere (a parallel
    -- road a few metres off, joined far ahead: the walk stops at the first
    -- node past the target) is no join; the chain ends at its last point.
    if failed then break end
    if reach then
      if reach ~= tgt.a and reach ~= tgt.b then break end
    elseif not ((ra == tgt.a and rb == tgt.b) or (ra == tgt.b and rb == tgt.a)) then
      break
    end
    if not add(tgt) then break end
    prevT = tgt
  end
  if last.s - s0 < minLen then return nil, "short" end
  return chain
end

-- Heights of route points that come neither from the road graph nor from a
-- snapped chain (a line window's points, the route beyond a chain: GE
-- fearless/main), 0.4.3 (docs/briefs/v0.4.3-radar-z.md 2): Earth's raw z there
-- is the ground's, a bridge deck's at a 2D crossing, or 0 where the heights are
-- not loaded, and the radar scans at the window's height.
M.Z_NONE = 1e-3     -- m: |z| under this is no height (Earth's unloaded height is exactly 0)
M.Z_EXC = 4         -- m: a point this far off the local line of its neighbours is another level
M.EXC_M = 30        -- m along the route: the neighbours (the other side to 2 * EXC_M at the route's ends)
M.EXC_SIDE = 2      -- a side with fewer neighbours than this within EXC_M is the route's end
M.EXC_N = 12        -- the nearest this many neighbours (by s) at most: the GE window build stays cheap
M.EXC_DS = 1        -- m: a slope's two points at least this far apart
M.EXC_GRADE = 0.4   -- m/m: an excursion is a step at least this steep (real roads are gentler, a deck's step is not)
M.FILL_LEN = 80     -- m: a missing height continues the grade over this much before it (fearless/farroute GRADE_LEN)
M.FILL_MIN_LEN = 10 -- m: over less the height continues flat (fearless/farroute GRADE_MIN_LEN)

local floor, HUGE = math.floor, math.huge

-- The k-th smallest of a[1..n] (quickselect; a is reordered, afterwards
-- a[1..k-1] <= a[k] <= a[k+1..n]).
local function kth(a, n, k)
  local lo, hi = 1, n
  while lo < hi do
    local pivot = a[floor((lo + hi) / 2)]
    local i, j = lo, hi
    while i <= j do
      while a[i] < pivot do i = i + 1 end
      while a[j] > pivot do j = j - 1 end
      if i <= j then
        a[i], a[j] = a[j], a[i]
        i, j = i + 1, j - 1
      end
    end
    if k <= j then hi = j elseif k >= i then lo = i else return a[k] end
  end
  return a[k]
end

-- The median of a[1..n] (n >= 1; a is reordered).
local function median(a, n)
  local h = floor((n + 1) / 2)
  local lo = kth(a, n, h)
  if n % 2 == 1 then return lo end
  local hi = a[h + 1]
  for q = h + 2, n do if a[q] < hi then hi = a[q] end end
  return (lo + hi) / 2
end

-- Buffers the excursion test reuses (no garbage per window point).
local nbS, nbZ, buf = {}, {}, {}

-- The Theil-Sen line of the m neighbours (nbS, nbZ) at s0: the slope is the
-- median of the pairwise slopes (pairs at least EXC_DS apart; none: flat),
-- the value the median of z - slope * (s - s0). A minority of outliers (a
-- deck's points) moves neither; exact on a straight slope, close on a hump.
local function lineAt(m, s0)
  local np = 0
  for a = 1, m - 1 do
    for b = a + 1, m do
      local ds = nbS[b] - nbS[a]
      if abs(ds) >= M.EXC_DS then
        np = np + 1
        buf[np] = (nbZ[b] - nbZ[a]) / ds
      end
    end
  end
  local slope = np > 0 and median(buf, np) or 0
  for a = 1, m do buf[a] = nbZ[a] - slope * (nbS[a] - s0) end
  return median(buf, m)
end

-- The known points on one side of i (dir -1 / +1) within lim m along the
-- route, counted up to `upto`.
local function sideCount(s, known, i, dir, lim, upto)
  local c, j, n = 0, i + dir, #s
  while j >= 1 and j <= n and abs(s[j] - s[i]) <= lim and c < upto do
    if known[j] then c = c + 1 end
    j = j + dir
  end
  return c
end

-- Point i's neighbours into nbS / nbZ (heights zx), their number: the known
-- points other than i within EXC_M before and after it (a side with fewer than
-- EXC_SIDE of them is the route's end: the other side then reaches
-- 2 * EXC_M), the EXC_N nearest by s.
local function neighbours(s, known, zx, i)
  local n = #s
  local lb, la = M.EXC_M, M.EXC_M
  if sideCount(s, known, i, -1, M.EXC_M, M.EXC_SIDE) < M.EXC_SIDE then la = 2 * M.EXC_M end
  if sideCount(s, known, i, 1, M.EXC_M, M.EXC_SIDE) < M.EXC_SIDE then lb = 2 * M.EXC_M end
  local m, l, r = 0, i - 1, i + 1
  while m < M.EXC_N do
    while l >= 1 and not known[l] and s[i] - s[l] <= lb do l = l - 1 end
    while r <= n and not known[r] and s[r] - s[i] <= la do r = r + 1 end
    local dl = (l >= 1 and known[l] and s[i] - s[l] <= lb) and s[i] - s[l] or HUGE
    local dr = (r <= n and known[r] and s[r] - s[i] <= la) and s[r] - s[i] or HUGE
    if dl == HUGE and dr == HUGE then break end
    m = m + 1
    if dl <= dr then
      nbS[m], nbZ[m], l = s[l], zx[l], l - 1
    else
      nbS[m], nbZ[m], r = s[r], zx[r], r + 1
    end
  end
  return m
end

-- The grade a gap of missing heights at i continues: over the FILL_LEN m of
-- kept heights before i (known and changed by no filter: a corrected or a
-- clamped height is a guess, not the road's), flat under FILL_MIN_LEN m or
-- with no kept height, clamped to +-GRADE_MAX.
local function fillGrade(pts, s, kept, i)
  local j = i - 1
  while j >= 1 and not kept[j] do j = j - 1 end
  if j < 1 then return 0 end
  local k = nil
  for q = j - 1, 1, -1 do
    if kept[q] then
      k = q
      if s[j] - s[q] >= M.FILL_LEN then break end
    end
  end
  if not (k and s[j] - s[k] >= M.FILL_MIN_LEN) then return 0 end
  return clamp((pts[j].z - pts[k].z) / (s[j] - s[k]), -M.GRADE_MAX, M.GRADE_MAX)
end

-- |grade| from the previous known point (its corrected height zx) to i; with
-- none before i, from i to the next known point's original height; none: 0.
local function stepGrade(s, known, zx, pts, i)
  for j = i - 1, 1, -1 do
    if known[j] then return s[i] > s[j] and abs(zx[i] - zx[j]) / (s[i] - s[j]) or 0 end
  end
  for j = i + 1, #pts do
    if known[j] then return s[j] > s[i] and abs(pts[j].z - zx[i]) / (s[j] - s[i]) or 0 end
  end
  return 0
end

-- pts[i] = {x, y, z} in route order, changed in place where free[i]; the other
-- points' heights are trusted references (GE makes a line window's first
-- point one, at the car's height when the route's is another level). In turn:
-- 1. an excursion, forward: a free point with a height more than Z_EXC off the
--    Theil-Sen line of its neighbours (the known points other than itself
--    within EXC_M along the route, the earlier ones with their corrected
--    heights; at the route's ends the other side to 2 * EXC_M; the EXC_N
--    nearest; at least 3) takes the line's value at it, but only at a step:
--    its grade to the previous known point (that point's corrected height; the
--    first known point: to the next known point's original height) is over
--    EXC_GRADE. A real crest or hill rises gently and stays even where the line
--    through its neighbours cuts below it (a 9 m cosine crest at 15 m spacing,
--    0.4.3 re-review). The line follows a real slope (exactly) or hump, a
--    deck's one or two points are outvoted, and
--    leaving the point out and seeing the corrected ones before it outvotes a
--    deck's two points at the route's far end too (a deck's two points at the
--    start need the trusted first point). Not the level test or hold beyond a
--    chain that 0.4.2 dropped: no state, no continuation;
-- 2. fill and clamp in one forward pass: a free point without a height
--    (non-finite or |z| < Z_NONE) continues the previous point's final height
--    at the grade of the kept heights before it (fillGrade): not a ramp
--    towards 0, and a corrected or clamped height never sets a tail's grade.
--    With rate (m/m: the route beyond a chain) each free point then stays at
--    most rate per metre from the previous point's final height. Leading
--    points without a height take the first known point's final height; with
--    no height at all nothing changes.
function M.heights(pts, free, rate)
  local n = #pts
  local s = polyline(pts)
  local known, zx, kept = {}, {}, {}
  local firstKnown = nil
  for i = 1, n do
    local z = pts[i].z
    known[i] = finite(z) and (not free[i] or abs(z) >= M.Z_NONE)
    zx[i], kept[i] = z, known[i]
    if known[i] and not firstKnown then firstKnown = i end
  end
  if not firstKnown then return pts end
  for i = 1, n do
    if free[i] and known[i] then
      local m = neighbours(s, known, zx, i)
      if m >= 3 then
        local v = lineAt(m, s[i])
        if abs(zx[i] - v) > M.Z_EXC and stepGrade(s, known, zx, pts, i) > M.EXC_GRADE then
          zx[i], kept[i] = v, false
        end
      end
    end
  end
  local grade = nil -- the current gap's
  for i = firstKnown, n do
    local z
    if known[i] then
      z, grade = zx[i], nil
    else
      grade = grade or fillGrade(pts, s, kept, i)
      z = pts[i - 1].z + grade * (s[i] - s[i - 1])
    end
    if rate and free[i] and i > firstKnown then
      local zp, d = pts[i - 1].z, rate * (s[i] - s[i - 1])
      local c = clamp(z, zp - d, zp + d)
      if c ~= z then z, kept[i] = c, false end
    end
    pts[i].z = z
  end
  for i = 1, firstKnown - 1 do pts[i].z = pts[firstKnown].z end
  return pts
end


-- 0.4.3 5j-B (docs/briefs/v0.4.3-nohw.md): a width for the route points the
-- map gives none. When the snap fails ("short": the graph agrees with the
-- route for less than MIN_LEN), GE's window is Earth's line itself, no map
-- node and so no width anywhere: fearless/window marks every point hwGiven
-- false and the car keeps the centre ("hw_missing"). Yet such a line mostly
-- runs a metre or two beside the loaded road (the play test's windows: a
-- median 0.3-1.5 m off the snapped windows' roads, 0-2 deg off their
-- heading). A point gets the width of the map road it runs along: its best
-- road (findBestRoad along the route's direction there) when the point lies
-- within that edge's radius + NEAR_REACH of its centre line, the edge's
-- heading within NEAR_DEG of the route's (either way along a two-way edge,
-- a one-way edge only its own way), the point not beyond the edge's ends by
-- more than NEAR_REACH (findBestRoad falls back to the closest road, which
-- may end before the point), and not another level (NEAR_DZ; a point without
-- a finite height gets none: GE runs this after the window's heights are
-- final, SNAP.heights). Anything else keeps no width (the centre, as
-- before) and is marked hwFrom = "graph_none": fearless/window then gives
-- it no neighbour's width either (review round 1, 4 and 7).
-- The width is r - d (r: the smaller of the edge's two node radii, as a
-- merged junction node's radius is the junction's, not the side road's; d:
-- the point's distance from its centre line): fearless/line's room is symmetric around the
-- window's point, so r would reach d beyond the paved edge on the far side
-- and the edge probe would test the verge (the line keeps to the paved road,
-- 5j-A). Under NEAR_HW_MIN no width (the centre, as before): a given width
-- brings the passage cap (fearless/line room: g = hw - halfWidth -
-- TRACK_LOW; style squeezeV 3 m/s at g 0.25 m, +40 m/s per m), and at hw
-- 2.0 m a 2.1 m wide car keeps g 0.85 m -> ~27 m/s, above the ~23-25 m/s
-- from which Earth's route is its line at all; a narrower width would make
-- the car crawl where today's centre does not slow it.
M.NEAR_REACH = 1.0  -- m beyond the edge's radius
M.NEAR_DEG = 20     -- deg between the edge and the route
M.NEAR_DZ = 4       -- m: a road this far above or below the point is another level
M.NEAR_HW_MIN = 2.0 -- m: the least width r - d given

-- The width (m) of the best road at route point p along (dx, dy) around p
-- (the smaller node radius of its edge - p's distance from its centre line),
-- or nil. map as for M.snap plus radius = fn(name) -> m or nil and
-- (optional) edge = fn(a, b) -> oneWay, inNode (either way round: BeamNG
-- keeps an edge on one of its nodes only).
local function nearRoad(map, p, dx, dy, cosMax)
  if not finite(p.z) then return nil end
  local a, b = map.best(p.x, p.y, p.z, dx, dy)
  if a == nil or b == nil then return nil end
  local ax, ay, az = map.pos(a)
  local bx, by, bz = map.pos(b)
  local ra, rb = map.radius(a), map.radius(b)
  if not (finite(ax) and finite(ay) and finite(az) and finite(bx) and finite(by) and finite(bz)
    and finite(ra) and finite(rb)) then return nil end
  local ex, ey = bx - ax, by - ay
  local l2 = ex * ex + ey * ey
  if l2 < 1e-6 then return nil end
  local len = sqrt(l2)
  local c = (ex * dx + ey * dy) / len
  local oneWay, inNode = nil, nil
  if type(map.edge) == "function" then oneWay, inNode = map.edge(a, b) end
  if oneWay == true and (inNode == a or inNode == b) then
    if inNode == b then c = -c end -- the edge is driven from inNode on
  else
    c = abs(c)
  end
  if c < cosMax then return nil end
  local t = ((p.x - ax) * ex + (p.y - ay) * ey) / l2
  if (t < 0 and -t or t > 1 and t - 1 or 0) * len > M.NEAR_REACH then return nil end -- beyond the edge's end
  t = clamp(t, 0, 1)
  local d = sqrt((ax + ex * t - p.x) ^ 2 + (ay + ey * t - p.y) ^ 2)
  local r = min(ra, rb)
  if r <= 0 or d > r + M.NEAR_REACH then return nil end
  if abs(az + (bz - az) * t - p.z) > M.NEAR_DZ then return nil end
  local hw = r - d
  if hw < M.NEAR_HW_MIN then return nil end
  return hw
end

-- Gives each route point without a width (route[i].hw nil) the width of
-- the map road it runs along around it (nearRoad; the route's direction at
-- i: its chord from i - 1 to i + 1), marked hwFrom = "graph_near"; a point
-- without such a road (or whose map read fails: one bad read does not stop
-- the rest) keeps no width, marked hwFrom = "graph_none". Points with
-- non-finite x, y are left as they are. Returns the number of points given
-- a width and the number whose map read failed.
function M.nearWidths(route, map)
  if type(route) ~= "table" or type(map) ~= "table" or type(map.best) ~= "function"
    or type(map.pos) ~= "function" or type(map.radius) ~= "function" then return 0, 0 end
  local cosMax = math.cos(math.rad(M.NEAR_DEG))
  local n, given, failed = #route, 0, 0
  for i = 1, n do
    local p, a, b = route[i], route[i > 1 and i - 1 or i], route[i < n and i + 1 or i]
    if p.hw == nil and finite(p.x) and finite(p.y) then
      local hw = nil
      if finite(a.x) and finite(a.y) and finite(b.x) and finite(b.y) then
        local dx, dy = b.x - a.x, b.y - a.y
        local l = sqrt(dx * dx + dy * dy)
        if l > 1e-6 then
          local ok, w = pcall(nearRoad, map, p, dx / l, dy / l, cosMax)
          if ok then hw = w else failed = failed + 1 end
        end
      end
      if hw then
        p.hw, p.hwFrom = hw, "graph_near"
        given = given + 1
      else
        p.hwFrom = "graph_none"
      end
    end
  end
  return given, failed
end

return M
