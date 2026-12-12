-- fearless/window: the own driver's route window cut from the GPS route
-- (docs/v0.3-plan.md 5.1). Pure maths, no game globals; GE loads it with
-- require("fearless/window") and sends the result to fearless_vown.
--
-- The window starts BACK metres behind the car's place on the route (so the
-- car's rear axle projects inside it) and runs `len` metres ahead of it. A
-- window that reaches the route's last point carries goalDist, the distance
-- from the window's start to the goal; otherwise goalDist is nil and the car's
-- speed profile ends at 0 at the window end.
--
-- Top speed (docs/v0.3.4-topspeed-plan.md 3.5): the window must be longer than
-- the car's braking distance at the lowest limit cap (0.5: about 2.8 m/s^2)
-- plus the distance driven while the next window is on its way, or its end
-- binds the speed. 2.6 km is enough for ~104 m/s at cap 0.5 and 111 m/s at
-- the default cap. Far points are thinned so a 2.6 km window stays within
-- MAX_POINTS (and the car command within 24 kB): the car only needs the far
-- part for the speed profile, and a new window replaces it long before the
-- car gets there.
local M = {}

M.MIN_LEN = 300          -- m ahead of the car
M.MAX_LEN = 2600
M.DECEL = 2.5            -- m/s^2: braking distance estimate for the length
M.DELAY_S = 1            -- s driven before the next window lands (period + link)
M.BACK = 10              -- m behind the car's place on the route
M.CMD_BYTES = 24576      -- the car command's limit (GE junctionsLiteral fits the junctions' legs within it)
M.MIN_SPACING = 1.5      -- m: closer route points are dropped (the car resamples at 2 m)
-- {from, spacing}: route points this far (m along the route from the car's
-- place) and beyond are kept only this far from the previous kept point.
M.FAR_SPACING = {{1000, 10}, {300, 5}}
M.MAX_POINTS = 600

local EPS = 1e-6
local sqrt, max, min = math.sqrt, math.max, math.min

local function finite(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end

local function dist(a, b)
  local dx, dy, dz = b.x - a.x, b.y - a.y, b.z - a.z
  return sqrt(dx * dx + dy * dy + dz * dz)
end

-- Window length ahead of the car for speed v (m/s):
-- max(MIN_LEN, v^2 / (2 * DECEL) + v * DELAY_S + 100), at most MAX_LEN.
function M.length(v)
  v = finite(v) and max(v, 0) or 0
  return min(max(M.MIN_LEN, v * v / (2 * M.DECEL) + v * M.DELAY_S + 100), M.MAX_LEN)
end

-- The least spacing of kept route points acc m along the route.
local function spacingAt(acc)
  for _, f in ipairs(M.FAR_SPACING) do
    if acc >= f[1] then return f[2] end
  end
  return M.MIN_SPACING
end

-- Route points with finite x, y (z defaults to 0); a missing or invalid hw
-- is taken from the nearest following point that has one, else the nearest
-- preceding one (the GPS route's start and end points are not map nodes).
-- Such a filled-in width is marked hwGiven = false: it is one neighbour's,
-- not the road's at the point, so fearless/line keeps the line in the
-- centre there (a junction's or the map edge's width must not widen it).
-- Except before the first point with a width: route[1] is the car's own
-- place on the road (GE's route starts there, not at a node) and lies on
-- the segment to that node, whose width it shares; marking it would pin the
-- line to the centre at the car in every window.
-- Lane counts (lf, lb: fearless/lanes, the segment from a point to the
-- next): a point without them takes the previous point's (BeamNG.Earth's
-- continuation and the route's end are not map nodes), and the points
-- before the first known take that one's (route[1], the car's own place,
-- lies on the segment to the first node). One-way counts (lb 0) only fill a
-- gap between two one-way points (q112): past the last map edge or before
-- the first the road may be two-way, and a pass there needs the sight.
-- A point of a repaired stretch (laneNone = true, GE M.fix.route, q110) has no
-- map edge: its lanes stay unknown, and no counts are carried across it.
-- A point GE looked up on the map and found beside no road (fearless/snap
-- nearWidths, hwFrom = "graph_none", 0.4.3 5j-B review round 1) is marked
-- hwNone = true and keeps no width: no neighbour's (here), never filled in
-- by the car (fillHoles, fillFrom). The fills pass over it as over a point
-- without a width.
local function fillLanes(out)
  local nextLf, nextLb = {}, {} -- the first known counts at or after i
  local lf, lb = nil, nil
  for i = #out, 1, -1 do
    if out[i].lf then lf, lb = out[i].lf, out[i].lb elseif out[i].laneNone then lf, lb = nil, nil end
    nextLf[i], nextLb[i] = lf, lb
  end
  lf, lb = nil, nil
  for i = 1, #out do
    local p = out[i]
    if p.lf then
      lf, lb = p.lf, p.lb
    elseif p.laneNone then
      lf, lb = nil, nil
    else
      local f, k = lf, lb
      if not f then f, k = nextLf[i], nextLb[i] end
      if f and (k > 0 or (lf and nextLb[i] == 0)) then p.lf, p.lb = f, k end
    end
  end
end

local function clean(route)
  local out = {}
  for i = 1, #route do
    local p = route[i]
    if type(p) == "table" and finite(p.x) and finite(p.y) then
      out[#out + 1] = {x = p.x, y = p.y, z = finite(p.z) and p.z or 0,
        hw = finite(p.hw) and p.hw > 0 and p.hw or nil}
      if out[#out].hw == nil and (p.hwFrom == "graph_none" or p.hwNone == true) then out[#out].hwNone = true end
      if finite(p.lf) and finite(p.lb) and p.lf >= 0 and p.lb >= 0 then
        out[#out].lf, out[#out].lb = p.lf, p.lb
      end
      if p.laneNone == true and not out[#out].lf then out[#out].laneNone = true end
      if p.junction == true then out[#out].junction, out[#out].jlegs = true, p.jlegs end
    end
  end
  fillLanes(out)
  local nextHw, first = nil, nil
  for i = #out, 1, -1 do
    if out[i].hw then
      nextHw, first = out[i].hw, i
    elseif not out[i].hwNone then
      out[i].hw, out[i].hwGiven = nextHw, false
    end
  end
  for i = 1, (first or 1) - 1 do out[i].hwGiven = nil end
  local prevHw = nil
  for i = 1, #out do
    if out[i].hw then
      prevHw = out[i].hw
    elseif not out[i].hwNone then
      out[i].hw, out[i].hwGiven = prevHw, false
    end
  end
  return out
end

-- route: GPS route points {x, y, z, hw} from the car's place on the route
-- (route[1]) to the destination (route[#route]). len: metres ahead (M.length).
-- opts.open: route[#route] is not the destination (BeamNG.Earth's local path
-- ends where the loaded map does), so goalDist stays nil even when the window
-- reaches it.
-- Route points may carry lane counts lf, lb (fearless/lanes: the segment to
-- the next point, GE windowRoute); the window's points keep them (a point
-- cut inside a segment: the segment's start).
-- A route point marked junction = true (a map node with 3 or more links, GE
-- windowRoute; 0.4.0 10.5 decision 7) keeps the mark; one dropped by the
-- spacing passes it to the next kept point, its legs (jlegs) merged with
-- every other junction's that lands there (M.mergeLegs: two side roads'
-- nodes 0.30 m apart kept the second one's legs only, stop-047 P-C1).
-- Returns {pts = {{x, y, z, hw, hwGiven, hwNone, lf, lb, junction}, ...}, goalDist = m or nil, length = m}, or
-- nil when no point lies ahead of route[1] (no route, or at the goal).
function M.cut(route, len, opts)
  if type(route) ~= "table" then return nil end
  local r = clean(route)
  if #r < 2 then return nil end
  len = finite(len) and len > 0 and len or M.MIN_LEN
  local first = r[1]
  local dirTo = nil
  for i = 2, #r do
    if dist(first, r[i]) >= 0.5 then dirTo = r[i] break end
  end
  if not dirTo then return nil end
  local d = dist(first, dirTo)
  local ux, uy, uz = (dirTo.x - first.x) / d, (dirTo.y - first.y) / d, (dirTo.z - first.z) / d
  local pts = {
    {x = first.x - ux * M.BACK, y = first.y - uy * M.BACK, z = first.z - uz * M.BACK, hw = first.hw,
      hwGiven = first.hwGiven, hwNone = first.hwNone, lf = first.lf, lb = first.lb, laneNone = first.laneNone},
    {x = first.x, y = first.y, z = first.z, hw = first.hw, hwGiven = first.hwGiven, hwNone = first.hwNone,
      lf = first.lf, lb = first.lb, laneNone = first.laneNone},
  }
  local acc, truncated, jPend, jLegs = 0, false, false, nil
  for i = 2, #r do
    local a, b = r[i - 1], r[i]
    local seg = dist(a, b)
    if acc + seg >= len then
      local t = seg > EPS and (len - acc) / seg or 1
      local hwA, hwB = a.hw or b.hw, b.hw or a.hw
      -- interpolated between two given widths is given (hwGiven nil = given)
      local given = nil
      if a.hwGiven == false or b.hwGiven == false then given = false end
      -- next to a point beside no road (hwNone): none either
      local none = (a.hwNone or b.hwNone) or nil
      if none then hwA, given = nil, nil end
      pts[#pts + 1] = {x = a.x + (b.x - a.x) * t, y = a.y + (b.y - a.y) * t, z = a.z + (b.z - a.z) * t,
        hw = hwA and hwB and hwA + (hwB - hwA) * t or nil, hwGiven = given, hwNone = none, lf = a.lf, lb = a.lb,
        laneNone = a.laneNone}
      acc, truncated = len, i < #r or acc + seg > len + EPS
      break
    end
    acc = acc + seg
    local last = pts[#pts]
    if i == #r or dist(last, b) >= spacingAt(acc) then
      local legs = jLegs
      -- (an if, not and/or: a nil merge, one junction without legs, stays
      -- nil -> the fallback stop; stop-047 Q-m1)
      if b.junction then
        if jPend then legs = M.mergeLegs(jLegs, b.jlegs) else legs = b.jlegs end
      end
      pts[#pts + 1] = {x = b.x, y = b.y, z = b.z, hw = b.hw, hwGiven = b.hwGiven, hwNone = b.hwNone, lf = b.lf,
        lb = b.lb, laneNone = b.laneNone, junction = (b.junction or jPend) or nil, jlegs = legs}
      jPend, jLegs = false, nil
    elseif b.junction then
      if jPend then jLegs = M.mergeLegs(jLegs, b.jlegs) else jLegs = b.jlegs end
      jPend = true
    end
    if #pts >= M.MAX_POINTS and i < #r then
      truncated = true
      break
    end
  end
  local open = type(opts) == "table" and opts.open
  return {pts = pts, goalDist = not truncated and not open and M.BACK + acc or nil, length = M.BACK + acc}
end

-- The window's back part along the route the car came by (0.4.3 5a): cut
-- starts a window on the straight extension of the route's first segment,
-- and when route[1] lies just past a node kink (or a snapped <-> line flip
-- gives a new first segment) that extension leaves the road the car is on
-- (0.9-2.2 m beside the car at the roundabout of play test 26.11): the
-- anchored rebuild got a curvature spike at the car and the profile a full
-- brake. When pts[2] (route[1]) lies on the previous window's raw route
-- oldPts (within JOIN_LAT, on its level within JOIN_DZ, the old route's
-- direction there within acos(JOIN_DOT) of the new first segment) and the
-- old route reaches the window's back length behind that place, pts[1] is
-- replaced by the old route's points over that length, ending at pts[2]: the
-- arc length behind route[1] stays the back length (within the lateral
-- tolerance), so goalDist and length still hold. The old points keep their
-- own fields (hw, hwGiven, lf, lb, junction); an old point closer than
-- MIN_SPACING to pts[2] is left out unless it is a corner or a junction
-- (JOIN_KEEP_DOT, JOIN_KEEP_MIN), the start moved back by what that cuts. pts itself otherwise (no old route, a
-- route far to the side: VEH.routeFade's parallel jump, a U-turn, another
-- level). opts.car = {x, y}: the car's place; the join is made only when the
-- old route at the car (the car projected onto it) lies behind route[1]
-- more than JOIN_CAR beside GE's back extension: the seam's case (1.2-2 m
-- at the play test's full brakes). The route's own offset, not the car's:
-- the line cuts corners metres off the route, and a ring's arc or a
-- node's noise just behind the car keeps GE's own window as before (joined
-- there, the copied ring nodes moved the path's heading at the car window by
-- window: steering reversals 0.56 -> 0.71/s at 20 fps on an R 25 m ring; a
-- chord instead of the old points: worse, ~11 deg off the ring at the car).
-- Unless the old route turns more than acos(JOIN_KINK_DOT) at one node
-- within the back part (a junction's corner, never a ring's arc of R 25 m):
-- then joined wherever the car is, as GE's extension leaves the road behind
-- the car even when it passes under it (a window starting at the node 5 m
-- past a 55 deg corner, the car 1 m behind it: planned v 0.61 x without).
-- opts: lat, dz, dot, kinkDot override the tolerances.
-- Returns a new table (pts' non-array fields copied) or pts.
-- JOIN_LAT stays within vown's ROUTE_SHIFT_STEP: a route beside the old one
-- is VEH.routeFade's (it fades down to that step window by window); a join
-- farther out would end such a fade at once with a step at route[1] (0.4.2
-- play test B: a full brake). At a seam route[1] is the old route's own node.
M.JOIN_LAT = 0.15 -- m
M.JOIN_DZ = 3 -- m
M.JOIN_DOT = 0.5 -- cos 60 deg
M.JOIN_CAR = 0.5 -- m
M.JOIN_KINK_DOT = math.cos(math.rad(35))
-- route[1] is looked for on the old route's current part only: its first
-- JOIN_AHEAD m past BACK (route[1] is the car's place, which the old window
-- had ~BACK + one window's drive from its start: 0.5 s or 50 m) and its
-- first pass within JOIN_NEAR of route[1] (on its level, in its direction):
-- a route looping back (a hairpin, a roundabout, a return leg) can pass
-- nearer later, and a join there would copy the loop's far part as the
-- back part.
M.JOIN_AHEAD = 120 -- m
M.JOIN_NEAR = 1 -- m
-- an old point closer than MIN_SPACING to route[1] is kept when it turns the
-- route more than acos(JOIN_KEEP_DOT) or carries a junction mark, down to
-- JOIN_KEEP_MIN from route[1] (a corner or a junction just behind the car)
M.JOIN_KEEP_DOT = math.cos(math.rad(10))
M.JOIN_KEEP_MIN = 0.3 -- m

-- The back part keeps the old geometry, but only the new window supplies material proof.
-- (wl, wr stay: a car beside the map's width in a pass has its rear on the back part.)
local function copyBackPoint(p)
  local o = {}
  for k, v in pairs(p) do o[k] = v end
  o.mxL, o.mxR, o.sxL, o.sxR = nil, nil, nil, nil
  return o
end

function M.joinBack(pts, oldPts, opts)
  if type(pts) ~= "table" or #pts < 3 or type(oldPts) ~= "table" or #oldPts < 2 then return pts end
  opts = type(opts) == "table" and opts or {}
  local latTol = finite(opts.lat) and opts.lat or M.JOIN_LAT
  local dzTol = finite(opts.dz) and opts.dz or M.JOIN_DZ
  local dotMin = finite(opts.dot) and opts.dot or M.JOIN_DOT
  local p1, p2 = pts[1], pts[2]
  if not (finite(p1.x) and finite(p1.y) and finite(p1.z) and finite(p2.x) and finite(p2.y) and finite(p2.z)) then
    return pts
  end
  local back = dist(p1, p2)
  if back < 1 then return pts end
  -- the new first segment's direction (as cut: the first point 0.5 m on)
  local nx, ny
  for i = 3, #pts do
    local q = pts[i]
    if finite(q.x) and finite(q.y) then
      local dx, dy = q.x - p2.x, q.y - p2.y
      local l = sqrt(dx * dx + dy * dy)
      if l >= 0.5 then nx, ny = dx / l, dy / l break end
    end
  end
  if not nx then return pts end
  -- route[1] on the old route's current part: the old route's first pass
  -- within JOIN_NEAR of it (on its level, in its direction), the nearest
  -- segment of that pass
  local cum, best = {0}, nil
  local ahead = back + M.JOIN_AHEAD
  local passed = false -- the first pass is over (a later segment is not looked at)
  for i = 1, #oldPts - 1 do
    local a, b = oldPts[i], oldPts[i + 1]
    if not (finite(a.x) and finite(a.y) and finite(a.z) and finite(b.x) and finite(b.y) and finite(b.z)) then
      return pts
    end
    local seg = dist(a, b)
    cum[i + 1] = cum[i] + seg
    local dx, dy = b.x - a.x, b.y - a.y
    local l2 = dx * dx + dy * dy
    if l2 > EPS then
      local t = max(0, min(1, ((p2.x - a.x) * dx + (p2.y - a.y) * dy) / l2))
      local ex, ey = a.x + dx * t - p2.x, a.y + dy * t - p2.y
      local d = sqrt(ex * ex + ey * ey)
      local ux, uy = dx / sqrt(l2), dy / sqrt(l2)
      local near = not passed and cum[i] <= ahead and d <= M.JOIN_NEAR
        and math.abs(a.z + (b.z - a.z) * t - p2.z) <= dzTol and ux * nx + uy * ny >= dotMin
      if near then
        if not best or d < best.d then best = {d = d, i = i, t = t, s = cum[i] + seg * t, ux = ux, uy = uy} end
      elseif best then
        passed = true
      end
    end
  end
  if not best or best.d > latTol or best.ux * nx + best.uy * ny < dotMin then return pts end
  local s0 = best.s - back
  if s0 < -1e-3 then return pts end -- the old route does not reach that far back
  s0 = max(s0, 0)
  -- a sharp node kink of the old route within the back part (a junction's
  -- corner, not a ring's arc): joined wherever the car is
  local sharp = false
  local kinkDot = finite(opts.kinkDot) and opts.kinkDot or M.JOIN_KINK_DOT
  for k = 2, min(best.i + 1, #oldPts - 1) do
    if cum[k] > s0 + EPS and cum[k] <= best.s + 1e-3 then
      local a, b, c = oldPts[k - 1], oldPts[k], oldPts[k + 1]
      local ax, ay, bx, by = b.x - a.x, b.y - a.y, c.x - b.x, c.y - b.y
      local la, lb = sqrt(ax * ax + ay * ay), sqrt(bx * bx + by * by)
      if la > EPS and lb > EPS and (ax * bx + ay * by) / (la * lb) < kinkDot then
        sharp = true
        break
      end
    end
  end
  local car = opts.car
  if not sharp and type(car) == "table" and finite(car.x) and finite(car.y) then
    -- the old route at the car (2D nearest on the back part's segments, never
    -- a loop's other part), then its offset from GE's back extension
    local cx, cy, cd = nil, nil, math.huge
    for i = 1, #oldPts - 1 do
      if cum[i] > best.s + 2 then break end
      local a, b = oldPts[i], oldPts[i + 1]
      if cum[i + 1] >= s0 - 2 then
        local dx, dy = b.x - a.x, b.y - a.y
        local l2 = dx * dx + dy * dy
        local t = l2 > EPS and max(0, min(1, ((car.x - a.x) * dx + (car.y - a.y) * dy) / l2)) or 0
        local qx, qy = a.x + dx * t, a.y + dy * t
        local d = (qx - car.x) ^ 2 + (qy - car.y) ^ 2
        if d < cd then cx, cy, cd = qx, qy, d end
      end
    end
    if not cx then return pts end
    local dx, dy = p2.x - p1.x, p2.y - p1.y
    local l2 = dx * dx + dy * dy
    local t = ((cx - p1.x) * dx + (cy - p1.y) * dy) / l2
    if t >= 1 then return pts end -- the car on the first segment: GE's back part is behind it
    t = max(t, 0)
    local ex, ey = p1.x + dx * t - cx, p1.y + dy * t - cy
    if sqrt(ex * ex + ey * ey) <= (finite(opts.carTol) and opts.carTol or M.JOIN_CAR) then return pts end
  end
  -- the old route from s0 to route[1]: its start, then its points (a point
  -- near route[1] kept only as a corner or a junction); `full` is the arc
  -- length over all of them, `arc` over the points kept
  local function backPart(from)
    local j = 1
    while j < best.i and cum[j + 1] <= from do j = j + 1 end
    local a, b = oldPts[j], oldPts[j + 1]
    local seg = cum[j + 1] - cum[j]
    local t = seg > EPS and (from - cum[j]) / seg or 0
    local hwA, hwB = a.hw or b.hw, b.hw or a.hw
    local start = copyBackPoint(a)
    start.x, start.y, start.z = a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t
    start.hw = hwA and hwB and hwA + (hwB - hwA) * t or nil
    if a.hwGiven == false or b.hwGiven == false then start.hwGiven = false end
    if a.hwNone or b.hwNone then start.hw, start.hwGiven, start.hwNone = nil, nil, true end
    start.junction = t <= EPS and a.junction or nil
    start.jlegs = start.junction and a.jlegs or nil
    local out, full, arc, prev = {start}, 0, 0, start
    for k = j + 1, best.i do
      local q = oldPts[k]
      if cum[k] > from + EPS then
        full = full + dist(prev, q)
        prev = q
        local dq = dist(q, p2)
        local keep = dq >= M.MIN_SPACING
        if not keep and dq >= M.JOIN_KEEP_MIN then
          if q.junction then
            keep = true
          else
            local o, r = oldPts[k - 1], oldPts[k + 1]
            local ax, ay, bx, by = q.x - o.x, q.y - o.y, r.x - q.x, r.y - q.y
            local la, lb = sqrt(ax * ax + ay * ay), sqrt(bx * bx + by * by)
            keep = la > EPS and lb > EPS and (ax * bx + ay * by) / (la * lb) < M.JOIN_KEEP_DOT
          end
        end
        if keep and dist(q, out[#out]) >= 0.05 then
          arc = arc + dist(out[#out], q)
          out[#out + 1] = copyBackPoint(q)
        end
      end
    end
    return out, full + dist(prev, p2) - arc - dist(out[#out], p2)
  end
  local out, short = backPart(s0)
  -- a point left out shortens the back part: its start that much farther back
  if short > 1e-4 and s0 > EPS then out = backPart(max(0, s0 - short)) end
  for k = 2, #pts do out[#out + 1] = pts[k] end
  for k, v in pairs(pts) do
    if type(k) ~= "number" then out[k] = v end
  end
  return out
end

-- The car command carries the points as one flat array {x1, y1, z1, hw1, x2,
-- ...} (GE: fearless/main ptsLiteral, 1 cm and hw 0.1 m; hw 0 = none, a
-- negative hw = the width -hw filled in by cut, hwGiven = false): named
-- fields cost ~52 bytes a point, so 600 points would not fit the 24 kB the
-- command may take, and the sign keeps the width's origin without one.
-- HW_NONE_LIT (a negative hw under 0.05 m in size: a filled-in width is
-- written at 0.1 m) marks a point beside no road (hwNone, see clean): no
-- width, never filled in.
-- Returns the {x, y, z, hw, hwGiven, hwNone} points of a flat array; a table of
-- point tables (tests, older callers) is returned as it is, anything else as
-- nil. A trailing partial point is dropped.
M.HW_NONE_LIT = "-0.01"

function M.unpack(flat)
  if type(flat) ~= "table" then return nil end
  if type(flat[1]) ~= "number" then return flat end
  local out = {}
  for i = 1, #flat - 3, 4 do
    local hw, given, none = flat[i + 3], nil, nil
    if finite(hw) and hw < 0 then
      if hw > -0.05 then hw, none = nil, true else hw, given = -hw, false end
    end
    out[#out + 1] = {x = flat[i], y = flat[i + 1], z = flat[i + 2], hw = finite(hw) and hw > 0 and hw or nil,
      hwGiven = given, hwNone = none}
  end
  return out
end

-- The points' lane counts for the car command as runs {n1, lf1, lb1, n2,
-- ...} (n points in a row with the same counts; -1 = unknown): lanes change
-- rarely along a route, and a flat array of two numbers a point would take
-- ~2.4 kB of the command's 24 kB. nil when no point has lanes.
function M.packLanes(pts)
  if type(pts) ~= "table" then return nil end
  local out, any = {}, false
  for _, p in ipairs(pts) do
    local lf, lb = -1, -1
    if finite(p.lf) and finite(p.lb) then lf, lb, any = p.lf, p.lb, true end
    local n = #out
    if n >= 3 and out[n - 1] == lf and out[n] == lb then
      out[n - 2] = out[n - 2] + 1
    else
      out[n + 1], out[n + 2], out[n + 3] = 1, lf, lb
    end
  end
  return any and out or nil
end

-- Sets lf, lb on the points (fearless/window unpack) from packLanes runs;
-- -1 or missing runs leave a point without lanes. Anything that is not a
-- table (an older GE, tests) leaves the points as they are. Returns pts.
function M.unpackLanes(pts, runs)
  if type(pts) ~= "table" or type(runs) ~= "table" then return pts end
  local i = 1
  for r = 1, #runs - 2, 3 do
    local n, lf, lb = runs[r], runs[r + 1], runs[r + 2]
    if not (finite(n) and n >= 0) then break end
    local known = finite(lf) and finite(lb) and lf >= 0 and lb >= 0
    for _ = 1, n do
      local p = pts[i]
      if type(p) ~= "table" then return pts end
      if known then p.lf, p.lb = lf, lb end
      i = i + 1
    end
  end
  return pts
end

-- Road widths on the car (0.4.2 9a) -------------------------------------------
-- GE's windows over the same road do not all carry the road's width: on
-- BeamNG.Earth consecutive windows alternate between one with a width at
-- every point and one without any (log 184508: 11 points all hw 38 dm, then
-- 26 points all missing). Without a width fearless/line keeps the line in
-- the centre, so the line under the car went to the centre and back within
-- a second (a 1-2 m step of the line error at 25 m/s). The car keeps the
-- given widths of recent windows (newMemory, remember) and fills a point
-- without one from them (fillFrom); a short hole inside one window is
-- filled from its two neighbours (fillHoles). A filled point is marked
-- given (hwGiven nil) and hwFill = true: never remembered itself, never
-- wider than what it came from (the smaller of the widths it lies between).
-- Never across a junction point (a junction's node radius is the junction,
-- not the road) but a minor one's (q114, M.flares: a side road narrower than
-- the road driven does not widen it).

-- m along the route: a hole between two given widths this far apart is
-- filled. Route nodes in the logs lie 10-47 m apart, so this is a hole of one
-- or two nodes between two given ones on the same road (no junction between).
M.HOLE_MAX = 40
-- m: a point this close (horizontally) to a remembered segment takes its
-- width. GE's two window shapes are two point sets on the same road (map
-- nodes vs. the planner's points every 15 m), a few dm apart off a bend's
-- chord; 3 m stays well inside a road (the narrowest given hw is 2.8 m)
-- and far from a parallel road.
M.MEM_LAT = 3
M.MEM_DZ = 3       -- m: and this close in height (a road on a bridge over it)
M.MEM_MAX = 1500   -- segments remembered at most (the farthest from the car go first)
M.MEM_CELL = 25    -- m: the memory's grid cell

local function given(p) return finite(p.hw) and p.hw > 0 and p.hwGiven ~= false end

-- Fills the runs of points without a given width (hw missing or hwGiven
-- false) that lie between two given points at most maxGap (m, default
-- HOLE_MAX) apart along the route, with no junction point among them or at
-- the two ends: hw = the smaller of the two, hwGiven nil, hwFill true; a
-- point beside no road (hwNone, see clean) among them keeps none.
-- Returns the number of points filled.
function M.fillHoles(pts, maxGap)
  if type(pts) ~= "table" then return 0 end
  maxGap = finite(maxGap) and maxGap or M.HOLE_MAX
  local n, filled, i = #pts, 0, 2
  while i < n do
    if given(pts[i]) or not given(pts[i - 1]) then
      i = i + 1
    else
      local a, j = i - 1, i
      while j <= n and not given(pts[j]) do j = j + 1 end
      if j <= n then
        local len, junction = 0, M.flares(pts, a) or M.flares(pts, j)
        for q = a + 1, j do
          local p, b = pts[q - 1], pts[q]
          len = len + dist({x = p.x, y = p.y, z = finite(p.z) and p.z or 0}, {x = b.x, y = b.y, z = finite(b.z) and b.z or 0})
          if M.flares(pts, q) then junction = true end
        end
        if len <= maxGap and not junction then
          local hw = min(pts[a].hw, pts[j].hw)
          for q = a + 1, j - 1 do
            if pts[q].hwNone ~= true then
              pts[q].hw, pts[q].hwGiven, pts[q].hwFill = hw, nil, true
              filled = filled + 1
            end
          end
        end
      end
      i = j + 1
    end
  end
  return filled
end

-- An empty width memory (one per run).
function M.newMemory() return {segs = {}, keys = {}, grid = {}} end

local function cellOf(x) return math.floor(x / M.MEM_CELL) end

local function gridAdd(mem, sg)
  local pad = M.MEM_LAT
  for cx = cellOf(min(sg.ax, sg.bx) - pad), cellOf(max(sg.ax, sg.bx) + pad) do
    for cy = cellOf(min(sg.ay, sg.by) - pad), cellOf(max(sg.ay, sg.by) + pad) do
      local k = cx .. ":" .. cy
      local list = mem.grid[k]
      if not list then
        list = {}
        mem.grid[k] = list
      end
      list[#list + 1] = sg
    end
  end
end

local function segKey(a, b)
  return string.format("%d:%d:%d:%d", math.floor(a.x * 2 + 0.5), math.floor(a.y * 2 + 0.5),
    math.floor(b.x * 2 + 0.5), math.floor(b.y * 2 + 0.5))
end

-- Remembers the segments of pts whose two ends carry a given width of their
-- own (not hwFill) and neither is a junction point, width = the smaller of
-- the two; one already remembered (same ends to 0.5 m) is not added again.
-- x, y (optional): the car's place; segments with both ends farther than
-- range (m) from it are forgotten, and beyond MEM_MAX the farthest ones.
-- Returns the number of segments remembered.
function M.remember(mem, pts, x, y, range)
  if type(mem) ~= "table" or type(pts) ~= "table" then return 0 end
  local function own(i)
    local p = pts[i]
    return type(p) == "table" and given(p) and not p.hwFill and not M.flares(pts, i)
  end
  for i = 2, #pts do
    local a, b = pts[i - 1], pts[i]
    if own(i - 1) and own(i) and finite(a.x) and finite(a.y) and finite(b.x) and finite(b.y) then
      local k = segKey(a, b)
      if not mem.keys[k] then
        mem.keys[k] = true
        mem.segs[#mem.segs + 1] = {ax = a.x, ay = a.y, az = finite(a.z) and a.z or 0, bx = b.x, by = b.y,
          bz = finite(b.z) and b.z or 0, hw = min(a.hw, b.hw), key = k}
      end
    end
  end
  local keep, near = mem.segs, finite(x) and finite(y)
  if near or #keep > M.MEM_MAX then
    local function d2(sg)
      if not near then return 0 end
      local da = (sg.ax - x) ^ 2 + (sg.ay - y) ^ 2
      local db = (sg.bx - x) ^ 2 + (sg.by - y) ^ 2
      return min(da, db)
    end
    local out = {}
    local r2 = finite(range) and range * range or math.huge
    for _, sg in ipairs(keep) do
      sg.d2 = d2(sg)
      if sg.d2 <= r2 then out[#out + 1] = sg end
    end
    if #out > M.MEM_MAX then
      table.sort(out, function(p, q) return p.d2 < q.d2 end)
      for i = #out, M.MEM_MAX + 1, -1 do out[i] = nil end
    end
    keep = out
  end
  mem.segs, mem.keys, mem.grid = keep, {}, {}
  for _, sg in ipairs(keep) do
    mem.keys[sg.key] = true
    gridAdd(mem, sg)
  end
  return #keep
end

-- The remembered width at p: the smallest of the segments within MEM_LAT
-- (horizontally) and MEM_DZ (in height) of it, or nil.
function M.recall(mem, p)
  if type(mem) ~= "table" or type(p) ~= "table" or not (finite(p.x) and finite(p.y)) then return nil end
  local list = mem.grid[cellOf(p.x) .. ":" .. cellOf(p.y)]
  if not list then return nil end
  local pz, best = finite(p.z) and p.z or 0, nil
  local lim2 = M.MEM_LAT * M.MEM_LAT
  for _, sg in ipairs(list) do
    local ux, uy = sg.bx - sg.ax, sg.by - sg.ay
    local l2 = ux * ux + uy * uy
    local t = l2 > EPS and max(0, min(1, ((p.x - sg.ax) * ux + (p.y - sg.ay) * uy) / l2)) or 0
    local qx, qy = sg.ax + ux * t - p.x, sg.ay + uy * t - p.y
    local qz = sg.az + (sg.bz - sg.az) * t - pz
    if qx * qx + qy * qy <= lim2 and math.abs(qz) <= M.MEM_DZ and (not best or sg.hw < best) then best = sg.hw end
  end
  return best
end

-- Fills the points of pts without a given width (not junction points, not
-- one beside no road: hwNone) from the memory (recall): hw, hwGiven nil,
-- hwFill true. Returns the number filled.
function M.fillFrom(mem, pts)
  if type(mem) ~= "table" or type(pts) ~= "table" or #mem.segs == 0 then return 0 end
  local filled = 0
  for i, p in ipairs(pts) do
    if type(p) == "table" and not given(p) and p.hwNone ~= true and not M.flares(pts, i) then
      local hw = M.recall(mem, p)
      if hw then
        p.hw, p.hwGiven, p.hwFill = hw, nil, true
        filled = filled + 1
      end
    end
  end
  return filled
end

-- The links of map node n (nodes: map.getMap().nodes) but the route's own
-- (to the nodes named in skip, a set: the route's nodes before and after n)
-- as a junction point's crossing legs (stop-047 N-C1: the corner wait keeps
-- the car's body out of each crossing leg's real room): {x, y (the node),
-- dx1, dy1, hw1, dx2, ...} with each link's unit heading from the node to
-- its other node and that node's radius (the node's own without one); {x, y}
-- alone when every link is the route's; nil without the node. links (q112):
-- n's neighbours from both ends of its edges (GE M.mapLinks), else nodes[n].links.
function M.junctionLegs(nodes, n, skip, links)
  local ok, out = pcall(function()
    local nd = nodes[n]
    local px, py, r0 = nd.pos.x, nd.pos.y, nd.radius
    local o = {px, py}
    for m in pairs(links or nd.links) do
      local q = not (skip and skip[m]) and nodes[m] or nil
      if q then
      local dx, dy = q.pos.x - px, q.pos.y - py
      local l = sqrt(dx * dx + dy * dy)
      local hw = finite(q.radius) and q.radius or r0
      if l > 0.1 and finite(hw) then o[#o + 1], o[#o + 2], o[#o + 3] = dx / l, dy / l, hw end
      end
    end
    return o
  end)
  return ok and type(out) == "table" and finite(out[1]) and finite(out[2]) and out or nil
end

-- A point's jlegs as a list of junctions' legs: one junction's
-- {x, y, dx1, dy1, hw1, ...} (M.junctionLegs) as {it}, several merged into
-- one point (M.mergeLegs) as they are; nil when unknown.
function M.legGroups(J)
  if type(J) ~= "table" then return nil end
  if type(J[1]) == "table" then return J end
  return {J}
end

-- The legs of two junctions that share one point (the window's thinning,
-- the car command's unpack): every junction's own {x, y, ...} kept
-- ({group1, group2, ...}); nil when either one's legs are unknown (the corner
-- wait then keeps its stop, as for any junction without legs).
function M.mergeLegs(a, b)
  local ga, gb = M.legGroups(a), M.legGroups(b)
  if not (ga and gb) then return nil end
  local out = {}
  for _, g in ipairs(ga) do out[#out + 1] = g end
  for _, g in ipairs(gb) do out[#out + 1] = g end
  return out
end

-- (q114) The main crossings. The road driven at point i of pts: the wider of
-- the given half-widths before and after it (the nearest point that is no
-- junction within OWN_PTS points, else the nearest: a junction node's radius
-- is the average of its roads').
M.MAIN_LEG = 0.9 -- of the road driven: a crossing leg this wide is a main crossing (10 % for the map radii's noise)
M.OWN_DOT = 0.94 -- cos ~20 deg: a leg along the route is the road driven or a ramp, no crossing
M.OWN_PTS = 3
local function roadHw(pts, i, step)
  local near = nil
  for k = 1, M.OWN_PTS do
    local p = pts[i + k * step]
    if type(p) ~= "table" then break end
    if given(p) then
      if p.junction ~= true then return p.hw end
      near = near or p.hw
    end
  end
  return near
end

-- Whether the junction point i of pts is a main crossing: a crossing leg
-- (jlegs) at least MAIN_LEG of the road driven, or either of them unknown.
-- Second and third value for the log: the widest crossing leg's half-width
-- and the road driven's (nil: unknown).
function M.mainCrossing(pts, i)
  local a, q, b = pts[i - 1], pts[i], pts[i + 1]
  local h1, h2 = roadHw(pts, i, -1), roadHw(pts, i, 1)
  local own = h1 and h2 and max(h1, h2) or h1 or h2
  local G = M.legGroups(q.jlegs)
  if not G then return true, nil, own end
  -- (a leg back along the segment before i or on along the one after it: GE
  -- cannot leave out the car's own road where the route starts between nodes)
  local function along(from, to, dx, dy)
    if not (from and to) then return false end
    local ex, ey = to.x - from.x, to.y - from.y
    local l = sqrt(ex * ex + ey * ey)
    return l > EPS and (ex * dx + ey * dy) / l > M.OWN_DOT
  end
  local leg = 0
  for _, J in ipairs(G) do
    for k = 3, #J - 2, 3 do
      if not (along(q, a, J[k], J[k + 1]) or along(q, b, J[k], J[k + 1])) then leg = max(leg, J[k + 2]) end
    end
  end
  return not own or leg >= M.MAIN_LEG * own, leg, own
end

-- Whether point i of pts is a junction whose node radius may be wider than
-- the road driven: a main crossing, or a place where the road driven changes its width.
function M.flares(pts, i)
  if pts[i].junction ~= true then return false end
  local h1, h2 = roadHw(pts, i, -1), roadHw(pts, i, 1)
  -- (the road itself changes its width here: the wider side's is not carried on past the node)
  if h1 and h2 and min(h1, h2) < M.MAIN_LEG * max(h1, h2) then return true end
  return (M.mainCrossing(pts, i))
end

-- Marks path's samples within r m of the main crossings of pts (its window
-- points) for fearless/pass: junction = true, jleg, jown (mainCrossing's
-- half-widths for the log). project: fearless/path's.
function M.markCrossings(path, pts, r, project)
  for i, q in ipairs(pts) do
    if q.junction and finite(q.x) and finite(q.y) then
      local main, leg, own = M.mainCrossing(pts, i)
      local s = main and project(path, q.x, q.y, nil, q.z).s
      for _, p in ipairs(main and path.pts or {}) do
        if math.abs(p.s - s) <= r then p.junction, p.jleg, p.jown = true, leg, own end
      end
    end
  end
end

-- The points marked junction = true (0.4.0 10.5 decision 7: a compact list
-- for the car command): each its index, or {index, x, y, dx1, dy1, hw1, ...}
-- with its legs (p.jlegs, M.junctionLegs; a point with several junctions'
-- legs, M.mergeLegs: one such entry per junction, the same index); nil when
-- none.
function M.packJunctions(pts)
  if type(pts) ~= "table" then return nil end
  local out = nil
  for i, p in ipairs(pts) do
    if type(p) == "table" and p.junction == true then
      out = out or {}
      local G = M.legGroups(p.jlegs)
      local n0 = #out
      for _, L in ipairs(G or {}) do
        if type(L) == "table" and #L >= 2 then
          local e = {i}
          for k = 1, #L do e[k + 1] = L[k] end
          out[#out + 1] = e
        end
      end
      if #out == n0 then out[#out + 1] = i end
    end
  end
  return out
end

-- Marks the points (fearless/window unpack) listed by packJunctions with
-- junction = true (and jlegs = {x, y, dx1, dy1, hw1, ...} where the entry
-- carries legs; several entries for one point: their legs merged,
-- M.mergeLegs); anything that is not a table (an older GE: no junction
-- data, no junctions) leaves them as they are. Returns pts.
function M.unpackJunctions(pts, list)
  if type(pts) ~= "table" or type(list) ~= "table" then return pts end
  local seen = {}
  for _, e in ipairs(list) do
    local i, L = e, nil
    if type(e) == "table" then
      i, L = e[1], {}
      for k = 2, #e do
        if not finite(e[k]) then L = nil break end
        L[k - 1] = e[k]
      end
      if L and #L < 2 then L = nil end
    end
    local p = finite(i) and pts[i] or nil
    if type(p) == "table" then
      if seen[p] then
        p.jlegs = M.mergeLegs(p.jlegs, L)
      else
        seen[p] = true
        p.junction, p.jlegs = true, L or p.jlegs
      end
    end
  end
  return pts
end

-- (q128) A short narrow stretch of one carriageway between wider ones is a
-- map artefact (a ramp's gore, a node radius dip), not a road narrowing: the
-- window's lanes and half width flipped to it for a moment, the bounds jumped
-- 2.5 m and the car braked 38 -> 22 m/s on a straight motorway.
-- NARROW_MAX: the longest such stretch (m, from its first node to the first
-- of the wider edge after it) that is bridged; a narrowing held over more, or
-- running to the window's end, is real and kept.
M.NARROW_MAX = 150
M.NARROW_START = 2 -- the stretch may start at the car (point 1 or 2), when the car drove a wide one (opts.at)

-- route: the raw route points (before cut) with lf, lb (the edge to the next
-- point) and hw. Only one-way edges (lb == 0) are touched: a two-way road's
-- width covers the oncoming side, and a one-way/two-way change is real. A
-- run of edges narrower than the edge after it, preceded by an edge of the
-- same lane count as that one, within NARROW_MAX m: its lanes become the wide
-- ones' and its points' hw at least the narrower of the neighbours'. A run at
-- the route's start has opts.at = {lf, lb, hw} before it: the last window's
-- edge at the car (without it, a one-lane ramp that joins a motorway would
-- count as wide). Changes route in place; returns it.
function M.bridgeNarrow(route, opts)
  if type(route) ~= "table" then return route end
  local at = opts and opts.at
  if at and not (at.lb == 0 and finite(at.lf)) then at = nil end
  local n = #route
  local function lanes(i)
    local p = route[i]
    if p and not p.laneNone and p.lb == 0 and finite(p.lf) and p.lf > 0 then return p.lf end
    return nil
  end
  local a = 1
  while a < n do
    local la, prev = lanes(a), route[a - 1]
    local before = lanes(a - 1)
    if a <= M.NARROW_START and not (before and la and before > la) and at then before, prev = at.lf, at end
    local start = la and before and before > la
    local k, s, ok = a + 1, 0, false
    while start and k < n do
      s = s + sqrt((route[k].x - route[k - 1].x) ^ 2 + (route[k].y - route[k - 1].y) ^ 2)
      local lk = lanes(k)
      if s > M.NARROW_MAX or not lk then break end
      -- (the same count as before: a run that meets more lanes is no dip in the same road, e.g. a lane that starts)
      if lk > before then break end
      if lk == before then
        ok = true
        break
      end
      k = k + 1
    end
    if ok then
      local ref = nil
      for _, q in ipairs({prev, route[k + 1]}) do
        if finite(q.hw) then ref = ref and min(ref, q.hw) or q.hw end
      end
      for e = a, k do
        if e < k then route[e].lf = before end
        local h = route[e].hw
        if ref and finite(h) and h < ref then route[e].hw = ref end
      end
      a = k
    else
      a = a + 1
    end
  end
  return route
end

return M
