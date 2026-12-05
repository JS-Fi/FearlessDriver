-- fearless/evade: steering the own AI around a static obstacle
-- (docs/v0.3.3-evasion-plan.md 2, 4). Pure maths, no game globals; loaded with
-- require("fearless/evade") in both VMs.
--
-- Offsets are right-positive on the route window (fearless/path). This
-- module holds the obstacle's geometry: the free gaps of the cell probe, the
-- candidate offsets, the car's rectangle, the clearance between quads and
-- the obstacle's footprint. Since 0.3.6 8.4 the way round is not a frozen
-- manoeuvre (0.3.3's plan / line / stitch, removed in part C2b) but a
-- constraint of the driving line (fearless/cons, fearless/evader).
local P = require("fearless/path")

local M = {}

local sqrt, abs, min, max = math.sqrt, math.abs, math.min, math.max

M.MARGIN = 0.6 -- m, car side to an occupied interval
M.PAD = 0.15 -- m, around every occupied cell: one probe spacing of uncertainty
M.FACE_GAP = 2 -- m, bumper to the obstacle face while at full offset
M.EDGE_TOL = 0.01 -- m, a gap's end this near the road's edge is the edge (candidates' edgeMargin)

local EPS = 1e-9

local function finite(x)
  return type(x) == "number" and x == x and x > -math.huge and x < math.huge
end

local function clamp(x, lo, hi)
  if x < lo then return lo elseif x > hi then return hi end
  return x
end

-- Sorts intervals by lo and joins those closer than `join`.
local function merge(list, join)
  table.sort(list, function(a, b) return a.lo < b.lo end)
  local out = {}
  for _, it in ipairs(list) do
    local last = out[#out]
    if last and it.lo <= last.hi + join then
      if it.hi > last.hi then last.hi = it.hi end
    else
      out[#out + 1] = {lo = it.lo, hi = it.hi}
    end
  end
  return out
end

-- Free lateral intervals from probe cells {lat, state = occ | free | unk}
-- sorted by lat (docs/v0.3.3-evasion-plan.md 3). Unknown is not free; every occupied cell and
-- confirmed hit blocks lat +- pad. Returns gaps {lo, hi} by lo and the raw
-- occupied runs {lo, hi} (no pad) for the obstacle footprint. A long
-- obstacle's cells (fearless/probe's length probe, 0.3.6 8.5) carry the
-- union of its steps (occupied on any step = occupied, an unbounded side
-- all occupied), so a gap is free over the whole length: it is chosen by
-- the obstacle's narrowest place.
function M.gaps(cells, opts)
  opts = opts or {}
  local pad = finite(opts.pad) and opts.pad >= 0 and opts.pad or M.PAD
  if type(cells) ~= "table" then return {}, {} end
  local free, occ, blocks = {}, {}, {}
  local runFree, runOcc
  for i = 1, #cells do
    local c = cells[i]
    local lat = type(c) == "table" and finite(c.lat) and c.lat or nil
    local st = lat and c.state -- an invalid cell counts as unknown
    if st == "free" then
      if runFree then runFree.hi = lat else runFree = {lo = lat, hi = lat} end
    elseif runFree then
      free[#free + 1], runFree = runFree, nil
    end
    if st == "occ" then
      blocks[#blocks + 1] = {lo = lat - pad, hi = lat + pad}
      if runOcc then runOcc.hi = lat else runOcc = {lo = lat, hi = lat} end
    elseif runOcc then
      occ[#occ + 1], runOcc = runOcc, nil
    end
  end
  if runFree then free[#free + 1] = runFree end
  if runOcc then occ[#occ + 1] = runOcc end
  for _, h in ipairs(type(opts.hits) == "table" and opts.hits or {}) do
    if finite(h) then
      blocks[#blocks + 1] = {lo = h - pad, hi = h + pad}
      occ[#occ + 1] = {lo = h, hi = h}
    end
  end
  -- A hit within one cell spacing of a run belongs to it; separate runs are
  -- always at least two spacings apart, so only hits join anything.
  local n = #cells
  local spacing = 0
  if n >= 2 and type(cells[1]) == "table" and type(cells[n]) == "table"
    and finite(cells[1].lat) and finite(cells[n].lat) then
    spacing = abs(cells[n].lat - cells[1].lat) / (n - 1)
  end
  occ = merge(occ, spacing * 1.01)
  blocks = merge(blocks, 0)
  local gaps = {}
  for _, r in ipairs(free) do
    local lo = r.lo
    for _, b in ipairs(blocks) do
      if b.lo > r.hi then break end
      if b.hi >= lo then
        if b.lo - lo > EPS then gaps[#gaps + 1] = {lo = lo, hi = b.lo} end
        lo = max(lo, b.hi)
      end
    end
    if r.hi - lo > EPS then gaps[#gaps + 1] = {lo = lo, hi = r.hi} end
  end
  table.sort(gaps, function(a, b) return a.lo < b.lo end)
  return gaps, occ
end

-- True when candidate a goes before b: road before shoulder, then nearest the
-- preferred offset, then the right side.
local function before(a, b, lat0)
  if a.shoulder ~= b.shoulder then return not a.shoulder end
  local da, db = abs(a.off - lat0), abs(b.off - lat0)
  if abs(da - db) > 1e-6 then return da < db end
  return a.off > b.off
end

-- Candidate offsets, one per gap wide enough for the car plus a margin on
-- each side. opts: halfWidth, margin (M.MARGIN), hw (road half-width), lat0
-- (0), hwL / hwR (the road's edge on each side when the offsets' line is off
-- the road's centre, default hw), edgeMargin (nil: margin; the margin at a
-- gap's end that is the road's edge, -hwL or hwR, instead of an occupied
-- interval: there the line's own bounds keep the body on the road).
function M.candidates(gaps, opts)
  opts = opts or {}
  local half, hw = opts.halfWidth, opts.hw
  local hwR = finite(opts.hwR) and opts.hwR or hw
  local hwL = finite(opts.hwL) and opts.hwL or hw
  local margin = finite(opts.margin) and opts.margin >= 0 and opts.margin or M.MARGIN
  local lat0 = finite(opts.lat0) and opts.lat0 or 0
  local out = {}
  if type(gaps) ~= "table" or not (finite(half) and half >= 0 and finite(hw)) then return out end
  local edge = finite(opts.edgeMargin) and opts.edgeMargin >= 0 and opts.edgeMargin or margin
  for _, g in ipairs(gaps) do
    local ok = type(g) == "table" and finite(g.lo) and finite(g.hi)
    local sLo = ok and half + (g.lo <= -hwL + M.EDGE_TOL and edge or margin)
    local sHi = ok and half + (g.hi >= hwR - M.EDGE_TOL and edge or margin)
    if ok and g.hi - g.lo >= sLo + sHi - EPS then
      local off = clamp(lat0, g.lo + sLo, g.hi - sHi)
      local c = {
        off = off,
        side = off > 0 and "R" or (off < 0 and "L" or "C"),
        lo = g.lo,
        hi = g.hi,
        shoulder = (off >= 0 and off + half > hwR + EPS) or (off <= 0 and -off + half > hwL + EPS),
        pR = off > 0 and max(0, off + half - hwR) or 0,
        pL = off < 0 and max(0, -off + half - hwL) or 0,
      }
      -- insertion sort: the tie tolerance is not a strict order for table.sort
      local at = #out + 1
      for i = 1, #out do
        if before(c, out[i], lat0) then at = i break end
      end
      table.insert(out, at, c)
    end
  end
  return out
end

-- Car rectangle for reference (x, y), unit forward (fx, fy): front-left,
-- front-right, rear-right, rear-left. The right vector is (fy, -fx).
function M.corners(x, y, fx, fy, front, rear, halfWidth)
  local rx, ry = fy, -fx
  local fX, fY, bX, bY = x + front * fx, y + front * fy, x - rear * fx, y - rear * fy
  return {
    {x = fX - halfWidth * rx, y = fY - halfWidth * ry},
    {x = fX + halfWidth * rx, y = fY + halfWidth * ry},
    {x = bX + halfWidth * rx, y = bY + halfWidth * ry},
    {x = bX - halfWidth * rx, y = bY - halfWidth * ry},
  }
end

local function cross(ox, oy, ax, ay, bx, by)
  return (ax - ox) * (by - oy) - (ay - oy) * (bx - ox)
end

-- Inside or on a convex quad of either orientation. The bounding box keeps a
-- degenerate (zero-width) quad from claiming collinear points beyond it.
local function inside(q, x, y)
  local x0, x1, y0, y1 = math.huge, -math.huge, math.huge, -math.huge
  for i = 1, 4 do
    x0, x1 = min(x0, q[i].x), max(x1, q[i].x)
    y0, y1 = min(y0, q[i].y), max(y1, q[i].y)
  end
  if x < x0 - EPS or x > x1 + EPS or y < y0 - EPS or y > y1 + EPS then return false end
  local pos, neg = false, false
  for i = 1, 4 do
    local a, b = q[i], q[i % 4 + 1]
    local c = cross(a.x, a.y, b.x, b.y, x, y)
    if c > 1e-12 then pos = true elseif c < -1e-12 then neg = true end
  end
  return not (pos and neg)
end

local function onSeg(a, b, p)
  return min(a.x, b.x) - EPS <= p.x and p.x <= max(a.x, b.x) + EPS
    and min(a.y, b.y) - EPS <= p.y and p.y <= max(a.y, b.y) + EPS
end

local function sign(x)
  if x > 1e-12 then return 1 elseif x < -1e-12 then return -1 end
  return 0
end

local function segsMeet(a, b, c, d)
  local d1 = sign(cross(c.x, c.y, d.x, d.y, a.x, a.y))
  local d2 = sign(cross(c.x, c.y, d.x, d.y, b.x, b.y))
  local d3 = sign(cross(a.x, a.y, b.x, b.y, c.x, c.y))
  local d4 = sign(cross(a.x, a.y, b.x, b.y, d.x, d.y))
  if d1 * d2 < 0 and d3 * d4 < 0 then return true end
  return (d1 == 0 and onSeg(c, d, a)) or (d2 == 0 and onSeg(c, d, b))
    or (d3 == 0 and onSeg(a, b, c)) or (d4 == 0 and onSeg(a, b, d))
end

local function segDist(p, a, b)
  local ex, ey = b.x - a.x, b.y - a.y
  local l2 = ex * ex + ey * ey
  local t = l2 > EPS and clamp(((p.x - a.x) * ex + (p.y - a.y) * ey) / l2, 0, 1) or 0
  local dx, dy = p.x - (a.x + ex * t), p.y - (a.y + ey * t)
  return sqrt(dx * dx + dy * dy)
end

-- Minimum distance (m) between two convex quads, 0 when they touch or overlap.
function M.quadGap(a, b)
  for i = 1, 4 do
    if inside(b, a[i].x, a[i].y) or inside(a, b[i].x, b[i].y) then return 0 end
  end
  for i = 1, 4 do
    for j = 1, 4 do
      if segsMeet(a[i], a[i % 4 + 1], b[j], b[j % 4 + 1]) then return 0 end
    end
  end
  local best = math.huge
  for i = 1, 4 do
    for j = 1, 4 do
      best = min(best, segDist(a[i], b[j], b[j % 4 + 1]), segDist(b[i], a[j], a[j % 4 + 1]))
    end
  end
  return best
end

-- World quads of the occupied runs {lo, hi} between the obstacle faces
-- sFront, sBack. A run with steps (fearless/probe's length probe, 0.3.6 8.5:
-- {{sFront, sBack, lo, hi}, ...}) has a quad per step over the step's own
-- faces and interval instead, so the footprint follows a widening or
-- narrowing obstacle and a bend in chords of one step; a step that is not
-- finite gives the run's single quad. A step's optional loB, hiB are its
-- back face's interval (lo, hi its front face's).
function M.footprint(path, sFront, sBack, runs)
  local function at(s, lat)
    local p = P.pointAt(path, s)
    return {x = p.x + lat * p.ty, y = p.y - lat * p.tx}
  end
  local function stepsOf(r)
    if type(r.steps) ~= "table" or #r.steps == 0 then return nil end
    for _, st in ipairs(r.steps) do
      if type(st) ~= "table" or not (finite(st.sFront) and finite(st.sBack) and finite(st.lo)
        and finite(st.hi)) then return nil end
    end
    return r.steps
  end
  local out = {}
  for _, r in ipairs(runs or {}) do
    local steps = stepsOf(r)
    if steps then
      for _, st in ipairs(steps) do
        -- (a step's back face may have its own interval, loB / hiB: fearless/pass
        -- probe's runs laid along the road, 0.4.7 pass-047 1)
        local loB = finite(st.loB) and st.loB or st.lo
        local hiB = finite(st.hiB) and st.hiB >= loB and st.hiB or max(st.hi, loB)
        out[#out + 1] = {at(st.sFront, st.lo), at(st.sFront, st.hi), at(st.sBack, hiB), at(st.sBack, loB)}
      end
    else
      out[#out + 1] = {at(sFront, r.lo), at(sFront, r.hi), at(sBack, r.hi), at(sBack, r.lo)}
    end
  end
  return out
end

return M
