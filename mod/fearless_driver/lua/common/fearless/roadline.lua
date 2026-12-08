-- fearless/roadline (q110): centres a replaced stretch of the line (Earth's
-- polyline points from fearless/farroute repair) on the road the terrain
-- material shows, and gives it the road's half width. Earth's polyline is
-- simplified to 4 m and offset by the map data, so it lies beside the
-- surface: across each point the paved run nearest to it is the road.
-- Pure: GE passes the material lookup in (surfaceAt), tests a fake.
local M = {}

local sqrt, max, min, abs, floor, huge = math.sqrt, math.max, math.min, math.abs, math.floor, math.huge
local ceil, cos, pi = math.ceil, math.cos, math.pi

M.RANGE = 12       -- m: across each point, to both sides
M.STEP = 0.5       -- m between the lookups
M.HW_MIN = 1.5     -- m: a paved run narrower than 2 x this is not a road
M.HW_MAX = 8       -- m: wider than 2 x this is a square or a field of asphalt
M.OFF_MAX = 8      -- m: the run's centre at most this far from the point
M.EDGE_MAX = 3     -- m: a run beside the point (not under it) has its near edge within this, or is the previous point's road
M.CONT = 2         -- m: a run whose centre is within this of the previous point's is the same road
M.JUMP = 0.2       -- m of sideways step per m between neighbours (2 m per 10 m) after smoothing
M.JUMP_MIN = 0.5   -- m: the step allowed between very close neighbours (the lookups' own 0.5 m grid)
M.GAP = 10         -- points: an unmeasured point looks this far each way for a measured one
M.HW_GAP = 3       -- points: past the last measured point its width holds this far
M.GRID = 10        -- m of the polyline between M.run's sections (fearless/farroute FILL_STEP)
M.CORNER = cos(math.rad(15)) -- a polyline corner whose centred line turns this much stays a corner
M.CORNER_GAP = 3   -- m: no grid section this near such a corner (as fearless/farroute CORNER_GAP)
M.CROSS = cos(math.rad(45))  -- a corner this sharp: a section across the line beside it runs along the other leg ...
M.CROSS_GAP = 6    -- m: ... so none is measured this near it (interpolated)
M.BEHIND = 5       -- sections kept behind the run's start (a section's result needs its neighbours)
M.LOOK = 400       -- m of the run looked up
M.BLEND_K = 0.004  -- 1/m: the bend a sideways blend may add (R 250 m)
M.BLEND_MIN = 20   -- m: the shortest blend
M.Z_SLACK = 1.5    -- m: a terrain height may differ from the last one by this ...
M.Z_GRADE = 0.2    -- ... and this much per m (more: a valley under a bridge)

local function finite(x) return type(x) == "number" and x == x and x ~= huge and x ~= -huge end

-- Paved: the material name contains "asphalt" or "concrete" (any case).
-- memo caches the verdict per name.
local function isPaved(name, memo)
  if type(name) ~= "string" then return false end
  local v = memo[name]
  if v == nil then
    local l = name:lower()
    v = l:find("asphalt", 1, true) ~= nil or l:find("concrete", 1, true) ~= nil
    memo[name] = v
  end
  return v
end

local function median3(a, b, c)
  if a > b then a, b = b, a end
  if b > c then b = c end
  return a > b and a or b
end

-- The run to take across a point: scalars in, scalars out (no allocation
-- per run). offsets are along the normal, lo/hi the run's outer samples.
-- prevLat: the previous accepted centre as a lateral offset in this point's
-- frame (nil: none). A run that neither holds the point, nor has its edge
-- within EDGE_MAX, nor goes on from the previous one is another road (beside
-- a gravel road). Returns the winning run's centre and half width.
local function pickRun(runs, nRuns, prevLat)
  local best, bestScore, bc, bh = nil, huge, nil, nil
  for r = 1, nRuns do
    local lo, hi = runs[2 * r - 1], runs[2 * r]
    local cen = (lo + hi) / 2
    local score
    if prevLat and abs(cen - prevLat) <= M.CONT then
      score = abs(cen - prevLat) - 1000 -- continuity first
    elseif lo <= 0 and hi >= 0 then
      score = 0
    else
      score = min(abs(lo), abs(hi))
      if score > M.EDGE_MAX then score = huge end
    end
    if score < bestScore then best, bestScore, bc, bh = r, score, cen, (hi - lo + M.STEP) / 2 end
  end
  return bc, bh
end

-- One cross-section at p along the unit normal (ex, ey): {ex, ey, off, hw}
-- of the run taken (off nil: none accepted), or nil when the terrain is not
-- known there (one lookup). px, py: the previous accepted centre or nil.
local function measure(p, ex, ey, px, py, surfaceAt, memo, info)
  info.lookups = info.lookups + 1
  if surfaceAt(p.x, p.y) == nil then return nil end
  local half, step = floor(M.RANGE / M.STEP + 0.5), M.STEP
  local runs, nRuns, lo = {}, 0, nil
  for j = -half, half + 1 do
    local on = false
    if j <= half then
      on = isPaved(surfaceAt(p.x + j * step * ex, p.y + j * step * ey), memo)
      info.lookups = info.lookups + 1
    end
    if on then
      lo = lo or j * step
    elseif lo then
      nRuns = nRuns + 1
      runs[2 * nRuns - 1], runs[2 * nRuns] = lo, (j - 1) * step
      lo = nil
    end
  end
  local c = {ex = ex, ey = ey}
  if nRuns > 0 then
    local cen, hw = pickRun(runs, nRuns, px and (px - p.x) * ex + (py - p.y) * ey or nil)
    if cen and hw >= M.HW_MIN and hw <= M.HW_MAX and abs(cen) <= M.OFF_MAX then c.off, c.hw = cen, hw end
  end
  return c
end

-- pts: the points to centre, in order ({x, y, z, ...}; Earth's line every
-- <= 10 m). surfaceAt(x, y) -> the material name there, false (unknown) or
-- nil (no terrain). opts.budget: the most lookups; opts.from, opts.to: only
-- these indices are looked up; opts.cache: the sections measured before,
-- by pts[i].k (a place on the polyline), so a point is looked up once.
--
-- Across each point, +-RANGE m every STEP m, the run of paved material
-- nearest to the point (continuity with the previous accepted point's run
-- first); centre and half width from it. Accepted: half width HW_MIN..HW_MAX,
-- centre <= OFF_MAX from the point, and, after a median of 3, a sideways
-- step to the neighbour of at most JUMP per m (JUMP_MIN at least). The other
-- points are interpolated between the nearest accepted ones within GAP; with
-- one on one side only its offset fades out over GAP. Last a quadratic
-- smoothing over 5 points (the lookups' grid must not become bends; a bend
-- keeps its shape). Every result depends on the few points around it only,
-- so with the cache successive windows give the same line.
-- pts[i].corner: a corner of the polyline (grid = true: a grid point too). It
-- stays a corner, and nothing is smoothed across it, unless the measured
-- road does not turn there (a bend's simplified line): then soft = true.
--
-- Returns out, info. None accepted (a dirt road: nothing paved; no api
-- result): out == pts, the line as it is and no width. Otherwise out is a
-- new list of copies of pts, x and y moved onto the road's centre and hw set
-- to its half width; fit = "road" (measured) | "interp" | "fade"; the points
-- beyond GAP are plain copies without fit. info = {n = accepted, interp =
-- interpolated or faded, looked = points looked up now, lookups, rejected}.
function M.centre(pts, surfaceAt, opts)
  local info = {n = 0, interp = 0, looked = 0, lookups = 0, rejected = 0}
  if type(pts) ~= "table" or type(surfaceAt) ~= "function" or #pts < 1 then return pts, info end
  opts = type(opts) == "table" and opts or {}
  local n = #pts
  local budget = finite(opts.budget) and opts.budget or huge
  local from, to = opts.from or 1, opts.to or n
  local cache = type(opts.cache) == "table" and opts.cache or nil
  local cost = 2 * floor(M.RANGE / M.STEP + 0.5) + 2
  local memo, sec = {}, {}
  -- the corners' sections lie along the bisector; beside a sharp one (skip)
  -- none is measured; slope: a smooth road's offset per m beside the corner
  local bis, skip, slope = {}, {}, {}
  for i = 2, n - 1 do
    if pts[i].corner then
      local a, p, b = pts[i - 1], pts[i], pts[i + 1]
      local ax, ay, bx, by = p.x - a.x, p.y - a.y, b.x - p.x, b.y - p.y
      local la, lb = sqrt(ax * ax + ay * ay), sqrt(bx * bx + by * by)
      if la > 1e-6 and lb > 1e-6 then
        local tx, ty = ax / la + bx / lb, ay / la + by / lb
        if tx * tx + ty * ty > 1e-6 then bis[i] = {tx, ty} end
        local dot = (ax * bx + ay * by) / (la * lb)
        slope[i] = min(1, sqrt(max(0, 1 - dot) / max(1 + dot, 1e-6)))
        if dot <= M.CROSS then
          for d = -1, 1, 2 do
            local j = i + d
            while pts[j] and (pts[j].x - p.x) ^ 2 + (pts[j].y - p.y) ^ 2 < M.CROSS_GAP ^ 2 do
              skip[j] = not pts[j].corner
              j = j + d
            end
          end
        end
      end
    end
  end
  local prevX, prevY, prevI
  local known, spent = 0, false
  for i = 1, n do
    local p = pts[i]
    local c = cache and p.k and cache[p.k] or nil
    if not c then
      local a, b = pts[max(1, i - 1)], pts[min(n, i + 1)]
      local tx, ty = b.x - a.x, b.y - a.y
      if bis[i] then tx, ty = bis[i][1], bis[i][2] end
      local tl = sqrt(tx * tx + ty * ty)
      local ex, ey = 0, 0
      if tl > 1e-6 then ex, ey = -ty / tl, tx / tl end
      if i >= from and i <= to and not spent and not skip[i] and tl > 1e-6 then
        if info.lookups + cost > budget then
          spent = true
        else
          if prevI and i - prevI > M.GAP then prevX, prevY = nil, nil end
          c = measure(p, ex, ey, prevX, prevY, surfaceAt, memo, info)
          info.looked = info.looked + 1
          if c and cache and p.k then cache[p.k] = c end
        end
      end
      c = c or {ex = ex, ey = ey}
    end
    sec[i] = c
    if c.off then
      known = known + 1
      prevX, prevY, prevI = p.x + c.off * c.ex, p.y + c.off * c.ey, i
    end
  end
  if known == 0 then
    info.rejected = info.looked
    return pts, info
  end

  -- the median of 3 and the step test
  local function med(i, key)
    local v = sec[i][key]
    local a, b = sec[i - 1] and sec[i - 1][key], sec[i + 1] and sec[i + 1][key]
    if not (a and b) or (slope[i] and key == "off") then return v end -- (the offset has its extreme at a corner)
    return median3(a, v, b)
  end
  local off, hw = {}, {}
  for i = 1, n do
    if sec[i].off then
      local o = med(i, "off")
      local ok = true
      if i > 1 and sec[i - 1].off then
        local a, b = pts[i - 1], pts[i]
        local d = sqrt((b.x - a.x) ^ 2 + (b.y - a.y) ^ 2)
        ok = abs(o - med(i - 1, "off")) <= max(M.JUMP_MIN, (M.JUMP + max(slope[i - 1] or 0, slope[i] or 0)) * d)
      end
      if ok then off[i], hw[i] = o, med(i, "hw") end
    end
  end
  local out = {}
  for i = 1, n do
    local p, c = pts[i], {}
    for key, v in pairs(p) do c[key] = v end
    local o, h = off[i], hw[i]
    if o then
      c.fit = "road"
      info.n = info.n + 1
    else
      local a, b
      for j = 1, M.GAP do
        if not a and off[i - j] then a = j end
        if not b and off[i + j] then b = j end
      end
      if a and b then
        local t = a / (a + b)
        o, h = off[i - a] + (off[i + b] - off[i - a]) * t, hw[i - a] + (hw[i + b] - hw[i - a]) * t
        c.fit = "interp"
      elseif a or b then
        local d, q = a or b, a and i - a or i + b
        o, h = off[q] * (1 - d / (M.GAP + 1)), d <= M.HW_GAP and hw[q] or nil
        c.fit = "fade"
      end
      if o then info.interp = info.interp + 1 end
    end
    if o then c.x, c.y, c.hw = p.x + o * sec[i].ex, p.y + o * sec[i].ey, h end
    out[i] = c
  end
  -- the corners: does the centred line turn there?
  local function beside(i, d)
    local j = i + d
    while out[j] and (out[j].x - out[i].x) ^ 2 + (out[j].y - out[i].y) ^ 2 < M.CORNER_GAP ^ 2 do j = j + d end
    return out[j]
  end
  local u, sharp = {}, {[0] = 0} -- u: the evenly spaced points; sharp: the corners kept up to i
  for i = 1, n do
    local c = out[i]
    if not c.corner or c.grid then u[#u + 1] = i end
    if c.corner and c.fit then
      local a, b = beside(i, -1), beside(i, 1)
      if a and b then
        local ax, ay, bx, by = c.x - a.x, c.y - a.y, b.x - c.x, b.y - c.y
        c.soft = ax * bx + ay * by > M.CORNER * sqrt((ax * ax + ay * ay) * (bx * bx + by * by)) or nil
      end
    end
    sharp[i] = sharp[i - 1] + (c.corner and not c.soft and 1 or 0)
  end
  -- the smoothing (Savitzky-Golay, 5 points, quadratic)
  local sx, sy = {}, {}
  for j = 3, #u - 2 do
    local a, b, c, d, e = out[u[j - 2]], out[u[j - 1]], out[u[j]], out[u[j + 1]], out[u[j + 2]]
    if a.fit and b.fit and c.fit and d.fit and e.fit and sharp[u[j + 2]] == sharp[u[j - 2] - 1] then
      for key, t in pairs({x = sx, y = sy}) do
        t[u[j]] = (17 * c[key] + 12 * (b[key] + d[key]) - 3 * (a[key] + e[key])) / 35
      end
    end
  end
  for i in pairs(sx) do out[i].x, out[i].y = sx[i], sy[i] end
  info.rejected = max(0, info.looked - info.n)
  return out, info
end

-- A sideways blend's length (m) for an offset of d m: a half cosine whose
-- bend stays under BLEND_K.
local function blendLen(d) return max(M.BLEND_MIN, pi * sqrt(d / (2 * M.BLEND_K))) end
local function half(s, len) return s >= len and 0 or 0.5 * (1 + cos(pi * s / len)) end

-- The run of Earth points out[info.first .. info.last] of a repaired route
-- (fearless/farroute repair: out, info) centred on the road, in place. at(s):
-- the polyline's point (farroute at); surfaceAt, opts.budget, opts.cache: as
-- in centre (nil surfaceAt: not centred). The sections lie on the
-- polyline's fixed grid and at its corners (opts.corners(lo, hi): their arc
-- lengths, farroute corners), some behind the run's start: the point at the car's
-- place lies on the same line in every window. Where the local route goes on
-- before or after the run, the run leaves it and comes back to it in a
-- smooth sideways blend. opts.old = {x, y}: the place beside the run's start
-- of the line the car drives now; a run starting on an uncentred line more
-- than opts.oldMin from it starts there and blends out (the car's own line
-- is the better guess of where the road is).
-- Returns the number of points centred, the sideways shift at the start (m,
-- 0: none) and centre's info.
function M.run(out, info, at, surfaceAt, opts)
  local i0, i1 = info.first, info.last
  if not (i0 and i1) then return 0, 0, nil end
  opts = type(opts) == "table" and opts or {}
  local s, g = info.s, M.GRID
  local s0, s1 = s[i0], s[i1]
  local k0, k1 = max(0, floor(s0 / g) - M.BEHIND), ceil(s1 / g) + 1
  local grid, from, to = {}, nil, nil
  local sTo = floor((s0 + M.LOOK) / g) * g
  local cor, c = opts.corners and opts.corners(k0 * g, k1 * g + M.CROSS_GAP) or {}, 1
  local function put(v, isGrid, corner)
    local x, y = at(v)
    if not x then return false end
    grid[#grid + 1] = {x = x, y = y, rx = x, ry = y, s = v, k = v / g, grid = isGrid, corner = corner}
    if isGrid and v <= s0 then from = #grid end
    if v <= sTo then to = #grid end
    return true
  end
  for k = k0, k1 do
    while cor[c] and cor[c] < k * g - 1e-3 do
      put(cor[c], nil, true)
      c = c + 1
    end
    local both = cor[c] and cor[c] <= k * g + 1e-3 or nil
    if not put(k * g, true, both) then break end
    if both then c = c + 1 end
  end
  for i = c, #cor do put(cor[i], nil, true) end -- (past the last grid section)
  local all, cinfo = M.centre(grid, surfaceAt, {budget = opts.budget, cache = opts.cache, from = from, to = to})
  -- the line's sections: without the soft corners and the grid beside a kept one
  local line, lastC = {}, -huge
  for _, q in ipairs(all) do
    if q.corner and not q.soft then
      while line[1] and not line[#line].corner and q.s - line[#line].s < M.CORNER_GAP do line[#line] = nil end
      line[#line + 1], lastC = q, q.s
    elseif q.grid and q.s - lastC >= M.CORNER_GAP then
      line[#line + 1] = q
    end
  end
  -- the line at arc length v: on the chord of its two sections (past the
  -- last one, the polyline's end, moved as that section)
  local li = 0 -- (v grows from call to call)
  local function lineAt(v)
    while line[li + 1] and line[li + 1].s <= v + 1e-5 do li = li + 1 end
    local a, b = line[li], line[li + 1]
    if not a then return at(v) end
    if v - a.s < 1e-5 then return a.x, a.y, a.hw, a.fit end
    if not b then
      local x, y = at(v)
      return x + a.x - a.rx, y + a.y - a.ry, a.hw, a.fit
    end
    local t = (v - a.s) / (b.s - a.s)
    local hw = a.hw and b.hw and a.hw + (b.hw - a.hw) * t or nil
    return a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, hw, a.fit == b.fit and a.fit or a.fit and b.fit and "interp" or nil
  end
  local n = 0
  for i = i0, i1 do
    local p = out[i]
    p.x, p.y, p.hw, p.fit = lineAt(s[i])
    if p.fit then n = n + 1 end
  end
  -- q's offset across the run at its point i, the next one j
  local function across(q, i, j)
    local p, r = out[i], out[j]
    if not (q and p and r) then return 0, 0, 0 end
    local tx, ty = r.x - p.x, r.y - p.y
    local l = sqrt(tx * tx + ty * ty)
    if l < 1e-6 then return 0, 0, 0 end
    local nx, ny = -ty / l, tx / l
    local d = (q.x - p.x) * nx + (q.y - p.y) * ny
    return d * nx, d * ny, abs(d)
  end
  local ax, ay, ad, shift = 0, 0, 0, 0
  if i0 > 1 then
    ax, ay, ad = across(out[i0 - 1], i0, i0 + 1)
  elseif opts.old and (out[1].fit == nil or out[1].fit == "fade") then
    ax, ay, ad = across(opts.old, i0, i0 + 1)
    if ad > (opts.oldMin or 0) then shift = ad else ax, ay, ad = 0, 0, 0 end
  end
  local bx, by, bd = 0, 0, 0
  if out[i1 + 1] and i1 > i0 then bx, by, bd = across(out[i1 + 1], i1, i1 - 1) end
  local run = max(s1 - s0, 1)
  local la, lb = min(blendLen(ad), run), min(blendLen(bd), run)
  for i = i0, i1 do
    local wa, wb = half(s[i] - s0, la), half(s1 - s[i], lb)
    out[i].x, out[i].y = out[i].x + ax * wa + bx * wb, out[i].y + ay * wa + by * wb
  end
  return n, shift, cinfo
end

-- The heights of the run out[i0 .. i1] from the terrain (heightAt(x, y) -> z,
-- nil or 0: none), in place. The road lies on the terrain where its surface
-- was measured, and on an unpaved line; between measured points (a bridge)
-- or where the height leaves the last one too steeply it is interpolated.
-- z0: the height at the run's start (the car's road). Past the last known
-- height z = 0 (missing: fearless/snap heights goes on at the grade).
function M.heights(out, i0, i1, heightAt, z0)
  local lastZ, lastS, lastI = finite(z0) and z0 or nil, 0, i0 - 1
  local s, acc = {[i0 - 1] = 0}, 0
  for i = i0, i1 + 1 do
    local p = out[i]
    if not p then break end
    if i > 1 and out[i - 1] then acc = acc + sqrt((p.x - out[i - 1].x) ^ 2 + (p.y - out[i - 1].y) ^ 2) end
    s[i] = acc
    local z
    if i > i1 then
      z = p.z -- (the local route's own height where it goes on)
      if not finite(z) or abs(z) < 1e-3 then z = nil end
    else
      p.z = 0
      if p.fit ~= "interp" then z = heightAt(p.x, p.y) end
      if not finite(z) or abs(z) < 1e-3 or (lastZ and abs(z - lastZ) > M.Z_SLACK + M.Z_GRADE * (acc - lastS)) then z = nil end
    end
    if z then
      if i <= i1 then p.z = z end
      for j = lastI + 1, i - 1 do
        local t = acc > lastS and (s[j] - lastS) / (acc - lastS) or 1
        out[j].z = lastZ and lastZ + (z - lastZ) * t or z
      end
      lastZ, lastS, lastI = z, acc, i
    end
  end
end

return M
