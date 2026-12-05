-- fearless/matext: the material extent beyond a road's given width (L3a-2,
-- docs/learning-plan.md 3 L3). On terrain the wheels' surface is the
-- terrain material's groundmodel (a decal road has no collision of its
-- own), so ground beyond the given edge that carries the route point's own
-- groundmodel grips as the road does; a mesh (a MeshRoad, a bridge, a
-- static object) above the terrain has its own surface and is unknown.
-- GE (fearless/main) looks the groundmodels up per window point and sends
-- each side's extent as STEPs beyond hw (pack); the car (unpack) keeps it
-- as p.mxL, p.mxR, and fearless/edge surveys a flat extent beyond the
-- given width only out to it. Pure: the lookups come in as functions
-- (tests give fakes).
local M = {}

local floor, max, min, sqrt, huge, abs = math.floor, math.max, math.min, math.sqrt, math.huge, math.abs

-- m between the lookups outward from hw
M.STEP = 0.5
-- m beyond hw at most (fearless/line EXT_MAX: the widening's own most)
M.EXT_MAX = 3.0
-- the most STEPs beyond hw (hw's own lookup is step 0)
M.N = floor(M.EXT_MAX / M.STEP + 1e-9)
-- m: the static surface within this of the terrain's height is the
-- terrain (GE's onTerrain; a mesh lies higher)
M.ON_DZ = 0.15
-- m: a route point whose height is further than this from the terrain's
-- is not on the terrain (a bridge deck, a MeshRoad over a valley)
M.CENTRE_DZ = 1.0
-- m above the route's height where the static surface's search starts (a
-- mesh above the route is not the road's surface)
M.START_DZ = 1.5
-- m: the most cross-sections' spacing along a segment (both ends included):
-- the car takes a point pair's min between them, so every stretch between
-- two points is measured
M.SECTION = 2.5
-- fearless/line HW_MAX: a point at it or wider gets none (the line never
-- widens there)
M.HW_MAX = 6
-- groundmodel names the stats keep
M.GM_NAMES = 3

local function finite(x) return type(x) == "number" and x == x and x ~= huge and x ~= -huge end

local function given(p) return finite(p.hw) and p.hw > 0 and p.hwGiven ~= false end

-- hw as the wire carries it (fearless/main ptsLiteral "%.1f"): the car adds
-- its k x STEP to exactly this
function M.wireHw(hw) return tonumber(string.format("%.1f", hw)) end

-- The steps (0..N) of the unbroken run outward from hw along (nx, ny) off
-- the route point (x, y, z) whose groundmodel is gm and whose static
-- surface is the terrain: hw + STEP * steps is its last point; nil when
-- hw's own point fails. materialAt(x, y, z) -> groundmodel (false: an
-- unknown one, a break; nil: no terrain); onTerrain(x, y, z, centre) ->
-- true where no mesh lies above the terrain.
function M.sideSteps(x, y, z, nx, ny, hw, gm, materialAt, onTerrain)
  local k = nil
  for j = 0, M.N do
    local d = hw + j * M.STEP
    local px, py = x + d * nx, y + d * ny
    local g = materialAt(px, py, z)
    if not g or g ~= gm or not onTerrain(px, py, z, false) then break end
    k = j
  end
  return k
end

-- onTerrain for windowExtents from heightAt(x, y) -> the terrain's height
-- and surfaceBelow(x, y, z) -> the static surface's height below z: the
-- surface searched from the route's height + START_DZ is the terrain's
-- within ON_DZ, and a centre (the route itself) lies within CENTRE_DZ of
-- the terrain (else a bridge deck over it).
function M.onTerrainWith(heightAt, surfaceBelow)
  return function(x, y, z, centre)
    local th = heightAt(x, y)
    if not finite(th) or not finite(z) then return false end
    if centre and abs(z - th) > M.CENTRE_DZ then return false end
    local sh = surfaceBelow(x, y, z + M.START_DZ)
    return finite(sh) and abs(sh - th) <= M.ON_DZ
  end
end

-- One cross-section's extents (m from the route, magnitudes; -1: none) at
-- (x, y, z) along the unit normal (rx, ry) to the right, from h0 out to
-- cap: the centre's own groundmodel on the terrain, then per side the last
-- lateral of the unbroken run (lookups every STEP from h0, and at cap).
-- Also the centre's groundmodel (nil: no terrain or unknown) and whether
-- the centre is on the terrain. st.lookups counts the groundmodel lookups.
local function section(x, y, z, rx, ry, h0, cap, materialAt, onTerrain, st)
  local gm = materialAt(x, y, z)
  st.lookups = st.lookups + 1
  if not gm then return -1, -1, nil, false end
  if not onTerrain(x, y, z, true) then return -1, -1, gm, false end
  local out = {}
  for s = -1, 1, 2 do
    local e, d = -1, h0
    while true do
      local px, py = x + s * d * rx, y + s * d * ry
      local g = materialAt(px, py, z)
      st.lookups = st.lookups + 1
      if not g or g ~= gm or not onTerrain(px, py, z, false) then break end
      e = d
      if d >= cap then break end
      d = min(d + M.STEP, cap)
    end
    out[s] = e
  end
  return out[-1], out[1], gm, true
end

-- m along the window from its start that gets extents: beyond the car's
-- outer survey reach (fearless/edge looks ~100 m ahead, a window is resent
-- every 0.5 s and 50 m), and the next windows measure it when it comes
-- within (the cache keeps the rest)
M.RANGE = 300
-- groundmodel lookups a window at most (newKeys cost them; the points past
-- the cut get none this window and are measured in the next ones)
M.BUDGET = 3000
-- the cache's most entries (beyond: dropped whole)
M.CACHE_MAX = 5000

-- a wire hw a point measures from (nil: none: no given width or HW_MAX)
local function measHw(p)
  if not (given(p) and finite(p.x) and finite(p.y)) then return nil end
  local h = M.wireHw(p.hw)
  return h < M.HW_MAX and h or nil
end

local function r2(v) return floor(v * 100 + 0.5) end

-- a cross-section direction (x, y) in whole degrees for a cache key: two
-- windows' points within the same 1 cm cells can still face other ways
-- (a short segment), and the extents depend on the normal
local function degOf(x, y) return string.format("%d", floor(math.deg(math.atan2(y, x)) + 0.5) % 360) end

-- a point's cache key: its place (the height too: a route over another
-- one) and wire hw
local function keyOf(p, h)
  return string.format("%d,%d,%d,%s", r2(p.x), r2(p.y), r2(finite(p.z) and p.z or 0), h and string.format("%.1f", h) or "-")
end

-- A new cache for windowExtents' opts.cache (one per run: GE clears it at a
-- run's start and a map's load).
function M.newCache() return {n = 0, seg = {}, bis = {}} end

local function put(cache, tbl, k, v)
  if cache.n >= M.CACHE_MAX then
    cache.n, cache.seg, cache.bis = 0, {}, {}
    tbl = tbl == "seg" and cache.seg or cache.bis
  else
    tbl = cache[tbl]
  end
  tbl[k] = v
  cache.n = cache.n + 1
end

-- Per point of pts ({x, y, z, hw, hwGiven}) with a given width under
-- HW_MAX within RANGE m along the window from pts[1]: p.mxL, p.mxR (m from
-- the point, magnitudes; nil = none) = wireHw(hw) + STEP x k, k the whole
-- STEPs (0..N) that the min of every cross-section touching the point
-- covers: along both adjacent segments every <= SECTION m (both ends, each
-- with its segment's right normal (ty, -tx)) and at the point along the
-- bisector of the two. A segment's cross-sections run from the lesser of
-- its two hw outward (early exit at the first break) and need their own
-- centre's groundmodel on the terrain; so the car's min of a point pair is
-- backed by the measurements between them. opts (optional): cache
-- (newCache: a segment's and a bisector's result by its points' place
-- (x, y, z, 1 cm), hw, the normal's direction (1 deg) and, for a segment,
-- its cross-section count, reused across a run's windows), range (m, default RANGE), budget
-- (lookups, default BUDGET: the points from the first one that would need
-- more get none, st.cut of them). Returns the points with an extent and
-- stats {pts, given, on, mesh, gms, sides, beyond, lookups, cached, cut}.
function M.windowExtents(pts, materialAt, onTerrain, opts)
  opts = opts or {}
  local st = {pts = 0, given = 0, on = 0, mesh = 0, gms = {}, sides = 0, beyond = 0, lookups = 0, cached = 0, cut = 0}
  if type(pts) ~= "table" then return 0, st end
  local n = #pts
  st.pts = n
  for i = 1, n do pts[i].mxL, pts[i].mxR = nil, nil end
  if type(materialAt) ~= "function" or type(onTerrain) ~= "function" or n < 2 then return 0, st end
  local cache = opts.cache or M.newCache()
  local range, budget = opts.range or M.RANGE, opts.budget or M.BUDGET
  local seen = {}
  local function note(gm, on)
    if on then st.on = st.on + 1 elseif gm then st.mesh = st.mesh + 1 end
    if type(gm) == "string" and not seen[gm] and #st.gms < M.GM_NAMES then
      seen[gm] = true
      st.gms[#st.gms + 1] = gm
    end
  end
  local function zOf(p) return finite(p.z) and p.z or 0 end
  local hw, key = {}, {}
  for i = 1, n do
    hw[i] = measHw(pts[i])
    key[i] = (finite(pts[i].x) and finite(pts[i].y)) and keyOf(pts[i], hw[i]) or nil
  end
  local function tangent(i)
    local a, b = pts[i], pts[i + 1]
    if not (key[i] and key[i + 1]) then return nil end
    local tx, ty = b.x - a.x, b.y - a.y
    local len = sqrt(tx * tx + ty * ty)
    if len <= 1e-6 then return nil end
    return tx / len, ty / len, len
  end
  -- segment i's result {l, r, gm0, on0, gm1, on1} (nil: unmeasurable),
  -- from the cache or measured; false: over the budget
  local segs = {}
  local function seg(i)
    if segs[i] ~= nil then return segs[i] end
    local tx, ty, len = tangent(i)
    local h0 = min(hw[i] or huge, hw[i + 1] or huge)
    if not tx or h0 == huge then
      segs[i] = {l = -1, r = -1}
      return segs[i]
    end
    local k = key[i] .. ">" .. key[i + 1] .. "@" .. degOf(tx, ty) .. "#" .. math.ceil(len / M.SECTION - 1e-9)
    local c = cache.seg[k]
    if c then
      st.cached = st.cached + 1
      segs[i] = c
      return c
    end
    if st.lookups >= budget then return false end
    local a, b = pts[i], pts[i + 1]
    local cap = max(hw[i] or -huge, hw[i + 1] or -huge) + M.EXT_MAX
    local m = math.ceil(len / M.SECTION - 1e-9)
    local za, zb = zOf(a), zOf(b)
    local res = {l = huge, r = huge}
    for q = 0, m do
      local f = q / m
      local l, r, gm, on = section(a.x + f * (b.x - a.x), a.y + f * (b.y - a.y), za + f * (zb - za), ty, -tx, h0, cap,
        materialAt, onTerrain, st)
      res.l, res.r = min(res.l, l), min(res.r, r)
      if q == 0 then res.gm0, res.on0 = gm, on end
      if q == m then res.gm1, res.on1 = gm, on end
    end
    put(cache, "seg", k, res)
    segs[i] = res
    return res
  end
  -- the bisector's {l, r} at inner point i, as seg
  local function bis(i)
    local t1x, t1y = tangent(i - 1)
    local t2x, t2y = tangent(i)
    if not (t1x and t2x) then return {l = -1, r = -1} end
    local bx, by = t1x + t2x, t1y + t2y
    local len = sqrt(bx * bx + by * by)
    local k = key[i - 1] .. ">" .. key[i] .. ">" .. key[i + 1] .. "@" .. (len > 1e-6 and degOf(bx, by) or "-")
    local c = cache.bis[k]
    if c then
      st.cached = st.cached + 1
      return c
    end
    if st.lookups >= budget then return false end
    local res = {l = -1, r = -1}
    if len > 1e-6 then
      local p = pts[i]
      res.l, res.r = section(p.x, p.y, zOf(p), by / len, -bx / len, hw[i], hw[i] + M.EXT_MAX, materialAt, onTerrain, st)
    end
    put(cache, "bis", k, res)
    return res
  end
  local cnt, s = 0, 0
  for i = 1, n do
    if i > 1 and key[i] and key[i - 1] then
      s = s + sqrt((pts[i].x - pts[i - 1].x) ^ 2 + (pts[i].y - pts[i - 1].y) ^ 2)
    end
    if s > range then break end
    if hw[i] then
      st.given = st.given + 1
      local a, b, c = nil, nil, nil -- false: over the budget
      if i > 1 then a = seg(i - 1) end
      if i < n and a ~= false then b = seg(i) end
      if i > 1 and i < n and a ~= false and b ~= false then c = bis(i) end
      if a == false or b == false or c == false then
        for j = i, n do
          if hw[j] then st.cut = st.cut + 1 end
        end
        st.given = st.given - 1
        break
      end
      local own = b or a
      if own then
        if b then note(b.gm0, b.on0) else note(a.gm1, a.on1) end
      end
      local eL, eR = huge, huge
      for _, x in ipairs({a or false, b or false, c or false}) do
        if x then eL, eR = min(eL, x.l), min(eR, x.r) end
      end
      local p, h = pts[i], hw[i]
      local function ext(e)
        if not (finite(e) and e >= h - 1e-9) then return nil end
        local k = min(M.N, floor((e - h) / M.STEP + 1e-9))
        if k > 0 then
          st.sides = st.sides + 1
          st.beyond = max(st.beyond, k * M.STEP)
        end
        return h + k * M.STEP
      end
      p.mxL, p.mxR = ext(eL), ext(eR)
      if p.mxL or p.mxR then cnt = cnt + 1 end
    end
  end
  return cnt, st
end

-- windowExtents under pcall: a failure mid-window leaves no point with an
-- extent (no partial mx goes to the car). Returns the count (0 on a
-- failure), the stats and the error (nil: none).
function M.safeExtents(pts, materialAt, onTerrain, opts)
  local okCall, n, st = pcall(M.windowExtents, pts, materialAt, onTerrain, opts)
  if okCall then return n, st, nil end
  if type(pts) == "table" then
    for _, p in ipairs(pts) do
      if type(p) == "table" then p.mxL, p.mxR = nil, nil end
    end
  end
  return 0, {pts = type(pts) == "table" and #pts or 0, err = tostring(n)}, n
end

-- a side's steps beyond the wire's hw (-1 = none)
local function stepsOf(p, mx)
  if not (finite(mx) and given(p)) then return -1 end
  return max(0, min(M.N, floor((mx - M.wireHw(p.hw)) / M.STEP + 1e-6)))
end

-- The points' extents for the car command as runs {n1, kL1, kR1, n2, ...}
-- (n points in a row with the same steps beyond their hw; -1 = none): a
-- road's material runs long, and a pair of numbers a point would take
-- ~4.8 kB of a 600-point command's 24 kB. nil when no point has one.
function M.pack(pts)
  if type(pts) ~= "table" then return nil end
  local runs, any, lastL, lastR = {}, false, nil, nil
  for _, p in ipairs(pts) do
    local kL, kR = stepsOf(p, p.mxL), stepsOf(p, p.mxR)
    if kL >= 0 or kR >= 0 then any = true end
    if #runs > 0 and kL == lastL and kR == lastR then
      runs[#runs - 2] = runs[#runs - 2] + 1
    else
      runs[#runs + 1], runs[#runs + 2], runs[#runs + 3] = 1, kL, kR
    end
    lastL, lastR = kL, kR
  end
  return any and runs or nil
end

-- pack's runs as a Lua literal ("nil" without any)
function M.literal(pts)
  local runs = M.pack(pts)
  if not runs then return "nil" end
  local parts = {}
  for i, v in ipairs(runs) do parts[i] = string.format("%d", v) end
  return "{" .. table.concat(parts, ",") .. "}"
end

local function int(v, lo, hi) return finite(v) and v == floor(v) and v >= lo and v <= hi end

-- Sets p.mxL, p.mxR on the points pts from pack's runs where the point's
-- width is given (p.hw as decoded: the wire's) and returns pts. nil runs
-- (an older GE) or bad ones (a count or step not an integer in range, the
-- runs' total not the point count) set none and return nil: the whole
-- mats is rejected.
function M.unpack(pts, runs)
  if type(pts) ~= "table" then return pts end
  -- a missing or rejected mats never leaves an earlier window's extents
  for _, p in ipairs(pts) do if type(p) == "table" then p.mxL, p.mxR = nil, nil end end
  if type(runs) ~= "table" then return nil end
  local nr, total = #runs, 0
  if nr == 0 or nr % 3 ~= 0 then return nil end
  for r = 1, nr, 3 do
    if not (int(runs[r], 1, #pts) and int(runs[r + 1], -1, M.N) and int(runs[r + 2], -1, M.N)) then return nil end
    total = total + runs[r]
  end
  if total ~= #pts then return nil end
  local i = 1
  for r = 1, nr, 3 do
    local n, kL, kR = runs[r], runs[r + 1], runs[r + 2]
    for _ = 1, n do
      local p = pts[i]
      if type(p) == "table" and given(p) then
        p.mxL = kL >= 0 and p.hw + kL * M.STEP or nil
        p.mxR = kR >= 0 and p.hw + kR * M.STEP or nil
      end
      i = i + 1
    end
  end
  return pts
end

return M
