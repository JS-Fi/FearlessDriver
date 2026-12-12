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
-- (q136) groundmodels a flat shoulder beside the road may be of: loose ground whose lateral grip the pass planner
-- takes from the surface (fearless/shoulder kind "level"); never mud, sand, rock, ice or snow, nor an unknown one
M.SHOULDER_GM = {GRASS = true, GRASS2 = true, DIRT = true, DIRT_DUSTY = true, GRAVEL = true}

local carriageway -- (below)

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

-- The groundmodel name lookup of TerrainBlock tb (v3: the game's vec3):
-- f(x, y, z) -> name, false (unknown) or nil (off the terrain). Cached per
-- material index, for one window's lookups (Earth's indices may change).
function M.materialWith(tb, v3)
  local gms = {}
  return function(x, y, z)
    local idx = tb:getMaterialIdxWs(v3(x, y, z))
    if type(idx) ~= "number" or idx < 0 then return nil end
    local gm = gms[idx]
    if gm == nil then
      local mtl = tb:getMaterial(idx)
      gm = mtl and mtl.getGroundmodelName and mtl:getGroundmodelName() or nil
      if type(gm) ~= "string" or gm == "" then gm = mtl and mtl.getInternalName and mtl:getInternalName() or nil end
      if type(gm) ~= "string" or gm == "" then gm = tb:getMaterialName(idx) end
      if type(gm) ~= "string" or gm == "" then gm = false end
      gms[idx] = gm
    end
    return gm
  end
end

-- One cross-section's extents (m from the route, magnitudes; -1: none) at
-- (x, y, z) along the unit normal (rx, ry) to the right, from h0 out to
-- cap: the centre's own groundmodel on the terrain, then per side the last
-- lateral of the unbroken run (lookups every STEP from h0, and at cap).
-- Also the centre's groundmodel (nil: no terrain or unknown) and whether
-- the centre is on the terrain, and per side whether the run reached cap
-- the surface goes on). st.lookups counts the groundmodel lookups.
-- (q136) Also per side the last lateral of the shoulder run (sl, sr): the unbroken run outward from h0 where each
-- lookup is the centre's own groundmodel or a SHOULDER_GM one (>= the own run's), at most to cap. The lookups after
-- the own run's end are the shoulder's alone (st.slookups, M.BUDGET_SHOULDER): the own run's lookups, and so its
-- extents, are exactly those of a window without the shoulder; when the shoulder budget is spent the run stops
-- (st.scut: the section's shoulder is a lower bound; the ninth result says which sides were cut, resumeShoulder
-- continues them later, the own run's part is cached as measured).
local function section(x, y, z, rx, ry, h0, cap, materialAt, onTerrain, st)
  local gm = materialAt(x, y, z)
  st.lookups = st.lookups + 1
  if not gm then return -1, -1, nil, false end
  if not onTerrain(x, y, z, true) then return -1, -1, gm, false end
  local out = {}
  local sh, cut = {}, nil
  for s = -1, 1, 2 do
    local e, x2, d, own = -1, -1, h0, true
    while true do
      if not own and st.slookups >= st.sbudget then
        st.scut = true
        cut = cut or {}
        cut[s] = true
        break
      end
      local px, py = x + s * d * rx, y + s * d * ry
      local g = materialAt(px, py, z)
      if own then st.lookups = st.lookups + 1 else st.slookups = st.slookups + 1 end
      if not g or not onTerrain(px, py, z, false) then break end
      if own and g == gm then e = d else own = false end
      if not (g == gm or M.SHOULDER_GM[g]) then break end
      x2 = d
      if d >= cap then break end
      d = min(d + M.STEP, cap)
    end
    out[s], sh[s] = e, x2
  end
  return out[-1], out[1], gm, true, out[-1] >= cap, out[1] >= cap, sh[-1], sh[1], cut
end

-- (q136) The shoulder runs a spent shoulder budget cut (sec: {x, y, z, gm, sl, sr, cutL, cutR}, the section's place,
-- its centre's groundmodel, the shoulder extents so far and the cut sides) go on from their last lateral, in the same
-- unbroken-run rule as section's after the own run: only the shoulder's lookups (st.slookups), never the own run's.
-- Returns whether a side is still cut.
local function resumeSide(sec, s, rx, ry, cap, materialAt, onTerrain, st)
  local key = s < 0 and "sl" or "sr"
  local x2 = sec[key]
  local d = min(x2 + M.STEP, cap)
  while x2 < cap do
    if st.slookups >= st.sbudget then return true end
    local px, py = sec.x + s * d * rx, sec.y + s * d * ry
    local g = materialAt(px, py, sec.z)
    st.slookups = st.slookups + 1
    if not g or not onTerrain(px, py, sec.z, false) then break end
    if not (g == sec.gm or M.SHOULDER_GM[g]) then break end
    x2 = d
    d = min(d + M.STEP, cap)
  end
  sec[key] = x2
  return false
end

local function resumeShoulder(res, rx, ry, cap, materialAt, onTerrain, st)
  local sl, sr, left = huge, huge, false
  for _, sec in ipairs(res.secs) do
    if sec.cutL then sec.cutL = resumeSide(sec, -1, rx, ry, cap, materialAt, onTerrain, st) end
    if sec.cutR then sec.cutR = resumeSide(sec, 1, rx, ry, cap, materialAt, onTerrain, st) end
    left = left or sec.cutL or sec.cutR
    sl, sr = min(sl, sec.sl), min(sr, sec.sr)
  end
  res.sl, res.sr = sl, sr
  if not left then res.secs = nil end
  return left
end

-- m along the window from its start that gets extents: beyond the car's
-- outer survey reach (fearless/edge looks ~100 m ahead, a window is resent
-- every 0.5 s and 50 m), and the next windows measure it when it comes
-- within (the cache keeps the rest)
M.RANGE = 300
-- (q115) on a known one-way road the range grows with the speed: the car's shoulder lasts as far as it is
-- known, so the unknown part beyond it must be rare (the owner takes the shoulder 110-150 m before the cars)
M.RANGE_WAY_T, M.RANGE_WAY_MAX = 8, 600
function M.wayRange(v)
  return max(M.RANGE, min(M.RANGE_WAY_MAX, M.RANGE_WAY_T * (finite(v) and v or 0)))
end
-- (q124c) and on any road the range grows with the speed to RANGE_MAX: the shoulder pass of the owner at 60-70 m/s
-- needs the paved proof 400 m ahead (fearless/edge REACH_MAX), the car's outer survey reaches that far
M.RANGE_T, M.RANGE_MAX = 8, 450
function M.rangeAt(v)
  return max(M.RANGE, min(M.RANGE_MAX, M.RANGE_T * (finite(v) and v or 0)))
end
-- groundmodel lookups a window at most (newKeys cost them; the points past
-- the cut get none this window and are measured in the next ones)
M.BUDGET = 3000
-- (q136) the shoulder's own lookups a window at most (beyond the own run's: section); spent, only the shoulder stops
M.BUDGET_SHOULDER = 3000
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

-- One-way carriageways (q113) --------------------------------------------------
-- On a known one-way road (lf >= 1, lb 0) the extents are also the room a
-- pass may use (p.way; the car's p.wl, p.wr). hw itself stays the map's: the
-- lanes, the own lane's place and the lines are laid out from it. EXT_MAX is
-- the most beyond the map's width on a side: a motorway's outer shoulder is
-- 3 m, a lane more than that is another road's.
-- Never the opposite carriageway (a median barrier would trap the car there):
--  * a place beside the road counts only while the own centre line is the
--    map's nearest one: at most half way to any other road's;
--  * on the median side (left, rhd: right) it counts only where the surface
--    ends by itself before that: asphalt that goes on may be the opposite
--    carriageway's, the map keeps its width there.

-- m along the road between the map lookups
M.WAY_STEP = 10
-- m: the route lies within this of the map's centre line (else no room), and
-- a bend's inside may be this much nearer to it
M.WAY_TOL = 0.3
-- m each way along the road: the least extent counts (a gore, a joining lane)
M.WAY_SMOOTH = 30

local function oneWay(p) return p ~= nil and finite(p.lf) and p.lf >= 1 and p.lb == 0 end

local function isPaved(gm)
  if type(gm) ~= "string" then return false end
  local l = gm:lower()
  return l:find("asphalt", 1, true) ~= nil or l:find("concrete", 1, true) ~= nil
end

-- The extents that the map's centre lines leave of mL, mR (the most measured
-- on the segment a -> b, nil: none) at every lookup along it; 0: none.
-- closest(x, y, z, r) -> the distance to the nearest centre line within r m.
-- A place q m out is the own road's when the place WAY_TOL farther out has no
-- centre line within q: q + half of WAY_TOL is then at most half way (the
-- route itself may lie WAY_TOL off the own centre line).
local function nearestOwn(a, b, h0, mL, mR, closest, st)
  local dx, dy, za, zb = b.x - a.x, b.y - a.y, finite(a.z) and a.z or 0, finite(b.z) and b.z or 0
  local len = sqrt(dx * dx + dy * dy)
  if len <= 1e-6 or not closest then return 0, 0 end
  local function dist(x, y, z, r)
    st.roads = st.roads + 1
    local d = closest(x, y, z, r)
    return finite(d) and d or nil
  end
  local lim = {[-1] = mL or 0, [1] = mR or 0}
  local m = math.ceil(len / M.WAY_STEP)
  for j = 0, m do
    if lim[-1] <= h0 and lim[1] <= h0 then break end
    local x, y, z = a.x + dx * j / m, a.y + dy * j / m, za + (zb - za) * j / m
    local d0 = dist(x, y, z, 1)
    if not d0 or d0 > M.WAY_TOL then return 0, 0 end
    for s = -1, 1, 2 do
      while lim[s] > h0 do
        local o = s * (lim[s] + M.WAY_TOL) / len
        local d = dist(x + o * dy, y - o * dx, z, lim[s] + 1)
        if d and d >= lim[s] then break end
        lim[s] = lim[s] - M.STEP
      end
    end
  end
  return lim[-1] > h0 and lim[-1] or 0, lim[1] > h0 and lim[1] or 0
end

-- Limits the extents of the one-way points way[i] = {full (the surface goes
-- on past the cap: [-1] left, [1] right), gm} of pts and marks the paved ones
-- p.way. opts: closest, rhd, roads = {seg = {}, n} (the map lookups' results,
-- the caller drops them with the map's nodes). st: way (points), wayL, wayR
-- (m beyond hw at the first of them), roads (map lookups).
function carriageway(pts, way, opts, st)
  local cache = opts.roads or {seg = {}, n = 0}
  local median = opts.rhd == true and 1 or -1
  local KEY = {[-1] = "mxL", [1] = "mxR"}
  st.way, st.roads = 0, 0
  local raw = {}
  for i in pairs(way) do raw[i] = {[-1] = pts[i].mxL, [1] = pts[i].mxR} end
  -- segment i's limits from the measured extents of its points
  local function seg(i)
    local a, b, ra, rb = pts[i], pts[i + 1], raw[i], raw[i + 1]
    local function most(s)
      local x, y = ra and ra[s], rb and rb[s]
      return x and y and max(x, y) or x or y
    end
    local h0 = min(ra and M.wireHw(a.hw) or huge, rb and M.wireHw(b.hw) or huge)
    local mL, mR = most(-1), most(1)
    local k = string.format("%s>%s:%.1f,%.1f,%.1f", keyOf(a), keyOf(b), h0, mL or 0, mR or 0)
    local c = cache.seg[k]
    if not c then
      c = {}
      c[-1], c[1] = nearestOwn(a, b, h0, mL, mR, opts.closest, st)
      if cache.n >= M.CACHE_MAX then cache.seg, cache.n = {}, 0 end
      cache.seg[k], cache.n = c, cache.n + 1
    end
    return c
  end
  local at, s = {}, 0
  for i = 1, #pts do
    local p, w = pts[i], way[i]
    if i > 1 and finite(p.x) and finite(pts[i - 1].x) then
      s = s + sqrt((p.x - pts[i - 1].x) ^ 2 + (p.y - pts[i - 1].y) ^ 2)
    end
    if w then
      local h, segs = M.wireHw(p.hw), {}
      if pts[i + 1] then segs[1] = seg(i) end
      if oneWay(pts[i - 1]) then segs[#segs + 1] = seg(i - 1) end
      for d = -1, 1, 2 do
        local mx = p[KEY[d]]
        if mx and mx > h then
          local e = #segs > 0 and mx or h
          for _, c in ipairs(segs) do e = min(e, c[d]) end
          if d == median and (w.full[d] or e < mx) then e = h end
          p[KEY[d]] = h + M.STEP * max(0, floor((e - h) / M.STEP + 1e-6))
        end
      end
      if isPaved(w.gm) and (i == 1 or oneWay(pts[i - 1])) then at[#at + 1] = {p = p, s = s, h = h} end
    end
  end
  -- the least extra within WAY_SMOOTH (a side without any: 0)
  local ex = {}
  for j, q in ipairs(at) do ex[j] = {[-1] = (q.p.mxL or q.h) - q.h, [1] = (q.p.mxR or q.h) - q.h} end
  for j, q in ipairs(at) do
    for d = -1, 1, 2 do
      local e = ex[j][d]
      local k = j - 1
      while at[k] and q.s - at[k].s <= M.WAY_SMOOTH do e, k = min(e, ex[k][d]), k - 1 end
      k = j + 1
      while at[k] and at[k].s - q.s <= M.WAY_SMOOTH do e, k = min(e, ex[k][d]), k + 1 end
      if q.p[KEY[d]] then q.p[KEY[d]] = q.h + e end
      if j == 1 then st[d < 0 and "wayL" or "wayR"] = e end
    end
    q.p.way = true
    st.way = st.way + 1
  end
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
-- more get none, st.cut of them), rangeWay (m: the range of a known one-way road's points, M.wayRange),
-- closest, rhd, roads (carriageway: the points of a known one-way road). Returns the points with an extent and
-- stats {pts, given, on, mesh, gms, sides, beyond, lookups, cached, cut}.
function M.windowExtents(pts, materialAt, onTerrain, opts)
  opts = opts or {}
  local st = {pts = 0, given = 0, on = 0, mesh = 0, gms = {}, sides = 0, beyond = 0, lookups = 0, cached = 0, cut = 0,
    slookups = 0, sbudget = opts.budgetShoulder or M.BUDGET_SHOULDER}
  if type(pts) ~= "table" then return 0, st end
  local n = #pts
  st.pts = n
  for i = 1, n do pts[i].mxL, pts[i].mxR, pts[i].way, pts[i].sxL, pts[i].sxR = nil, nil, nil, nil, nil end
  if type(materialAt) ~= "function" or type(onTerrain) ~= "function" or n < 2 then return 0, st end
  local cache = opts.cache or M.newCache()
  local range, budget = opts.range or M.RANGE, opts.budget or M.BUDGET
  local rangeWay = max(range, opts.rangeWay or range) -- (a known one-way road's points: M.wayRange)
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
      -- (q136) a section whose shoulder a spent budget cut: the shoulder goes on, the own run's part stands
      if c.secs then
        resumeShoulder(c, ty, -tx, max(hw[i] or -huge, hw[i + 1] or -huge) + M.EXT_MAX, materialAt, onTerrain, st)
      end
      segs[i] = c
      return c
    end
    if st.lookups >= budget then return false end
    local a, b = pts[i], pts[i + 1]
    local cap = max(hw[i] or -huge, hw[i + 1] or -huge) + M.EXT_MAX
    local m = math.ceil(len / M.SECTION - 1e-9)
    local za, zb = zOf(a), zOf(b)
    local res = {l = huge, r = huge, sl = huge, sr = huge}
    st.scut = false
    local secs = {}
    for q = 0, m do
      local f = q / m
      local sx, sy, sz = a.x + f * (b.x - a.x), a.y + f * (b.y - a.y), za + f * (zb - za)
      local l, r, gm, on, fl, fr, sl, sr, cut = section(sx, sy, sz, ty, -tx, h0, cap, materialAt, onTerrain, st)
      res.l, res.r = min(res.l, l), min(res.r, r)
      res.sl, res.sr = min(res.sl, sl or -1), min(res.sr, sr or -1)
      secs[#secs + 1] = {x = sx, y = sy, z = sz, gm = gm, sl = sl or -1, sr = sr or -1, cutL = cut and cut[-1] or nil,
        cutR = cut and cut[1] or nil}
      res.fl, res.fr = res.fl or fl, res.fr or fr
      if q == 0 then res.gm0, res.on0 = gm, on end
      if q == m then res.gm1, res.on1 = gm, on end
    end
    -- (q136) a shoulder cut by its own budget is kept with its cut sections: the own run's part is as measured, the
    -- next window goes on with the shoulder alone (resumeShoulder)
    if st.scut then res.secs = secs end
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
      if c.secs then resumeShoulder(c, by / len, -bx / len, hw[i] + M.EXT_MAX, materialAt, onTerrain, st) end
      return c
    end
    if st.lookups >= budget then return false end
    local res = {l = -1, r = -1}
    st.scut = false
    if len > 1e-6 then
      local p = pts[i]
      local l, r, gm, _, fl, fr, sl, sr, cut = section(p.x, p.y, zOf(p), by / len, -bx / len, hw[i], hw[i] + M.EXT_MAX,
        materialAt, onTerrain, st)
      res.l, res.r, res.fl, res.fr, res.sl, res.sr = l, r, fl, fr, sl or -1, sr or -1
      if cut then
        res.secs = {{x = p.x, y = p.y, z = zOf(p), gm = gm, sl = res.sl, sr = res.sr, cutL = cut[-1], cutR = cut[1]}}
      end
    end
    put(cache, "bis", k, res)
    return res
  end
  local cnt, s, way = 0, 0, {}
  for i = 1, n do
    if i > 1 and key[i] and key[i - 1] then
      s = s + sqrt((pts[i].x - pts[i - 1].x) ^ 2 + (pts[i].y - pts[i - 1].y) ^ 2)
    end
    if s > rangeWay then break end
    if hw[i] and (s <= range or oneWay(pts[i])) then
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
      local eL, eR, full, sL, sR = huge, huge, {}, huge, huge
      for _, x in ipairs({a or false, b or false, c or false}) do
        if x then
          eL, eR = min(eL, x.l), min(eR, x.r)
          sL, sR = min(sL, x.sl or x.l), min(sR, x.sr or x.r)
          full[-1], full[1] = full[-1] or x.fl, full[1] or x.fr
        end
      end
      local p, h = pts[i], hw[i]
      if oneWay(p) then way[i] = {full = full, gm = own and (b and b.gm0 or a and a.gm1) or nil} end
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
      -- (q136) the shoulder run's extent, at least the own run's (no stats: they are mx's)
      local function ext2(e, m)
        if not (finite(e) and e >= h - 1e-9) then return m end
        local x = h + min(M.N, floor((e - h) / M.STEP + 1e-9)) * M.STEP
        return m and max(m, x) or x
      end
      p.sxL, p.sxR = ext2(sL, p.mxL), ext2(sR, p.mxR)
      if p.mxL or p.mxR then cnt = cnt + 1 end
    end
  end
  if next(way) then carriageway(pts, way, opts, st) end
  -- (q136) a one-way carriageway's room is its own (carriageway): no shoulder beyond it; st.shoulder: the points
  -- with a shoulder extent beyond the material's
  st.shoulder = 0
  for i = 1, n do
    local p = pts[i]
    if p.way then p.sxL, p.sxR = nil, nil end
    if (p.sxL and p.sxL > (p.mxL or -huge)) or (p.sxR and p.sxR > (p.mxR or -huge)) then st.shoulder = st.shoulder + 1 end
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
      if type(p) == "table" then p.mxL, p.mxR, p.way, p.sxL, p.sxR = nil, nil, nil, nil, nil end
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
-- WAY added to kL: the extents are a one-way carriageway's room (p.way).
M.WAY = 10
function M.pack(pts)
  if type(pts) ~= "table" then return nil end
  local runs, any, lastL, lastR = {}, false, nil, nil
  for _, p in ipairs(pts) do
    local kL, kR = stepsOf(p, p.mxL), stepsOf(p, p.mxR)
    if kL >= 0 or kR >= 0 then any = true end
    if p.way then kL = kL + M.WAY end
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
-- mats is rejected. On a one-way carriageway's points (WAY) also p.wl, p.wr:
-- the same extents as a pass's room (fearless/pass, fearless/cons c.way).
function M.unpack(pts, runs)
  if type(pts) ~= "table" then return pts end
  -- a missing or rejected mats never leaves an earlier window's extents
  for _, p in ipairs(pts) do if type(p) == "table" then p.mxL, p.mxR, p.wl, p.wr = nil, nil, nil, nil end end
  if type(runs) ~= "table" then return nil end
  local nr, total = #runs, 0
  if nr == 0 or nr % 3 ~= 0 then return nil end
  for r = 1, nr, 3 do
    if not (int(runs[r], 1, #pts) and (int(runs[r + 1], -1, M.N) or int(runs[r + 1], M.WAY - 1, M.WAY + M.N)) and int(runs[r + 2], -1, M.N)) then return nil end
    total = total + runs[r]
  end
  if total ~= #pts then return nil end
  local i = 1
  for r = 1, nr, 3 do
    local n, kL, kR = runs[r], runs[r + 1], runs[r + 2]
    local way = kL >= M.WAY - 1
    if way then kL = kL - M.WAY end
    for _ = 1, n do
      local p = pts[i]
      if type(p) == "table" and given(p) then
        p.mxL = kL >= 0 and p.hw + kL * M.STEP or nil
        p.mxR = kR >= 0 and p.hw + kR * M.STEP or nil
        if way then p.wl, p.wr = p.mxL, p.mxR end
      end
      i = i + 1
    end
  end
  return pts
end

-- (q136) The shoulder extents sxL, sxR as pack's runs (no WAY flag): nil unless some point's shoulder reaches
-- beyond its material's (smats beside mats: a window without grass or dirt beside the road sends nothing).
function M.packShoulder(pts)
  if type(pts) ~= "table" then return nil end
  local runs, any, lastL, lastR = {}, false, nil, nil
  for _, p in ipairs(pts) do
    local kL, kR = stepsOf(p, p.sxL), stepsOf(p, p.sxR)
    if kL > stepsOf(p, p.mxL) or kR > stepsOf(p, p.mxR) then any = true end
    if #runs > 0 and kL == lastL and kR == lastR then
      runs[#runs - 2] = runs[#runs - 2] + 1
    else
      runs[#runs + 1], runs[#runs + 2], runs[#runs + 3] = 1, kL, kR
    end
    lastL, lastR = kL, kR
  end
  return any and runs or nil
end

-- packShoulder's runs as a Lua literal ("nil" without any)
function M.literalShoulder(pts)
  local runs = M.packShoulder(pts)
  if not runs then return "nil" end
  local parts = {}
  for i, v in ipairs(runs) do parts[i] = string.format("%d", v) end
  return "{" .. table.concat(parts, ",") .. "}"
end

-- Sets p.sxL, p.sxR on the points pts from packShoulder's runs where the point's width is given (as unpack, no
-- WAY flag) and returns pts. nil or bad runs set none and return nil (the shoulder is then as today: none).
function M.unpackShoulder(pts, runs)
  if type(pts) ~= "table" then return pts end
  for _, p in ipairs(pts) do if type(p) == "table" then p.sxL, p.sxR = nil, nil end end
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
        p.sxL = kL >= 0 and p.hw + kL * M.STEP or nil
        p.sxR = kR >= 0 and p.hw + kR * M.STEP or nil
      end
      i = i + 1
    end
  end
  return pts
end

-- (q115) The fallback pass's room on a one-way carriageway never includes the median side: drops p.wl in right-hand
-- traffic, p.wr in left-hand (rhd); mxL, mxR stay as they are.
function M.dropMedian(pts, rhd)
  if type(pts) ~= "table" then return pts end
  local key = rhd and "wr" or "wl"
  for _, p in ipairs(pts) do if type(p) == "table" then p[key] = nil end end
  return pts
end

return M
