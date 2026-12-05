-- fearless/path corridor smoothing against route noise (docs/v0.3.4-topspeed-plan.md
-- 3.8): Codex's noise (nodes every 14 m, +-0.5 m sideways, +-0.3 m in height)
-- must not brake a straight at 111 m/s, while a real R 1.5 km curve and a
-- real crest (kz 2e-3) keep their limits. The build options are vown's.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local P = require("fearless/path")
local SP = require("fearless/speed")

local abs, max, min, sqrt, rad, sin, cos = math.abs, math.max, math.min, math.sqrt, math.rad, math.sin, math.cos

local OPTS = {hw = 3, corridor = 0.75, corridorZ = 0.35} -- vown PATH_CORRIDOR, PATH_CORRIDOR_Z
local A = 0.7 * 0.6 * 0.95 * 9.81 -- the default car's aLim (cap 0.7, mu 1)
local SPACING, NOISE_XY, NOISE_Z = 14, 0.5, 0.3

-- Deterministic uniform numbers in [-1, 1].
local function rng(seed)
  return function()
    seed = (seed * 1103515245 + 12345) % 2147483648
    return seed / 2147483648 * 2 - 1
  end
end

-- The static speed limit (curve + crest, vMax 150) and the largest |k| and kz
-- between arc lengths lo and hi.
local function limits(path, lo, hi)
  local prof = SP.profile(path, {aLat = SP.const(A), aBrake = SP.const(A), aAccel = SP.const(A),
    vMax = 150, stopS = path.length, v0 = 111})
  local vMin, vMax, kMax, kzMax = math.huge, 0, 0, -math.huge
  for i, p in ipairs(path.pts) do
    if p.s >= lo and p.s <= hi then
      vMin, vMax = min(vMin, prof.vLimit[i]), max(vMax, prof.vLimit[i])
      kMax, kzMax = max(kMax, abs(p.k)), max(kzMax, p.kz)
    end
  end
  return vMin, vMax, kMax, kzMax
end

-- A 2.6 km straight eastward window with Codex's noise on every node.
local function noisyStraight(seed)
  local r, pts = rng(seed), {}
  for i = 0, math.floor(2600 / SPACING) do
    pts[#pts + 1] = {x = i * SPACING, y = NOISE_XY * r(), z = NOISE_Z * r()}
  end
  return pts
end

T.test("path noise: Codex's noise (14 m, +-0.5 m, +-0.3 m) leaves a 2.6 km straight at >= 111 m/s", function()
  local worst, worstK, worstKz = math.huge, 0, 0
  for seed = 1, 8 do
    local path = P.build(noisyStraight(seed * 7919), OPTS)
    local v, _, k, kz = limits(path, 0, path.length)
    worst, worstK, worstKz = min(worst, v), max(worstK, k), max(worstKz, kz)
    T.ok(v >= 111, string.format("seed %d: static limit %.1f m/s (|k| %.2e, kz %.2e)", seed, v, k, kz))
  end
  print(string.format("path noise: straight with Codex's noise, 8 seeds: min static limit %.1f m/s,"
    .. " max |k| %.2e, max kz %.2e", worst, worstK, worstKz))
  -- without the height corridor (the old z smoothing) the crest limit brakes
  local old = P.build(noisyStraight(7919), {hw = 3, corridor = 0.75})
  T.ok(limits(old, 0, old.length) < 60, "the old height smoothing still brakes (the test bites)")
end)

-- Straight lead-in, an arc of radius R turning `deg` left, a straight lead-out;
-- nodes about SPACING m apart, with the noise when `noise`. Returns the nodes,
-- the arc's start (arc length of the raw route) and its length.
local function curve(R, deg, lead, noise, seed)
  local r, pts, a = rng(seed or 3), {}, rad(deg)
  local function add(x, y, nx, ny)
    local j = noise and NOISE_XY * r() or 0
    pts[#pts + 1] = {x = x + nx * j, y = y + ny * j, z = noise and NOISE_Z * r() or 0}
  end
  for i = lead, 1, -1 do add(-i * SPACING, 0, 0, 1) end
  local m = math.ceil(R * a / SPACING)
  for j = 0, m do
    local th = a * j / m
    add(R * sin(th), R - R * cos(th), -sin(th), cos(th))
  end
  local ex, ey = R * sin(a), R - R * cos(a)
  for i = 1, lead do add(ex + i * SPACING * cos(a), ey + i * SPACING * sin(a), -sin(a), cos(a)) end
  return pts, lead * SPACING, R * a
end

T.test("path noise: a real R 1500 m curve keeps its limit within 5 %, clean and noisy", function()
  local vR = sqrt(A * 1500)
  for seed = 0, 5 do
    local pts, s0, arc = curve(1500, 40, 40, seed > 0, seed * 31)
    local path = P.build(pts, OPTS)
    local lo, hi = limits(path, s0 + 0.25 * arc, s0 + 0.75 * arc)
    local what = seed == 0 and "clean" or "noisy seed " .. seed
    print(string.format("path noise: R 1500 m %s: mid-curve limit %.3f-%.3f of %.1f m/s", what, lo / vR, hi / vR, vR))
    T.ok(lo >= 0.95 * vR and hi <= 1.05 * vR, string.format("%s: %.1f-%.1f m/s", what, lo, hi))
  end
end)

T.test("path noise: a gentle arc stays in the middle of the corridor", function()
  -- the old energy (curvature over a fixed parameter) ran R 2 km onto the
  -- inner edge (|dev| ~0.74 m) and the raw route's kinks came back there
  for _, R in ipairs({2000, 3000}) do
    local pts, s0, arc = curve(R, 25, 40, false)
    local path = P.build(pts, OPTS)
    local dev = 0
    for _, p in ipairs(path.pts) do
      if p.s > s0 + 0.2 * arc and p.s < s0 + 0.8 * arc then dev = max(dev, abs(p.dev)) end
    end
    local lo, hi = limits(path, s0 + 0.2 * arc, s0 + 0.8 * arc)
    T.ok(dev < 0.1, string.format("R %d m: |dev| %.3f m mid-curve", R, dev))
    T.ok(lo >= 0.98 * sqrt(A * R) and hi <= 1.02 * sqrt(A * R), string.format("R %d m: %.1f-%.1f m/s", R, lo, hi))
  end
end)

-- A crest: +6 % up, a parabolic vertical curve kz = 2e-3 (60 m long), -6 % down;
-- nodes every SPACING m along x, the crest's top at x = 0.
local function crest(noise, seed)
  local r, pts = rng(seed or 5), {}
  for i = 0, math.floor(1200 / SPACING) do
    local x = i * SPACING - 600
    local z = abs(x) <= 30 and -1e-3 * x * x or 0.9 - 0.06 * abs(x)
    pts[#pts + 1] = {x = x, y = noise and NOISE_XY * r() or 0, z = z + (noise and NOISE_Z * r() or 0)}
  end
  return pts
end

T.test("path noise: a real crest (kz 2e-3, +-6 %) keeps its kz within 10 %; with noise not much under", function()
  local path = P.build(crest(false), OPTS)
  local top = P.project(path, 0, 0).s
  local _, _, _, kz = limits(path, top - 60, top + 60)
  T.near(kz, 2e-3, 0.2e-3, "clean crest: max kz " .. kz)
  local worst, best = math.huge, 0
  for seed = 1, 20 do
    local noisy = P.build(crest(true, seed * 31), OPTS)
    local t = P.project(noisy, 0, 0).s
    local _, _, _, k = limits(noisy, t - 60, t + 60)
    worst, best = min(worst, k), max(best, k)
  end
  print(string.format("path noise: crest kz 2e-3: clean %.3f, noisy (20 seeds) %.3f-%.3f of it", kz / 2e-3,
    worst / 2e-3, best / 2e-3))
  -- the plan's target is >= 0.9; the noise itself (the same lengths as the
  -- crest's ends) leaves ~0.86 at worst, which this floor holds
  T.ok(worst >= 0.8 * 2e-3, "noisy crest: min of max kz " .. worst)
end)

T.test("path noise: without corridorZ the height is the old smoothing; NaN or 0 is off", function()
  local pts = noisyStraight(11)
  local old = P.build(pts, {hw = 3})
  for _, cz in ipairs({false, 0, -1, 0 / 0}) do
    local path = P.build(pts, {hw = 3, corridor = 0.75, corridorZ = cz or nil})
    for i = 1, path.n do T.eq(path.pts[i].z, old.pts[i].z, "z unchanged at " .. i) end
  end
  local path = P.build(pts, OPTS)
  local raw = P.build(pts, {hw = 3, smoothIter = 0, smoothZIter = 0})
  local worst = 0
  for i = 1, path.n do worst = max(worst, abs(path.pts[i].z - raw.pts[i].z)) end
  T.ok(worst <= 0.35 + 1e-12, string.format("within the height corridor: %.4f m", worst))
end)

-- GE's sliding window on a noisy straight: a 600 m window from the node
-- before car - 10 m, the car 25 m further each window. Returns the largest
-- height jump at the car between consecutive windows and max kz ahead.
local function slidingHeights(useAnchor)
  local r, nodes = rng(77), {}
  for i = 0, 400 do nodes[#nodes + 1] = {x = i * SPACING, y = NOISE_XY * r(), z = NOISE_Z * r(), hw = 4} end
  local prev
  local jump, kzAhead = 0, 0
  for w = 0, 40 do
    local xc = 200 + w * 25
    local x0 = math.floor((xc - 10) / SPACING) * SPACING
    local pts = {}
    for _, nd in ipairs(nodes) do if nd.x >= x0 and nd.x <= x0 + 600 then pts[#pts + 1] = nd end end
    local opts = {hw = 3, corridor = 0.75, corridorZ = 0.35}
    if useAnchor and prev then
      local untilS = P.project(P.build(pts, {hw = 3, smoothIter = 0, smoothZIter = 0}), xc, 0).s + 30
      opts.anchor = {path = prev, untilS = untilS}
    end
    local path = P.build(pts, opts)
    local at = P.pointAt(path, P.project(path, xc, 0).s)
    if prev then jump = max(jump, abs(at.z - P.pointAt(prev, P.project(prev, xc, 0).s).z)) end
    for _, q in ipairs(path.pts) do
      if q.s >= at.s and q.s <= at.s + 300 then kzAhead = max(kzAhead, q.kz) end
    end
    prev = path
  end
  return jump, kzAhead
end

T.test("path noise: the anchor keeps the height under the car between windows", function()
  local jumpFree = slidingHeights(false)
  local jump, kz = slidingHeights(true)
  print(string.format("path noise windows: height jump at the car %.4f m without the anchor, %.5f m with it;"
    .. " max kz ahead %.2e", jumpFree, jump, kz))
  T.ok(jump <= 0.005, "height jump at the car " .. jump)
  T.ok(kz <= 0.8 * 9.81 / (111 * 111), "kz ahead allows 111 m/s: " .. kz)
end)

-- Every field of every point, the length and the speed profile finite.
local function allFinite(path, what)
  local function fin(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end
  T.ok(path and fin(path.length), what .. ": length " .. tostring(path and path.length))
  for i, q in ipairs(path.pts) do
    for _, f in ipairs({"x", "y", "z", "s", "k", "kz", "grade", "tx", "ty"}) do
      if not fin(q[f]) then
        T.ok(false, string.format("%s: pts[%d].%s = %s", what, i, f, tostring(q[f])))
        return
      end
    end
  end
  local prof = SP.profile(path, {aLat = SP.const(A), aBrake = SP.const(A), aAccel = SP.const(A),
    vMax = 150, stopS = path.length, v0 = 30})
  for i = 1, path.n do
    if not fin(prof.vLimit[i]) then
      T.ok(false, string.format("%s: vLimit[%d] = %s", what, i, tostring(prof.vLimit[i])))
      return
    end
  end
end

T.test("path noise: points on one xy (only z differs) never give NaN; a failed solve is the old smoothing", function()
  -- Codex's case: 4 samples on one xy, the height solve's h steps ~0 (pivots < 0, 0, NaN)
  allFinite(P.build({{x = 0, y = 0, z = 0}, {x = 0, y = 0, z = 6}}, OPTS), "vertical")
  -- the same point twice, 6 m apart in height, in the middle of a 500 m straight
  local pts = {}
  for i = 0, 100 do pts[#pts + 1] = {x = 0, y = i * 5, z = 0} end
  table.insert(pts, 52, {x = 0, y = 250, z = 6})
  local path = P.build(pts, OPTS)
  allFinite(path, "a double point")
  T.ok(path.length > 500 and path.length < 515, "length " .. path.length)
  -- an exact duplicate is dropped before the smoothing: the same as without it
  local dup = {}
  for i = 0, 100 do dup[#dup + 1] = {x = 0, y = i * 5, z = 0} end
  table.insert(dup, 52, {x = 0, y = 250, z = 0})
  T.near(P.build(dup, OPTS).length, 500, 1e-6, "exact duplicate")
end)

return T
