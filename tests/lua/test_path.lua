-- fearless/path: resampling, curvature, grade, pointAt, project; env.require.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local E = require("env")
local P = require("fearless/path")
local SP = require("fearless/speed")

local function isNum(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end

local function allFinite(path)
  for i, p in ipairs(path.pts) do
    for _, f in ipairs({"x", "y", "z", "hw", "s", "tx", "ty", "k", "kz", "grade"}) do
      if not isNum(p[f]) then return false, i .. "." .. f end
    end
  end
  return true
end

local function line(n, dx, dy, dz)
  local pts = {}
  for i = 0, n do pts[#pts + 1] = {x = i * dx, y = i * dy, z = i * (dz or 0), hw = 4} end
  return pts
end

-- Arc of radius R around (0, 0) from angle 0 to `arc` (rad); dir = 1 is
-- counter-clockwise (a left turn), -1 clockwise (a right turn).
local function circle(R, dir, arc, spacing)
  local pts = {}
  local m = math.ceil(R * arc / (spacing or 1))
  for j = 0, m do
    local th = dir * arc * j / m
    pts[#pts + 1] = {x = R * math.cos(th), y = R * math.sin(th), z = 0}
  end
  return pts
end

T.test("path: resampling at 2 m with the exact end point last", function()
  local path = P.build(line(10, 2.3, 0)) -- 23 m straight (smoothing keeps a line exact)
  T.ok(path, "path built")
  T.eq(path.n, 13, "samples 0..22 plus the end")
  T.near(path.length, 23, 1e-9, "length")
  for i = 2, path.n - 1 do T.near(path.pts[i].s - path.pts[i - 1].s, 2, 1e-9, "spacing " .. i) end
  local e = path.pts[path.n]
  T.near(e.x, 23, 1e-12, "end x exact")
  T.near(e.s - path.pts[path.n - 1].s, 1, 1e-9, "last spacing shorter")
  T.ok(allFinite(path), "finite")
  local smooth = P.build(line(10, 2.3, 0))
  T.near(smooth.pts[smooth.n].x, 23, 1e-12, "end fixed by smoothing")
  T.near(smooth.length, 23, 1e-9, "straight length kept")
end)

T.test("path: 3D arc length, hw interpolation and default", function()
  local path = P.build({{x = 0, y = 0, z = 0, hw = 2}, {x = 6, y = 0, z = 8, hw = 6}})
  T.near(path.length, 10, 1e-9, "3D length")
  T.near(path.pts[2].hw, 2.8, 1e-9, "hw at s = 2")
  local def = P.build({{x = 0, y = 0}, {x = 10, y = 0}}, {hw = 5})
  T.near(def.pts[1].hw, 5, 0, "opts.hw default")
  T.near(P.build({{x = 0, y = 0}, {x = 10, y = 0}}).pts[1].hw, 3, 0, "hw default 3")
end)

T.test("path: project with z keeps the car's level where the route crosses itself", function()
  -- North at z 0, then round and back west over the first part on a bridge (z 8).
  local path = P.build({{x = 0, y = 0, z = 0}, {x = 0, y = 100, z = 0}, {x = 50, y = 100, z = 4},
    {x = 50, y = 50, z = 8}, {x = -50, y = 50, z = 8}})
  local flat = P.project(path, 0.7, 50, nil)
  T.ok(flat.s > 150, "horizontally the bridge is nearer: " .. flat.s)
  local low = P.project(path, 0.7, 50, nil, 0.5)
  T.near(low.s, 50, 2, "on the lower road")
  T.near(low.lat, 0.7, 0.1, "lat stays horizontal")
  local high = P.project(path, 0.7, 50, nil, 8.5)
  T.ok(high.s > 150, "on the bridge: " .. high.s)
  T.near(P.project(path, 0.7, 50, nil, 0 / 0).s, flat.s, 1e-9, "a NaN z is ignored")
end)

T.test("path: short window gives 2 samples", function()
  local path = P.build({{x = 0, y = 0, z = 0}, {x = 1.5, y = 0, z = 0}})
  T.eq(path.n, 2, "two samples")
  T.near(path.length, 1.5, 1e-12, "length")
  T.ok(allFinite(path), "finite")
end)

T.test("path: degenerate inputs give nil, duplicates are skipped", function()
  T.eq(P.build({}), nil, "empty")
  T.eq(P.build({{x = 1, y = 2, z = 3}}), nil, "one point")
  T.eq(P.build({{x = 1, y = 2, z = 3}, {x = 1, y = 2, z = 3}, {x = 1, y = 2, z = 3}}), nil, "duplicates")
  T.eq(P.build({{x = 0 / 0, y = 0}, {x = 1, y = 0 / 0}}), nil, "NaN points")
  local path = P.build({{x = 0, y = 0}, {x = 0, y = 0}, {x = 10, y = 0}, {x = 10, y = 0}, {x = 20, y = 0}})
  T.ok(path, "built")
  T.near(path.length, 20, 1e-9, "length")
  T.ok(allFinite(path), "finite with duplicates")
end)

T.test("path: straight line has k = 0 and kz = 0", function()
  local path = P.build(line(50, 3, 4))
  for _, p in ipairs(path.pts) do
    T.near(p.k, 0, 1e-9, "k")
    T.near(p.kz, 0, 1e-9, "kz")
    T.near(p.tx, 0.6, 1e-9, "tx")
    T.near(p.ty, 0.8, 1e-9, "ty")
  end
end)

for _, R in ipairs({20, 50, 200}) do
  for _, dir in ipairs({1, -1}) do
    local name = dir == -1 and "right (clockwise)" or "left (counter-clockwise)"
    T.test("path: circle R = " .. R .. " " .. name .. " gives k = " .. (-dir) .. "/R", function()
      local path = P.build(circle(R, dir, math.pi))
      T.ok(allFinite(path), "finite")
      local want = -dir / R
      local checked = 0
      for _, p in ipairs(path.pts) do
        if p.s > 20 and p.s < path.length - 20 then
          T.ok(math.abs(p.k - want) <= 0.05 / R, string.format("k at s=%.1f: %g vs %g", p.s, p.k, want))
          checked = checked + 1
        end
      end
      T.ok(checked > 5, "samples checked")
    end)
  end
end

T.test("path: navgraph 90-degree corner gives a finite peak and total heading pi/2", function()
  -- north 60 m, then east 60 m: a right turn
  local path = P.build({{x = 0, y = 0}, {x = 0, y = 30}, {x = 0, y = 60}, {x = 30, y = 60}, {x = 60, y = 60}})
  T.ok(allFinite(path), "finite")
  local peak, total = 0, 0
  for i = 1, path.n - 1 do
    local a, b = path.pts[i], path.pts[i + 1]
    total = total + 0.5 * (a.k + b.k) * (b.s - a.s)
    peak = math.max(peak, math.abs(a.k))
  end
  T.near(total, math.pi / 2, 0.08, "integral of k ds")
  T.ok(peak > 0.05 and peak < 1, "peak |k| finite: " .. peak)
  -- right-positive: the corner bends right
  local mid = P.project(path, 0, 60)
  T.ok(P.pointAt(path, mid.s).k > 0, "corner k > 0 (right)")
  -- the heading changes from north to east
  T.near(path.pts[1].ty, 1, 1e-6, "start north")
  T.near(path.pts[path.n].tx, 1, 1e-6, "end east")
end)

-- z = c - x^2 / (2 R) (crest) or + (dip) along a straight x line
local function vertical(R, sign)
  local pts = {}
  for x = -40, 40, 1 do pts[#pts + 1] = {x = x, y = 0, z = sign * x * x / (2 * R)} end
  return P.build(pts)
end

T.test("path: crest kz > 0 and dip kz < 0 with |kz| = 1/R at the top", function()
  local R = 100
  local crest, dip = vertical(R, -1), vertical(R, 1)
  local c = P.pointAt(crest, crest.length / 2)
  local d = P.pointAt(dip, dip.length / 2)
  T.ok(c.kz > 0, "crest positive")
  T.ok(d.kz < 0, "dip negative")
  T.near(c.kz, 1 / R, 0.05 / R, "crest magnitude")
  T.near(d.kz, -1 / R, 0.05 / R, "dip magnitude")
  T.near(c.k, 0, 1e-9, "no horizontal curvature")
end)

T.test("path: constant 10 % slope gives grade = sin(atan(0.1))", function()
  local up = P.build(line(40, 1, 0, 0.1))
  local down = P.build(line(40, -1, 0, -0.1))
  local want = 0.1 / math.sqrt(1.01)
  for i = 1, up.n do
    T.near(up.pts[i].grade, want, 1e-9, "uphill grade")
    T.near(up.pts[i].kz, 0, 1e-9, "no vertical curvature")
  end
  T.near(down.pts[5].grade, -want, 1e-9, "downhill grade")
end)

T.test("path: pointAt interpolates and clamps", function()
  local path = P.build({{x = 0, y = 0, z = 0, hw = 2}, {x = 10, y = 0, z = 0, hw = 4}})
  local p = path and P.pointAt(path, 5)
  T.near(p.x, 5, 1e-9, "x")
  T.near(p.hw, 3, 1e-9, "hw")
  T.near(p.s, 5, 0, "s")
  T.near(p.tx, 1, 1e-12, "tangent")
  T.near(P.pointAt(path, -3).x, 0, 0, "clamped low")
  local hi = P.pointAt(path, 99)
  T.near(hi.x, 10, 1e-12, "clamped high")
  T.near(hi.s, 10, 1e-12, "clamped s")
  T.near(P.pointAt(path, 0 / 0).x, 0, 0, "NaN s gives the start")
  -- on a curve the tangent stays a unit vector
  local arc = P.build(circle(30, 1, 2))
  for s = 0, arc.length, 0.7 do
    local q = P.pointAt(arc, s)
    T.near(q.tx * q.tx + q.ty * q.ty, 1, 1e-9, "unit tangent")
  end
end)

T.test("path: project lateral sign, s and distance", function()
  local path = P.build(line(50, 0, 2)) -- northwards
  local r = P.project(path, 1.5, 20)
  T.near(r.lat, 1.5, 1e-9, "east of a north path is right")
  T.near(r.dist, 1.5, 1e-9, "dist")
  T.near(r.s, 20, 1e-9, "s")
  T.near(r.hw, 4, 1e-9, "hw")
  T.near(r.ty, 1, 1e-9, "tangent")
  T.near(P.project(path, -2, 30).lat, -2, 1e-9, "west is left")
  local before = P.project(path, 1, -3)
  T.near(before.s, 0, 0, "before the start")
  T.near(before.dist, math.sqrt(10), 1e-9, "distance to the start point")
  T.near(before.lat, 1, 1e-9, "lateral component before the start")
  local after = P.project(path, 0, 104)
  T.near(after.s, path.length, 1e-9, "beyond the end")
  T.near(after.dist, 4, 1e-9, "distance to the end point")
end)

T.test("path: project uses the hint window and falls back to a full search", function()
  local path = P.build(line(200, 2, 0)) -- 400 m east, 201 samples
  local near = P.project(path, 101, -1, 50)
  T.near(near.s, 101, 1e-9, "found near the hint")
  T.near(near.lat, 1, 1e-9, "south of an east path is right")
  local far = P.project(path, 351, 0, 10)
  T.near(far.s, 351, 1e-9, "fallback outside the window")
  T.eq(P.project(path, 351, 0).i, far.i, "same segment as without a hint")
  T.near(P.project(path, 5, 0, 9999).s, 5, 1e-9, "out-of-range hint")
  -- a loop that comes back close: the hint keeps the local branch
  local loop = {}
  for x = 0, 100, 2 do loop[#loop + 1] = {x = x, y = 0} end
  for x = 100, 0, -2 do loop[#loop + 1] = {x = x, y = 10} end
  local lp = P.build(loop, {smoothIter = 0})
  local h = P.project(lp, 20, 4.5)
  T.ok(h.s < 50, "no hint: nearest branch")
  local hinted = P.project(lp, 20, 5.5, h.i)
  T.ok(hinted.s < 50, "hint keeps the first branch")
end)

T.test("path: about 750 samples build quickly", function()
  local pts = {}
  for i = 0, 300 do pts[#pts + 1] = {x = i * 5, y = 40 * math.sin(i / 20), z = 3 * math.sin(i / 10), hw = 4} end
  local t0 = os.clock()
  local path
  for _ = 1, 10 do path = P.build(pts) end
  local per = (os.clock() - t0) / 10
  T.ok(path.n > 700, "samples " .. path.n)
  T.ok(allFinite(path), "finite")
  T.ok(per < 0.05, "build time " .. per)
end)

-- Corridor smoothing (the own driver's path) ---------------------------------------

local CORR = 0.75
local A_LAT = 4.5

-- Straight eastward route, a node every `sp` m; offsets[i] (m, +y) moves node i.
local function nodeLine(count, sp, offsets)
  local pts = {}
  for i = 0, count do pts[#pts + 1] = {x = i * sp, y = offsets[i] or 0, z = 0} end
  return pts
end

-- Straight lead-in, an arc of radius R turning `deg` left, a straight lead-out;
-- nodes about `sp` m apart.
local function nodeCurve(R, deg, sp, lead)
  local pts, a = {}, math.rad(deg)
  for i = lead, 1, -1 do pts[#pts + 1] = {x = -i * sp, y = 0, z = 0} end
  local m = math.ceil(R * a / sp)
  for j = 0, m do
    local th = a * j / m
    pts[#pts + 1] = {x = R * math.sin(th), y = R - R * math.cos(th), z = 0}
  end
  local ex, ey = R * math.sin(a), R - R * math.cos(a)
  for i = 1, lead do pts[#pts + 1] = {x = ex + i * sp * math.cos(a), y = ey + i * sp * math.sin(a), z = 0} end
  return pts
end

-- max |k| and the minimum curve speed limit (aLat 4.5) more than `margin` m from the ends
local function curveStats(path, margin)
  local prof = SP.profile(path, {aLat = SP.const(A_LAT)})
  local kMax, vMin = 0, math.huge
  for i, p in ipairs(path.pts) do
    if p.s > margin and p.s < path.length - margin then
      kMax = math.max(kMax, math.abs(p.k))
      vMin = math.min(vMin, prof.vLimit[i])
    end
  end
  return kMax, vMin
end

-- Every sample within the corridor of the raw resampled route, dev consistent.
local function checkCorridor(path, pts, what)
  local raw = P.build(pts, {smoothIter = 0})
  local worst, devWorst = 0, 0
  for i, p in ipairs(path.pts) do
    T.ok(isNum(p.dev), what .. ": dev finite at " .. i)
    worst = math.max(worst, P.project(raw, p.x, p.y).dist)
    devWorst = math.max(devWorst, math.abs(p.dev))
    T.near(math.sqrt((p.x - raw.pts[i].x) ^ 2 + (p.y - raw.pts[i].y) ^ 2), math.abs(p.dev), 1e-9,
      what .. ": dev is the offset from the raw sample " .. i)
  end
  T.ok(worst <= CORR + 1e-6, string.format("%s: within the corridor (%.4f m)", what, worst))
  T.ok(devWorst <= CORR + 1e-12, string.format("%s: |dev| <= corridor (%.4f m)", what, devWorst))
end

T.test("path corridor: a 0.5 m node offset on a straight road no longer makes a phantom curve", function()
  local pts = nodeLine(60, 14, {[30] = 0.5})
  local kOff, vOff = curveStats(P.build(pts, {hw = 3}), 40)
  local path = P.build(pts, {hw = 3, corridor = CORR})
  local kOn, vOn = curveStats(path, 40)
  T.ok(kOff > 0.0028, "without the corridor the bug reproduces: " .. kOff)
  T.ok(kOn <= 0.0028, string.format("max |k| %.5f (off %.5f), vmin %.1f (off %.1f) m/s", kOn, kOff, vOn, vOff))
  T.ok(vOn >= 40, "40 m/s at aLat 4.5")
  T.ok(allFinite(path), "finite")
  checkCorridor(path, pts, "0.5 m")
end)

T.test("path corridor: +-0.3 m random jitter on every node stays below the 40 m/s curvature", function()
  local seed = 20261122
  local function rnd()
    seed = (seed * 1103515245 + 12345) % 2147483648
    return seed / 2147483648
  end
  local off = {}
  for i = 0, 60 do off[i] = (rnd() * 2 - 1) * 0.3 end
  local pts = nodeLine(60, 14, off)
  local kOff = curveStats(P.build(pts), 40)
  local path = P.build(pts, {corridor = CORR})
  local kOn, vOn = curveStats(path, 40)
  T.ok(kOff > 0.0028, "without the corridor the jitter brakes: " .. kOff)
  T.ok(kOn <= 0.0028, string.format("max |k| %.5f (off %.5f), vmin %.1f m/s", kOn, kOff, vOn))
  checkCorridor(path, pts, "jitter")
end)

T.test("path corridor: a 1.0 m node offset (beyond the corridor) is clearly softer and stays inside", function()
  local pts = nodeLine(60, 14, {[30] = 1.0})
  local kOff = curveStats(P.build(pts), 40)
  local path = P.build(pts, {corridor = CORR})
  local kOn = curveStats(path, 40)
  T.ok(kOn < 0.5 * kOff, string.format("max |k| %.5f vs %.5f without", kOn, kOff))
  checkCorridor(path, pts, "1.0 m")
end)

for _, c in ipairs({{100, 60, 12}, {100, 60, 14}, {30, 90, 10}, {30, 90, 12}}) do
  local R, deg, sp = c[1], c[2], c[3]
  T.test(string.format("path corridor: a real %d-degree curve R = %d m (nodes %d m) is not sharpened", deg, R, sp), function()
    local pts = nodeCurve(R, deg, sp, 8)
    local kOff, vOff = curveStats(P.build(pts), 30)
    local path = P.build(pts, {corridor = CORR})
    local kOn, vOn = curveStats(path, 30)
    T.ok(kOn <= kOff, string.format("max |k| %.5f (off %.5f)", kOn, kOff))
    T.ok(vOn >= vOff, string.format("curve vmin %.2f (off %.2f) m/s", vOn, vOff))
    T.ok(kOn > 0.8 / R, "still a curve: " .. kOn)
    T.ok(allFinite(path), "finite")
    checkCorridor(path, pts, "curve")
    -- the heading change is kept (within ~2 degrees: the path eases back onto the fixed end point)
    T.near(math.atan2(path.pts[path.n].ty, path.pts[path.n].tx), math.rad(deg), 0.035, "end heading")
  end)
end

T.test("path corridor: 0, negative, NaN or absent is bit-for-bit the old build (an anchor is ignored)", function()
  local pts = nodeCurve(30, 90, 12, 8)
  pts[5].y, pts[9].z = 0.4, 1.5
  local base = P.build(pts, {hw = 3})
  local prev = P.build(pts, {hw = 3, corridor = CORR})
  for _, c in ipairs({0, -1, 0 / 0}) do
    local other = P.build(pts, {hw = 3, corridor = c, anchor = {path = prev, untilS = 50}})
    T.eq(other.n, base.n, "n")
    T.eq(other.corridor, nil, "no corridor field")
    for i = 1, base.n do
      for _, f in ipairs({"x", "y", "z", "hw", "s", "tx", "ty", "k", "kz", "grade"}) do
        T.eq(other.pts[i][f], base.pts[i][f], f .. " at " .. i)
      end
      T.eq(other.pts[i].dev, nil, "no dev")
    end
  end
  T.eq(P.build(pts, {corridor = CORR}).corridor, CORR, "the corridor is recorded")
end)

T.test("path corridor: short windows and duplicate points", function()
  local two = P.build({{x = 0, y = 0}, {x = 1.5, y = 0}}, {corridor = CORR})
  T.eq(two.n, 2, "two samples")
  T.ok(allFinite(two), "finite")
  T.eq(two.pts[1].dev, 0, "dev on two samples")
  local three = P.build({{x = 0, y = 0}, {x = 3, y = 0.5}, {x = 6, y = 0}}, {corridor = CORR})
  T.ok(three and allFinite(three), "three points")
  checkCorridor(three, {{x = 0, y = 0}, {x = 3, y = 0.5}, {x = 6, y = 0}}, "three points")
  local dup = {{x = 0, y = 0}, {x = 0, y = 0}, {x = 14, y = 0.5}, {x = 14, y = 0.5}, {x = 28, y = 0}, {x = 28, y = 0}}
  local path = P.build(dup, {corridor = CORR})
  T.ok(path and allFinite(path), "duplicates")
  T.near(path.length, P.build(dup).length, 0.05, "length")
  checkCorridor(path, dup, "duplicates")
  -- a vertical step (same x/y, different z) has no horizontal normal there
  local step = P.build({{x = 0, y = 0, z = 0}, {x = 10, y = 0, z = 0}, {x = 10, y = 0, z = 3}, {x = 20, y = 0, z = 3}},
    {corridor = CORR})
  T.ok(step and allFinite(step), "vertical step")
end)

-- GE's sliding window: a straight route with +-0.3 m jitter (seed 7), a 600 m
-- window from the node before car - 10 m, the car 25 m further each window
-- (0.5 s at 50 m/s). Returns the largest lateral jump of the path at the car
-- between consecutive windows, max |k| over 150 m ahead and |k| at untilS.
local function slidingWindows(useAnchor)
  local seed = 7
  local function rnd()
    seed = (seed * 1103515245 + 12345) % 2147483648
    return seed / 2147483648
  end
  local nodes = {}
  for i = 0, 400 do nodes[#nodes + 1] = {x = i * 14, y = (rnd() * 2 - 1) * 0.3, z = 0, hw = 4} end
  local prev
  local jump, kAhead, kSeam = 0, 0, 0
  for w = 0, 40 do
    local xc = 200 + w * 25
    local x0 = math.floor((xc - 10) / 14) * 14
    local pts = {}
    for _, nd in ipairs(nodes) do if nd.x >= x0 and nd.x <= x0 + 600 then pts[#pts + 1] = nd end end
    local opts, untilS = {hw = 3, corridor = CORR}, nil
    if useAnchor and prev then
      untilS = P.project(P.build(pts, {hw = 3, smoothIter = 0, smoothZIter = 0}), xc, 0).s + 30
      opts.anchor = {path = prev, untilS = untilS}
    end
    local path = P.build(pts, opts)
    local at = P.pointAt(path, P.project(path, xc, 0).s)
    if prev then jump = math.max(jump, math.abs(at.y - P.pointAt(prev, P.project(prev, xc, 0).s).y)) end
    for _, q in ipairs(path.pts) do
      if q.s >= at.s and q.s <= at.s + 150 then kAhead = math.max(kAhead, math.abs(q.k)) end
    end
    if untilS then
      for _, q in ipairs(path.pts) do
        if math.abs(q.s - untilS) <= 4 then kSeam = math.max(kSeam, math.abs(q.k)) end
      end
    end
    prev = path
  end
  return jump, kAhead, kSeam
end

T.test("path corridor: the anchor joins sliding windows without a jump at the car", function()
  local jumpFree, kFree = slidingWindows(false)
  local jump, kAhead, kSeam = slidingWindows(true)
  print(string.format("path corridor windows: jump at the car %.3f m without the anchor, %.4f m with it;"
    .. " max |k| ahead %.5f / %.5f, at untilS %.5f", jumpFree, jump, kFree, kAhead, kSeam))
  T.ok(jump <= 0.02, "jump at the car " .. jump)
  T.ok(kAhead <= 0.0028, "max |k| in 150 m ahead " .. kAhead)
  T.ok(kSeam <= 0.0028, "no spike at untilS: " .. kSeam)
end)

T.test("path corridor: anchored samples copy the previous path; uncovered ones stay free", function()
  local pts = nodeLine(60, 14, {[3] = 0.4, [30] = 0.5})
  local free = P.build(pts, {corridor = CORR})
  -- the previous path: the same route 0.6 m further left (+y), from x = 14 on
  local shifted = {}
  for i = 2, #pts do shifted[#shifted + 1] = {x = pts[i].x, y = pts[i].y + 0.6, z = 0} end
  local prev = P.build(shifted, {corridor = CORR})
  local path = P.build(pts, {corridor = CORR, anchor = {path = prev, untilS = 60}})
  for _, p in ipairs(path.pts) do
    if p.s > 16 and p.s <= 60 then
      local q = P.project(prev, p.x, p.y)
      T.ok(q.dist < 1e-4 or math.abs(p.dev) >= CORR - 1e-12, string.format("on the previous path at s %.0f (%.2g m)", p.s, q.dist))
    end
  end
  T.ok(math.abs(path.pts[1].dev) <= CORR + 1e-12, "the start (not covered) is free and inside")
  checkCorridor(path, pts, "anchored")
  local k = curveStats(path, 40)
  T.ok(k <= 0.0028, "smooth beyond untilS: " .. k)
  -- a previous path somewhere else anchors nothing
  local far = P.build({{x = 0, y = 50}, {x = 800, y = 50}}, {corridor = CORR})
  local same = P.build(pts, {corridor = CORR, anchor = {path = far, untilS = 300}})
  for i = 1, free.n do T.eq(same.pts[i].x, free.pts[i].x, "x unchanged at " .. i) T.eq(same.pts[i].y, free.pts[i].y, "y") end
  T.ok(P.build(pts, {corridor = CORR, anchor = {path = 7, untilS = 0 / 0}}), "a bad anchor is ignored")
end)

T.test("path corridor: about 750 samples build quickly", function()
  local pts = {}
  for i = 0, 300 do pts[#pts + 1] = {x = i * 5, y = 40 * math.sin(i / 20), z = 3 * math.sin(i / 10), hw = 4} end
  local t0 = os.clock()
  local path
  for _ = 1, 10 do path = P.build(pts, {corridor = CORR}) end
  local per = (os.clock() - t0) / 10
  T.ok(path.n > 700, "samples " .. path.n)
  T.ok(allFinite(path), "finite")
  T.ok(per < 0.05, "build time " .. per)
end)

T.test("env.require: pure modules load in a sandbox without leaking globals", function()
  local env = E.newEnv({})
  local C = env.require("fearless/control")
  T.ok(type(C.steer) == "function", "control loaded")
  T.ok(env.package.loaded["fearless/path"], "dependency cached")
  T.eq(env.require("fearless/control"), C, "cached on the second call")
  env.require("fearless/speed")
  T.deepEq(E.leaks(env), {}, "no leaked globals")
  T.ok(not pcall(env.require, "fearless/nope"), "unknown module still errors")
  T.ok(not pcall(env.require, "something_else"), "non-common name errors")
end)

-- Line choice (opts.bounds, stage 2; docs/v0.3.6-line-plan.md 3.2, 5, 10.3).
local LN = require("fearless/line")
local LINE_CAR = {halfWidth = 0.95}
local LINE_OPTS = {hw = 3, corridor = CORR, corridorZ = 0.35}

local function withHw(pts, hw)
  for _, p in ipairs(pts) do p.hw = hw end
  return pts
end

-- opts for a full-road build, the bounds it was given kept in seen.lo/hi
local function lineOpts(seen, anchor)
  local fn = LN.bounds("full", LINE_CAR)
  local o = {bounds = function(pts)
    local lo, hi = fn(pts)
    seen.lo, seen.hi = lo, hi
    return lo, hi
  end, anchor = anchor}
  for k, v in pairs(LINE_OPTS) do o[k] = v end
  return o
end

local function kMaxOf(path)
  local k = 0
  for _, p in ipairs(path.pts) do k = math.max(k, math.abs(p.k)) end
  return k
end

-- The lap-time proxy of the line choice (decision 20), from the path's own
-- s and k: corner speed sqrt(7 / |k|) up to 70 m/s, braking and
-- accelerating at 5 m/s^2 (forward and backward passes).
local function lapProxy(path)
  local v2, n = {}, path.n
  for i = 1, n do
    local k = math.abs(path.pts[i].k)
    v2[i] = k > 1e-9 and math.min(7 / k, 70 ^ 2) or 70 ^ 2
  end
  for i = 1, n - 1 do
    v2[i + 1] = math.min(v2[i + 1], v2[i] + 10 * (path.pts[i + 1].s - path.pts[i].s))
  end
  for i = n - 1, 1, -1 do
    v2[i] = math.min(v2[i], v2[i + 1] + 10 * (path.pts[i + 1].s - path.pts[i].s))
  end
  local t = 0
  for i = 1, n - 1 do
    t = t + 2 * (path.pts[i + 1].s - path.pts[i].s) / (math.sqrt(v2[i]) + math.sqrt(v2[i + 1]))
  end
  return t
end

-- Every sample within its bounds and dev = its offset from the raw sample.
local function checkBounds(path, pts, seen, what)
  local raw = P.build(pts, {hw = 3, smoothIter = 0})
  for i, p in ipairs(path.pts) do
    T.ok(p.dev >= seen.lo[i] - 1e-9 and p.dev <= seen.hi[i] + 1e-9,
      string.format("%s: within the bounds at %d (%.3f in [%.3f, %.3f])", what, i, p.dev, seen.lo[i], seen.hi[i]))
    T.near(math.sqrt((p.x - raw.pts[i].x) ^ 2 + (p.y - raw.pts[i].y) ^ 2), math.abs(p.dev), 1e-9,
      what .. ": dev is the offset from the raw sample " .. i)
  end
end

T.test("path line: an R 100 m bend on an 8 m road is cut within the bounds", function()
  local ratio = {}
  for _, deg in ipairs({30, 45, 90}) do
    local pts = withHw(nodeCurve(100, deg, 14, 30), 4)
    local centre = P.build(pts, LINE_OPTS)
    local seen = {}
    local path = P.build(pts, lineOpts(seen))
    T.ok(path.line and path.line.ok and path.line.converged, deg .. " deg: solved and converged")
    T.ok(allFinite(path), deg .. " deg: finite")
    checkBounds(path, pts, seen, deg .. " deg")
    ratio[deg] = kMaxOf(path) / kMaxOf(centre)
    T.ok(centre.line == nil, "no bounds, no line report")
    T.ok(path.line.T <= path.line.T0, deg .. " deg: the chosen line is not slower than the stage-1 line by the proxy")
    T.ok(lapProxy(path) <= lapProxy(centre), deg .. " deg: nor by the proxy of the built paths")
  end
  print(string.format("path line R 100 m, 8 m road: peak |k| full / centre %.3f (30 deg), %.3f (45 deg), %.3f (90 deg)",
    ratio[30], ratio[45], ratio[90]))
  T.ok(ratio[30] <= 0.75, "30 deg: peak curvature >= 25 % lower " .. ratio[30])
  T.ok(ratio[45] <= 0.90, "45 deg: peak curvature >= 10 % lower " .. ratio[45])
  -- At 90 deg the plan's >= 5 % (decision 19) is not met and not asserted
  -- (decision 20): the least-curvature family does not make the widest
  -- arc of a long bend (~0.5 % lower), a known limit. Guarded: not above
  -- the centre line.
  T.ok(ratio[90] <= 1, "90 deg: not above the centre line " .. ratio[90])
end)

T.test("path line: on a straight road with node jitter the line stays in the middle", function()
  local seed = 5
  local function rnd()
    seed = (seed * 1103515245 + 12345) % 2147483648
    return seed / 2147483648
  end
  local offsets = {}
  for i = 0, 80 do offsets[i] = (rnd() * 2 - 1) * 0.3 end
  local pts = withHw(nodeLine(80, 14, offsets), 4)
  local seen = {}
  local path = P.build(pts, lineOpts(seen))
  T.ok(path.line.ok, "solved")
  -- dev is against the jittered raw route; the road's own centre is y = 0
  local worst, devWorst = 0, 0
  for _, p in ipairs(path.pts) do
    worst = math.max(worst, math.abs(p.y))
    devWorst = math.max(devWorst, math.abs(p.dev))
  end
  print(string.format("path line straight: max offset from the road centre %.3f m (|dev| %.3f m)", worst, devWorst))
  T.ok(worst < 0.2, "< 0.2 m from the centre on a straight: " .. worst)
  T.ok(devWorst <= 0.3 + CORR, "|dev| within the jitter and the corridor: " .. devWorst)
  checkBounds(path, pts, seen, "straight")
end)

T.test("path line: rejections return the stage-1 path with the reason", function()
  local pts = withHw(nodeCurve(100, 45, 14, 10), 4)
  local stage1 = P.build(pts, LINE_OPTS)
  local function same(path, what)
    T.eq(path.n, stage1.n, what .. ": n")
    for i = 1, stage1.n do
      local a, b = path.pts[i], stage1.pts[i]
      T.ok(a.x == b.x and a.y == b.y and a.z == b.z and a.dev == b.dev and a.k == b.k, what .. ": stage-1 sample " .. i)
    end
  end
  local function build(bounds, anchor)
    local o = {bounds = bounds, anchor = anchor}
    for k, v in pairs(LINE_OPTS) do o[k] = v end
    return P.build(pts, o)
  end
  -- an empty interval (lo > hi) at one sample
  local path = build(function(q)
    local lo, hi = {}, {}
    for i = 1, #q do lo[i], hi[i] = -2, 2 end
    lo[20], hi[20] = 1, -1
    return lo, hi
  end)
  T.ok(path.line.ok == false and path.line.why == "empty", "empty: " .. tostring(path.line.why))
  T.ok(type(path.line.ms) == "number", "empty: timed")
  same(path, "empty")
  -- bounds that are not a pair of tables, or a function that throws
  path = build(function() return nil end)
  T.eq(path.line.why, "bounds", "no bounds returned")
  same(path, "nil bounds")
  path = build(function() error("boom") end)
  T.eq(path.line.why, "bounds", "a throwing bounds function")
  path = build(function(q)
    local lo, hi = {}, {}
    for i = 1, #q do lo[i], hi[i] = -2, 2 end
    hi[3] = 0 / 0
    return lo, hi
  end)
  T.eq(path.line.why, "bounds", "a NaN bound")
  path = build("full")
  T.eq(path.line.why, "bounds", "bounds not a function")
  -- an anchor 2.5 m to the left (dev -2.5) where the bounds allow 1 m on
  -- that side (3 m on the other: it is within their reach)
  local shifted = {}
  for i = 1, #pts do shifted[i] = {x = pts[i].x, y = pts[i].y, z = 0} end
  for i = 1, 11 do shifted[i].y = shifted[i].y + 2.5 end
  local prev = P.build(shifted, {hw = 3})
  local narrow = function(q)
    local lo, hi = {}, {}
    for i = 1, #q do lo[i], hi[i] = -1, 3 end
    return lo, hi
  end
  path = build(narrow, {path = prev, untilS = 60})
  T.ok(path.line.ok == false and path.line.why == "anchor", "anchor outside the bounds: " .. tostring(path.line.why))
  same(path, "anchor")
  -- without a corridor there is no frame for a line
  path = P.build(pts, {hw = 3, bounds = narrow})
  T.eq(path.line.why, "bounds", "no corridor")
  -- feasible bounds that do not contain the stage-1 line start inside them
  path = build(function(q)
    local lo, hi = {}, {}
    for i = 1, #q do lo[i], hi[i] = 1.0, 2.0 end
    return lo, hi
  end)
  T.ok(path.line.ok, "a corridor beside the route solves")
  for i, p in ipairs(path.pts) do T.ok(p.dev >= 1.0 - 1e-9 and p.dev <= 2.0 + 1e-9, "beside the route at " .. i) end
end)

-- A winding road (heading as two sines), a node every 14 m with +-0.3 m jitter.
local function windingNodes(len, seed)
  local function rnd()
    seed = (seed * 1103515245 + 12345) % 2147483648
    return seed / 2147483648
  end
  local nodes, x, y, h, s = {}, 0, 0, 0, 0
  while s <= len do
    h = h + 14 * (0.012 * math.sin(s / 90) + 0.008 * math.sin(s / 37))
    x, y = x + 14 * math.cos(h), y + 14 * math.sin(h)
    nodes[#nodes + 1] = {x = x + (rnd() * 2 - 1) * 0.3, y = y + (rnd() * 2 - 1) * 0.3, z = 2 * math.sin(s / 200), hw = 4, s = s}
    s = s + 14
  end
  return nodes
end

T.test("path line: consecutive windows 0.5 s apart keep the line under the car (anchor)", function()
  local nodes = windingNodes(3000, 9)
  -- +-0.3 m height jitter as well: each window smooths it a little
  -- differently, which the height anchor keeps from showing under the car
  local seed = 21
  for _, nd in ipairs(nodes) do
    seed = (seed * 1103515245 + 12345) % 2147483648
    nd.z = nd.z + (seed / 2147483648 * 2 - 1) * 0.3
  end
  local v, prev, jump, jumpZ, rejected, solves, warm = 25, nil, 0, 0, 0, 0, 0
  for w = 0, 60 do
    local sCar = 100 + w * v * 0.5
    local pts = {}
    for _, nd in ipairs(nodes) do if nd.s >= sCar - 20 and nd.s <= sCar + 700 then pts[#pts + 1] = nd end end
    local car
    for _, nd in ipairs(nodes) do if nd.s >= sCar then car = nd break end end
    local anchor
    if prev then
      local raw = P.build(pts, {hw = 3, smoothIter = 0, smoothZIter = 0})
      anchor = {path = prev, untilS = P.project(raw, car.x, car.y).s + 10 + v * 0.5}
    end
    local seen = {}
    local path = P.build(pts, lineOpts(seen, anchor))
    if not path.line.ok then rejected = rejected + 1 end
    if prev then
      local at = P.pointAt(path, P.project(path, car.x, car.y).s)
      local pr = P.project(prev, at.x, at.y)
      jump = math.max(jump, pr.dist)
      -- stage 1 keeps the height anchor under a line choice (decision 18)
      jumpZ = math.max(jumpZ, math.abs(at.z - P.pointAt(prev, pr.s).z))
      solves = solves + path.line.iters
    end
    -- the bound sides the next window's warm start reads
    for _, p in ipairs(path.pts) do if p.bnd ~= 0 then warm = warm + 1 break end end
    prev = path
  end
  print(string.format("path line windows: jump at the car %.4f m, height %.4f m, %.1f solves per window",
    jump, jumpZ, solves / 60))
  T.ok(jumpZ < 0.01, "height under the car changes < 0.01 m: " .. jumpZ)
  T.ok(warm > 0, "the samples carry their bound side")
  T.eq(rejected, 0, "every window solved")
  T.ok(jump < 0.05, "line under the car changes < 0.05 m: " .. jump)
end)

-- GE's window starts BACK = 10 m behind the car on the straight extension
-- of the route's first segment; in an R 150 m bend the previous line at the
-- road's edge lies up to ~0.4 m farther out than the extension's bounds
-- there (0.4.3 5b, line jump B). Held where the car came by, as long as the
-- held line runs on to the car; left free, the solver drew that part
-- straight into a node kink 2-10 m behind the car (k 0.13: brake 0.78).
T.test("path line: behind the car the previous line is held beyond the back extension's bounds (0.4.3 5b)", function()
  local R, sp = 150, 5
  local function arc(r, th0, th1, step)
    local out = {}
    for th = th0, th1 + 1e-9, step / R do out[#out + 1] = {x = r * math.sin(th), y = R - r * math.cos(th), z = 0, hw = 4} end
    return out
  end
  -- the previous line: 2.9 m inside the bend over the whole stretch
  local prevPts = arc(R - 2.9, -0.4, 1.2, 2)
  local prev = P.build(prevPts, {hw = 4, smoothIter = 0, smoothZIter = 0})
  -- GE's window: route[1] at th0, its first segment's extension 10 m back
  local th0 = 0.3
  local route = arc(R, th0, 1.1, sp)
  local a, b = route[1], route[2]
  local l = math.sqrt((b.x - a.x) ^ 2 + (b.y - a.y) ^ 2)
  local pts = {{x = a.x - 10 * (b.x - a.x) / l, y = a.y - 10 * (b.y - a.y) / l, z = 0, hw = 4}}
  for _, q in ipairs(route) do pts[#pts + 1] = q end
  local bounds = function(q)
    local lo, hi = {}, {}
    for i = 1, #q do lo[i], hi[i] = -2.48, 2.48 end
    return lo, hi
  end
  local function run(untilS, prevPath)
    local o = {bounds = bounds, anchor = {path = prevPath, fromS = 11, carS = 11, untilS = untilS}}
    for k, v in pairs(LINE_OPTS) do o[k] = v end
    o.hw = 4
    local path = P.build(pts, o)
    T.ok(path.line and path.line.ok, "solved: " .. tostring(path.line and path.line.why))
    local kmax, offMax = 0, 0
    for _, q in ipairs(path.pts) do
      if q.s <= 11 then offMax = math.max(offMax, P.project(prev, q.x, q.y).dist) end
      if q.s >= 3 and q.s <= 25 then kmax = math.max(kmax, math.abs(q.k)) end
    end
    return path, kmax, offMax
  end
  local _, kmax, offMax = run(40, prev)
  print(string.format("    held behind the car: |k| max %.4f near the car, %.3f m off the previous line behind it", kmax, offMax))
  T.ok(offMax < 0.05, string.format("behind the car on the previous line: %.3f m", offMax))
  T.ok(kmax < 0.02, string.format("no kink near the car: |k| %.4f (road 0.0067)", kmax))
  -- a previous line that ends before the car's place: nothing at the car
  -- holds, so the samples off the bounds behind it stay free as before
  local shortPrev = P.build(arc(R - 2.9, -0.4, th0 + 0.2 / R, 2), {hw = 4, smoothIter = 0, smoothZIter = 0})
  local p2 = run(40, shortPrev)
  local free = 0
  for _, q in ipairs(p2.pts) do
    if q.s <= 8 and P.project(shortPrev, q.x, q.y).dist > 0.1 then free = free + 1 end
  end
  T.ok(free > 0, "unheld at the car: the back part off the bounds is not held")
end)

-- 0.4.4 P4 (play test 28.11., a phantom curve on a straight, step 2): the
-- tracking allowance by the previous plan's local speed (a polluted p95 by
-- speed: 1.9 m above 21 m/s, 0.05 below) made the full road's bounds step
-- between ~0.75 and ~2.45 m along s while the anchor held a previous line
-- 1.2-1.6 m to the left. The anchor holds a covered sample up to
-- ANCHOR_REACH beyond its bound beside a clamped uncovered one: node kinks
-- (k 0.13-0.27 m^-1 measured with the speed alternating every 2-40 m). With
-- one planned speed along the straight (fearless_vown's speedAt, the
-- highest limit within VEH.SPEED_AT_REACH: a kink's own lower limit no
-- longer widens the bound) the line stays straight.
T.test("path line: a held line 1.2-1.6 m left with the speed allowance's bounds keeps a straight straight", function()
  local pts = {}
  for x = -10, 300, 5 do pts[#pts + 1] = {x = x, y = 0, z = 0, hw = 4} end
  local function build(prevY, speedAt, untilS)
    local prevPts = {}
    for x = -20, 300, 2 do prevPts[#prevPts + 1] = {x = x, y = prevY, z = 0, hw = 4} end -- (+y: left of +x)
    local prev = P.build(prevPts, {hw = 4, smoothIter = 0, smoothZIter = 0})
    local o = {bounds = LN.bounds("full", LINE_CAR, {speedAt = speedAt,
      trackAt = function(v) return v and v > 21 and 1.9 or 0.05 end}),
      anchor = {path = prev, fromS = 10, carS = 10, untilS = untilS}}
    for k, v in pairs(LINE_OPTS) do o[k] = v end
    o.hw = 4
    local path = P.build(pts, o)
    local kmax, held = 0, 0
    for _, q in ipairs(path.pts) do
      if q.s >= 10 and q.s <= 250 then kmax = math.max(kmax, math.abs(q.k)) end
      if q.held and q.s >= 10 and q.s <= untilS then held = held + 1 end
    end
    return path, kmax, held
  end
  local worst, heldSeen = 0, 0
  for _, prevY in ipairs({1.2, 1.3, 1.6}) do
    for _, untilS in ipairs({30, 45, 60}) do
      for _, v in ipairs({30, 10}) do
        local path, kmax, held = build(prevY, function() return v end, untilS)
        T.ok(path.line and path.line.ok, "solved: " .. tostring(path.line and path.line.why))
        worst, heldSeen = math.max(worst, kmax), math.max(heldSeen, held)
      end
      local _, kAlt = build(prevY, function(p) return math.floor(p.s / 10) % 2 == 0 and 30 or 10 end, untilS)
      print(string.format("    previous line %.1f m left, held to %d m: |k| max %.4f; speed alternating every 10 m: %.4f",
        prevY, untilS, worst, kAlt))
    end
  end
  T.ok(worst <= 0.02, string.format("one planned speed: no node kinks, |k| max %.4f", worst))
  T.ok(heldSeen >= 5, "the samples carry the anchor's hold (held): " .. heldSeen)
end)

T.test("path line: a 2.6 km winding window converges in time", function()
  local nodes = windingNodes(2600, 3)
  local seen = {}
  local path = P.build(nodes, lineOpts(seen))
  local t0 = os.clock()
  for _ = 1, 5 do path = P.build(nodes, lineOpts(seen)) end
  local ms = (os.clock() - t0) * 1000 / 5
  local ln = path.line
  local centre = P.build(nodes, LINE_OPTS)
  local kc, kl, tc, tl = kMaxOf(centre), kMaxOf(path), lapProxy(centre), lapProxy(path)
  print(string.format("path line 2.6 km winding: %d samples, %d solves in %d passes (pass %d chosen), "
    .. "%d on a bound, %.2f ms (build %.2f ms); kmax %.5f / centre %.5f, T %.2f / centre %.2f (%.1f %% lower)",
    path.n, ln.iters, ln.passes, ln.pass, ln.active, ln.ms, ms, kl, kc, tl, tc, 100 * (1 - tl / tc)))
  T.ok(ln.ok and ln.converged, "solved and converged")
  T.ok(ln.active > 0, "the line touches the bounds")
  T.ok(kl <= kc, "kmax not above the centre line's: " .. kl .. " vs " .. kc)
  -- The plan's T >= 5 % lower (decision 19) is not asserted (~1.7 % by
  -- the envelope proxy, decision 20); the real gain is measured by the
  -- faster test on the fake car (test_line_track). Guarded: not slower.
  T.ok(tl <= tc, "T not above the centre line's: " .. tl .. " vs " .. tc)
  T.ok(allFinite(path), "finite")
  checkBounds(path, nodes, seen, "winding")
  T.ok(ms < 40, "build time " .. ms .. " ms")
end)

T.test("path line: the lane counts reach the bounds (lane mode sees the lanes through path.build)", function()
  -- 7 m road, nodes every 3 m (off the 2 m grid): 1+1 for the first 150 m,
  -- one-way 2+0 after it; the input's own lane counts, not interpolated
  local nodes = {}
  for i = 0, 100 do
    local x = i * 3
    nodes[#nodes + 1] = {x = x, y = 0, z = 0, hw = 3.5, lf = x < 150 and 1 or 2, lb = x < 150 and 1 or 0}
  end
  local seen = {}
  local fn = LN.bounds("lane", LINE_CAR)
  local o = {bounds = function(pts)
    seen.pts = pts
    seen.lo, seen.hi = fn(pts)
    return seen.lo, seen.hi
  end}
  for k, v in pairs(LINE_OPTS) do o[k] = v end
  local path = P.build(nodes, o)
  T.ok(path.line and path.line.ok, "solved")
  local twoWay, oneWay = 0, 0
  for i, p in ipairs(path.pts) do
    T.ok(p.lf ~= nil and p.lb ~= nil, "sample " .. i .. " carries lf, lb")
    -- the segment's start node's counts: a sample below 150 m lies on a
    -- segment that starts below it
    if p.s < 147 then
      T.ok(p.lf == 1 and p.lb == 1, "1+1 at " .. p.s)
      T.ok(seen.lo[i] > 0, string.format("1+1 at %.0f m: the right half (lo %.3f)", p.s, seen.lo[i]))
      T.ok(p.dev >= seen.lo[i] - 1e-9, "the line on the right half at " .. p.s)
      twoWay = twoWay + 1
    elseif p.s > 175 and p.s < 280 then
      T.ok(p.lf == 2 and p.lb == 0, "2+0 at " .. p.s)
      T.ok(seen.lo[i] < 0, string.format("one-way at %.0f m: the full road (lo %.3f)", p.s, seen.lo[i]))
      oneWay = oneWay + 1
    end
  end
  T.ok(twoWay > 50 and oneWay > 30, "both parts sampled " .. twoWay .. " / " .. oneWay)
  local e = path.pts[path.n]
  T.ok(e.lf == 2 and e.lb == 0, "the end point carries the last node's lanes")
  -- without lane counts the samples carry none (lane = full)
  local plain = P.build(line(20, 3, 0), LINE_OPTS)
  for i, p in ipairs(plain.pts) do T.ok(p.lf == nil and p.lb == nil, "no lanes given at " .. i) end
end)

-- 0.4.1: a capped line solve is polished. A previous window's bound sides
-- that no longer belong (every other sample on the opposite bound of a
-- narrow corridor, both within WARM_TOL of the previous line) start the
-- active set on a zigzag; capped after 1-3 solves (ACTIVE_MAX_LINE) the
-- unpolished line keeps it (|k| ~0.1 1/m from sample to sample: the
-- profile braked for such spikes), the polished one is straight. Within
-- the bounds, the anchored samples kept, finite, and the energy lower.
T.test("path line: a capped solve from wrong warm sides -> polished, no one-sample spikes", function()
  local route = {}
  for x = 0, 400, 10 do route[#route + 1] = {x = x, y = 0, z = 0, hw = 3.5} end
  local cap0, pol0 = P.ACTIVE_MAX_LINE, P.LINE_POLISH
  local function solve(cap, pol)
    P.ACTIVE_MAX_LINE, P.LINE_POLISH = cap, pol
    local prev = P.build(route, LINE_OPTS)
    for j, q in ipairs(prev.pts) do
      if q.s >= 100 and q.s <= 200 then q.bnd = j % 2 == 0 and 1 or -1 end
    end
    local lo, hi = {}, {}
    local opts = {hw = 3, corridor = CORR, corridorZ = 0.35, anchor = {path = prev, untilS = 4, fromS = 0},
      bounds = function(pts)
        for i = 1, #pts do lo[i], hi[i] = -0.1, 0.1 end
        return lo, hi
      end}
    local ok, path = pcall(P.build, route, opts)
    P.ACTIVE_MAX_LINE, P.LINE_POLISH = cap0, pol0
    if not ok then error(path) end
    local kmax, energy = 0, 0
    for i, p in ipairs(path.pts) do
      T.ok(isNum(p.dev) and isNum(p.k), "finite at " .. i)
      T.ok(p.dev >= lo[i] - 1e-9 and p.dev <= hi[i] + 1e-9, "within the bounds at " .. i .. ": " .. p.dev)
      if p.s <= 4 then T.near(p.dev, 0, 1e-9, "anchored at " .. p.s) end
      kmax, energy = math.max(kmax, math.abs(p.k)), energy + p.k * p.k * path.step
    end
    T.ok(path.line and path.line.ok, "solved")
    return path, kmax, energy
  end
  for _, cap in ipairs({1, 3}) do
    local raw, kRaw, eRaw = solve(cap, 0)
    local pol, kPol, ePol = solve(cap, 8)
    T.ok(not raw.line.converged and not pol.line.converged, "capped at " .. cap)
    T.ok(kRaw > 0.05, string.format("cap %d: without the polish the zigzag stays: |k| %.4f", cap, kRaw))
    T.ok(kPol < 1e-3, string.format("cap %d: polished, no spike: |k| %.5f", cap, kPol))
    T.ok(ePol <= eRaw, string.format("cap %d: the energy does not grow: %.3e <= %.3e", cap, ePol, eRaw))
  end
  T.eq(P.ACTIVE_MAX_LINE, cap0, "the cap restored")
end)

-- 0.4.7 d2 fix 7: a junction's mouth and the lane mode's empty corner
-- (path cornerOf MOUTH_MAX, openCorners, widenMouths). A single route node
-- turning 90 deg right at (0, 200), hw 2.9 on both legs, the junction node's
-- own radius 3.8 (its roads' average half-width); the car's half-width 1.01,
-- the inset 1.01 + EDGE_MARGIN + TRACK_FLOOR = 1.61: c = 1.29 m.
do
  local LN = require("fearless/line")
  local EDGE = require("fearless/edge")
  local HALF = 1.01
  local INSET = HALF + LN.EDGE_MARGIN + LN.TRACK_FLOOR
  local function jNodes(junction, lanes)
    local out = {}
    for y = 0, 180, 20 do out[#out + 1] = {x = 0, y = y, z = 0, hw = 2.9} end
    out[#out + 1] = {x = 0, y = 200, z = 0, hw = 3.8, junction = junction or nil}
    for x = 20, 260, 20 do out[#out + 1] = {x = x, y = 200, z = 0, hw = 2.9} end
    if lanes then for _, p in ipairs(out) do p.lf, p.lb = 1, 1 end end
    return out
  end
  local function fullFn() return LN.bounds("full", {halfWidth = HALF}, {trackMin = LN.TRACK_FLOOR}) end
  local function build(nodes, arc, extra)
    local o = {hw = 3, corridor = 0.75, corridorZ = 0.35, bounds = fullFn(), cornerArc = arc}
    for k, v in pairs(extra or {}) do o[k] = v end
    return P.build(nodes, o)
  end
  -- the solved line's deepest inside offset (dev > 0: right) and its sharpest k near the corner
  local function cornerLine(path)
    local dev, kMax = -math.huge, 0
    for _, p in ipairs(path.pts) do
      if math.abs(p.x) < 30 and math.abs(p.y - 200) < 30 then
        dev, kMax = math.max(dev, p.dev or 0), math.max(kMax, math.abs(p.k or 0))
      end
    end
    return dev, kMax
  end

  T.test("junction mouth: a junction node's 90 deg corner gets the legs' inner edge corner as its apex room", function()
    local plain = build(jNodes(false), {inset = INSET})
    local mouth = build(jNodes(true), {inset = INSET})
    T.ok(plain.line and plain.line.ok and mouth.line and mouth.line.ok, "both lines solved")
    local c0, c1 = plain.corners and plain.corners[1], mouth.corners and mouth.corners[1]
    T.ok(c0 and c1, "both have the corner arc")
    local h = 2.9 - INSET
    T.near(c0.c, h, 1e-6, "the apex room hw_min - inset")
    T.near(c0.hwMin, 2.9, 1e-6, "hw_min: the legs' (the junction node's 3.8 never widens it)")
    T.ok(c0.mouth ~= true and c1.mouth == true and c1.junction == true, "the mouth only at the junction node")
    -- today's R: the apex h from the crossing; the mouth's: h / cos 45 from it
    T.near(c0.R, h / (1 / math.cos(math.pi / 4) - 1), 0.05, "the plain arc's R")
    T.near(c1.R, h / (1 - math.cos(math.pi / 4)), 0.05, "the mouth's R (the inset edges' corner)")
    local d0, k0 = cornerLine(plain)
    local d1, k1 = cornerLine(mouth)
    print(string.format("    R %.2f -> %.2f, inside dev %.2f -> %.2f, k max %.3f -> %.3f", c0.R, c1.R, d0, d1, k0, k1))
    T.ok(d1 > d0 + 0.2 and d1 <= h / math.cos(math.pi / 4) + 0.05,
      "the line cuts deeper, within the mouth's apex (" .. string.format("%.2f", d1) .. ")")
    T.ok(k1 < k0, "the line's sharpest k is lower")
  end)

  -- (73a, 0.4.18 log 003251) the car's limit is checked against the road's
  -- own arc: its apex within the room h across both legs (h / cos 45 out on
  -- the bisector), not h on it (k 1.4x too high: bends parked as turn_room);
  -- the line's reference arc stays
  T.test("turn record: a 90 deg corner's k for the car's limit is the arc within h across both legs", function()
    local h = 2.9 - INSET
    local kT = (1 - math.cos(math.pi / 4)) / h
    local function turns(kMax)
      local p = build(jNodes(false), {inset = INSET, kMax = kMax})
      return p, p.turns
    end
    local p1, t1 = turns(kT * 1.1)
    T.ok(t1 == nil or #t1 == 0, "the road's arc within kMax: no record")
    T.near(p1.corners[1].R, h / (1 / math.cos(math.pi / 4) - 1), 0.05, "the line's reference arc unchanged")
    local _, t2 = turns(kT * 0.9)
    T.ok(t2 and t2[1] ~= nil, "a sharper limit: the record")
    if t2 and t2[1] then T.near(t2[1].k, kT, 0.005, string.format("its k %.3f (across the legs)", t2[1].k)) end
  end)

  T.test("junction mouth: a bad edge record at the mouth (no_ground) keeps today's arc", function()
    local plain = build(jNodes(false), {inset = INSET})
    local map = EDGE.newMap()
    -- the inner corner: the incoming leg's right edge near the crossing, outward normal +x
    EDGE.record(map, 2.5, 198, 1, 0, false, "no_ground", 0, "right", nil, 0)
    EDGE.record(map, 2.5, 198, 0, -1, false, "no_ground", 0, "right", nil, 0)
    local function mouthOk(x, y, n1x, n1y, n2x, n2y)
      return EDGE.query(map, x, y, n1x, n1y) ~= "bad" and EDGE.query(map, x, y, n2x, n2y) ~= "bad"
    end
    local held = build(jNodes(true), {inset = INSET, mouthOk = mouthOk})
    local free = build(jNodes(true), {inset = INSET, mouthOk = function() return true end})
    T.ok(held.corners[1].mouth ~= true, "no mouth on the bad edge")
    T.near(held.corners[1].R, plain.corners[1].R, 1e-6, "the plain arc's R")
    T.ok(free.corners[1].mouth == true, "the mouth where the edge is not bad")
  end)

  -- (Codex review C1) the mouth's neighbours at 2 m wide (hw 6), the legs
  -- narrowed to hw 2.5 from 4 m on: the mouth's arc (R from the neighbours'
  -- hw) would sweep onto the narrow stretch, beyond both legs
  T.test("junction mouth: a mouth whose arc reaches a narrower stretch of the legs keeps today's arc", function()
    local function nodes(junction)
      local out = {}
      for y = 0, 180, 20 do out[#out + 1] = {x = 0, y = y, z = 0, hw = 2.5} end
      out[#out + 1] = {x = 0, y = 196, z = 0, hw = 2.5}
      out[#out + 1] = {x = 0, y = 198, z = 0, hw = 6}
      out[#out + 1] = {x = 0, y = 200, z = 0, hw = 6, junction = junction or nil}
      out[#out + 1] = {x = 2, y = 200, z = 0, hw = 6}
      out[#out + 1] = {x = 4, y = 200, z = 0, hw = 2.5}
      for x = 20, 260, 20 do out[#out + 1] = {x = x, y = 200, z = 0, hw = 2.5} end
      return out
    end
    local plain = build(nodes(false), {inset = INSET})
    local mouth = build(nodes(true), {inset = INSET})
    local c0, c1 = plain.corners and plain.corners[1], mouth.corners and mouth.corners[1]
    T.ok(c0 and c1, "both have the corner arc")
    if not (c0 and c1) then return end
    print(string.format("    plain R %.2f, junction R %.2f mouth %s", c0.R, c1.R, tostring(c1.mouth)))
    T.ok(c1.mouth ~= true, "no mouth: its sweep leaves the narrow legs")
    T.near(c1.R, c0.R, 1e-6, "today's arc")
    -- and a uniform mouth still widens (the sweep within the legs)
    local wide = build(jNodes(true), {inset = INSET})
    T.ok(wide.corners[1].mouth == true, "the uniform legs' mouth widens")
  end)

  -- (Codex review M4) the meeting zone is on the raw route's s: a sample
  -- past the corner's arc whose p.s the arc shortened below the zone's
  -- start is in the zone (its narrow test takes the bounds' own allowance)
  T.test("corner arc: a sample past the arc is in the meeting zone by its raw route s (p.sr), not its shortened s",
    function()
    local speed = function() return 5 end
    local needL = 2 * HALF + LN.LANE_DIV_MARGIN + LN.EDGE_MARGIN + LN.trackAllowance(5, 0, 0.2)
    local needB = 2 * HALF + LN.LANE_DIV_MARGIN + LN.EDGE_MARGIN + LN.trackAllowance(5, 0, 0.8)
    local hw = (needL + needB) / 2
    local nodes = jNodes(true, true)
    for _, p in ipairs(nodes) do p.hw = hw end
    local function laneBuild(zone)
      local fn = LN.bounds("lane", {halfWidth = HALF}, {trackMin = 0.8, speedAt = speed, speedLocal = speed,
        trackLocal = function() return 0.2 end, rhd = true, oncoming = zone})
      local s0 = {}
      local path = P.build(nodes, {hw = 3, corridor = 0.75, corridorZ = 0.35, cornerArc = {inset = INSET},
        bounds = function(pts)
          for i, q in ipairs(pts) do s0[i] = q.s end
          return fn(pts)
        end})
      return path, s0
    end
    local probe = laneBuild(nil)
    local sp = probe.corners and probe.corners[1]
    T.ok(sp ~= nil, "the corner arc")
    if not sp then return end
    local zone = {sA = sp.sB + 0.5, sZ = sp.sB + 40}
    local path, s0 = laneBuild(zone)
    local nShort, nIn, nBefore = 0, 0, 0
    for i, q in ipairs(path.pts) do
      local sr = q.sr or q.s
      if sr >= zone.sA + 0.05 and sr <= zone.sZ - 0.05 then
        nIn = nIn + 1
        T.ok(q.narrow == true, string.format("in the zone (raw s %.2f, s %.2f): narrow", sr, s0[i]))
        if s0[i] < zone.sA then nShort = nShort + 1 end
      elseif sr < sp.sA - 10 then
        nBefore = nBefore + 1
        T.ok(q.narrow ~= true, string.format("before the corner (s %.2f): not narrow", sr))
      end
    end
    print(string.format("    zone from %.2f (arc's end %.2f): %d samples in it, %d of them with s before it; %d before",
      zone.sA, sp.sB, nIn, nShort, nBefore))
    T.ok(nShort >= 1 and nIn >= 10 and nBefore >= 10, "the shortened samples tested")
  end)

  T.test("open corner: the lane mode's empty corner uses the whole road's bounds over its span", function()
    local lane = LN.bounds("lane", {halfWidth = HALF}, {trackMin = LN.TRACK_FLOOR, rhd = true})
    local arc = {inset = INSET}
    local function laneBuild(open)
      return P.build(jNodes(true, true), {hw = 3, corridor = 0.75, corridorZ = 0.35, bounds = lane, cornerArc = arc,
        boundsOpen = fullFn(), cornerOpenExt = 4.9, cornerOpen = function() return open end})
    end
    local shut, open = laneBuild(false), laneBuild(true)
    T.ok(shut.line and shut.line.ok and open.line and open.line.ok, "both lines solved")
    T.ok(open.corners[1].open == true and shut.corners[1].open ~= true, "the span marked open")
    -- left-hand traffic: the own lane is the left half; the right turn's inside is the oncoming half
    local hiMax, beyond, copen = -math.huge, 0, 0
    for _, p in ipairs(shut.pts) do hiMax = math.max(hiMax, p.dev - (p.bhi or math.huge)) end
    for _, p in ipairs(open.pts) do
      beyond = math.max(beyond, (p.dev or 0) - (p.bhi or math.huge), (p.blo or -math.huge) - (p.dev or 0))
      if p.copen then copen = copen + 1 end
    end
    local ds, ks = cornerLine(shut)
    local dop, kop = cornerLine(open)
    print(string.format("    lane line: inside dev %.2f, k max %.3f; open: %.2f, %.3f; %d samples open", ds, ks, dop, kop, copen))
    T.ok(hiMax <= 1e-3 and beyond <= 1e-3, "both lines within their bounds")
    T.ok(ds < 0, "shut: the line stays on the own (left) half")
    T.ok(dop > 0.5, "open: the line cuts over the inside (" .. string.format("%.2f", dop) .. ")")
    T.ok(kop < ks, "open: a wider line (k max lower)")
    T.ok(copen > 0, "samples marked copen")
    -- the lane bounds again past the span (+ the car's length)
    local sp = open.corners[1]
    for _, p in ipairs(open.pts) do
      if p.s > sp.uB + 4.9 + 10 then T.ok(not p.copen, "no copen beyond the span") break end
    end
  end)
end
