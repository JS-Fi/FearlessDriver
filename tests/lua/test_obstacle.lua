local commonPath = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(commonPath, 1, true) then package.path = commonPath .. package.path end
local T = require("testlib")
local O = require("fearless/obstacle")
local R = require("fake_rays")

local function straight(s)
  return {x = s, y = 0, z = 0, tx = 1, ty = 0}
end

local function rng(seed)
  return function()
    seed = seed * 16807 % 2147483647
    return (seed - 1) / 2147483646
  end
end

local function hit(s, lat)
  return {s = s, lat = lat or 0, h = 0.5, x = s, y = -(lat or 0), z = 0.5}
end

local function box(world, x0, x1, z0, z1)
  R.addBox(world, {min = {x = x0, y = -2, z = z0}, max = {x = x1, y = 2, z = z1}})
end

T.test("obstacle: straight box requires two distinct scans", function()
  local world = R.newWorld()
  box(world, 20.2, 21.2, 0, 1)
  local cast, tr = R.caster(world), O.newTracker()
  local hits = O.scan(straight, 0, 60, cast, {rng = rng(1)})
  T.ok(#hits > 1)
  for _, h in ipairs(hits) do
    T.near(h.s, 20, 0.3) T.near(h.x, 20, 0.3) T.near(h.y, -h.lat)
  end
  local events = O.update(tr, hits, 0)
  T.eq(#events, 1) T.eq(events[1].kind, "hit")
  T.eq(tr.clusters[1].hits, 1) T.eq(O.nearest(tr, 0), nil)
  T.eq(#O.update(tr, hits, 0), 0)
  T.eq(tr.clusters[1].hits, 1)
  events = O.update(tr, O.scan(straight, 0, 60, cast, {rng = rng(2)}), 0.1)
  T.eq(#events, 1) T.eq(events[1].kind, "confirmed")
  T.ok(O.nearest(tr, 0.1))
  T.eq(#O.update(tr, hits, 0.2), 0)
end)

for _, dimensions in ipairs({{19, 1}, {19.6, 1}, {19.9, 1}, {20, 1}, {20.2, 1}, {18, 6}}) do
  for _, seed in ipairs({1, 7, 42, 12345, 98765}) do
    local x0, length, initial = dimensions[1], dimensions[2], seed
    T.test("obstacle: phased box x=" .. x0 .. " length=" .. length .. " seed=" .. initial, function()
      local world, tr = R.newWorld(), O.newTracker()
      box(world, x0, x0 + length, 0, 1)
      local cast, opts = R.caster(world), {rng = rng(initial), surface = {}}
      local confirmed
      for frame = 0, 12 do
        local now = frame / 24
        O.update(tr, O.scan(straight, 0, 60, cast, opts), now)
        if O.nearest(tr, now) then confirmed = now break end
      end
      T.ok(confirmed and confirmed <= 0.5, "box confirmation deadline")
      T.near(O.nearest(tr, confirmed).s, x0, 0.01)
    end)
  end
end

T.test("obstacle: spike rejection detects a box on a fixed grid boundary", function()
  for _, x0 in ipairs({19, 19.6, 19.9, 20, 20.2}) do
    local world = R.newWorld()
    box(world, x0, x0 + 1, 0, 1)
    local opts = {phase = 0, rng = rng(42), surface = {}}
    for _ = 1, 3 do
      local hits = O.scan(straight, 0, 60, R.caster(world), opts)
      T.ok(#hits > 0, "fixed phase box at " .. x0)
      for _, h in ipairs(hits) do T.near(h.s, x0, 0.01) end
      T.near(opts.surface[40], x0 <= 20 and x0 + 1 >= 20 and 1 or 0, 1e-7)
    end
  end
end)

for _, lateral in ipairs({-1, -0.3, 0.4, 1.1}) do
  for _, seed in ipairs({1, 7, 12345, 98765}) do
    local lat, initial = lateral, seed
    T.test("obstacle: pole lateral " .. lat .. " seed " .. initial, function()
      local world = R.newWorld()
      R.addPole(world, {x = 22.5, y = -lat, r = 0.125, z0 = 0, z1 = 1.2})
      local cast, tr, random = R.caster(world), O.newTracker(), rng(initial)
      local confirmed
      for frame = 0, 12 do
        local now = frame / 24
        O.update(tr, O.scan(straight, 0, 60, cast, {rng = random}), now)
        if O.nearest(tr, now) then confirmed = now break end
      end
      T.ok(confirmed and confirmed <= 0.5, "pole confirmation deadline")
    end)
  end
end

T.test("obstacle: low bump and overhead roof are ignored", function()
  for _, dimensions in ipairs({{0, 0.4}, {2.2, 3}}) do
    local world = R.newWorld()
    box(world, 21, 22, dimensions[1], dimensions[2])
    local hits = O.scan(straight, 0, 60, R.caster(world), {rng = rng(42)})
    T.eq(#hits, 0)
  end
end)

for _, radius in ipairs({50, 250}) do
  for _, direction in ipairs({-1, 1}) do
    for _, offset in ipairs({-0.3, 0.3}) do
      local r, sign, dz = radius, direction, offset
      T.test("obstacle: vertical arc radius " .. r .. " sign " .. sign .. " nav offset " .. dz, function()
        local function ground(x)
          return sign * (math.sqrt(math.max(0, r * r - x * x)) - r)
        end
        local function at(s)
          local x = r * math.sin((s - 50) / r)
          return {x = x, y = 0, z = ground(x) + dz, tx = 1, ty = 0}
        end
        local world = R.newWorld({ground = ground})
        local opts = {rng = rng(77), surface = {}}
        for _ = 1, 60 do
          local hits = O.scan(at, 0, 100, R.caster(world), opts)
          T.eq(#hits, 0, "road must not look like an obstacle")
        end
      end)
    end
  end
end

for _, slope in ipairs({0, 0.2}) do
  for _, offset in ipairs({-0.3, 0.3}) do
    local grade, dz = slope, offset
    T.test("obstacle: radius 30 curve slope " .. grade .. " nav offset " .. dz, function()
      local function ground(x, y) return grade * x + grade * 0.5 * y end
      local function at(s)
        local theta = s / 30
        local x, y = 30 * math.sin(theta), 30 * (1 - math.cos(theta))
        return {x = x, y = y, z = ground(x, y) + dz, tx = math.cos(theta), ty = math.sin(theta)}
      end
      local world = R.newWorld({ground = ground})
      local opts = {rng = rng(33), surface = {}}
      for _ = 1, 60 do T.eq(#O.scan(at, 0, 100, R.caster(world), opts), 0) end
    end)
  end
end

T.test("obstacle tracker: window, near face, nearest and expiry", function()
  local tr = O.newTracker()
  local e = O.update(tr, {hit(21, 1)}, 0)
  T.eq(#e, 1) T.eq(e[1].kind, "hit")
  e = O.update(tr, {hit(20, -0.3)}, 0.3)
  T.eq(#e, 1) T.eq(e[1].kind, "confirmed")
  local c = O.nearest(tr, 0.3)
  T.eq(c.s, 20) T.eq(c.lat, -0.3) T.eq(c.x, 20) T.eq(c.y, 0.3)
  T.eq(c.first, 0) T.eq(c.last, 0.3) T.eq(c.hits, 2)
  O.update(tr, {hit(23)}, 0.3)
  T.eq(#tr.clusters, 2)
  O.update(tr, {hit(23)}, 0.4)
  T.eq(O.nearest(tr, 0.4, 21).s, 23)
  T.eq(O.nearest(tr, 0.4, 24), nil)
  T.eq(O.nearest(tr, 1.41), nil)
  e = O.update(tr, {}, 1.41)
  T.eq(#e, 2) T.eq(e[1].kind, "lost") T.eq(e[2].kind, "lost")
  T.eq(#tr.clusters, 0)
  T.eq(#O.update(tr, {}, 2), 0)
end)

-- 0.4.5 PF 3 (run A: confirmed at 195 m, dropped "lost" at 142 m after 1 s
-- without a hit, confirmed again at 55 m): the car's front at s 0, the
-- every-frame range to s 60.
T.test("obstacle tracker: a confirmed cluster ahead beyond the near range keeps HOLD_S, a passed or near one 1 s", function()
  local function confirmed(s)
    local tr = O.newTracker()
    O.update(tr, {hit(s)}, 0)
    O.update(tr, {hit(s)}, 0.4)
    O.update(tr, {hit(s)}, 0.6)
    T.ok(tr.clusters[1].confirmed)
    return tr
  end
  -- ahead, beyond the near range: no hit from t 0.6 until t 3, still the nearest at t 2
  local tr = confirmed(150)
  for i = 7, 20 do T.eq(#O.update(tr, {}, i / 10, -1, 60), 0) end
  T.eq(O.nearest(tr, 2, -1, nil, 60).s, 150)
  T.eq(O.nearest(tr, 2), nil) -- (an old caller without sMin: the 1 s expiry)
  T.eq(#O.update(tr, {}, 3.5, -1, 60), 0)
  local e = O.update(tr, {}, 3.61, -1, 60)
  T.eq(#e, 1) T.eq(e[1].kind, "lost")
  T.eq(O.nearest(tr, 3.61, -1, nil, 60), nil)
  -- passed: the car's front at s 155 (sMin 154): dropped after 1 s
  tr = confirmed(150)
  e = O.update(tr, {}, 1.7, 154, 215)
  T.eq(#e, 1) T.eq(e[1].kind, "lost")
  -- within the near range: 1 s
  tr = confirmed(50)
  T.eq(O.nearest(tr, 1.7, -1, nil, 60), nil)
  e = O.update(tr, {}, 1.7, -1, 60)
  T.eq(#e, 1) T.eq(e[1].kind, "lost")
  -- not confirmed: 1 s
  tr = O.newTracker()
  O.update(tr, {hit(150)}, 0)
  e = O.update(tr, {}, 1.1, -1, 60)
  T.eq(#e, 0) T.eq(#tr.clusters, 0)
end)

T.test("obstacle tracker: slow scans cannot confirm, recent scans can", function()
  local tr = O.newTracker()
  O.update(tr, {hit(20)}, 0)
  T.eq(#O.update(tr, {hit(20)}, 0.7), 0)
  T.eq(O.nearest(tr, 0.7), nil)
  T.eq(O.update(tr, {hit(20)}, 1)[1].kind, "confirmed")
end)

T.test("obstacle tracker: rolling window and custom need", function()
  local tr = O.newTracker({need = 3})
  O.update(tr, {hit(20)}, 0)
  O.update(tr, {hit(20)}, 0.4)
  T.eq(#O.update(tr, {hit(20)}, 0.7), 0)
  T.eq(O.nearest(tr, 0.7), nil)
  T.eq(O.update(tr, {hit(20)}, 0.8)[1].kind, "confirmed")
end)

T.test("obstacle tracker: stale cluster is replaced before association", function()
  local tr = O.newTracker()
  O.update(tr, {hit(20)}, 0)
  O.update(tr, {hit(20)}, 0.1)
  local e = O.update(tr, {hit(20)}, 1.2)
  T.eq(#e, 2) T.eq(e[1].kind, "lost") T.eq(e[2].kind, "hit")
  T.eq(O.nearest(tr, 1.2), nil)
  T.eq(tr.clusters[1].hits, 1)
end)

T.test("obstacle tracker: remap preserves state and drops unmapped clusters", function()
  local tr = O.newTracker()
  O.update(tr, {hit(20), hit(30)}, 0)
  O.update(tr, {hit(20), hit(30)}, 0.2)
  local c = O.nearest(tr, 0.2)
  O.remap(tr, function(cluster) if cluster.s == 20 then return cluster.s - 10 end end)
  T.eq(#tr.clusters, 1) T.eq(O.nearest(tr, 0.3), c)
  T.eq(c.s, 10) T.eq(c.x, 20) T.eq(c.hits, 2) T.eq(c.first, 0) T.eq(c.last, 0.2)
end)

T.test("obstacle: surface cache and measured 60/300 m ray budgets", function()
  for _, distance in ipairs({60, 300}) do
    local world, cache = R.newWorld(), {}
    local opts = {surface = cache, rng = rng(77), phase = 0}
    local _, first = O.scan(straight, 0, distance, R.caster(world), opts)
    local _, second = O.scan(straight, 0, distance, R.caster(world), opts)
    T.eq(first.chunks, distance / 5)
    T.eq(first.rays, first.chunks * 4 * 2)
    T.eq(first.surfaceRays, first.chunks + 1)
    T.eq(second.surfaceRays, 0) T.eq(second.rays, first.rays)
    T.eq(world.casts, first.rays + first.surfaceRays + second.rays)
  end
end)

T.test("obstacle: all cached phases eliminate new surface rays", function()
  for _, distance in ipairs({60, 300}) do
    local world, cache = R.newWorld(), {}
    local opts, cast = {surface = cache, rng = rng(12345)}, R.caster(world)
    for i = 0, 9 do
      opts.phase = i * 0.5
      O.scan(straight, 0, distance, cast, opts)
    end
    opts.phase = nil
    for _ = 1, 30 do
      local _, stats = O.scan(straight, 0, distance, cast, opts)
      T.eq(stats.surfaceRays, 0)
      T.eq(stats.rays, stats.chunks * 8)
      T.ok(stats.chunks == distance / 5 or stats.chunks == distance / 5 + 1)
    end
  end
end)

T.test("obstacle: custom surface bins and non-bin phases use exact cache keys", function()
  local world, cache = R.newWorld(), {}
  local cast = R.caster(world)
  local opts = {phase = 0.25, surfBin = 0.25, surface = cache, rng = rng(7)}
  local _, first = O.scan(straight, 0.25, 10.25, cast, opts)
  local _, second = O.scan(straight, 0.25, 10.25, cast, opts)
  T.eq(first.surfaceRays, 3) T.eq(second.surfaceRays, 0)
  T.ok(cache[1]) T.ok(cache[21]) T.ok(cache[41])
  opts.phase = 0.125
  local _, offBin = O.scan(straight, 0.125, 10.125, cast, opts)
  T.eq(offBin.surfaceRays, 3)
end)

T.test("obstacle: endpoint surface spikes and spike tolerance", function()
  for _, x0 in ipairs({0, 9}) do
    local world = R.newWorld()
    box(world, x0, x0 + 1, 0, 1)
    local origins = {}
    local baseCast = R.caster(world)
    local function cast(origin, dir, len)
      if dir.z ~= -1 then origins[#origins + 1] = origin.z end
      return baseCast(origin, dir, len)
    end
    O.scan(straight, 0, 10, cast, {phase = 0, heights = {0.5}, lanes = 1})
    T.near(origins[1], 0.5, 1e-7) T.near(origins[2], 0.5, 1e-7)
  end
  local world = R.newWorld()
  box(world, 19.6, 20.6, 0, 1)
  T.eq(#O.scan(straight, 0, 60, R.caster(world), {phase = 0, spikeTol = 2}), 0)
end)

T.test("obstacle: endpoint tail accepts boundary hits without extending the scan range", function()
  local world = R.newWorld()
  box(world, 10, 11, 0, 1)
  local hits = O.scan(straight, 0, 10, R.caster(world), {phase = 0})
  T.ok(#hits > 0)
  for _, h in ipairs(hits) do T.near(h.s, 10, 1e-7) end
  local outside = R.newWorld()
  box(outside, 10.001, 11, 0, 1)
  T.eq(#O.scan(straight, 0, 10, R.caster(outside), {phase = 0}), 0)
end)

T.test("obstacle: clipped boundaries are not persistently cached", function()
  local world, cache = R.newWorld(), {}
  local opts = {surface = cache, rng = rng(1), phase = 0}
  local _, first = O.scan(straight, 2, 12, R.caster(world), opts)
  local _, second = O.scan(straight, 2, 12, R.caster(world), opts)
  T.eq(first.chunks, 3) T.eq(first.surfaceRays, 4)
  T.eq(second.surfaceRays, 2) T.eq(cache[4], nil) T.eq(cache[24], nil) T.ok(cache[10]) T.ok(cache[20])
  local _, shifted = O.scan(straight, 5, 15, R.caster(world), opts)
  T.eq(shifted.surfaceRays, 1)
end)

T.test("obstacle: jitter strata, latCenter and unit ray direction", function()
  local offsets, n = {}, 0
  local function cast(origin, dir, len)
    T.near(dir.x * dir.x + dir.y * dir.y + dir.z * dir.z, 1)
    if dir.z == -1 then return 2 end -- the ground at navZ (a missed surface casts no chords)
    offsets[#offsets + 1] = -origin.y
    return len
  end
  O.scan(straight, 0, 5, cast, {phase = 0, latCenter = 2, heights = {0.5}, rng = function()
    n = n + 1 return n / 5
  end})
  T.eq(n, 4)
  for k, o in ipairs(offsets) do
    T.near(o, 2 - 1.3 + (k - 1 + k / 5) * 0.65)
  end
end)

T.test("obstacle: a missed surface makes the boundary unknown (no chords to it), empty ranges cast nothing", function()
  local calls, chords = 0, 0
  local function cast(origin, dir, len)
    calls = calls + 1
    if dir.z ~= -1 then chords = chords + 1 end
    return len
  end
  local cache = {}
  local _, stats = O.scan(straight, 0, 5, cast, {phase = 0, heights = {0.5}, surface = cache})
  T.eq(stats.surfaceRays, 2) T.eq(stats.surfaceMiss, 2) T.eq(stats.rays, 0) T.eq(stats.chunks, 0) T.eq(chords, 0)
  T.eq(cache[0], false) T.eq(cache[10], false)
  -- a cached miss is not cast again and stays unknown
  local _, again = O.scan(straight, 0, 5, cast, {phase = 0, heights = {0.5}, surface = cache})
  T.eq(again.surfaceRays, 0) T.eq(again.surfaceMiss, 2) T.eq(again.rays, 0) T.eq(chords, 0)
  local before = calls
  T.eq(#O.scan(straight, 5, 5, cast), 0)
  T.eq(#O.scan(straight, 6, 5, cast), 0) T.eq(calls, before)
end)

-- A2 (the 26.11. motorway play test): flat ground at z 10, navZ on it to s 100,
-- then falling 0.15 m/m (Earth's unloaded heights ramped towards 0). The surface
-- rays miss from s ~113.3 on; before the fix the misses fell back to navZ and the
-- last good boundary was lowered as a "spike": hits at s 106.8-113.6 in every phase.
T.test("obstacle: navZ falling under the ground (A2) -> no hits in any phase", function()
  local world = R.newWorld({ground = function() return 10 end})
  local function at(s) return {x = s, y = 0, z = s <= 100 and 10 or 10 - 0.15 * (s - 100), tx = 1, ty = 0} end
  for i = 0, 9 do
    local hits, stats = O.scan(at, 0, 200, R.caster(world), {phase = i * 0.5, rng = rng(7 + i), surface = {}})
    T.eq(#hits, 0, "phase " .. i * 0.5 .. ": first hit at s " .. tostring(hits[1] and hits[1].s))
    T.ok(stats.surfaceMiss >= 17, "the boundaries past s 113.3 missed: " .. stats.surfaceMiss)
  end
end)

-- One boundary (s 20) with navZ 2.5 m under the ground: its ray misses. Its
-- neighbours (navZ 1 m under the ground, corrections +1) keep the ground's height.
T.test("obstacle: one missed boundary -> no hit, its neighbours not lowered", function()
  local world = R.newWorld()
  local function at(s) return {x = s, y = 0, z = math.abs(s - 20) < 1e-9 and -2.5 or -1, tx = 1, ty = 0} end
  for _, from in ipairs({0, 15}) do
    local ends, base = {}, R.caster(world)
    local function cast(origin, dir, len)
      if dir.z ~= -1 then
        ends[#ends + 1] = origin.z
        ends[#ends + 1] = origin.z + dir.z * (len - 0.002)
      end
      return base(origin, dir, len)
    end
    local hits, stats = O.scan(at, from, 60, cast, {phase = 0, rng = rng(3), surface = {}})
    T.eq(#hits, 0, "from " .. from) T.eq(stats.surfaceMiss, 1)
    T.eq(stats.chunks, (60 - from) / 5 - 2, "the two chords at s 20 are not cast")
    for _, z in ipairs(ends) do T.ok(math.abs(z - 0.5) < 1e-6 or math.abs(z - 1) < 1e-6, "chord at ground + h: " .. z) end
  end
end)

-- A long obstacle covers 2-3 boundaries (its top is their surface): the phases in
-- which a chord meets its front face confirm it, like the 6 m box above.
for _, seed in ipairs({1, 7, 42, 12345, 98765}) do
  local initial = seed
  T.test("obstacle: a 12 m long obstacle on correct navZ is confirmed, seed " .. initial, function()
    local world, tr = R.newWorld(), O.newTracker()
    box(world, 30, 42, 0, 1)
    local cast, opts = R.caster(world), {rng = rng(initial), surface = {}}
    local confirmed
    for frame = 0, 12 do
      local now = frame / 24
      O.update(tr, O.scan(straight, 0, 80, cast, opts), now)
      if O.nearest(tr, now) then confirmed = now break end
    end
    T.ok(confirmed and confirmed <= 0.5, "long obstacle confirmation deadline")
    T.near(O.nearest(tr, confirmed).s, 30, 0.01)
  end)
end

T.test("obstacle: reach and stop thresholds guard unavailable brakes", function()
  T.eq(O.CONFIRM_S, 1) T.eq(O.REACH_MAX, 1500)
  T.near(O.reach(20, 5), 20 * O.CONFIRM_S + 40 + 50, 1e-9, "confirmation travel + braking + 50 m")
  T.near(O.reach(100, 5), 100 + 1000 + 50, 1e-9) T.eq(O.reach(200, 5), 1500) T.eq(O.reach(0, 5), 50)
  T.eq(O.reach(20, 0), 1500) T.eq(O.reach(20, -1), 1500)
  -- tConfirm and the budget's cap; the cap never exceeds REACH_MAX
  T.near(O.reach(20, 5, 0.5), 10 + 40 + 50, 1e-9, "tConfirm")
  T.eq(O.reach(100, 5, 1, 400), 400) T.eq(O.reach(20, 0, 1, 400), 400)
  T.eq(O.reach(200, 5, 1, 5000), 1500) T.eq(O.reach(20, 5, 1, -3), 0)
  T.near(O.reach(20, 5, nil, 1000), O.reach(20, 5), 1e-9, "defaults")
  T.eq(O.mustStop(61.9, 20, 5), true) T.eq(O.mustStop(62, 20, 5), false)
  T.eq(O.mustStop(9, 0, 5), true) T.eq(O.mustStop(10, 0, 5), false)
  T.eq(O.mustStop(1000, 20, 0), true) T.eq(O.mustStop(1000, 20, -1), true)
end)

T.test("obstacle: maxSpeed leaves room to confirm and stop inside the reach", function()
  for _, a in ipairs({1, 2.15, 3.9, 4.5, 8}) do
    for _, tc in ipairs({0.5, 1}) do
      local v = O.maxSpeed(a, tc, 5)
      T.ok(v > 0, "positive")
      T.ok(O.reach(v, a) - v * tc >= v * v / (2 * a) + 5 - 1e-6, "stops in time a=" .. a .. " t=" .. tc)
      local w = v + 0.5
      T.ok(O.reach(w, a) - w * tc < w * w / (2 * a) + 5, "the highest such speed a=" .. a .. " t=" .. tc)
    end
  end
  local v = O.maxSpeed(7.46, 1, 5, 300)
  T.near(v, 59.3, 0.1, "asphalt at the emergency 0.8 * 0.95 g in 300 m")
  T.near(v * 1 + v * v / (2 * 7.46) + 5, 300, 1e-6, "confirm and stop exactly inside 300 m")
  T.eq(O.reach(v, 7.46, 1, 300), 300)
  local top = O.maxSpeed(7.46, 1, 5)
  T.near(top * 1 + top * top / (2 * 7.46) + 5, 1500, 1e-6, "the default reach is REACH_MAX")
  T.near(O.maxSpeed(7.46, 1, 5, 9000), top, 1e-9, "a reach beyond REACH_MAX is clamped")
  T.eq(O.maxSpeed(0, 1, 5), 0) T.eq(O.maxSpeed(-1, 1, 5), 0) T.eq(O.maxSpeed(7.46, 1, 5, 4), 0)
  -- with a reach and the scan's tConfirm the same model holds
  for _, reach in ipairs({200, 540, 1250}) do
    local tc = O.confirmTime(0.27)
    local w = O.maxSpeed(7.46, tc, 5, reach)
    T.near(w * tc + w * w / (2 * 7.46) + 5, reach, 1e-6, "inside " .. reach .. " m")
    T.near(O.reach(w, 7.46, tc, reach), reach, 1e-6)
  end
end)

T.test("obstacle: the confirmation window and time follow the revisit bound", function()
  T.eq(O.confirmWindow(0.1), 0.5) T.eq(O.confirmWindow(0.2), 0.5)
  T.near(O.confirmWindow(0.3), 0.75, 1e-12) T.near(O.confirmTime(0.3), 1.05, 1e-12)
  T.near(O.confirmTime(0.1), 0.6, 1e-12)
  local tRev = 0.25 + 1 / 60
  T.near(O.confirmTime(tRev), 3.5 * tRev, 1e-12, "60 fps: 2.5 tRev + tRev")
end)

T.test("fake rays: ground, slabs, caps, tangency and inside origins", function()
  local world = R.newWorld()
  box(world, 10, 12, 0, 2)
  R.addPole(world, {x = 20, y = 0, r = 1, z0 = 0, z1 = 3})
  local cast = R.caster(world)
  T.near(cast({x = 0, y = 0, z = 1}, {x = 1, y = 0, z = 0}, 30), 10)
  T.near(cast({x = 11, y = 0, z = 1}, {x = 1, y = 0, z = 0}, 30), 8)
  T.near(cast({x = 20, y = 0, z = 5}, {x = 0, y = 0, z = -1}, 10), 2)
  T.near(cast({x = 15, y = 1, z = 1}, {x = 1, y = 0, z = 0}, 10), 5)
  T.near(cast({x = 20, y = 0, z = 1}, {x = 1, y = 0, z = 0}, 10), 10)
  T.near(cast({x = 0, y = 0, z = 1}, {x = 0, y = 0, z = -1}, 5), 1, 1e-7)
  T.eq(cast({x = 0, y = 0, z = -1}, {x = 0, y = 0, z = -1}, 5), 5)
  T.eq(cast({x = 0, y = 3, z = 1}, {x = 1, y = 0, z = 0}, 30), 30)
  T.eq(world.casts, 8)
end)

-- 0.4.5 PF fix 3 (Codex on PF 3): a held ghost at 80 m (confirmed beyond the
-- every-frame range, then no hit) absorbed the hits of a real box at 81.4 m
-- and kept its place; with the car's front at 81.1 m (sMin 80.1) the tracker
-- had no obstacle while the box 0.3 m ahead was hit. The face moves to the
-- hits once no hit confirmed it for 1 s within the every-frame range (or once
-- the front passed it); beyond that range the held face stays (nearer). The
-- box is the nearest until it is passed, then dropped within 1 s.
T.test("obstacle tracker: a held ghost's cluster moves to a real box's hits 1.4 m beyond it, the box is the nearest until passed",
  function()
  for _, t1 in ipairs({0.8, 2}) do
    local tr = O.newTracker()
    for _, t in ipairs({0, 0.4, 0.6}) do O.update(tr, {hit(80)}, t, -1, 60) end
    T.ok(tr.clusters[1].confirmed, "the ghost confirmed")
    -- the car's front at s 0 until t1, then 10 m/s; the box hit every 0.02 s while ahead of the front
    local t, moved, nils, last = 0.6, nil, 0, nil
    while t < 20 do
      t = t + 0.02
      local f = t < t1 and 0 or 10 * (t - t1)
      local sMin, sNear = f - 1, f + 60
      local ahead = t >= t1 and f < 81.4
      if ahead then last = t end
      O.update(tr, ahead and {hit(81.4, 0.2)} or {}, t, sMin, sNear)
      local cl = O.nearest(tr, t, sMin, nil, sNear)
      if ahead then
        if not cl then nils = nils + 1 end
        T.ok(not cl or cl.s <= 81.4 + 1e-9, "never beyond the box")
        if cl and cl.s == 81.4 and not moved then moved = f end
        if moved then T.eq(cl and cl.s, 81.4, string.format("the box at front %.2f (t1 %.1f)", f, t1)) end
        if f >= 81 and f < 81.4 then T.eq(cl and cl.s, 81.4, string.format("Codex's front at %.2f: the box", f)) end
      elseif last and t > last + 1.05 then
        T.eq(cl, nil, "passed: dropped within 1 s")
        break
      end
    end
    T.eq(nils, 0, "never nil while the box is ahead (t1 " .. t1 .. ")")
    -- the ghost's face enters the every-frame range at front 20 (1 s after its last hit by then)
    T.ok(moved and moved <= 20.5 + 1e-9, "moved at front " .. tostring(moved))
  end
end)


-- 0.4.5 PF fix 7 (Codex on fix 3): staggered hits (81.4, 82.8, 84.2, then
-- 85.3 m) moved a passed 80 m cluster to 85.3 m under its old id, which the
-- evasion had marked passed (the radar's skip); with the front at 84.96 m
-- the tracker had no obstacle (the old version gave it a new id). The hits
-- come from the obstacle's nearest part ahead of the front. A face never
-- moves past the front, and a pinned (skipped) cluster takes only hits at
-- its face: the others start a new cluster, tracked until passed (nil only
-- in the frame a new cluster is made: it confirms with the second scan).
-- 10 m/s: the faces move as the front passes them; 1 m/s: they go stale.
for _, v in ipairs({10, 1}) do
  T.test("obstacle tracker: staggered hits beyond a passed (skipped) cluster at " .. v
    .. " m/s start a new cluster, tracked until passed", function()
    local tr = O.newTracker()
    for _, t in ipairs({0, 0.4, 0.6}) do O.update(tr, {hit(80)}, t, -1, 60) end
    local passedId = tr.clusters[1].id
    T.ok(tr.clusters[1].confirmed, "the 80 m cluster confirmed")
    local function pinned(c) return c.id == passedId end
    local P = {81.4, 82.8, 84.2, 85.3}
    local t, f, frames, nils, last, at8496 = 0.6, 79, 0, 0, nil, nil
    while t < 60 do
      t = t + 0.02
      f = f + v * 0.02
      local sMin, sNear = f - 1, f + 60
      local s
      for _, x in ipairs(P) do if x >= f then s = x break end end
      if s then last = t end
      local id0 = tr.nextId
      O.update(tr, s and {hit(s, 0.2)} or {}, t, sMin, sNear, pinned)
      local cl = O.nearest(tr, t, sMin, pinned, sNear)
      if s then
        frames = frames + 1
        if not cl and tr.nextId == id0 then nils = nils + 1 end
        T.ok(not cl or (cl.id ~= passedId and cl.s <= s + 1e-9 and cl.s >= sMin),
          string.format("front %.2f: the obstacle (hit at %.1f): %s", f, s, cl and (cl.id .. "@" .. cl.s) or "nil"))
        if f >= 84.8 and f < 85.1 then at8496 = cl end -- (the frame nearest 84.96 m)
      elseif last and t > last + 1.05 then
        T.eq(cl, nil, "passed: dropped within 1 s")
        break
      end
    end
    T.ok(frames > 3 and nils == 0, "tracked while ahead: " .. frames .. " frames, nil (no new cluster) " .. nils)
    T.ok(at8496 and at8496.id ~= passedId, "Codex's front at 84.96: tracked under a new id")
  end)
end

return T
