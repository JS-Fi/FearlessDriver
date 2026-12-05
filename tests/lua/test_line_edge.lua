-- The road edge check of the own driver's full-road line on the fake car
-- (docs/v0.3.6-line-plan.md 3.3, 5, 10.6; 0.3.6 subtask 8.3 part B): the
-- edge probe (fearless/edge in fearless_vobstacle) narrows the line at a
-- ditch, a kerb and missing ground on the inside of a bend, keeps the whole
-- width on a flat road, a mixed contact grows that side's margin, the edge
-- guard drives the centre, and the limit search starts on the full line.
-- The car follows GE's window chain (chain_lib) on an 8 m road.
local T = require("testlib")
local S = require("sim")
local FC = require("fake_car")
local CL = require("chain_lib")
local R = require("fake_rays")
local P = require("fearless/path")
local PR = require("fearless/profile")
local G = require("fearless/grip")

local abs, max, min, huge = math.abs, math.max, math.min, math.huge
local HW = 4 -- m: an 8 m road
local NO_PROBE_CAP = 0.99 -- the limit search off (test_line_track)

local function fresh() return PR.defaults("test|edge|0", {model = "test", config = "edge", hash = "0"}) end

-- A profile whose asphalt lateral bins start converged at K0 (ok = est = K0,
-- c 1: test_grip_drive's searchProfile, the state where the search may begin).
local function searchProfile()
  local p = fresh()
  p.surfaces.ASPHALT = p.surfaces.ASPHALT or {}
  local bins = {}
  for i = 1, G.NBINS do bins[i] = {G.K0, G.K0, 1, 1, 0, 0} end
  p.surfaces.ASPHALT.lat = bins
  return p
end

-- The car's four body corners (as test_line_track's).
local function corners(car)
  local p = FC.DEFAULTS
  local front = p.wheelbase * (1 - p.frontWeight) + FC.OVERHANG
  local rear = p.wheelbase * p.frontWeight + FC.OVERHANG
  local half = (p.track + 0.25) / 2
  local c, s = math.cos(car.th), math.sin(car.th)
  local out = {}
  for _, f in ipairs({front, -rear}) do
    for _, side in ipairs({1, -1}) do
      out[#out + 1] = {x = car.x + f * c + side * half * s, y = car.y + f * s - side * half * c}
    end
  end
  return out
end

-- A 100 m straight, a right bend R 60 m through 90 degrees, 200 m straight:
-- the bend's inside is the right (+ lat). BEND = its s range on the raw route.
local BENDY = {{len = 100}, {r = 60, deg = 90, right = true}, {len = 200}}
local BEND = {100, 100 + 60 * math.pi / 2}

-- One run (see test_line_track's drive). opts: segs, line, cap, mu, v0,
-- ground(s, lat) -> z (the road's cross-section, raw route s / lat), mat(s,
-- lat) -> material id at a wheel, each(game, st, plan, raw), maxS, profile.
local function drive(opts)
  local saved = CL.HW
  CL.HW = HW
  local nodes = CL.route(opts.segs or BENDY, 5, 0)
  local raw = P.build(nodes, {hw = HW, smoothIter = 0, smoothZIter = 0})
  local hint = nil
  local function at(x, y)
    local pr = P.project(raw, x, y, hint)
    hint = pr.i
    return pr.s, pr.lat
  end
  local world = R.newWorld(opts.ground and {ground = function(x, y) return opts.ground(at(x, y)) end} or nil)
  local v0 = opts.v0 or 10
  local car = {speed = v0, frictionCoefScale = opts.mu or 1, world = world}
  if opts.mat then
    car.wheelMaterial = function(i, c)
      -- wheels 0 FL, 1 FR, 2 RL, 3 RR at the axles' track
      local p = c.p
      local f = (i < 2) and p.wheelbase * (1 - p.frontWeight) or -p.wheelbase * p.frontWeight
      local side = (i % 2 == 1) and 1 or -1
      local cs, sn = math.cos(c.th), math.sin(c.th)
      return opts.mat(at(c.x + f * cs + side * p.track / 2 * sn, c.y + f * sn - side * p.track / 2 * cs))
    end
  end
  local game = CL.newGame(car)
  CL.start(game, nodes, raw, v0, opts.profile or fresh(), string.format('line = %q, cap = %s', opts.line or "full",
    tostring(opts.cap or NO_PROBE_CAP)))
  local feed = CL.feeder(game, nodes, raw, FC.speed)
  local res = {t = nil, game = game, raw = raw, devMax = 0, ms = {}, okAhead = {}}
  while game.t < (opts.maxS or 60) do
    feed.tick()
    S.step(game)
    local vown = CL.vown(game)
    local st = vown and vown.debugState()
    if not st then break end
    local plan = vown.plan()
    if plan and plan.mode == "drive" then
      if plan.dev then res.devMax = max(res.devMax, abs(plan.dev)) end
      if plan.path_ms then res.ms[#res.ms + 1] = plan.path_ms end
      -- the probe's reach, not the route's end: while 250 m of route are left
      if plan.edge_ok and game.t > 2 and P.project(raw, game.car.x, game.car.y).s < raw.length - 250 then
        res.okAhead[#res.okAhead + 1] = plan.edge_ok
      end
      if opts.each then opts.each(game, st, plan, raw) end
    end
    if not res.t and P.project(raw, game.car.x, game.car.y).s >= raw.length - 30 then res.t = game.t break end
  end
  -- end the run: its line summary comes with the back-end's stop
  CL.cmd(game, 'fearless_vdrive.disable("r1", "test")')
  for _ = 1, 3 do S.step(game) end
  CL.HW = saved
  res.trail = CL.trail(game)
  return res
end

local function msgs(game, kind)
  local out = {}
  for _, m in ipairs(game.vmsgs) do if m.kind == kind then out[#out + 1] = m end end
  return out
end

local function pct(xs, q)
  if #xs == 0 then return -1 end
  local c = {}
  for i, x in ipairs(xs) do c[i] = x end
  table.sort(c)
  return c[math.max(1, math.ceil(q * #c))]
end

-- The bend's corners: the largest lat (right-positive) of any corner while
-- the car is in BEND, and the largest |lat| anywhere.
local function cornerWatch()
  local w = {inside = -huge, any = 0}
  function w.each(g, _, _, raw)
    for _, q in ipairs(corners(g.car)) do
      local pr = P.project(raw, q.x, q.y)
      w.any = max(w.any, abs(pr.lat))
      if pr.s >= BEND[1] and pr.s <= BEND[2] then w.inside = max(w.inside, pr.lat) end
    end
  end
  return w
end

local function noGuardStop(r, what)
  T.ok(r.t ~= nil, what .. ": reached the end: " .. r.trail)
  T.ok(not r.trail:find("off_road", 1, true) and not r.trail:find("lost_control", 1, true),
    what .. ": no guard stop: " .. r.trail)
end

-- The inside of the bend from INSIDE_LAT m on: the edge point (3.6 m) lies
-- there, the midpoint (1.8 m) not.
local INSIDE_LAT = 2.5
local function insideBend(s, lat) return s >= BEND[1] - 5 and s <= BEND[2] + 5 and lat > INSIDE_LAT end

T.test("line edge: a flat wide road keeps the whole width; the probe covers 200 m at 40 m/s", function()
  local w = cornerWatch()
  local r = drive({each = w.each})
  noGuardStop(r, "flat")
  local sum = msgs(r.game, "line_summary")[1]
  print(string.format("line edge flat: dev max %.2f m, bend corner lat max %.2f m (any %.2f), edge_bad %s,"
    .. " rebuilds %s, path_ms p50 %.2f max %.2f", r.devMax, w.inside, w.any, tostring(sum and sum.edge_bad),
    tostring(sum and sum.rebuilds), pct(r.ms, 0.5), pct(r.ms, 1)))
  -- the bend's apex reaches the inside bound (hw - car half-width - 0.4 -
  -- 0.2 = 2.48 m; 8.2's full line)
  T.ok(r.devMax >= 2.2, "the line uses the width: dev max " .. r.devMax)
  T.ok(w.inside >= INSIDE_LAT + 0.3, "the apex corners at the inside edge: " .. w.inside)
  T.ok(w.any <= HW, "the corners within hw: " .. w.any)
  T.ok(sum and sum.edge_bad == 0, "no edge rejected")
  -- 40 m/s on a 1.5 km straight: the accepted reach ahead of the car
  local fast = drive({segs = {{len = 1500}}, v0 = 40, maxS = 30})
  print(string.format("line edge coverage at 40 m/s: edge_ok p10 %.0f m, p50 %.0f m, min %.0f m (%d samples)",
    pct(fast.okAhead, 0.1), pct(fast.okAhead, 0.5), pct(fast.okAhead, 0), #fast.okAhead))
  T.ok(#fast.okAhead > 0 and pct(fast.okAhead, 0.1) >= 150, "the probe keeps >= 150 m accepted ahead at 40 m/s")
end)

for _, case in ipairs({
  {name = "ditch", reason = "ditch", z = -0.4},
  {name = "kerb", reason = "kerb", z = 0.15},
  {name = "missing ground", reason = "no_ground", z = -50},
}) do
  T.test("line edge: a " .. case.name .. " on the bend's inside keeps the line off it", function()
    local w = cornerWatch()
    local r = drive({each = w.each, ground = function(s, lat) return insideBend(s, lat) and case.z or 0 end})
    noGuardStop(r, case.name)
    local ev, reasons = msgs(r.game, "edge"), {}
    for _, e in ipairs(ev) do reasons[e.reason] = (reasons[e.reason] or 0) + 1 end
    local sum = msgs(r.game, "line_summary")[1]
    print(string.format("line edge %s: bend corner lat max %.2f m, edge events %d (%s %d), in anchor %s,"
      .. " edge_bad %s, rebuilds %s, dev max %.2f", case.name, w.inside, #ev, case.reason, reasons[case.reason] or 0,
      tostring(sum and sum.edge_anchor), tostring(sum and sum.edge_bad), tostring(sum and sum.rebuilds), r.devMax))
    T.ok((reasons[case.reason] or 0) >= 1, "an edge event " .. case.reason)
    T.ok(w.inside <= INSIDE_LAT, string.format("the corners stay off the %s: %.2f m", case.name, w.inside))
    T.ok(w.any <= HW, "the corners within hw: " .. w.any)
    T.ok(sum and sum.edge_bad >= 1, "the summary counts the rejection")
  end)
end

T.test("line edge: a mixed contact at the line's edge grows that side's margin", function()
  -- the road is really 6 m (asphalt to 3 m), the radius says 8 m: dirt
  -- beyond, flat (the probe accepts it)
  local r = drive({mat = function(_, lat) return abs(lat) > 3.0 and FC.DIRT or FC.ASPHALT end})
  noGuardStop(r, "mixed")
  local ev = msgs(r.game, "edge")
  local mixed = nil
  for _, e in ipairs(ev) do if e.reason == "mixed" then mixed = mixed or e end end
  local sum = msgs(r.game, "line_summary")[1]
  print(string.format("line edge mixed: %d edge events, first mixed %s margin %s; summary edge_m_l %s edge_m_r %s",
    #ev, mixed and mixed.side or "-", mixed and tostring(mixed.margin) or "-", tostring(sum and sum.edge_m_l),
    tostring(sum and sum.edge_m_r)))
  T.ok(mixed ~= nil, "an edge event mixed")
  T.ok(mixed and mixed.margin >= 0.3 - 1e-9, "its side's margin grew")
  T.ok(sum and (sum.edge_m_l > 0 or sum.edge_m_r > 0), "the run keeps the margin")
end)

T.test("line edge: the edge guard drives the centre after two corner crossings within 10 s", function()
  -- the car is thrown sideways twice (a gust), 3 s apart, towards the
  -- nearer edge until its outer corners are 0.3 m beyond hw: two separate
  -- crossings within 10 s
  local throws, done = {4, 7}, 0
  local half = (FC.DEFAULTS.track + 0.25) / 2
  local r = drive({each = function(g, _, _, raw)
    if done < #throws and g.t >= throws[done + 1] then
      done = done + 1
      local lat = P.project(raw, g.car.x, g.car.y).lat
      local sg = lat >= 0 and 1 or -1
      local d = sg * (HW + 0.3 - abs(lat) - half)
      g.car.x, g.car.y = g.car.x + math.sin(g.car.th) * d, g.car.y - math.cos(g.car.th) * d
    end
  end})
  local line = nil
  for _, m in ipairs(msgs(r.game, "line")) do if m.why == "edge_unclear" then line = m end end
  local sum = msgs(r.game, "line_summary")[1]
  print(string.format("line edge guard: line event %s, summary line %s, trail %s", line and line.value or "-",
    tostring(sum and sum.line), r.trail:sub(1, 160)))
  T.ok(line ~= nil and line.value == "centre", "a line event centre, why edge_unclear")
  -- (0.4.3 L1 4b: the centre lasts until EDGE_CLEAN_M clean; the guard fires ~70 m into this 394 m route,
  -- which ends 30 m early: under 300 m of it are left, so the run still ends on the centre line)
  T.ok(sum and sum.line == "centre", "the run ends on the centre line")
end)

-- 0.4.3 L1 item 4b: the edge guard's centre line is temporary. As above on a 700 m straight: after
-- EDGE_CLEAN_M (300 m) without a new bad cell the line goes back to the full road (lineWhy edge_clean);
-- a kerb along both edges keeps giving bad cells and the centre stays.
local function guardRun(ground)
  local throws, done = {4, 7}, 0
  local half = (FC.DEFAULTS.track + 0.25) / 2
  local r = {}
  local res = drive({segs = {{len = 700}}, maxS = 150, ground = ground, each = function(g, st, _, raw)
    local pr = P.project(raw, g.car.x, g.car.y)
    if done < #throws and g.t >= throws[done + 1] then
      done = done + 1
      local sg = pr.lat >= 0 and 1 or -1
      local d = sg * (HW + 0.3 - abs(pr.lat) - half)
      g.car.x, g.car.y = g.car.x + math.sin(g.car.th) * d, g.car.y - math.cos(g.car.th) * d
    end
    if st.lineNow == "centre" and not r.centreS then r.centreS = pr.s end
    if r.centreS and st.lineNow == "full" and not r.fullS then r.fullS = pr.s end
  end})
  r.game, r.trail = res.game, res.trail
  r.clean = nil
  for _, m in ipairs(msgs(res.game, "line")) do if m.why == "edge_clean" then r.clean = m end end
  r.sum = msgs(res.game, "line_summary")[1]
  return r
end

T.test("line edge: the edge guard's centre goes back to the full road after a 300 m clean stretch, stays while a "
  .. "kerb keeps giving bad records", function()
  local r = guardRun(nil)
  print(string.format("line edge clean: centre at s %s, full again at s %s (%s m later), line event %s",
    tostring(r.centreS and math.floor(r.centreS)), tostring(r.fullS and math.floor(r.fullS)),
    tostring(r.fullS and r.centreS and math.floor(r.fullS - r.centreS)), tostring(r.clean and r.clean.value)))
  T.ok(r.centreS ~= nil, "the guard set the centre: " .. r.trail:sub(1, 160))
  T.ok(r.clean ~= nil and r.clean.value == "full", "a line event full, why edge_clean")
  T.ok(r.fullS and r.fullS - r.centreS >= 290 and r.fullS - r.centreS <= 360, string.format("about 300 m later: %s",
    tostring(r.fullS and r.fullS - r.centreS)))
  local k = guardRun(function(s, lat) return (s > 30 and abs(lat) > HW - 0.4) and 0.15 or 0 end)
  print(string.format("line edge kerb: centre at s %s, full again at s %s, summary line %s",
    tostring(k.centreS and math.floor(k.centreS)), tostring(k.fullS), tostring(k.sum and k.sum.line)))
  T.ok(k.centreS ~= nil, "kerb: the guard set the centre: " .. k.trail:sub(1, 160))
  T.eq(k.clean, nil, "kerb: no edge_clean")
  T.ok(k.sum and k.sum.line == "centre", "kerb: the run ends on the centre line")
end)

T.test("line edge: the limit search starts in a bend on the full line and the car stays on the road", function()
  local WINDING = {{len = 60}, {r = 60, deg = 90}, {len = 30}, {r = 40, deg = 100, right = true}, {len = 40},
    {r = 120, deg = 60}, {len = 20}, {r = 80, deg = 80, right = true}, {r = 150, deg = 45}, {len = 30},
    {r = 50, deg = 120}, {len = 40}, {r = 100, deg = 70, right = true}, {len = 60}}
  local runs = {}
  for _, line in ipairs({"full", "centre"}) do
    local worst = 0
    local r = drive({segs = WINDING, line = line, cap = 1, maxS = 200, profile = searchProfile(), each = function(g, _, _, raw)
      for _, q in ipairs(corners(g.car)) do worst = max(worst, abs(P.project(raw, q.x, q.y).lat)) end
    end})
    local probes, whys = 0, {}
    for _, l in ipairs(msgs(r.game, "learn")) do
      whys[tostring(l.why)] = true
      if l.why == "probe" then probes = probes + 1 end
    end
    local wl = {}
    for k in pairs(whys) do wl[#wl + 1] = k end
    print("line edge search " .. line .. ": learn whys " .. table.concat(wl, ","))
    runs[line] = {r = r, worst = worst, probes = probes}
  end
  local f, c = runs.full, runs.centre
  print(string.format("line edge search (cap 1, mu 1): full %.2f s (%d probe events, corners %.2f m),"
    .. " centre %.2f s (%d, %.2f m)", f.r.t or -1, f.probes, f.worst, c.r.t or -1, c.probes, c.worst))
  noGuardStop(f.r, "full")
  T.ok(f.probes >= 1, "the search ran on the full line: " .. f.probes)
  T.ok(f.worst <= HW, "the corners within hw: " .. f.worst)
end)
