-- fearless/line: the full-road corridor's bounds (docs/v0.3.6-line-plan.md 3.1, 5).
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local L = require("fearless/line")

local CAR = {halfWidth = 0.95}
local STEP = 2

-- Path-like samples every STEP m: hwAt(s), kAt(s) (default 0), givenAt(s) (default true).
local function samples(len, hwAt, kAt, givenAt)
  local pts = {}
  for i = 0, math.floor(len / STEP) do
    local s = i * STEP
    local given = true
    if givenAt then given = givenAt(s) end
    pts[#pts + 1] = {s = s, x = s, y = 0, hw = hwAt(s), hwGiven = given, k = kAt and kAt(s) or 0, dev = 0}
  end
  return pts
end

local function full(pts) return L.bounds("full", CAR)(pts) end

-- the magnitude on a wide-enough road of half-width hw (curvature k, nil =
-- straight)
local function mag(hw, k) return math.min(hw, L.HW_MAX) - CAR.halfWidth - L.EDGE_MARGIN - L.track(nil, k or 0) end

T.test("line bounds: centre builds without bounds, a bad car or mode too; lane is a function (0.4.0 10.3)", function()
  T.eq(L.bounds("centre", CAR), nil, "centre: nil")
  T.eq(type(L.bounds("lane", CAR)), "function", "lane: a function (test_line_lane)")
  T.eq(L.bounds("lane", {}), nil, "lane without halfWidth")
  T.eq(L.bounds("full", {}), nil, "no halfWidth")
  T.eq(L.bounds("full", nil), nil, "no car")
  T.eq(L.bounds("full", {halfWidth = 0 / 0}), nil, "NaN halfWidth")
  T.eq(L.bounds("sideways", CAR), nil, "unknown mode")
  T.eq(type(L.bounds("full", CAR)), "function", "full: a function")
end)

T.test("line bounds: an even 8 m road gives +-(hw - halfWidth - margin - track)", function()
  local pts = samples(400, function() return 4 end)
  local lo, hi = full(pts)
  T.eq(#lo, #pts, "one lo per sample")
  for i = 1, #pts do
    T.near(hi[i], mag(4), 1e-12, "hi at " .. i)
    T.near(lo[i], -mag(4), 1e-12, "lo at " .. i)
  end
  T.near(mag(4), 2.45, 1e-12, "4 - 0.95 - 0.4 - 0.2")
end)

T.test("line bounds: a junction node's radius spike does not widen the corridor", function()
  -- one node 12 m wide in the half-width (a junction), interpolated over +-2 m
  local pts = samples(400, function(s) return (s >= 198 and s <= 202) and 12 or 4 end)
  local lo, hi = full(pts)
  for i = 1, #pts do
    T.ok(hi[i] <= mag(4) + 1e-12 and lo[i] >= -mag(4) - 1e-12,
      string.format("no widening at s %.0f (%.2f / %.2f)", pts[i].s, lo[i], hi[i]))
  end
end)

T.test("line bounds: a narrowing reaches +-NARROW_REACH, and bounds narrow ahead at BOUND_SLOPE", function()
  -- the road narrows to hw 2.5 over 200..220 m
  local pts = samples(500, function(s) return (s >= 200 and s <= 220) and 2.5 or 4 end)
  local lo, hi = full(pts)
  -- the samples within the reach of the narrow stretch (a 2 m grid)
  local a = math.ceil((200 - L.NARROW_REACH) / STEP) * STEP
  local b = math.floor((220 + L.NARROW_REACH) / STEP) * STEP
  for i = 1, #pts do
    local s = pts[i].s
    if s >= a and s <= b then
      T.near(hi[i], mag(2.5), 1e-12, "narrow within the reach at s " .. s)
    end
    -- the expected taper from the narrow stretch's reach
    local dist = math.max(0, a - s, s - b)
    T.near(hi[i], math.min(mag(4), mag(2.5) + dist * L.BOUND_SLOPE), 1e-9, "taper at s " .. s)
    T.near(lo[i], -hi[i], 1e-12, "symmetric at s " .. s)
  end
end)

T.test("line bounds: never steeper than BOUND_SLOPE, never narrower than CENTRE or the road's own room", function()
  local seed = 11
  local function rnd()
    seed = (seed * 1103515245 + 12345) % 2147483648
    return seed / 2147483648
  end
  local hws = {}
  for i = 0, 200 do hws[i] = 1 + rnd() * 8 end
  local pts = samples(400, function(s) return hws[math.floor(s / 2)] end,
    function(s) return (rnd() * 2 - 1) * 0.1 end, function() return rnd() > 0.1 end)
  local lo, hi = full(pts)
  -- the floor: CENTRE, or a given width's own room where narrower (0.4.3
  -- C1, line.room), narrowing ahead at BOUND_SLOPE
  local flo = {}
  for j, p in ipairs(pts) do
    flo[j] = p.hwGiven and math.min(L.CENTRE, math.max(0, p.hw - CAR.halfWidth - L.TRACK_LOW)) or L.CENTRE
  end
  for i = 1, #pts do
    local env = math.huge
    for j = 1, #pts do env = math.min(env, flo[j] + L.BOUND_SLOPE * math.abs(pts[i].s - pts[j].s)) end
    T.ok(hi[i] >= env - 1e-9 and -lo[i] >= env - 1e-9, "at least the floor at " .. i)
    T.ok(hi[i] <= mag(L.HW_MAX) + 1e-12 and -lo[i] <= mag(L.HW_MAX) + 1e-12, "at most HW_MAX at " .. i)
    if i > 1 then
      local ds = pts[i].s - pts[i - 1].s
      T.ok(math.abs(hi[i] - hi[i - 1]) <= L.BOUND_SLOPE * ds + 1e-12, "hi slope at " .. i)
      T.ok(math.abs(lo[i] - lo[i - 1]) <= L.BOUND_SLOPE * ds + 1e-12, "lo slope at " .. i)
    end
  end
end)

T.test("line bounds: a road wider than HW_MAX uses HW_MAX; a narrow road keeps CENTRE or its own room", function()
  local lo, hi = full(samples(300, function() return 10 end))
  T.near(hi[50], mag(L.HW_MAX), 1e-12, "wide: HW_MAX")
  T.near(lo[50], -mag(L.HW_MAX), 1e-12, "wide: HW_MAX left")
  lo, hi = full(samples(300, function() return 1.9 end))
  T.near(hi[50], L.CENTRE, 1e-12, "narrow, room 0.85: CENTRE")
  T.near(lo[50], -L.CENTRE, 1e-12, "narrow, room 0.85: CENTRE left")
  -- (0.4.3 C1: was CENTRE 0.75) narrower than the car + 2 CENTRE: the road's own room
  lo, hi = full(samples(300, function() return 1.5 end))
  T.near(hi[50], 1.5 - CAR.halfWidth - L.TRACK_LOW, 1e-12, "narrow, room 0.45: the room")
  T.near(lo[50], -(1.5 - CAR.halfWidth - L.TRACK_LOW), 1e-12, "narrow, room 0.45: the room left")
end)

T.test("q135 line bounds: lane counts widen the own side and keep the lane divider", function()
  local function wide(lf, lb)
    local pts = samples(100, function() return 7.6 end)
    for _, p in ipairs(pts) do p.lf, p.lb = lf, lb end
    return pts
  end
  local use = 7.6 - CAR.halfWidth - L.EDGE_MARGIN - L.track(nil, 0)
  local divider = CAR.halfWidth + L.LANE_DIV_MARGIN
  local lo, hi = L.bounds("lane", CAR)(wide(2, 2))
  T.ok(hi[20] > 5.6, "right-hand traffic can use the outside lane")
  T.near(hi[20], use, 1e-12, "right outer bound")
  T.near(lo[20], divider, 1e-12, "right inner bound keeps the body on the own side")
  lo, hi = L.bounds("lane", CAR, {rhd = true})(wide(2, 2))
  T.near(lo[20], -use, 1e-12, "left outer bound")
  T.near(hi[20], -divider, 1e-12, "left inner bound mirrors the right")

  for _, rhd in ipairs({false, true}) do
    lo, hi = L.bounds("full", CAR, {rhd = rhd})(wide(2, 2))
    T.near(rhd and -lo[20] or hi[20], use, 1e-12, "the wider full bound on the own side")
    T.near(rhd and hi[20] or -lo[20], mag(6), 1e-12, "the existing full bound on the far side")
    lo, hi = L.bounds("lane", CAR, {rhd = rhd})(wide(3, 1))
    T.near(rhd and -hi[20] or lo[20], -3 + divider, 1e-12, "an asymmetric divider adds no room toward oncoming")
  end
  lo, hi = full(wide(2, 2))
  T.near(lo[20], -use, 1e-12, "whole road available to a pass")
  T.near(hi[20], use, 1e-12, "whole road available to a pass")

  local oldL, oldR = full(wide())
  lo, hi = full(wide(1, 1))
  T.eq(oldL[20], -mag(6), "unknown counts retain the exact left bound")
  T.eq(oldR[20], mag(6), "unknown counts retain the exact right bound")
  T.eq(lo[20], oldL[20], "1+1 retains the left cap")
  T.eq(hi[20], oldR[20], "1+1 retains the right cap")
  lo, hi = L.bounds("lane", CAR)(wide(1, 1))
  T.eq(lo[20], divider, "1+1 retains the inner bound")
  T.eq(hi[20], mag(6), "1+1 retains the outer bound")
  T.eq(L.hwMax({lf = 2}), 6, "an incomplete count stays unknown")
  T.near(L.hwMax({lf = 3, lb = 1}), 7.6, 1e-12, "sum of the directed counts")
  T.eq(L.hwMax({lf = 3, lb = 2}), 9, "the widest cap")
end)

T.test("line bounds: samples without a given width get CENTRE, with a taper into them", function()
  -- the width is missing (filled in) over 200..260 m
  local pts = samples(500, function() return 4 end, nil, function(s) return s < 200 or s > 260 end)
  local lo, hi = full(pts)
  for i = 1, #pts do
    local s = pts[i].s
    if s >= 200 and s <= 260 then
      T.near(hi[i], L.CENTRE, 1e-12, "centre without a width at s " .. s)
      T.near(lo[i], -L.CENTRE, 1e-12, "centre left at s " .. s)
    end
    local dist = math.max(0, 200 - s, s - 260)
    T.near(hi[i], math.min(mag(4), L.CENTRE + dist * L.BOUND_SLOPE), 1e-9, "taper at s " .. s)
  end
end)

T.test("line bounds: the inside of a tight bend stops INNER_GAP short of its centre", function()
  -- R 3.5 m to the right (k > 0): the inside is +
  local R = 3.5
  local lo, hi = full(samples(100, function() return 4 end, function() return 1 / R end))
  T.near(hi[20], R - CAR.halfWidth - L.INNER_GAP, 1e-12, "right bend: inner (right) bound")
  T.near(lo[20], -mag(4, 1 / R), 1e-12, "right bend: the outside keeps the road")
  lo, hi = full(samples(100, function() return 4 end, function() return -1 / R end))
  T.near(lo[20], -(R - CAR.halfWidth - L.INNER_GAP), 1e-12, "left bend: inner (left) bound")
  T.near(hi[20], mag(4, 1 / R), 1e-12, "left bend: the outside keeps the road")
  -- an R 30 m bend is far from it: the road decides
  lo, hi = full(samples(100, function() return 4 end, function() return 1 / 30 end))
  T.near(hi[20], mag(4, 1 / 30), 1e-12, "R 30 m: road")
end)

T.test("line track: rows by speed and curvature, the largest when the speed is unknown", function()
  local saved = L.TRACK
  L.TRACK = {{v = 20, k = 0.01, m = 0.2}, {v = 20, k = math.huge, m = 0.3}, {v = math.huge, k = math.huge, m = 0.5}}
  T.eq(L.track(10, 0.005), 0.2, "slow, gentle")
  T.eq(L.track(10, 0.05), 0.3, "slow, tight")
  T.eq(L.track(30, 0.005), 0.5, "fast")
  T.eq(L.track(nil, 0.005), 0.5, "unknown speed: the largest match")
  L.TRACK = {{v = math.huge, k = 0.01, m = 0.2}, {v = 20, k = math.huge, m = 0.3}, {v = math.huge, k = math.huge, m = 0.5}}
  T.eq(L.track(nil, 0.005), 0.2, "unknown speed: a tight bend's rows never win in a gentle one")
  T.eq(L.track(nil, 0.05), 0.5, "unknown speed: the tight bend's largest")
  local lo, hi = L.bounds("full", CAR, {speedAt = function() return 10 end})(samples(100, function() return 4 end))
  T.near(hi[10], 4 - CAR.halfWidth - L.EDGE_MARGIN - 0.2, 1e-12, "speedAt picks the row")
  T.near(lo[10], -hi[10], 1e-12, "both sides")
  L.TRACK = saved
end)

T.test("line track: the floor of 0.2 m (3.4) and the run's trackMin raises it, never lowers it", function()
  for _, k in ipairs({0, 0.003, 0.01, 0.05}) do
    T.ok(L.track(nil, k) >= 0.2 and L.track(30, k) >= 0.2, "table >= 0.2 at |k| " .. k)
  end
  local pts = samples(100, function() return 4 end)
  local _, hi0 = full(pts)
  local _, hiLow = L.bounds("full", CAR, {trackMin = 0.1})(samples(100, function() return 4 end))
  local lo, hi = L.bounds("full", CAR, {trackMin = 0.5})(samples(100, function() return 4 end))
  T.near(hiLow[10], hi0[10], 1e-12, "a trackMin below the table changes nothing")
  T.near(hi[10], 4 - CAR.halfWidth - L.EDGE_MARGIN - 0.5, 1e-12, "a larger trackMin narrows the bounds")
  T.near(lo[10], -hi[10], 1e-12, "both sides")
  local _, hiBad = L.bounds("full", CAR, {trackMin = 0 / 0})(samples(100, function() return 4 end))
  T.near(hiBad[10], hi0[10], 1e-12, "a NaN trackMin is none")
end)

T.test("line track window: p95 of |lat_err| at 10 Hz over 20 s, none before 20 samples", function()
  local w = L.newTrackWindow()
  T.eq(L.trackP95(w), 0, "empty: 0")
  -- 19 samples at 0.1 s frames: below the minimum
  for _ = 1, 19 do L.trackSample(w, 0.1, -0.3) end
  T.eq(w.n, 19, "one sample per 0.1 s")
  T.eq(L.trackP95(w), 0, "19 samples: none yet")
  L.trackSample(w, 0.1, 0.3)
  T.near(L.trackP95(w), 0.3, 1e-12, "|err|: both signs count")
  -- 0.02 s frames: one sample in five frames
  local w2 = L.newTrackWindow()
  for _ = 1, 100 do L.trackSample(w2, 0.02, 0.1) end
  T.eq(w2.n, 20, "2 s of 0.02 s frames: 20 samples")
  -- p95 by nearest rank: 100 samples 0.01 .. 1.00 -> the 95th
  local w3 = L.newTrackWindow()
  for i = 1, 100 do L.trackSample(w3, 0.1, i / 100) end
  T.near(L.trackP95(w3), 0.95, 1e-12, "p95 of 0.01 .. 1.00")
  -- the window slides: 200 small samples push the large ones out
  for _ = 1, 200 do L.trackSample(w3, 0.1, 0.05) end
  T.eq(w3.n, 200, "the window holds 20 s")
  T.near(L.trackP95(w3), 0.05, 1e-12, "the old samples left")
  -- a long frame gives one sample; bad input is skipped
  local w4 = L.newTrackWindow()
  L.trackSample(w4, 5, 0.4)
  T.eq(w4.n, 1, "a 5 s frame: one sample")
  L.trackSample(w4, 0.1, 0 / 0)
  L.trackSample(w4, 0 / 0, 0.2)
  L.trackSample(w4, -1, 0.2)
  T.eq(w4.n, 1, "NaN err, NaN or negative dt: skipped")
  T.eq(L.trackP95(nil), 0, "no window: 0")
  T.eq(L.trackP95(L.newTrackWindow()), 0, "a fresh window (a run's start): 0")
end)

-- 0.4.3 C2 item 7: the tracking allowance by the planned speed (TRACK_V_BAND)
T.test("line track window by speed: slips at 60 m/s do not raise a 10 m/s query, slips at 10 m/s do", function()
  local w = L.newTrackWindow()
  -- 40 calm samples at 10 m/s (0.08 m, TRACK's measured low-speed tracking)
  for _ = 1, 40 do L.trackSample(w, 0.1, 0.08, 10) end
  T.near(L.trackP95(w, 10), 0.08, 1e-12, "calm: 0.08 at 10 m/s")
  -- 60 slips at 60 m/s (1.2 m, the run's losses at 58-67 m/s)
  for _ = 1, 60 do L.trackSample(w, 0.1, 1.2, 60) end
  T.near(L.trackP95(w), 1.2, 1e-12, "the whole window: 1.2")
  T.near(L.trackP95(w, 60), 1.2, 1e-12, "a 60 m/s query: 1.2")
  T.near(L.trackP95(w, 10), 0.08, 1e-12, "a 10 m/s query: the 60 m/s slips do not count")
  -- the band: samples up to ceil(v + TRACK_V_BAND) count
  T.near(L.trackP95(w, 60 - L.TRACK_V_BAND), 1.2, 1e-12, "60 - TRACK_V_BAND: within the band")
  T.near(L.trackP95(w, 60 - L.TRACK_V_BAND - 1.01), 0.08, 1e-12, "beyond the band: none of the slips")
  -- through the bounds (opts.trackAt, the planned speed by speedAt): the
  -- 10 m/s bound keeps the table's 0.2, the 60 m/s one takes 1.2
  local function hiAt(v)
    local _, hi = L.bounds("full", CAR, {trackMin = L.trackP95(w), speedAt = function() return v end,
      trackAt = function(q) return L.trackP95(w, q) end})(samples(100, function() return 4 end))
    return hi[10]
  end
  T.near(hiAt(10), 4 - CAR.halfWidth - L.EDGE_MARGIN - L.track(10, 0), 1e-12, "bound at 10 m/s: the table")
  T.near(hiAt(60), 4 - CAR.halfWidth - L.EDGE_MARGIN - 1.2, 1e-12, "bound at 60 m/s: the slips")
  -- slips at 10 m/s do count at 10 m/s (the memo is dropped by the new samples)
  for _ = 1, 60 do L.trackSample(w, 0.1, 0.9, 10) end
  T.near(L.trackP95(w, 10), 0.9, 1e-12, "slips at 10 m/s: 0.9 at 10 m/s")
  T.near(hiAt(10), 4 - CAR.halfWidth - L.EDGE_MARGIN - 0.9, 1e-12, "bound at 10 m/s: narrowed by them")
  -- fewer than TRACK_P95_MIN samples at or below the band: 0 (the table holds)
  local w2 = L.newTrackWindow()
  for _ = 1, L.TRACK_P95_MIN - 1 do L.trackSample(w2, 0.1, 0.9, 10) end
  for _ = 1, 40 do L.trackSample(w2, 0.1, 1.2, 60) end
  T.eq(L.trackP95(w2, 10), 0, "19 samples at 10 m/s: none yet")
  T.near(L.trackP95(w2, 60), 1.2, 1e-12, "... the 60 m/s query has them all")
  -- a sample without a speed counts at every speed
  local w3 = L.newTrackWindow()
  for _ = 1, 30 do L.trackSample(w3, 0.1, 0.7) end
  T.near(L.trackP95(w3, 5), 0.7, 1e-12, "unknown speed: counts at 5 m/s")
end)

-- 0.3.6 subtask 8.3: the edge options (edgeExtra, extraAt, sideLimit)

-- a 400 m road with a narrowing, a missing width and bends both ways: every
-- branch of fullBounds
local function mixedRoad()
  return samples(400, function(s) return s < 150 and 4 or 3 end,
    function(s) return (s > 60 and s < 100) and 0.04 or ((s > 250 and s < 300) and -0.02 or 0) end,
    function(s) return not (s > 320 and s < 340) end)
end

T.test("line edge: without the edge options (or with neutral ones) the bounds are the same bit for bit", function()
  local lo0, hi0 = L.bounds("full", CAR, {trackMin = 0.3})(mixedRoad())
  for _, opts in ipairs({
    {trackMin = 0.3, edgeExtra = {left = 0, right = 0}},
    {trackMin = 0.3, edgeExtra = {}},
    {trackMin = 0.3, edgeExtra = {left = -1, right = 0 / 0}},
    {trackMin = 0.3, extraAt = function() return 0, 0 end},
    {trackMin = 0.3, sideLimit = function(pts) return {}, {} end},
    {trackMin = 0.3, sideLimit = function(pts)
      local l = {}
      for i = 1, #pts do l[i] = math.huge end
      return l, l
    end},
  }) do
    local lo, hi = L.bounds("full", CAR, opts)(mixedRoad())
    for i = 1, #lo0 do
      T.eq(lo[i], lo0[i], "lo at " .. i)
      T.eq(hi[i], hi0[i], "hi at " .. i)
    end
  end
end)

T.test("line edge: edgeExtra comes off its side before the CENTRE floor", function()
  local pts = samples(200, function() return 4 end)
  local lo, hi = L.bounds("full", CAR, {edgeExtra = {right = 0.6}})(pts)
  for i = 1, #pts do
    T.near(hi[i], mag(4) - 0.6, 1e-12, "right narrowed at " .. i)
    T.near(lo[i], -mag(4), 1e-12, "left as before at " .. i)
  end
  local lo2, hi2 = L.bounds("full", CAR, {edgeExtra = {left = 5, right = 0.3}})(samples(200, function() return 4 end))
  for i = 1, #lo2 do
    T.near(lo2[i], -L.CENTRE, 1e-12, "a large extra stops at CENTRE at " .. i)
    T.near(hi2[i], mag(4) - 0.3, 1e-12, "right at " .. i)
  end
  -- a sample without a given width stays CENTRE (not narrower)
  local lo3, hi3 = L.bounds("full", CAR, {edgeExtra = {left = 1, right = 1}})(
    samples(100, function() return 4 end, nil, function() return false end))
  for i = 1, #lo3 do T.near(hi3[i] - lo3[i], 2 * L.CENTRE, 1e-12, "no width: CENTRE at " .. i) end
end)

T.test("line edge: extraAt adds per-sample margins on top of edgeExtra", function()
  local pts = samples(400, function() return 4 end)
  local lo, hi = L.bounds("full", CAR, {edgeExtra = {left = 0.2},
    extraAt = function(p) if p.s >= 150 and p.s <= 250 then return 0, 1 end return nil, nil end})(pts)
  for i = 1, #pts do
    T.near(lo[i], -(mag(4) - 0.2), 1e-12, "left: edgeExtra only at " .. i)
    if pts[i].s >= 150 and pts[i].s <= 250 then
      T.near(hi[i], mag(4) - 1, 1e-12, "right: extraAt at " .. i)
    end
    T.ok(hi[i] <= mag(4) + 1e-12, "right never wider at " .. i)
  end
  -- the taper into the narrowing: BOUND_SLOPE
  for i = 2, #pts do
    T.ok(math.abs(hi[i] - hi[i - 1]) <= L.BOUND_SLOPE * STEP + 1e-12, "slope at " .. i)
  end
  -- a failing extraAt adds nothing
  local _, hiBad = L.bounds("full", CAR, {extraAt = function() error("boom") end})(samples(100, function() return 4 end))
  for i = 1, #hiBad do T.near(hiBad[i], mag(4), 1e-12, "failing extraAt at " .. i) end
end)

T.test("line edge: sideLimit caps the right side to CENTRE with a taper, the left keeps the full road", function()
  local pts = samples(400, function() return 4 end)
  local seenHwE = nil
  local lo, hi = L.bounds("full", CAR, {sideLimit = function(ps, hwE)
    seenHwE = hwE
    local l, r = {}, {}
    for i = 1, #ps do
      l[i] = math.huge
      r[i] = (ps[i].s >= 150 and ps[i].s <= 250) and L.CENTRE or math.huge
    end
    return l, r
  end})(pts)
  T.ok(type(seenHwE) == "table" and #seenHwE == #pts, "sideLimit gets the narrowed half-widths")
  T.near(seenHwE[10], 4, 1e-12, "hwE")
  for i = 1, #pts do
    local s = pts[i].s
    T.near(lo[i], -mag(4), 1e-12, "left full at " .. i)
    if s >= 150 and s <= 250 then T.near(hi[i], L.CENTRE, 1e-12, "right CENTRE at " .. s) end
    -- the taper: the cap reaches (mag - CENTRE) / BOUND_SLOPE ahead and behind
    local d = math.max(150 - s, s - 250, 0)
    T.near(hi[i], math.min(mag(4), L.CENTRE + L.BOUND_SLOPE * d), 1e-9, "right tapered at " .. s)
  end
  -- a cap below CENTRE is floored at CENTRE; a failing sideLimit caps nothing
  local _, hiLow = L.bounds("full", CAR, {sideLimit = function(ps)
    local r = {}
    for i = 1, #ps do r[i] = 0.1 end
    return nil, r
  end})(samples(100, function() return 4 end))
  for i = 1, #hiLow do T.near(hiLow[i], L.CENTRE, 1e-12, "floored at " .. i) end
  local loE, hiE = L.bounds("full", CAR, {sideLimit = function() error("boom") end})(samples(100, function() return 4 end))
  for i = 1, #hiE do
    T.near(hiE[i], mag(4), 1e-12, "failing sideLimit: hi at " .. i)
    T.near(loE[i], -mag(4), 1e-12, "failing sideLimit: lo at " .. i)
  end
end)
