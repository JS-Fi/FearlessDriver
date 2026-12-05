-- A narrow road's own room (0.4.3 C1, docs/briefs/v0.4.3-corridor1.md):
-- fearless/line room and the full bounds' floor, line.corridor (stage 1's
-- corridor), path.build opts.corridorAt and fearless/edge kerbLaterals.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local L = require("fearless/line")
local P = require("fearless/path")
local E = require("fearless/edge")

local HALF = 1.05 -- a 2.1 m car
local STEP = 2

-- Straight samples along +x every STEP m: hwAt(s), hwGiven true.
local function samples(len, hwAt)
  local pts = {}
  for i = 0, math.floor(len / STEP) do
    local s = i * STEP
    pts[#pts + 1] = {s = s, x = s, y = 0, hw = hwAt(s), hwGiven = true, k = 0, dev = 0}
  end
  return pts
end

T.test("line room: hw - halfWidth - TRACK_LOW per side, a nearer kerb binds, nil without a given width", function()
  local l, r = L.room({hw = 1.6, hwGiven = true}, HALF)
  T.near(l, 1.6 - HALF - L.TRACK_LOW, 1e-12, "left")
  T.near(r, 1.6 - HALF - L.TRACK_LOW, 1e-12, "right")
  l, r = L.room({hw = 1.6, hwGiven = true}, HALF, 1.4, 2.5)
  T.near(l, 1.4 - HALF - L.TRACK_LOW, 1e-12, "a kerb nearer than hw binds its side")
  T.near(r, 1.6 - HALF - L.TRACK_LOW, 1e-12, "a kerb beyond hw binds nothing")
  l, r = L.room({hw = 1.0, hwGiven = true}, HALF)
  T.eq(l, 0, "never below 0 (left)")
  T.eq(r, 0, "never below 0 (right)")
  T.eq(L.room({hw = 1.6, hwGiven = false}, HALF), nil, "no given width: nil")
  T.eq(L.room({hw = 1.6, hwGiven = true}, nil), nil, "no car width: nil")
end)

T.test("line bounds: the full road's floor is the road's own room where it is narrower than CENTRE", function()
  local car = {halfWidth = HALF}
  local room = 1.6 - HALF - L.TRACK_LOW
  local pts = samples(100, function() return 1.6 end)
  local lo, hi = L.bounds("full", car)(pts)
  for i = 1, #pts do
    T.near(lo[i], -room, 1e-9, "left at " .. i)
    T.near(hi[i], room, 1e-9, "right at " .. i)
    T.near(pts[i].rmL, room, 1e-12, "the room kept on the sample (left)")
  end
  -- a kerb record's lateral on the left at 1.4 binds that side only
  local kerbs = function(ps)
    local kl = {}
    for i = 1, #ps do kl[i] = 1.4 end
    return kl, {}
  end
  pts = samples(100, function() return 1.6 end)
  lo, hi = L.bounds("full", car, {kerbs = kerbs})(pts)
  T.near(lo[20], -(1.4 - HALF - L.TRACK_LOW), 1e-9, "the kerb's side")
  T.near(hi[20], room, 1e-9, "the other side")
  -- a failing kerbs function is no kerbs
  pts = samples(100, function() return 1.6 end)
  lo = L.bounds("full", car, {kerbs = function() error("boom") end})(pts)
  T.near(lo[20], -room, 1e-9, "a failing kerbs: the hw's room")
  -- a road with room >= CENTRE keeps CENTRE as the floor (bit for bit as before)
  pts = samples(100, function() return 2.0 end)
  lo, hi = L.bounds("full", car)(pts)
  T.near(hi[20], L.CENTRE, 1e-12, "room 0.85: CENTRE")
  T.ok(pts[20].rmL and pts[20].rmL > L.CENTRE, "the room is kept there too (the passage cap's clearance)")
  -- without a given width: CENTRE, no room
  pts = samples(100, function() return 1.6 end)
  for _, p in ipairs(pts) do p.hwGiven = false end
  lo, hi = L.bounds("full", car)(pts)
  T.near(hi[20], L.CENTRE, 1e-12, "hwGiven false: CENTRE")
  T.eq(pts[20].rmL, nil, "hwGiven false: no room")
end)

T.test("line corridor: narrowed to the room, widening at most BOUND_SLOPE, c where every room is wider", function()
  -- room 0.85 up to s 40, 0.25 from s 40 to s 60, 0.85 beyond
  local pts = samples(120, function(s) return (s >= 40 and s <= 60) and 1.4 or 2.0 end)
  local s = {}
  for i, p in ipairs(pts) do s[i] = p.s end
  local l, r = L.corridor(pts, s, HALF, 0.75)
  local narrow = 1.4 - HALF - L.TRACK_LOW
  for i, p in ipairs(pts) do
    T.ok(l[i] <= 0.75 + 1e-12 and r[i] <= 0.75 + 1e-12, "never wider than c at " .. i)
    if p.s >= 40 and p.s <= 60 then T.near(l[i], narrow, 1e-9, "the narrow part's room at " .. i) end
    if i > 1 then
      T.ok(math.abs(l[i] - l[i - 1]) <= L.BOUND_SLOPE * STEP + 1e-9, "slope-limited at " .. i)
    end
  end
  T.near(l[1], 0.75, 1e-12, "far before the narrow part: c")
  T.ok(l[#pts - 3] > narrow, "it widens again beyond")
  local wide = samples(60, function() return 3 end)
  l, r = L.corridor(wide, nil, HALF, 0.75)
  for i = 1, #wide do T.eq(l[i] == 0.75 and r[i] == 0.75, true, "a wide road: c at " .. i) end
end)

T.test("path corridorAt: stage 1 stays within the per-sample corridor, clamped to [0, corridor]", function()
  -- a zigzag of +-0.6 m every 10 m: stage 1 smooths it within its corridor
  local pts = {}
  for i = 0, 30 do pts[#pts + 1] = {x = i * 10, y = (i % 2 == 0) and 0.6 or -0.6, z = 0, hw = 1.6} end
  local base = P.build(pts, {corridor = 0.75})
  local devBase = 0
  for _, p in ipairs(base.pts) do devBase = math.max(devBase, math.abs(p.dev)) end
  T.ok(devBase > 0.3, string.format("the zigzag moves stage 1 (%.2f)", devBase))
  local narrow = P.build(pts, {corridor = 0.75, corridorAt = function(ps)
    local l, r = {}, {}
    for i = 1, #ps do l[i], r[i] = 0.2, 0.1 end
    return l, r
  end})
  for i, p in ipairs(narrow.pts) do
    T.ok(p.dev >= -0.2 - 1e-6 and p.dev <= 0.1 + 1e-6, string.format("within [-0.2, 0.1] at %d: %.3f", i, p.dev))
  end
  -- entries beyond the corridor clamp to it, a failing call keeps it
  for _, fn in ipairs({function(ps)
    local l, r = {}, {}
    for i = 1, #ps do l[i], r[i] = 5, 5 end
    return l, r
  end, function() error("boom") end}) do
    local p2 = P.build(pts, {corridor = 0.75, corridorAt = fn})
    for i, p in ipairs(p2.pts) do T.near(p.dev, base.pts[i].dev, 1e-9, "as without corridorAt at " .. i) end
  end
end)

T.test("edge kerbLaterals: the innermost kerb record of that side within KERB_REACH, ok records ignored", function()
  local map = E.newMap()
  local pts = samples(60, function() return 1.6 end)
  -- heading +x: the left normal is +y, the right -y
  -- a probed kerb: its face located 0.16 inside the edge point (0.4.3 C2)
  E.record(map, 30, 1.76, 0, 1, false, "kerb", 30, "left", {faceIn = 0.16, dz = 0.15})
  E.record(map, 30, -1.6, 0, -1, true, nil, 30, "right")
  E.record(map, 40, -1.5, 0, -1, false, "ditch", 40, "right")
  -- a kerb record more than KERB_IN inside hw (another frame's) binds nothing
  E.record(map, 50, 1.6 - E.KERB_IN - 0.05, 0, 1, false, "kerb", 50, "left")
  local l, r = E.kerbLaterals(map, pts)
  T.eq(l[26], nil, "a record further in than KERB_IN: none")
  T.near(l[16], 1.60, 1e-9, "the kerb's located face at its sample (s 30)")
  T.eq(l[1], nil, "far from it: none")
  T.eq(l[16 + math.ceil(E.KERB_REACH / STEP) + 1], nil, "beyond KERB_REACH: none")
  for i = 1, #pts do T.eq(r[i], nil, "an ok or a ditch record is no kerb (right " .. i .. ")") end
  -- a face-less record (an old one, the budget spent): EDGE_BAD_PAD inside
  local fm = E.newMap()
  E.record(fm, 30, 1.76, 0, 1, false, "kerb", 30, "left")
  local fl = E.kerbLaterals(fm, pts)
  T.near(fl[16], 1.76 - E.EDGE_BAD_PAD, 1e-9, "a face-less kerb: its lateral less EDGE_BAD_PAD")
  local el, er = E.kerbLaterals(E.newMap(), pts)
  T.eq(next(el) == nil and next(er) == nil, true, "an empty map: none")
end)

-- 0.4.3 C2: the road's own room is a hard limit of the bound and of the anchor

T.test("line bounds: the room is the full bound's hard maximum (hw 2.4, a kerb at 1.4), the stage-1 corridor too",
  function()
  local car = {halfWidth = HALF}
  local room = 1.4 - HALF - L.TRACK_LOW
  local kerbs = function(ps)
    local kl = {}
    for i = 1, #ps do kl[i] = 1.4 end
    return kl, {}
  end
  -- base 2.4 - 1.05 - EDGE_MARGIN - TRACK_FLOOR = 0.75 would put the car's side 0.5 m over the kerb
  for _, o in ipairs({{kerbs = kerbs}, {kerbs = kerbs, edgeExtra = {left = 0, right = 0},
    sideLimit = function(ps) local l = {} for i = 1, #ps do l[i] = 2 end return l, {} end}}) do
    local pts = samples(100, function() return 2.4 end)
    local lo, hi = L.bounds("full", car, o)(pts)
    for i = 1, #pts do
      T.ok(-lo[i] <= room + 1e-9, string.format("left bound within the room at %d: %.3f", i, -lo[i]))
      T.near(pts[i].rmL, room, 1e-12, "the room kept at " .. i)
      T.near(hi[i], 2.4 - HALF - L.EDGE_MARGIN - L.TRACK_FLOOR, 1e-9, "the right side keeps its base at " .. i)
    end
  end
  -- a bend's inside and a kerb on the same side: still the room
  local pts = samples(100, function() return 2.4 end)
  for _, p in ipairs(pts) do p.k = -0.01 end
  local lo = L.bounds("full", car, {kerbs = kerbs})(pts)
  for i = 1, #pts do T.ok(-lo[i] <= room + 1e-9, "a bend's inside within the room at " .. i) end
  pts = samples(100, function() return 2.4 end)
  local s = {}
  for i, p in ipairs(pts) do s[i] = p.s end
  local l = L.corridor(pts, s, HALF, 0.75, kerbs)
  for i = 1, #pts do T.ok(l[i] <= room + 1e-9, "the stage-1 corridor within the room at " .. i) end
end)

-- A route: 60 m straight, a left bend of R 60 over 50 deg, a straight; points every 5 m, hw 2.4.
local function bendRoute()
  local r, x, y, h = {}, -60, 0, 0
  local function add() r[#r + 1] = {x = x, y = y, z = 0, hw = 2.4} end
  add()
  for _ = 1, 24 do x = x + 5 add() end
  local dth = math.rad(50) / 10
  for _ = 1, 10 do
    h = h + dth
    local c = 2 * 60 * math.sin(dth / 2)
    x, y = x + c * math.cos(h - dth / 2), y + c * math.sin(h - dth / 2)
    add()
  end
  for _ = 1, 40 do x, y = x + 5 * math.cos(h), y + 5 * math.sin(h) add() end
  return r
end

-- 0.4.3 5b review (Codex 1): a start anchor holds to fromS = untilS, `ahead`
-- m beyond the car (carS); the previous line is held beyond a hard limit
-- behind the car only, never between the car and fromS.
T.test("path anchor: a start anchor never holds the previous line past a hard limit ahead of the car", function()
  local car = {halfWidth = HALF}
  local raw, prevPts = {}, {}
  for x = 0, 150, 5 do
    raw[#raw + 1] = {x = x, y = 0, z = 0, hw = 3}
    prevPts[#prevPts + 1] = {x = x, y = -1.2, z = 0}
  end
  local prev = P.build(prevPts, {hw = 3, smoothIter = 0, smoothZIter = 0})
  local carS, k0, k1 = 10, 15, 30
  local kerbs = function(ps)
    local kr = {}
    for i, p in ipairs(ps) do if p.s >= k0 and p.s <= k1 then kr[i] = 1.4 end end
    return {}, kr
  end
  local path = P.build(raw, {hw = 3, corridor = 0.75, corridorZ = 0.35,
    anchor = {path = prev, untilS = carS + 30, fromS = carS + 30, carS = carS},
    corridorAt = function(ps, u) return L.corridor(ps, u, HALF, 0.75, kerbs) end,
    bounds = L.bounds("full", car, {kerbs = kerbs})})
  T.ok(path.line and path.line.ok, "solved: " .. tostring(path.line and path.line.why))
  local room, worst, behind = 1.4 - HALF - L.TRACK_LOW, -1, 0
  for _, p in ipairs(path.pts) do
    if p.s >= k0 and p.s <= k1 then worst = math.max(worst, p.dev) end
    if p.s <= carS - 2 then behind = math.max(behind, math.abs(p.dev - 1.2)) end
  end
  print(string.format("start anchor: dev max %.3f ahead of the car in the kerb's part (room %.2f), "
    .. "%.3f m off the previous line behind it", worst, room, behind))
  T.ok(worst <= room + 0.05 + 1e-6, string.format("within room + ANCHOR_TOL ahead of the car: %.3f", worst))
  T.ok(behind < 0.05, string.format("behind the car the previous line: %.3f", behind))
end)

T.test("path anchor: a kerb record appearing 25-40 m ahead releases the anchor, the line bends in gently", function()
  local car = {halfWidth = HALF}
  local function opts(kerbs, anchor)
    return {hw = 3, corridor = 0.75, corridorZ = 0.35, anchor = anchor,
      corridorAt = function(ps, u) return L.corridor(ps, u, HALF, 0.75, kerbs) end,
      bounds = L.bounds("full", car, {kerbs = kerbs})}
  end
  local raw = bendRoute()
  local prev = P.build(raw, opts())
  T.ok(prev.line and prev.line.ok, "the first line")
  -- the new window starts 10 m later (2 route points); the car at prev's s 62, where the line 25-40 m
  -- ahead lies on its right bound (0.75 = hw - halfWidth - EDGE_MARGIN - TRACK_FLOOR)
  local w = {}
  for i = 3, #raw do w[#w + 1] = raw[i] end
  local carS, sideMax = 52, 0
  for _, q in ipairs(prev.pts) do
    if q.s >= carS + 10 + 25 and q.s <= carS + 10 + 40 then sideMax = math.max(sideMax, q.dev) end
  end
  T.ok(sideMax > 0.7, string.format("the previous line is on the right bound there (%.2f)", sideMax))
  local k0, k1 = carS + 25, carS + 40
  local kerbs = function(ps)
    local kr = {}
    for i, p in ipairs(ps) do if p.s >= k0 and p.s <= k1 then kr[i] = 1.4 end end
    return {}, kr
  end
  local path = P.build(w, opts(kerbs, {path = prev, untilS = carS + 40, fromS = carS}))
  T.ok(path.line and path.line.ok, "no anchor failure: " .. tostring(path.line and path.line.why))
  local room = 1.4 - HALF - L.TRACK_LOW
  local worst, kmax, kPrev = -1, 0, 0
  for _, p in ipairs(path.pts) do
    if p.s >= k0 and p.s <= k1 then worst = math.max(worst, p.dev) end
    if p.s >= carS and p.s <= k0 then kmax = math.max(kmax, math.abs(p.k)) end
  end
  for _, q in ipairs(prev.pts) do
    if q.s >= carS + 10 and q.s <= k0 + 10 then kPrev = math.max(kPrev, math.abs(q.k)) end
  end
  print(string.format("late kerb: dev max %.3f in the kerb's part (room %.2f), |k| max %.4f before it (prev %.4f)",
    worst, room, kmax, kPrev))
  T.ok(worst <= room + 0.05 + 1e-6, string.format("within room + ANCHOR_TOL from the record on: %.3f", worst))
  -- the correction: an S of R >= 200 m (1.6 m/s^2 at 20 m/s), no speed dip
  T.ok(kmax <= 0.005, string.format("the correction's curvature %.4f", kmax))
end)

-- 0.4.3 C2 review: a ditch's located face bounds the road's room as a kerb's

T.test("edge kerbLaterals: a ditch with a located face bounds the room at its face (hw 2.5, a ditch from 1.5), "
  .. "the full bound and the stage-1 corridor too; a face-less ditch binds nothing", function()
  -- the probe over a ditch on the right from lateral 1.5 (hw 2.5: the edge
  -- point 2.1, the midpoint 1.05; FACE_RAYS 3 locate the face at 1.44375)
  local raw = {}
  for x = 0, 100, 20 do raw[#raw + 1] = {x = x, y = 0, z = 0, hw = 2.5, hwGiven = true} end
  local map = E.newMap()
  local cast = function(o, _, len)
    local z = -o.y > 1.5 and -0.4 or 0
    local d = o.z - z
    return (d >= 0 and d < len) and d or len
  end
  local pr = E.newProbe(raw, map)
  E.stepProbe(pr, cast, 1000, 0, 0)
  local faces = 0
  for _, list in pairs(map.cells) do
    for _, r in ipairs(list) do
      if not r.ok then
        T.eq(r.reason, "ditch", "a ditch record")
        if r.faceIn then
          faces = faces + 1
          T.near(-r.y - r.faceIn, 1.44375, 1e-9, "the located face")
        end
      end
    end
  end
  T.ok(faces > 0, "ditch records with a located face")
  local car = {halfWidth = HALF}
  local room = 1.44375 - HALF - L.TRACK_LOW
  local function opts(m)
    return {kerbs = function(ps) return E.kerbLaterals(m, ps) end,
      sideLimit = function(ps, hwE) return E.sideLimits(m, ps, hwE, nil, HALF) end}
  end
  -- the final full bound (after the floor): the room, not CENTRE (0.75 put
  -- the car's side at 1.80, 0.3 m into the ditch)
  local pts = samples(100, function() return 2.5 end)
  local _, hi = L.bounds("full", car, opts(map))(pts)
  for i, p in ipairs(pts) do
    if p.s >= 10 and p.s <= 90 then
      T.near(hi[i], room, 1e-9, "the right bound at s " .. p.s)
      T.ok(hi[i] + HALF + L.TRACK_LOW <= 1.5, "the car's side short of the ditch at s " .. p.s)
    end
  end
  -- the stage-1 corridor (the anchor's frame) within it too
  pts = samples(100, function() return 2.5 end)
  local s = {}
  for i, p in ipairs(pts) do s[i] = p.s end
  local _, cr = L.corridor(pts, s, HALF, 0.75, opts(map).kerbs)
  for i, p in ipairs(pts) do
    if p.s >= 10 and p.s <= 90 then T.ok(cr[i] <= room + 1e-9, "the corridor within the room at s " .. p.s) end
  end
  -- a face-less ditch (classified at the midpoint, or no face rays): as before, no room from it
  local fm = E.newMap()
  for x = 0, 100, 5 do E.record(fm, x, -2.1, 0, -1, false, "ditch", x, "right", {dz = -0.4}) end
  local _, kr = E.kerbLaterals(fm, samples(100, function() return 2.5 end))
  T.eq(next(kr), nil, "a face-less ditch: no lateral")
  pts = samples(100, function() return 2.5 end)
  _, hi = L.bounds("full", car, opts(fm))(pts)
  T.near(hi[26], L.CENTRE, 1e-12, "a face-less ditch: the right bound CENTRE at s 50")
end)
