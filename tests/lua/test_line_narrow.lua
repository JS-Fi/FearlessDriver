-- The road's surveyed width (0.4.3 5j-A, docs/briefs/v0.4.3-narrow-room.md):
-- fearless/edge's outer survey beyond hw, its kerb faces in fearless/line's
-- room and full bounds, its flat shoulders in the passage cap's clearance
-- (p.clL, p.clR) and the edge guard's test (edge overEdge). The 27.11. log
-- (ge_t 2650-2890 s): hw 1.5, a 1.86 m car, room 0.47, the passage cap 42 km/h
-- and a false "edge unclear" in a left bend.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local E = require("fearless/edge")
local L = require("fearless/line")
local STY = require("fearless/style")

local HALF = 0.93 -- the log's car
local CAR = {halfWidth = HALF}

-- A caster over terrain zAt(x, y, z) (the highest ground under z; nil = no
-- ground), counting rays: a downward ray hits the ground under it, a level
-- one (the outer survey's wall ray) the first point where the ground rises
-- to its height (marched every 1 cm).
local function caster(zAt)
  local c = {rays = 0}
  c.cast = function(o, d, len)
    c.rays = c.rays + 1
    if d and d.z == 0 then
      for t = 0, len, 0.01 do
        local z = zAt(o.x + d.x * t, o.y + d.y * t, o.z)
        if z and z >= o.z then return t end
      end
      return len
    end
    local z = zAt(o.x, o.y, o.z)
    if z == nil then return len end
    local dist = o.z - z
    if dist >= 0 and dist < len then return dist end
    return len
  end
  return c
end

-- A straight road along +x (raw points every 20 m) of half-width hw; the
-- terrain's height by the lateral |y| (the same on both sides).
local function road(len, hw)
  local pts = {}
  for x = 0, len, 20 do pts[#pts + 1] = {x = x, y = 0, z = 0, hw = hw, hwGiven = true} end
  return pts
end

local function byLat(profile)
  return function(_, y) return profile(math.abs(y)) end
end

-- The map of the road's probe over zAt (outer: with the survey beyond hw).
local function probed(raw, zAt, outer)
  local map = E.newMap(outer and {outer = true} or nil)
  local c = caster(zAt)
  local pr = E.newProbe(raw, map)
  local carS = 0
  for _ = 1, 50 do
    E.stepProbe(pr, c.cast, 1000, carS, 0)
    if pr.state == "done" then break end
    carS = carS + 50
  end
  return map, c, pr
end

-- Path samples every 2 m along the road (the bounds' input).
local function samples(len, hw)
  local pts = {}
  for s = 0, len, 2 do pts[#pts + 1] = {s = s, x = s, y = 0, hw = hw, hwGiven = true, k = 0, dev = 0} end
  return pts
end

-- The full bounds as fearless_vown builds them over map (kerbs with the
-- outer survey, the edge's side limits).
local function bounds(map, pts)
  local opts = {
    kerbs = function(ps) return E.roomLaterals(map, ps) end,
    sideLimit = function(ps, hwE) return E.sideLimits(map, ps, hwE, nil, CAR) end,
  }
  return L.bounds("full", CAR, opts)(pts)
end

-- fearless_vown VEH.passage's gap and VEH.passageV's cap (the fearless style).
local function gapOf(p) return math.min(p.clL or p.rmL, p.clR or p.rmR) end
local function capOf(g)
  local sty = STY.fearless
  if g <= sty.squeezeGap then return sty.squeezeV end
  if g >= sty.passFreeGap then return nil end
  return sty.squeezeV + (g - sty.squeezeGap) / (sty.passFreeGap - sty.squeezeGap) * (sty.passFastV - sty.squeezeV)
end

local ROOM = 1.5 - HALF - L.TRACK_LOW -- 0.47

T.test("narrow room: a flat sand shoulder at hw 1.5 keeps the line's room (bit for bit) and lifts the passage "
  .. "cap's clearance to ~1.47", function()
  -- flat to 2.7 m, a ditch beyond
  local zAt = byLat(function(u) return u <= 2.7 and 0 or -0.5 end)
  local mapA = probed(road(300, 1.5), zAt, false)
  local mapB = probed(road(300, 1.5), zAt, true)
  local a, b = samples(240, 1.5), samples(240, 1.5)
  local loA, hiA = bounds(mapA, a)
  local loB, hiB = bounds(mapB, b)
  for i = 1, #a do
    T.eq(loB[i], loA[i], "lo bit for bit at " .. i)
    T.eq(hiB[i], hiA[i], "hi bit for bit at " .. i)
    T.eq(b[i].rmL, a[i].rmL, "rmL bit for bit")
    T.eq(b[i].rmR, a[i].rmR, "rmR bit for bit")
  end
  local p = b[60]
  T.near(p.rmL, ROOM, 1e-12, "the line's room stays 0.47")
  T.near(p.clL, 2.5 - HALF - L.TRACK_LOW, 1e-9, "the left clearance: the shoulder to 2.5 m")
  T.near(p.clR, 2.5 - HALF - L.TRACK_LOW, 1e-9, "the right clearance")
  T.eq(a[60].clL, nil, "without the survey: no clearance beyond the room")
  local capA, capB = capOf(gapOf(a[60])), capOf(gapOf(p))
  T.near(capA, 11.8, 0.05, "today's cap 11.8 m/s (42 km/h)")
  T.ok(capB and capB > 50, string.format("the cap mostly goes: %.1f m/s", capB or -1))
  io.write(string.format("    flat shoulder: room %.2f, gap %.2f -> %.2f, cap %.1f -> %.1f m/s\n", p.rmL,
    gapOf(a[60]), gapOf(p), capA, capB or -1))
end)

T.test("narrow room: a kerb face at 1.4 under hw 1.5: room and clearance both the kerb's (0.37)", function()
  local zAt = byLat(function(u) return u < 1.4 and 0 or 0.15 end)
  local map = probed(road(300, 1.5), zAt, true)
  local pts = samples(240, 1.5)
  local _, hi = bounds(map, pts)
  local p = pts[60]
  local kerb = 1.4 - HALF - L.TRACK_LOW
  T.ok(p.rmR <= kerb + 1e-9 and p.rmR > kerb - 0.03, string.format("room %.3f at the face (0.37)", p.rmR))
  T.eq(p.clR, nil, "no clearance beyond a kerb")
  T.near(gapOf(p), p.rmR, 1e-12, "the passage gap is the room")
  T.ok(hi[60] <= p.rmR + 1e-12, "the bound within the room")
  T.eq(p.reR, nil, "not widened")
end)

T.test("narrow room: a kerb face at 3.6 beyond hw 3.0 widens the room and the bound to the face, never past it",
  function()
  local zAt = byLat(function(u) return u < 3.6 and 0 or 0.15 end)
  local mapA = probed(road(300, 3.0), zAt, false)
  local mapB = probed(road(300, 3.0), zAt, true)
  local a, b = samples(240, 3.0), samples(240, 3.0)
  local _, hiA = bounds(mapA, a)
  local _, hiB = bounds(mapB, b)
  local p = b[60]
  local face = 3.6 - HALF - L.TRACK_LOW
  T.near(a[60].rmR, 3.0 - HALF - L.TRACK_LOW, 1e-12, "today: hw's room")
  T.ok(p.rmR <= face + 1e-9 and p.rmR > face - 0.03, string.format("room %.3f reaches the face (%.2f)", p.rmR, face))
  T.ok(p.reR and p.reR <= 3.6 and p.reR > 3.57, "the widened edge kept for the guard")
  T.ok(hiB[60] > hiA[60] + 0.5, string.format("the bound widens %.2f -> %.2f", hiA[60], hiB[60]))
  T.ok(hiB[60] + HALF <= 3.6 - L.OUTER_FACE_MARGIN + 1e-9, "the body stays FACE_MARGIN inside the face")
  T.eq(p.clR, nil, "a kerb is no flat clearance")
  io.write(string.format("    kerb beyond hw: room %.2f -> %.2f, bound %.2f -> %.2f\n", a[60].rmR, p.rmR,
    hiA[60], hiB[60]))
  -- a kerb beyond the survey's reach (hw + 1.2): flat to hw + 1, the room hw's
  zAt = byLat(function(u) return u < 4.2 and 0 or 0.15 end)
  local mapC = probed(road(300, 3.0), zAt, true)
  local c = samples(240, 3.0)
  local _, hiC = bounds(mapC, c)
  T.eq(c[60].rmR, a[60].rmR, "a flat survey never widens the room")
  T.eq(hiC[60], hiA[60], "nor the bound")
  -- a wall at 3.6 (2 m high) is no kerb: today's room
  zAt = byLat(function(u) return u < 3.6 and 0 or 2 end)
  local mapD = probed(road(300, 3.0), zAt, true)
  local d = samples(240, 3.0)
  bounds(mapD, d)
  T.eq(d[60].rmR, a[60].rmR, "a wall: hw's room")
  T.eq(d[60].clR, nil, "a wall: no clearance")
end)

T.test("narrow room: one side's survey never widens the other side", function()
  -- left (+y) flat sand to 3 m, right (-y) a ditch at 1.6
  local zAt = function(_, y)
    if y > 0 then return y <= 3 and 0 or -0.5 end
    return -y <= 1.6 and 0 or -0.5
  end
  local map = probed(road(300, 1.5), zAt, true)
  local pts = samples(240, 1.5)
  bounds(map, pts)
  local p = pts[60]
  T.ok(p.clL and p.clL > 1.4, "the left: its shoulder")
  T.eq(p.clR, nil, "the right: the room")
  T.near(gapOf(p), ROOM, 1e-12, "the gap: the narrower side's room")
end)

T.test("narrow room: the clearance widens at most BOUND_SLOPE along the road (no saw in the cap)", function()
  -- a sand shoulder with a 10 m ditch at x 100..110 on both sides
  local zAt = function(x, y)
    local u = math.abs(y)
    if u <= 1.5 then return 0 end
    if x >= 100 and x <= 110 then return -0.5 end
    return u <= 2.7 and 0 or -0.5
  end
  local map = probed(road(300, 1.5), zAt, true)
  local pts = samples(240, 1.5)
  bounds(map, pts)
  local worst = 0
  for i = 2, #pts do
    local g0, g1 = gapOf(pts[i - 1]), gapOf(pts[i])
    worst = math.max(worst, math.abs(g1 - g0) / (pts[i].s - pts[i - 1].s))
  end
  T.ok(worst <= L.BOUND_SLOPE + 1e-9, string.format("gap slope %.4f per m", worst))
  T.near(gapOf(pts[53]), ROOM, 1e-9, "the room at the ditch (x 104)")
  T.ok(gapOf(pts[20]) > 1.4 and gapOf(pts[100]) > 1.4, "the shoulder's clearance away from it")
end)

T.test("narrow room: a gentle wide road without outer records is bit for bit", function()
  local zAt = byLat(function(u) return u <= 9 and 0 or -1 end)
  -- hw 7 >= HW_MAX: no outer survey at all
  local mapB, cB = probed(road(300, 7), zAt, true)
  local mapA, cA = probed(road(300, 7), zAt, false)
  T.eq(mapB.outer.n, 0, "no outer records beyond HW_MAX")
  T.eq(cB.rays, cA.rays, "the same rays")
  local a, b = samples(240, 7), samples(240, 7)
  local loA, hiA = bounds(mapA, a)
  local loB, hiB = bounds(mapB, b)
  for i = 1, #a do
    T.eq(loB[i], loA[i], "lo at " .. i)
    T.eq(hiB[i], hiA[i], "hi at " .. i)
  end
  -- hw 4 on flat ground: outer records (flat) but the same bounds and rooms
  zAt = byLat(function() return 0 end)
  local mC, cC, prC = probed(road(300, 4), zAt, true)
  local mD, cD, prD = probed(road(300, 4), zAt, false)
  T.ok(mC.outer.n > 0, "flat outer records")
  T.eq(mC.n, mD.n, "the same edge records")
  T.eq(prC.front, prD.front, "the probe's front unchanged")
  -- (the level ray for walls and two downward rays, 5j-A review 12)
  T.eq(cC.rays - cD.rays, 3 * 2 * #prC.samples, "3 outer rays a side on top")
  local c, d = samples(240, 4), samples(240, 4)
  local loC, hiC = bounds(mC, c)
  local loD, hiD = bounds(mD, d)
  for i = 1, #c do
    T.eq(loC[i], loD[i], "flat lo at " .. i)
    T.eq(hiC[i], hiD[i], "flat hi at " .. i)
    T.eq(c[i].rmL, d[i].rmL, "flat rmL at " .. i)
  end
end)

T.test("narrow room: the probe's samples per frame are today's with the outer survey", function()
  local zAt = byLat(function(u) return u <= 2.7 and 0 or -0.5 end)
  local function fronts(outer)
    local map = E.newMap(outer and {outer = true} or nil)
    local c = caster(zAt)
    local pr = E.newProbe(road(400, 1.5), map)
    local out = {}
    for f = 1, 12 do
      E.stepProbe(pr, c.cast, E.BUDGET, 0, 20)
      out[f] = pr.front or -1
    end
    return out, map
  end
  local a = fronts(false)
  local b, map = fronts(true)
  for f = 1, #a do T.eq(b[f], a[f], "front at frame " .. f) end
  T.ok(map.outer.n > 0, "outer records")
end)

-- The log's 2801-2806 s: hw 1.5, the line at the room's bound 0.47 (the body's
-- side 1.40 m off the route), a left bend k -0.04: the front-right corner
-- (3.6 m ahead of the rear axle) swings out l^2 k / 2 = 0.26 m.
T.test("narrow room: the edge guard does not trip on the room's line in the log's left bend, a real excursion "
  .. "still trips", function()
  local hw, k, front, rear = 1.5, -0.04, 3.6, 1.0
  local side = ROOM + HALF
  local sweep = front * front * math.abs(k) / 2
  -- today's test (a corner beyond hw) fires on the front-right corner
  T.ok(side + sweep > hw, "today's guard sees the corner over hw")
  local run = E.newRun()
  local tripped = false
  for f = 0, 300 do
    local t = 2801 + f / 60
    -- the tracking wobble: +-0.06 m at 1 Hz
    local o = side + sweep + 0.06 * math.sin(2 * math.pi * t)
    local over = E.overEdge(o, hw, nil, k, front) or E.overEdge(-(side - 0.3), hw, nil, k, front)
      or E.overEdge(side + 0.05, hw, nil, k, rear)
    if E.guardStep(run, t, over) then tripped = true end
  end
  T.eq(tripped, false, "no edge_unclear on the room's line")
  -- the inside never gets the sweep: a corner 0.15 m over the inside (left) edge
  T.ok(E.overEdge(-(hw + 0.15), hw, nil, k, front), "the bend's inside: hw + GUARD_TOL")
  -- a real excursion: a corner 0.5 m over a ditch edge, twice within GUARD_S
  run = E.newRun()
  for f = 0, 300 do
    local t = 2810 + f / 60
    local o = (f % 120 < 30) and hw + 0.5 or side
    if E.guardStep(run, t, E.overEdge(o, hw, nil, 0, front)) then tripped = true end
  end
  T.eq(tripped, true, "a corner 0.5 m over the edge trips the guard")
  -- the surveyed kerb edge beyond hw moves the guard's edge with the room
  T.eq(E.overEdge(3.3, 3.0, 3.6, 0, front), false, "within a kerb face at 3.6")
  T.eq(E.overEdge(3.75, 3.0, 3.6, 0, front), true, "past it")
end)

-- The 5j-A review, round 1 (each failed on 1b4bc17) ---------------------------

-- Probes raw into map until the probe and its outer survey are done; returns
-- the caster and the probe.
local function probeInto(map, raw, zAt, budget)
  local c = caster(zAt)
  local pr = E.newProbe(raw, map)
  local carS = 0
  for _ = 1, 60 do
    E.stepProbe(pr, c.cast, budget or 1000, carS, 0)
    if pr.state == "done" and not (pr.oq and pr.oq.head <= pr.oq.n) then break end
    carS = carS + 50
  end
  return c, pr
end

-- Path samples every ds m (default 2) at height z (default none).
local function samplesAt(len, hw, ds, z)
  local pts = {}
  for s = 0, len, ds or 2 do pts[#pts + 1] = {s = s, x = s, y = 0, z = z, hw = hw, hwGiven = true, k = 0, dev = 0} end
  return pts
end

-- The sample of pts at s (x) m.
local function at(pts, s)
  for _, p in ipairs(pts) do
    if math.abs(p.s - s) < 1e-9 then return p end
  end
  return nil
end

T.test("narrow room (review 2): a kerb surveyed on the road below never widens the road above", function()
  local upper = {}
  for x = 0, 300, 20 do upper[#upper + 1] = {x = x, y = 0, z = 10, hw = 3.0, hwGiven = true} end
  -- below (z 0): a kerb face at 3.6; above (z 10): ground to 3.0, a drop beyond
  local zAt = function(_, y, oz)
    local u = math.abs(y)
    if oz > 9 then return u <= 3.0 and 10 or nil end
    return u < 3.6 and 0 or 0.15
  end
  local map = E.newMap({outer = true})
  probeInto(map, road(300, 3.0), zAt)
  local c = probeInto(map, upper, zAt)
  T.ok(c.rays > 0, "the road above is probed (another level's records are not its own)")
  local hi, lo = samplesAt(240, 3.0, 2, 10), samplesAt(240, 3.0, 2, 0)
  bounds(map, hi)
  bounds(map, lo)
  local room = 3.0 - HALF - L.TRACK_LOW
  T.near(at(hi, 120).rmR, room, 1e-12, "above: hw's room")
  T.eq(at(hi, 120).reR, nil, "above: not widened")
  T.ok(at(lo, 120).rmR > room + 0.5, string.format("below: the kerb's room %.2f", at(lo, 120).rmR))
end)

T.test("narrow room (review 3): a nearer flat record vetoes a farther kerb's widening", function()
  -- the right (-y): a kerb face at 2.0 to x 10, a flat sand shoulder to 2.7 beyond
  local zAt = function(x, y)
    if y < 0 and x <= 10 then return -y < 2.0 and 0 or 0.15 end
    return math.abs(y) <= 2.7 and 0 or -0.5
  end
  local map = probed(road(300, 1.5), zAt, true)
  local pts = samplesAt(60, 1.5, 1)
  bounds(map, pts)
  T.ok(at(pts, 5).rmR > ROOM + 0.3, string.format("on the kerb: widened %.2f", at(pts, 5).rmR))
  -- x 13: the kerb's record (x 10) 3 m back, the flat one (x 15) 2 m ahead
  T.near(at(pts, 13).rmR, ROOM, 1e-12, "past the kerb's end: hw's room")
  T.eq(at(pts, 13).reR, nil, "not widened")
  T.near(at(pts, 14).rmR, ROOM, 1e-12, "x 14: hw's room")
end)

T.test("narrow room (review 4): a ditch before a kerb beyond hw is bad, never room", function()
  -- hw 3.0: a ditch from 3.34 m, beyond 3.80 m ground 0.15 m above the road
  local zAt = byLat(function(u)
    if u < 3.34 then return 0 end
    if u < 3.80 then return -0.5 end
    return 0.15
  end)
  local map = probed(road(300, 3.0), zAt, true)
  local pts = samples(240, 3.0)
  bounds(map, pts)
  T.near(pts[60].rmR, 3.0 - HALF - L.TRACK_LOW, 1e-12, "hw's room")
  T.eq(pts[60].reR, nil, "not widened")
  T.eq(pts[60].clR, nil, "no clearance")
end)

T.test("narrow room (review 5): the guard's edge is the corner's own side and segment", function()
  local pa, pb = {reL = 2.4}, {reL = 2.4}
  -- a right corner at 1.83 on hw 1.5, only the left widened: the branch head's
  -- `o > 0 and p.reR or p.reL` gave the left's 2.4
  T.eq(E.cornerEdge(pa, pb, 1.83), nil, "no right edge")
  T.eq(E.overEdge(1.83, 1.5, E.cornerEdge(pa, pb, 1.83), 0, 3.6), true, "over hw: trips")
  T.eq(E.cornerEdge(pa, pb, -2.0), 2.4, "the left corner: the left edge")
  -- a segment widened at its start only (the kerb ends on it)
  T.eq(E.cornerEdge({reR = 3.6}, {}, 3.3), nil, "one end without: none")
  T.eq(E.overEdge(3.3, 3.0, E.cornerEdge({reR = 3.6}, {}, 3.3), 0, 3.6), true, "over hw: trips")
  T.eq(E.cornerEdge({reR = 3.6}, {reR = 3.4}, 3.3), 3.4, "both ends: the smaller")
end)

T.test("narrow room (review 6): the bend sweep allowance is capped at GUARD_SWEEP_MAX", function()
  -- k -0.08, the front corner 3.6 m ahead: a sweep of 0.52 m
  T.eq(E.overEdge(2.0, 1.5, nil, -0.08, 3.6), true, "0.5 m over the ditch edge on the bend's outside trips")
  -- the log's bend (k -0.05: 0.32 m) keeps its allowance
  T.eq(E.overEdge(1.5 + 0.324 + E.GUARD_TOL - 0.005, 1.5, nil, -0.05, 3.6), false, "the log's sweep allowed")
end)

T.test("narrow room (review 7): a widened side keeps the tracking allowance and FACE_MARGIN off the face", function()
  -- hw 1.5, a kerb face at 1.75 on both sides
  local zAt = byLat(function(u) return u < 1.75 and 0 or 0.15 end)
  local map = probed(road(300, 1.5), zAt, true)
  local pts = samples(240, 1.5)
  local lo, hi = bounds(map, pts)
  local p = pts[60]
  T.ok(p.reR and p.reR > 1.7, "the right widened to the face")
  local t = math.max(L.TRACK_LOW, L.trackAllowance(nil, 0, 0))
  T.ok(hi[60] + HALF <= p.reR - t - L.OUTER_FACE_MARGIN + 1e-9,
    string.format("the body %.3f m off the face (needs %.2f)", p.reR - hi[60] - HALF, t + L.OUTER_FACE_MARGIN))
  T.ok(-lo[60] + HALF <= p.reL - t - L.OUTER_FACE_MARGIN + 1e-9, "the left too")
  T.ok(hi[60] >= ROOM - 1e-12, "never narrower than hw's room")
end)

T.test("narrow room (review 8): a base probe's no_ground record vetoes the clearance beside it", function()
  -- the right: ground ends 1.0 m out from x 13 on, a flat shoulder to 2.7 before
  local zAt = function(x, y)
    local u = math.abs(y)
    if y < 0 and x >= 13 then return u <= 1.0 and 0 or nil end
    return u <= 2.7 and 0 or -0.5
  end
  local map = probed(road(300, 1.5), zAt, true)
  local pts = samplesAt(60, 1.5, 1)
  bounds(map, pts)
  T.ok(at(pts, 5).clR and at(pts, 5).clR > ROOM + 0.1, "the shoulder's clearance before")
  T.eq(at(pts, 12).clR, nil, "x 12: none (no_ground 3 m ahead)")
  T.eq(at(pts, 13).clR, nil, "x 13: none")
end)

T.test("narrow room (review 10): a narrower window over old edge points still gets its outer survey", function()
  local zAt = byLat(function() return 0 end)
  local map = E.newMap({outer = true})
  probeInto(map, road(300, 7), zAt)
  T.eq(map.outer.n, 0, "hw 7: no outer survey")
  local c = probeInto(map, road(300, 5.5), zAt)
  T.ok(c.rays > 0, "hw 5.5: rays cast")
  T.ok(map.outer.n > 0, "hw 5.5: outer records")
end)

T.test("narrow room (review 11): the outer survey stays within the caller's ray budget", function()
  local zAt = byLat(function(u) return u < 3.6 and 0 or 0.15 end)
  for _, budget in ipairs({5, 40}) do
    local map = E.newMap({outer = true})
    local c = caster(zAt)
    local pr = E.newProbe(road(400, 3.0), map)
    local worst, total = 0, 0
    for _ = 1, 200 do
      local before = c.rays
      local used = E.stepProbe(pr, c.cast, budget, 0, 0)
      T.eq(c.rays - before, used, "the count returned")
      worst, total = math.max(worst, used), total + used
    end
    -- (round 2, re-review 11: the leftover is carried while a survey
    -- waits, at most one survey's rays: a frame's peak over its budget)
    T.ok(total <= 200 * budget, string.format("budget %d: %d rays in 200 frames", budget, total))
    T.ok(worst <= budget + 2 + E.OUTER_RAYS - 1, string.format("budget %d: at most %d a frame", budget, worst))
    if budget == 40 then T.ok(map.outer.n > 0, "the survey catches up") end
  end
  -- the start survey: within START_BUDGET + START_FACE_BUDGET +
  -- START_OUTER_BUDGET, the same edge points and front (fix round 2, C b:
  -- the start drains its outer queue)
  local function start(outer)
    local map = E.newMap(outer and {outer = true} or nil)
    local c = caster(zAt)
    local ahead = E.probeStart(road(600, 3.0), map, c.cast, 0, 0, 0)
    return c.rays, ahead, map.n
  end
  local raysA, aheadA, nA = start(false)
  local raysB, aheadB, nB = start(true)
  T.ok(raysB <= E.START_BUDGET + E.START_FACE_BUDGET + E.START_OUTER_BUDGET, string.format("start rays %d", raysB))
  T.eq(nB, nA, "the start's edge points unchanged")
  T.eq(aheadB, aheadA, "the start's front the edge points'")
  io.write(string.format("    start survey rays %d -> %d\n", raysA, raysB))
end)

T.test("narrow room (review 12): a thin wall beyond hw and a kerb record the room uses veto the clearance",
  function()
  -- the right: a thin wall at 1.9 (the downward rays at 1.8 and 2.5 miss it);
  -- the left: a flat shoulder to 2.7
  local zAt = function(_, y)
    if y < 0 and math.abs(-y - 1.9) < 0.006 then return 2 end
    return math.abs(y) <= 2.7 and 0 or -0.5
  end
  local map = probed(road(300, 1.5), zAt, true)
  -- a base kerb record on the left (its face 1.8 m out: no narrowing)
  E.record(map, 102, 2.0, 0, 1, false, "kerb", 102, "left", {faceIn = 0.2, dz = 0.15})
  local pts = samplesAt(200, 1.5, 1)
  bounds(map, pts)
  T.eq(at(pts, 100).clR, nil, "the wall: no clearance")
  T.near(at(pts, 100).rmR, ROOM, 1e-12, "the wall: hw's room")
  T.eq(at(pts, 102).clL, nil, "the kerb record: no clearance")
  T.near(at(pts, 102).rmL, ROOM, 1e-12, "the kerb record: hw's room")
  T.ok(at(pts, 150).clL and at(pts, 150).clL > 1.0, "the left's shoulder away from it")
end)

-- The 5j-A review, round 2 (each failed on 9630b68) ---------------------------

T.test("narrow room (re-review A): a bad record on the road below never vetoes the clearance above", function()
  local upper = {}
  for x = 0, 300, 20 do upper[#upper + 1] = {x = x, y = 0, z = 10, hw = 1.5, hwGiven = true} end
  -- below (z 0): the right's ground ends 1.0 m out; above (z 10): a flat
  -- shoulder to 2.7 m, a ditch beyond
  local zAt = function(_, y, oz)
    local u = math.abs(y)
    if oz > 9 then return u <= 2.7 and 10 or 9.5 end
    if y < 0 then return u <= 1.0 and 0 or nil end
    return 0
  end
  local map = E.newMap({outer = true})
  probeInto(map, road(300, 1.5), zAt)
  T.ok(map.bad > 0, "below: no_ground records on the right")
  probeInto(map, upper, zAt)
  local hi = samplesAt(240, 1.5, 2, 10)
  bounds(map, hi)
  T.near(at(hi, 120).clR, 2.5 - HALF - L.TRACK_LOW, 1e-9, "above: the shoulder's clearance (1.47)")
  local lo = samplesAt(240, 1.5, 2, 0)
  bounds(map, lo)
  T.eq(at(lo, 120).clR, nil, "below: none")
end)

T.test("narrow room (re-review B): a narrower window re-probes its moved edge points (a ditch at 4.80-5.50)",
  function()
  local zAt = byLat(function(u) return (u >= 4.80 and u <= 5.50) and -0.5 or 0 end)
  local map = E.newMap({outer = true})
  probeInto(map, road(300, 7), zAt)
  T.eq(map.bad, 0, "hw 7: the edge point at 5.6 is clear")
  probeInto(map, road(300, 5.5), zAt)
  local fresh = E.newMap({outer = true})
  probeInto(fresh, road(300, 5.5), zAt)
  local a, b = samples(240, 5.5), samples(240, 5.5)
  local _, hiA = bounds(map, a)
  local _, hiB = bounds(fresh, b)
  T.ok(hiB[60] + HALF <= 4.80 - E.FACE_MARGIN + 1e-9, string.format("fresh: the body to %.2f", hiB[60] + HALF))
  T.near(hiA[60], hiB[60], 1e-9, string.format("the reused map as the fresh one: %.2f", hiA[60] + HALF))
end)

T.test("narrow room (re-review B, fix round 2): a moved edge point's ok re-probe keeps the old record's place",
  function()
  -- a route 0.8 m sideways over flat ground (test_vown_linejump's fallback
  -- windows): its edge points are probed again but prove nothing beyond
  -- the old ones (as before the re-probe)
  local zAt = byLat(function() return 0 end)
  local map = E.newMap({outer = true})
  probeInto(map, road(300, 4), zAt)
  local n = map.n
  local moved = road(300, 4)
  for _, p in ipairs(moved) do p.y = 0.8 end
  local c = probeInto(map, moved, zAt)
  T.ok(c.rays > 0, "the moved edge points probed again")
  T.eq(map.n, n, "no new records")
  T.eq(E.query(map, 150, 0.8 + 4 - L.EDGE_MARGIN, 0, 1), nil, "the moved left edge point: untested as before")
end)

T.test("narrow room (re-review C a): the outer survey drains on a frame budget under one survey's rays", function()
  local zAt = byLat(function(u) return u < 3.6 and 0 or 0.15 end)
  local map = E.newMap({outer = true})
  local c = caster(zAt)
  local pr = E.newProbe(road(400, 3.0), map)
  local budget, total, worst, frames = 5, 0, 0, nil
  for f = 1, 300 do
    local before = c.rays
    local used = E.stepProbe(pr, c.cast, budget, 0, 0)
    T.eq(c.rays - before, used, "the count returned")
    total, worst = total + used, math.max(worst, used)
    if not frames and f > 1 and not (pr.oq and pr.oq.head <= pr.oq.n) then frames = f end
  end
  T.ok(frames ~= nil, "the queue drains")
  T.ok(map.outer.n >= 80, string.format("%d outer records", map.outer.n))
  T.ok(total <= 300 * budget, string.format("on average within the budget (%d rays)", total))
  T.ok(worst <= budget + 2 + E.OUTER_RAYS - 1, string.format("peak %d a frame", worst))
  io.write(string.format("    budget %d: drained after %d frames, peak %d rays\n", budget, frames or -1, worst))
end)

T.test("narrow room (re-review C b): the start's first line has the surveyed clearance, later windows' "
  .. "outer records rebuild it", function()
  -- the re-review's start: a flat shoulder to 2.7 m (fix round 2: the start
  -- survey's own outer budget, START_OUTER_BUDGET)
  local zAt = byLat(function(u) return u <= 2.7 and 0 or -0.5 end)
  local CL = 2.5 - HALF - L.TRACK_LOW
  local function start(raw, z, outer)
    local map = E.newMap(outer and {outer = true} or nil)
    local c = caster(z)
    local t0 = os.clock()
    local ahead = E.probeStart(raw, map, c.cast, 0, 0, 0)
    return map, c, ahead, (os.clock() - t0) * 1000
  end
  local map, c, ahead, ms = start(road(400, 1.5), zAt, true)
  local _, cBase, aheadBase = start(road(400, 1.5), zAt, false)
  T.eq(ahead, aheadBase, string.format("the start's front the edge points' (%.0f m)", ahead))
  local pts = samplesAt(300, 1.5, 2)
  bounds(map, pts)
  T.near(at(pts, 100).clR, CL, 1e-9, "the first line: the clearance 1.47")
  T.near(at(pts, 298).clL, CL, 1e-9, "near the window's end too")
  -- the pull-away (the window's probe, 40-ray frames, 3 m/s^2): no rebuild
  local run = E.newRun()
  E.built(run, 0, map, ahead)
  local pr, rebuilds = E.newProbe(road(400, 1.5), map), 0
  for f = 1, 300 do
    local t = f / 60
    local odo, v = 1.5 * t * t, 3 * t
    E.stepProbe(pr, c.cast, E.BUDGET, odo, v)
    local res = E.probeResult(pr)
    local to = res.front and odo + math.max(0, res.front - odo) or nil
    if E.rebuildDue(run, t, map, to, odo) then
      rebuilds = rebuilds + 1
      E.built(run, t, map, to)
    end
  end
  T.eq(rebuilds, 0, "no coverage rebuild in the 5 s pull-away")
  -- the start frame's rays: flat shoulders, and a kerb beyond hw on both
  -- sides (the survey's face bisection: OUTER_RAYS a side, the worst)
  local kerb = byLat(function(u) return u < 3.6 and 0 or 0.15 end)
  local _, cK, aheadK, msK = start(road(400, 3.0), kerb, true)
  local _, cK0 = start(road(400, 3.0), kerb, false)
  T.ok(cK.rays - cK0.rays <= E.START_OUTER_BUDGET, "the kerbs' outer rays within START_OUTER_BUDGET")
  T.eq(aheadK, aheadBase, "the kerbed start's front the edge points'")
  io.write(string.format("    start frame: flat %d rays (%d outer) %.2f ms; kerbs %d rays (%d outer) %.2f ms\n",
    c.rays, c.rays - cBase.rays, ms, cK.rays, cK.rays - cK0.rays, msK))
  -- a window beyond START_REACH: its samples' outer records come from the
  -- running probe, and they rebuild the line (coverFront)
  local raw = road(700, 1.5)
  local mapL, cL, aheadL = start(raw, zAt, true)
  local runL = E.newRun()
  E.built(runL, 0, mapL, aheadL)
  local prL = E.newProbe(raw, mapL)
  local frames, odoAt, before = nil, nil, nil
  for f = 1, 1200 do
    local t = f / 60
    local odo, v = 20 * t, 20
    E.stepProbe(prL, cL.cast, E.BUDGET, odo, v)
    local res = E.probeResult(prL)
    local to = res.front and odo + math.max(0, res.front - odo) or nil
    if E.rebuildDue(runL, t, mapL, to, odo) then
      local far = samplesAt(700, 1.5, 2)
      bounds(mapL, far)
      if before == nil then before = at(far, 450).clR or false end
      E.built(runL, t, mapL, to)
      if not frames and at(far, 450).clR then frames, odoAt = f, odo end
    end
  end
  local far = samplesAt(700, 1.5, 2)
  local fresh = samplesAt(700, 1.5, 2)
  bounds(E.newMap({outer = true}), fresh)
  T.eq(at(fresh, 450).clR, nil, "x 450 unsurveyed: no clearance")
  T.ok(frames ~= nil, "a rebuild brings the clearance beyond START_REACH")
  bounds(mapL, far)
  T.near(at(far, 450).clR, CL, 1e-9, "x 450: the clearance 1.47")
  io.write(string.format("    beyond START_REACH: x 450's clearance after %d frames (%.0f m driven)\n",
    frames or -1, odoAt or -1))
end)
