-- fearless/edge: the road edge check (docs/v0.3.6-line-plan.md 3.3, 5; 0.3.6 subtask 8.3).
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local E = require("fearless/edge")
local L = require("fearless/line")
local P = require("fearless/path")
local W = require("fearless/window")

local HW = 4                      -- the roads' half-width (m)
local EP = HW - L.EDGE_MARGIN     -- the edge point's offset: 3.6 m
local CAR = {halfWidth = 0.95}
local CAR2 = {halfWidth = 1.05} -- a 2.1 m car (the 0.4.3 C2 review's repros)

-- A downward caster over terrain zAt(x, y) (nil = no ground), counting rays.
local function caster(zAt)
  local c = {rays = 0}
  c.cast = function(o, d, len)
    c.rays = c.rays + 1
    local z = zAt(o.x, o.y)
    if z == nil then return len end
    local dist = o.z - z
    if dist >= 0 and dist < len then return dist end
    return len
  end
  return c
end

-- A straight road along +x from x0 to x1 (raw points every 20 m, z of the
-- terrain's centre); the right side is -y (right normal (ty, -tx)).
local function road(x0, x1, zAt, hwGiven)
  local pts = {}
  local dir = x1 >= x0 and 1 or -1
  for x = x0, x1, 20 * dir do
    pts[#pts + 1] = {x = x, y = 0, z = zAt and zAt(x, 0) or 0, hw = HW, hwGiven = hwGiven}
  end
  return pts
end

-- The terrain of a road whose lateral offset u = -y (right-positive) has
-- the height side(u, x) on the right (u > 0) and left(u, x) on the left.
local function terrain(right, left)
  return function(x, y)
    local u = -y
    if u > 0 then return right(u, x) end
    if u < 0 then return (left or right)(u, x) end
    return (right(0, x))
  end
end

-- Probes the whole road (budget enough for everything within reach) and
-- returns the map, the probe and the caster.
local function probeAll(pts, zAt, map)
  map = map or E.newMap()
  local c = caster(zAt)
  local pr = E.newProbe(pts, map)
  local carS = 0
  for _ = 1, 200 do
    E.stepProbe(pr, c.cast, 1000, carS, 0)
    if pr.state == "done" then break end
    carS = carS + 50
  end
  return map, pr, c
end

-- The sides' verdicts at the probe's samples: left[i], right[i] = "ok" | "bad" | nil.
local function verdicts(map, pr)
  local left, right = {}, {}
  for i, p in ipairs(pr.samples) do
    local rx, ry = p.ty, -p.tx
    left[i] = E.query(map, p.x - EP * rx, p.y - EP * ry, -rx, -ry)
    right[i] = E.query(map, p.x + EP * rx, p.y + EP * ry, rx, ry)
  end
  return left, right
end

local function allOk(msg, map, pr)
  local l, r = verdicts(map, pr)
  for i = 1, #l do
    T.eq(l[i], "ok", msg .. ": left at " .. i)
    T.eq(r[i], "ok", msg .. ": right at " .. i)
  end
  T.eq(map.bad, 0, msg .. ": no bad side")
end

-- The reasons of the drained events by side.
local function reasons(map)
  local out = {left = {}, right = {}}
  for _, ev in ipairs(E.drainEvents(map)) do out[ev.side][ev.reason] = (out[ev.side][ev.reason] or 0) + 1 end
  return out
end

T.test("q135 edge: unpacked lane counts put probes and bounds at the same cap", function()
  local pts = road(0, 40)
  for _, p in ipairs(pts) do p.hw, p.lf, p.lb = 7.6, 2, 2 end
  local lanes = W.packLanes(pts)
  for _, p in ipairs(pts) do p.lf, p.lb = nil, nil end
  local unknown = E.newProbe(pts, E.newMap())
  T.near(unknown.samples[2].e, 5.6, 1e-12, "unknown counts keep the old probe")
  T.eq(unknown.samples[2].oe, nil, "unknown counts skip the outer survey")
  W.unpackLanes(pts, lanes)

  local map, pr = probeAll(pts, terrain(function() return 0 end))
  T.near(pr.samples[2].e, 7.2, 1e-12, "between wire points the probe reaches the outer lane")
  T.eq(pr.samples[2].oe, nil, "skip the outer survey at the lane cap")
  local path = P.build(pts)
  local _, right = E.sideLimits(map, path.pts)
  T.eq(right[3], math.huge, "the path sample finds the edge probe's verdict")
  local _, hi = L.bounds("lane", CAR, {sideLimit = function(samples, hwE)
    return E.sideLimits(map, samples, hwE)
  end})(path.pts)
  T.ok(hi[3] > 5.6, "the surveyed lane keeps its extra width")

  for _, p in ipairs(pts) do p.hw = 7 end
  local belowCap = E.newProbe(pts, E.newMap())
  T.near(belowCap.samples[2].oe, 7 + E.OUTER_REACH, 1e-12, "survey outside a wide road below its cap")
end)

T.test("edge classify: flat, a 6 % banked road, a 2 % crown (linear and parabolic) and an 8 % hill are ok", function()
  allOk("flat", probeAll(road(0, 300), terrain(function() return 0 end)))
  allOk("6 % bank", probeAll(road(0, 300), terrain(function(u) return 0.06 * u end)))
  allOk("2 % crown", probeAll(road(0, 300), terrain(function(u) return -0.02 * math.abs(u) end)))
  -- parabolic: the cross slope reaches 2 % at the edge point
  allOk("2 % parabola", probeAll(road(0, 300), terrain(function(u) return -0.02 * u * u / (2 * EP) end)))
  local hill = terrain(function(_, x) return 0.08 * x end)
  allOk("8 % hill", probeAll(road(0, 300, hill), hill))
  -- a bank built up from 0 to 6 % over 30 m: the edge point's relative
  -- height changes 0.036 m per sample, under STEP_DZ
  local ramp = terrain(function(u, x) return 0.06 * math.min(1, math.max(0, (x - 100) / 30)) * u end)
  allOk("bank transition", probeAll(road(0, 300), ramp))
end)

T.test("edge classify: a ditch (-0.4 m), a kerb (0.15 m) and missing ground make that side bad", function()
  local flat = function() return 0 end
  for _, case in ipairs({
    {name = "ditch", z = function(u) return u > 2.5 and -0.4 or 0 end},
    {name = "kerb", z = function(u) return u > 2.5 and 0.15 or 0 end},
    {name = "no_ground", z = function(u) if u > 2.5 then return nil end return 0 end},
  }) do
    local map, pr = probeAll(road(0, 300), terrain(case.z, flat))
    local l, r = verdicts(map, pr)
    for i = 1, #l do
      T.eq(l[i], "ok", case.name .. ": left ok at " .. i)
      T.eq(r[i], "bad", case.name .. ": right bad at " .. i)
    end
    local why = reasons(map)
    T.eq(why.right[case.name], #pr.samples, case.name .. ": one event per sample, with its reason")
    T.eq(next(why.left), nil, case.name .. ": none on the left")
    T.eq(map.bad, #pr.samples, case.name .. ": bad count")
  end
  -- a kerb of 0.10 m and a dip of 0.10 m stay under EDGE_DZ (ok)
  allOk("0.10 m", probeAll(road(0, 300), terrain(function(u) return u > 2.5 and 0.1 or 0 end, flat)))
  -- no ground under the centre: both sides
  local map, pr = probeAll(road(0, 100), function(x, y) if x > 48 and x < 52 then return nil end return 0 end)
  local why = reasons(map)
  T.eq(why.left.no_ground, 1, "centre: left")
  T.eq(why.right.no_ground, 1, "centre: right")
  T.ok(pr.rays > 0, "rays counted")
end)

T.test("edge classify: a step in the edge's height along the road is bad there only", function()
  -- the right shoulder rises 0.1 m from x = 100 on (under EDGE_DZ across,
  -- over STEP_DZ along)
  local z = terrain(function(u, x) return (u > 2.5 and x > 98) and 0.1 or 0 end, function() return 0 end)
  local map, pr = probeAll(road(0, 300), z)
  local why = reasons(map)
  T.eq(why.right.step, 1, "one step")
  T.eq(map.bad, 1, "only the step")
  local _, r = verdicts(map, pr)
  for i, p in ipairs(pr.samples) do
    -- the sweep: SWEEP m around the step's sample
    if math.abs(p.s - 100) <= E.SWEEP then T.eq(r[i], "bad", "swept at " .. p.s) else T.eq(r[i], "ok", "ok at " .. p.s) end
  end
end)

T.test("edge probe: the budget per frame, the reach ahead of the car and following it", function()
  local c = caster(function() return 0 end)
  local map = E.newMap()
  local pr = E.newProbe(road(0, 600), map)
  T.eq(E.stepProbe(pr, c.cast, 4, 0, 0), 0, "less than a sample: nothing")
  T.eq(E.stepProbe(pr, c.cast, E.BUDGET, 0, 0), E.BUDGET, "a whole budget")
  T.eq(pr.front, 35, "8 samples: 0..35 m")
  -- to the reach: 200 m ahead at low speed
  for _ = 1, 20 do E.stepProbe(pr, c.cast, E.BUDGET, 0, 10) end
  T.eq(pr.front, E.REACH, "front at REACH")
  T.eq(E.stepProbe(pr, c.cast, E.BUDGET, 0, 10), 0, "nothing beyond the reach")
  -- faster: REACH_T s of speed
  for _ = 1, 20 do E.stepProbe(pr, c.cast, E.BUDGET, 0, 60) end
  T.eq(pr.front, 300, "front at 5 s * 60 m/s")
  -- the car moves on: samples behind it are skipped, the front follows
  for _ = 1, 40 do E.stepProbe(pr, c.cast, E.BUDGET, 380, 0) end
  T.eq(pr.front, 580, "front at the car + REACH")
  T.eq(E.probeResult(pr).state, "probing", "still probing")
  for _ = 1, 10 do E.stepProbe(pr, c.cast, E.BUDGET, 500, 0) end
  local res = E.probeResult(pr)
  T.eq(res.state, "done", "the window's end")
  T.eq(res.rays, c.rays, "rays counted")
  T.eq(res.bad, 0, "no bad")
  -- skipped behind the car: 305..375 never probed
  local _, r = verdicts(map, pr)
  for i, p in ipairs(pr.samples) do
    if p.s > 305 and p.s < 375 then T.eq(r[i], nil, "untested at " .. p.s) end
  end
  -- coverage at 40 m/s (EDGE_REACH = max(200, 5 * 40) = 200 m): frames
  -- for the whole reach at the full budget
  local pr2 = E.newProbe(road(0, 600), E.newMap())
  local frames = 0
  while (pr2.front or -1) < E.REACH and frames < 100 do
    E.stepProbe(pr2, c.cast, E.BUDGET, 0, 40)
    frames = frames + 1
  end
  T.eq(frames, math.ceil((E.REACH / E.STEP + 1) * E.RAYS / E.BUDGET), "200 m in 6 frames at 40 rays")
  -- bad input
  T.eq(E.newProbe(nil, map), nil, "no points")
  T.eq(E.newProbe({{x = 0, y = 0}}, map), nil, "one point")
  T.eq(E.stepProbe(pr2, nil, 40, 0, 0), 0, "no caster")
end)

T.test("edge probe: the far reach (q124c) only on request: REACH_FAR_T s of speed up to REACH_MAX", function()
  local c = caster(function() return 0 end)
  local function front(v, far)
    local pr = E.newProbe(road(0, 1200), E.newMap())
    for _ = 1, 200 do E.stepProbe(pr, c.cast, E.BUDGET, 0, v, nil, nil, nil, far) end
    return pr.front
  end
  -- (a probe's front is its last sample's s: the samples every STEP m)
  local function floorStep(x) return math.floor(x / E.STEP) * E.STEP end
  T.eq(front(40), floorStep(math.max(E.REACH, E.REACH_T * 40)), "without it the ordinary reach at 40 m/s")
  T.eq(front(40, false), front(40), "far = false is the ordinary reach")
  T.eq(front(40, true), floorStep(math.min(E.REACH_MAX, E.REACH_FAR_T * 40)), "far: REACH_FAR_T s of speed at 40 m/s")
  T.ok(front(40, true) > front(40), "the far reach lies beyond the ordinary one")
  T.eq(front(60, true), floorStep(E.REACH_MAX), "far: at most REACH_MAX m at 60 m/s")
  T.eq(front(5, true), front(5), "far at a crawl: never less than the ordinary reach")
end)

T.test("edge probe: a street kerbed on both sides keeps the start's reach and every face at 40 m/s", function()
  -- kerbs at |u| > 2.5 on both sides of every sample (the edge points at 3.6)
  local zAt = function(_, y) return math.abs(y) > 2.5 and 0.15 or 0 end
  local v, dt = 40, 1 / 60
  local target = math.max(E.REACH, E.REACH_T * v)
  local samples = E.START_REACH / E.STEP + 1
  local function run(z)
    local c = caster(z)
    local map = E.newMap()
    local pts = road(0, 1600)
    local reach = E.probeStart(pts, map, c.cast, 0, 0, v)
    local startRays = c.rays
    -- the windows' probe follows the car at 40 m/s with the frame's budget
    local pr = E.newProbe(pts, map)
    local carS, minAhead, maxRays = 0, math.huge, 0
    while carS < 1200 do
      local used = E.stepProbe(pr, c.cast, E.BUDGET, carS, v)
      maxRays = math.max(maxRays, used)
      if carS > E.START_REACH then minAhead = math.min(minAhead, pr.front - carS) end
      carS = carS + v * dt
    end
    local kerb, faceless = 0, 0
    for _, list in pairs(map.cells) do
      for _, r in ipairs(list) do
        if r.reason == "kerb" then
          kerb = kerb + 1
          if not r.faceIn then faceless = faceless + 1 end
        end
      end
    end
    return reach, startRays, minAhead, maxRays, kerb, faceless
  end
  local reach, rays, ahead, maxRays, kerb, faceless = run(zAt)
  T.eq(reach, E.START_REACH, "the start covers START_REACH")
  -- 5 rays a sample + FACE_RAYS a side: 891 (out of START_BUDGET alone 180 m)
  T.eq(rays, samples * (E.RAYS + 2 * E.FACE_RAYS), "the start's rays: the faces on top of START_BUDGET")
  T.ok(rays <= E.START_BUDGET + E.START_FACE_BUDGET, "within the allowance")
  T.ok(ahead >= target - E.STEP, string.format("steady state: %.0f m ahead >= max(REACH, REACH_T v) - STEP", ahead))
  T.ok(maxRays <= E.BUDGET, "the frames' budget")
  T.ok(kerb > 2 * samples, "kerb records on both sides")
  T.eq(faceless, 0, "every kerb record has its face")
  -- a clean road: the start's and the frames' rays unchanged
  local cReach, cRays, cAhead, cMax = run(function() return 0 end)
  T.eq(cReach, E.START_REACH, "clean: START_REACH")
  T.eq(cRays, E.START_BUDGET, "clean: START_BUDGET's rays, none for faces")
  T.ok(cAhead >= target - E.STEP, "clean: steady reach")
  T.eq(cMax, E.RAYS, "clean: a sample a frame at 40 m/s")
end)

T.test("edge probe: samples without a given width are not probed", function()
  local c = caster(function() return 0 end)
  local pr = E.newProbe(road(0, 300, nil, false), E.newMap())
  for _ = 1, 10 do E.stepProbe(pr, c.cast, E.BUDGET, 0, 0) end
  T.eq(c.rays, 0, "no rays")
  T.eq(pr.front, 200, "but the front moves on")
end)

T.test("edge map: results survive a window change, bad wins, the other direction sees the same edge", function()
  local ditchRight = terrain(function(u, x) return (u > 2.5 and x > 200 and x < 230) and -0.4 or 0 end,
    function() return 0 end)
  local map, prA, cA = probeAll(road(0, 300), ditchRight)
  local raysA = cA.rays
  -- the next window overlaps 100..300: its samples there are known, no rays
  local prB = E.newProbe(road(100, 500), map)
  local cB = caster(ditchRight)
  -- reach 400 m (80 m/s): the whole window
  E.stepProbe(prB, cB.cast, 1000, 0, 80)
  T.eq(cB.rays, E.RAYS * (200 / E.STEP), "only the new 305..500 m: 40 samples")
  T.ok(raysA > cB.rays, "the first window cast more")
  local _, r = verdicts(map, prB)
  for i, p in ipairs(prB.samples) do
    local x = 100 + p.s
    if x >= 205 - E.SWEEP and x <= 225 + E.SWEEP then T.eq(r[i], "bad", "kept bad at x " .. x)
    elseif x <= 300 then T.eq(r[i], "ok", "kept ok at x " .. x) end
  end
  -- bad wins: an ok result at a bad record does not clear it, a bad one
  -- clears an ok record
  local m = E.newMap()
  T.eq(E.record(m, 10, -3, 0, -1, true), false, "ok: no event")
  T.eq(E.query(m, 10, -3, 0, -1), "ok", "ok")
  T.eq(E.record(m, 10.5, -3, 0, -1, false, "kerb", 10, "right"), true, "bad over ok: an event")
  T.eq(E.query(m, 10, -3, 0, -1), "bad", "bad wins")
  T.eq(E.record(m, 10, -3, 0, -1, true), false, "ok over bad: nothing")
  T.eq(E.record(m, 10, -3, 0, -1, false, "ditch"), false, "bad again: no second event")
  T.eq(E.query(m, 10, -3, 0, -1), "bad", "still bad")
  T.eq(m.n, 1, "one record")
  T.eq(E.query(m, 10, 3, 0, 1), nil, "the other edge (normal the other way) is untested")
  T.eq(E.query(m, 10, -3, 0, 1), nil, "a different edge's normal does not match")
  -- driven the other way (x 300 -> 0) the right ditch is on the left
  local back = road(300, 0)
  local pb = E.newProbe(back, E.newMap())
  local lb = E.sideLimits(map, (function()
    local ps = {}
    for i, p in ipairs(pb.samples) do ps[i] = {s = p.s, x = p.x, y = p.y, hw = HW, hwGiven = true} end
    return ps
  end)())
  for i, p in ipairs(pb.samples) do
    local x = 300 - p.s
    if x >= 205 - E.SWEEP and x <= 225 + E.SWEEP then T.eq(lb[i], L.CENTRE, "reversed: left CENTRE at x " .. x) end
  end
end)

-- Stage-1-like samples every 2 m along +x (s, x, y, hw, hwGiven, dev, tx, ty).
local function stage1(x0, len, dev)
  local pts = {}
  for i = 0, math.floor(len / 2) do
    local s = 2 * i
    -- dev: right-positive, the right normal is -y
    pts[#pts + 1] = {s = s, x = x0 + s, y = -(dev or 0), hw = HW, hwGiven = true, dev = dev or 0, tx = 1, ty = 0, k = 0}
  end
  return pts
end

T.test("edge face: a kerb's face is located between the midpoint and the edge point; a raised centre has none, "
  .. "its side stays CENTRE",
  function()
  local flat = function() return 0 end
  local map = probeAll(road(0, 100), terrain(function(u) return u > 2.5 and 0.15 or 0 end, flat))
  local faces = 0
  for _, list in pairs(map.cells) do
    for _, r in ipairs(list) do
      if r.reason == "kerb" then
        faces = faces + 1
        -- FACE_RAYS 3 from the midpoint 1.8: 2.7 kerb, 2.25 clear, 2.475 clear
        T.near(r.faceIn, EP - 2.475, 1e-9, "the face's last clear lateral")
        T.near(r.dz, 0.15, 1e-9, "the kerb's height")
      end
    end
  end
  T.ok(faces > 0, "kerb records")
  -- a 1 m box on the road's middle (|u| < 1): the centre on it reads a
  -- "kerb" at both edge points, but no lateral beyond the midpoint is clear
  local box = function(x, y) return (math.abs(y) < 1 and x > 48 and x < 52) and 1 or 0 end
  local bm = probeAll(road(0, 100), box)
  local n = 0
  for _, list in pairs(bm.cells) do
    for _, r in ipairs(list) do
      if not r.ok then
        n = n + 1
        T.eq(r.faceIn, nil, "a raised centre: no face (" .. tostring(r.reason) .. ")")
        T.eq(r.spans, true, "... the hazard spans the outer half: badCap keeps CENTRE")
      end
    end
  end
  T.ok(n > 0, "the box's sample is bad")
  -- its sides stay CENTRE (badCap), not the face-less record's lat - pad
  local pts = stage1(40, 20, 0)
  local l, r = E.sideLimits(bm, pts, nil, nil, CAR.halfWidth)
  for i = 1, #pts do
    T.eq(l[i], L.CENTRE, "left CENTRE at " .. i)
    T.eq(r[i], L.CENTRE, "right CENTRE at " .. i)
  end
end)

T.test("edge sideLimits: a bad record is measured from the raw route's frame where the line crosses the road", function()
  -- one kerb sample at x 110 on the right (face located at 2.475, true 2.5)
  local kerb = terrain(function(u, x) return (u > 2.5 and x > 108 and x < 112) and 0.15 or 0 end, function() return 0 end)
  local map = probeAll(road(0, 300), kerb)
  T.eq(map.bad, 1, "one bad sample (x 110)")
  -- the line swings 0 -> 0.3 m right over s 100..104 (its tangent tilts
  -- 0.075 rad there, the C1 street's 0.077), the raw route straight along +x
  local function devAt(s) return math.max(0, math.min(0.3, 0.3 * (s - 100) / 4)) end
  local pts = {}
  for i = 0, 100 do
    local s = 2 * i
    local d, sl = devAt(s), (devAt(s + 1) - devAt(s - 1)) / 2
    local len = math.sqrt(1 + sl * sl)
    pts[#pts + 1] = {s = s, x = s, y = -d, hw = HW, hwGiven = true, dev = d, tx = 1 / len, ty = -sl / len, k = 0}
  end
  local _, r = E.sideLimits(map, pts, nil, nil, CAR.halfWidth)
  -- the cap of the located face at the bound's tracking floor: 1.225 on the
  -- swept stretch (the line's tilted normal read the record 8 m along 0.48
  -- m in: 0.75 at s 102, 1.0 at s 104); s 100's edge point lies 10.1 m from
  -- the record along the line's normal (its verdict's), beyond SWEEP: ok
  local want = EP - (EP - 2.475) - math.max(L.TRACK_LOW, L.TRACK_FLOOR) - E.FACE_MARGIN - CAR.halfWidth
  for i, p in ipairs(pts) do
    if p.s >= 102 and p.s <= 120 then T.near(r[i], want, 1e-6, "right cap at s " .. p.s) end
  end
end)

T.test("edge sideLimits: untested is CENTRE, ok is uncapped, a bad spot sweeps +-SWEEP", function()
  local l0, r0 = E.sideLimits(E.newMap(), stage1(0, 100))
  for i = 1, #l0 do
    T.eq(l0[i], L.CENTRE, "empty map: left CENTRE")
    T.eq(r0[i], L.CENTRE, "empty map: right CENTRE")
  end
  local kerb = terrain(function(u, x) return (u > 2.5 and x > 148 and x < 152) and 0.15 or 0 end, function() return 0 end)
  local map = probeAll(road(0, 300), kerb)
  T.eq(map.bad, 1, "one bad sample (x 150)")
  -- the stage-1 samples lie 0.8 m right of the raw route (dev): sideLimits
  -- looks up the raw route's edge points
  local pts = stage1(0, 300, 0.8)
  local l, r = E.sideLimits(map, pts)
  for i, p in ipairs(pts) do
    T.eq(l[i], math.huge, "left uncapped at " .. p.s)
    if math.abs(p.s - 150) <= E.SWEEP - E.STEP / 2 then
      T.eq(r[i], L.CENTRE, "right swept at " .. p.s)
    elseif math.abs(p.s - 150) > E.SWEEP + 0.01 and p.s <= 300 - E.OK_REACH then
      T.eq(r[i], math.huge, "right uncapped at " .. p.s)
    end
  end
  -- beyond the probe's reach: untested, CENTRE
  local far = stage1(310, 50)
  local lf, rf = E.sideLimits(map, far)
  for i = 1, #far do
    T.eq(lf[i], L.CENTRE, "untested left")
    T.eq(rf[i], L.CENTRE, "untested right")
  end
  -- a wider road later (hw 6: the edge point 2 m further out) is not proven
  local wide = stage1(0, 100)
  for _, p in ipairs(wide) do p.hw = 6 end
  local lw, rw = E.sideLimits(map, wide)
  for i = 1, #wide do
    T.eq(lw[i], L.CENTRE, "wider: left CENTRE")
    T.eq(rw[i], L.CENTRE, "wider: right CENTRE")
  end
  -- no given width: CENTRE
  local ng = stage1(0, 100)
  for _, p in ipairs(ng) do p.hwGiven = false end
  local ln = E.sideLimits(map, ng)
  for i = 1, #ng do T.eq(ln[i], L.CENTRE, "no width") end
end)

T.test("edge + line.bounds: a probed flat road keeps the full bounds, a right ditch narrows only the right", function()
  local flat = function() return 0 end
  local map = probeAll(road(0, 300), terrain(flat))
  local pts = stage1(0, 200)
  local lo0, hi0 = L.bounds("full", CAR)(stage1(0, 200))
  local sideLimit = function(ps, hwE) return E.sideLimits(map, ps, hwE) end
  local lo, hi = L.bounds("full", CAR, {sideLimit = sideLimit})(pts)
  for i = 1, #pts do
    T.eq(lo[i], lo0[i], "flat: lo unchanged at " .. i)
    T.eq(hi[i], hi0[i], "flat: hi unchanged at " .. i)
  end
  local ditchMap = probeAll(road(0, 300), terrain(function(u, x) return (u > 2.5 and x > 80 and x < 120) and -0.4 or 0 end, flat))
  local lo2, hi2 = L.bounds("full", CAR, {sideLimit = function(ps, hwE) return E.sideLimits(ditchMap, ps, hwE) end})(stage1(0, 200))
  for i, p in ipairs(pts) do
    T.eq(lo2[i], lo0[i], "ditch: left unchanged at " .. p.s)
    -- the bad samples are x 85..115 (every STEP m)
    if p.s >= 85 - E.SWEEP and p.s <= 115 + E.SWEEP then T.near(hi2[i], L.CENTRE, 1e-12, "ditch: right CENTRE at " .. p.s) end
    T.ok(hi2[i] <= hi0[i] + 1e-12, "never wider at " .. p.s)
    if i > 1 then T.ok(math.abs(hi2[i] - hi2[i - 1]) <= L.BOUND_SLOPE * 2 + 1e-12, "tapered at " .. p.s) end
  end
end)

-- 0.4.3 L1 item 4: the floor while an oncoming car is met in lane mode (flo = {rhd, halfWidth})
T.test("edge sideLimits floor: the own side untested -> its lane's centre; a bad record caps it at min(centre, "
  .. "lat - halfWidth - EDGE_BAD_PAD), never below CENTRE; the other side and no width unchanged", function()
  local function lanePts(hwGiven)
    local pts = stage1(0, 100)
    for _, p in ipairs(pts) do p.hw, p.lf, p.lb, p.hwGiven = 2.8, 1, 1, hwGiven end
    return pts
  end
  local flo = {rhd = false, halfWidth = 0.925}
  -- untested: the right (own) side at its lane's centre 1.4 (hw 2.8, one lane each way), the left CENTRE
  local l, r = E.sideLimits(E.newMap(), lanePts(true), nil, flo)
  for i = 1, #r do
    T.ok(math.abs(r[i] - 1.4) < 1e-6, "untested right: the lane centre " .. tostring(r[i]))
    T.eq(l[i], L.CENTRE, "untested left: CENTRE")
  end
  -- rhd: the left is the own side
  local lr, rr = E.sideLimits(E.newMap(), lanePts(true), nil, {rhd = true, halfWidth = 0.925})
  T.ok(math.abs(lr[1] - 1.4) < 1e-6 and rr[1] == L.CENTRE, "rhd: the left at 1.4, the right CENTRE")
  -- bad records on the right (normal -y) at x 50: lateral 1.8 -> CENTRE (1.8 - 1.225 < CENTRE), 2.6 -> 1.375
  -- (2.6 - 0.925 - 0.3), 3.0 -> the lane centre 1.4
  local pad = 0.925 + E.EDGE_BAD_PAD
  for _, c in ipairs({{lat = 1.8, want = L.CENTRE}, {lat = 2.6, want = 2.6 - pad}, {lat = 3.0, want = 1.4}}) do
    local map = E.newMap()
    E.record(map, 50, -c.lat, 0, -1, false, "ditch", 50, "right")
    local pts = lanePts(true)
    local _, rb = E.sideLimits(map, pts, nil, flo)
    for i, p in ipairs(pts) do
      if math.abs(p.s - 50) < 1 then
        T.ok(math.abs(rb[i] - c.want) < 1e-6, string.format("bad at %.1f: %s at s %d", c.lat, tostring(rb[i]), p.s))
      elseif math.abs(p.s - 50) > E.SWEEP + 4 then
        T.ok(math.abs(rb[i] - 1.4) < 1e-6, string.format("bad at %.1f: untested elsewhere 1.4 at s %d", c.lat, p.s))
      end
    end
  end
  -- the review's replay: hw 2.8, halfWidth 0.95, a ditch starting at 2.2 recorded at the edge point 2.4 (hw -
  -- EDGE_MARGIN): the body's outer edge stays <= 2.10 m (the floor alone let it reach 2.35)
  do
    local map = E.newMap()
    local e = 2.8 - L.EDGE_MARGIN
    E.record(map, 50, -e, 0, -1, false, "ditch", 50, "right")
    local pts = lanePts(true)
    local _, rb = E.sideLimits(map, pts, nil, {rhd = false, halfWidth = 0.95})
    for i, p in ipairs(pts) do
      if math.abs(p.s - 50) < 1 then
        T.ok(rb[i] + 0.95 <= 2.10 + 1e-9, string.format("replay: outer edge %.3f at s %d", rb[i] + 0.95, p.s))
      end
    end
  end
  -- no given width: no floor
  local ln, rn = E.sideLimits(E.newMap(), lanePts(false), nil, flo)
  T.ok(ln[1] == L.CENTRE and rn[1] == L.CENTRE, "no width: CENTRE")
  -- flo nil: as before
  local _, r0 = E.sideLimits(E.newMap(), lanePts(true))
  T.eq(r0[1], L.CENTRE, "no floor: CENTRE")
end)

-- 0.4.3 C2 item 8 ------------------------------------------------------------

T.test("edge sideLimits: junction case 1, a step record at lateral 2.9 caps the side at 2.9 - halfWidth - "
  .. "EDGE_BAD_PAD, not CENTRE; never below CENTRE", function()
  local hwCar = 1.12
  local function pts33()
    local pts = stage1(0, 100)
    -- hw 3.3: the edge point at 2.9 (hw - EDGE_MARGIN)
    for _, p in ipairs(pts) do p.hw = 3.3 end
    return pts
  end
  for _, c in ipairs({{lat = 2.9, want = 2.9 - hwCar - E.EDGE_BAD_PAD}, {lat = 2.0, want = L.CENTRE}}) do
    local map = E.newMap()
    E.record(map, 50, -c.lat, 0, -1, false, "step", 50, "right", {dz = 0.1})
    local pts = pts33()
    local l, r = E.sideLimits(map, pts, nil, nil, hwCar)
    for i, p in ipairs(pts) do
      if math.abs(p.s - 50) <= E.SWEEP - 1 then
        T.near(r[i], c.want, 1e-9, string.format("step at %.1f: right cap at s %d", c.lat, p.s))
      end
      T.eq(l[i], L.CENTRE, "left untested: CENTRE at s " .. p.s)
    end
  end
  -- the junction's numbers: 1.48 (the brief's 1.5) instead of CENTRE 0.75
  T.near(2.9 - hwCar - E.EDGE_BAD_PAD, 1.48, 1e-9, "2.9 - 1.12 - 0.3")
  -- through line.bounds: the right bound reaches the cap at the record
  -- (the table's bound 3.3 - 1.12 - 0.4 - 0.2 = 1.58 is wider), not CENTRE
  local map = E.newMap()
  E.record(map, 50, -2.9, 0, -1, false, "step", 50, "right", {dz = 0.1})
  local pts = pts33()
  local _, hi = L.bounds("full", {halfWidth = hwCar},
    {sideLimit = function(ps, hwE) return E.sideLimits(map, ps, hwE, nil, hwCar) end})(pts)
  for i, p in ipairs(pts) do
    if p.s == 50 then T.near(hi[i], 1.48, 1e-9, "the bound at the record: 1.48") end
  end
end)

T.test("edge face: a kerb face at 1.5 under the edge point 2.1 is located 0.65625 inside it with FACE_RAYS 3", function()
  -- hw 2.5: the edge point at 2.1, the midpoint at 1.05; the kerb (0.15 m)
  -- on the right from u 1.5: 1.575 kerb, 1.3125 clear, 1.44375 clear
  local pts = road(0, 100)
  for _, p in ipairs(pts) do p.hw = 2.5 end
  local kerb = terrain(function(u) return u > 1.5 and 0.15 or 0 end, function() return 0 end)
  local map, pr, c = probeAll(pts, kerb)
  local n = 0
  for _, list in pairs(map.cells) do
    for _, r in ipairs(list) do
      if not r.ok then
        n = n + 1
        T.eq(r.reason, "kerb", "a kerb record")
        T.near(r.faceIn, 2.1 - 1.44375, 1e-9, "faceIn 0.65625")
        T.near(r.dz, 0.15, 1e-9, "the kerb's height")
      end
    end
  end
  T.eq(n, #pr.samples, "one kerb record per sample")
  -- FACE_RAYS per kerb record on top of the sample's RAYS
  T.eq(c.rays, #pr.samples * (E.RAYS + E.FACE_RAYS), "rays: RAYS + FACE_RAYS per kerbed sample")
  -- kerbLaterals takes the located face (1.44375, the true face 1.5), not
  -- the edge point 2.1
  local st = stage1(0, 100)
  for _, p in ipairs(st) do p.hw = 2.5 end
  local _, kr = E.kerbLaterals(map, st)
  for i, p in ipairs(st) do
    if p.s >= 10 and p.s <= 90 then T.near(kr[i], 1.44375, 1e-9, "the kerb's lateral at s " .. p.s) end
  end
end)

T.test("edge classify: a 2 % crown turning into a 6 % banking is no step; a kerb, a drop and a step along "
  .. "the road stay bad (STEP_LIN_TOL)", function()
  local crown = function(u) return -0.02 * math.abs(u) end
  local bank = function(u) return 0.06 * u end
  -- abrupt at x 100: the right edge point moves 0.288 m (> STEP_DZ), its
  -- midpoint half that: linear across, no step
  local function turning(x0, len, extra)
    return terrain(function(u, x)
      local a = math.min(1, math.max(0, (x - x0) / math.max(len, 1e-9)))
      if len == 0 then a = x >= x0 and 1 or 0 end
      return (1 - a) * crown(u) + a * bank(u) + (extra and extra(u, x) or 0)
    end)
  end
  T.ok(math.abs(bank(EP) - crown(EP)) > E.STEP_DZ, "the edge's change exceeds STEP_DZ")
  allOk("crown -> 6 % bank at once", probeAll(road(0, 300), turning(100, 0)))
  allOk("crown -> 6 % bank over 10 m", probeAll(road(0, 300), turning(100, 10)))
  -- parabolic crown (2 % at the edge point) into the bank: off linear by 0.018
  allOk("parabolic crown -> 6 % bank", probeAll(road(0, 300), terrain(function(u, x)
    if x >= 100 then return bank(u) end
    return -0.02 * u * u / (2 * EP)
  end)))
  -- on the banked road from x 200: a 0.15 m kerb, a 0.4 m drop, a 0.10 m step of the shoulder
  for _, case in ipairs({
    {name = "kerb", dz = 0.15, every = true},
    {name = "ditch", dz = -0.4, every = true},
    {name = "step", dz = 0.10, every = false},
  }) do
    local z = turning(100, 0, function(u, x) return (u > 2.5 and x > 198) and case.dz or 0 end)
    local map, pr = probeAll(road(0, 300), z)
    local why = reasons(map)
    local l, r = verdicts(map, pr)
    local nBad = 0
    for i, p in ipairs(pr.samples) do
      T.eq(l[i] == "bad", false, case.name .. ": left never bad at " .. p.s)
      if p.s < 200 - E.SWEEP then T.eq(r[i], "ok", case.name .. ": right ok before at " .. p.s) end
      if p.s >= 200 and p.s <= 205 then T.eq(r[i], "bad", case.name .. ": right bad at " .. p.s) end
      if p.s >= 200 then nBad = nBad + 1 end
    end
    T.eq(why.right[case.name], case.every and nBad or 1, case.name .. ": its records")
    T.eq(next(why.left), nil, case.name .. ": none on the left")
  end
  -- a 0.10 m step of the shoulder where the cross-fall turns: still a step
  local both = turning(100, 0, function(u, x) return (u > 2.5 and x > 98) and 0.1 or 0 end)
  local why = reasons(probeAll(road(0, 300), both))
  T.eq(why.right.step, 1, "a step with the turn: one step record")
  T.eq(next(why.left), nil, "... none on the left")
end)

-- 0.4.3 C2 review: a merged record's face in its own frame; an unlocated hazard keeps CENTRE

T.test("edge map: a face located from a moved window's edge point is kept in the merged record's frame, "
  .. "the innermost of two", function()
  -- the old window's face-less kerb records at its edge point y 3.59 (left)
  local map = E.newMap()
  for x = 0, 100, 5 do E.record(map, x, 3.59, 0, 1, false, "kerb", x, "left") end
  -- the new window: centre y 0.5, hw 2.5 (its left edge point y 2.6, 0.99 m
  -- inside the old ones: merged), the true kerb from y 2.0
  local pts = road(0, 100)
  for _, p in ipairs(pts) do p.y, p.hw = 0.5, 2.5 end
  local kerb = function(_, y) return y > 2.0 and 0.15 or 0 end
  probeAll(pts, kerb, map)
  local n = 0
  for _, list in pairs(map.cells) do
    for _, r in ipairs(list) do
      if not r.ok and r.ny > 0 and r.x >= 10 and r.x <= 90 then
        n = n + 1
        T.near(r.y, 3.59, 1e-12, "the kept record's place at x " .. r.x)
        -- the located face y 0.5 + 1.44375 (FACE_RAYS 3 from the midpoint
        -- 1.05), 1.64625 inside the kept record (copied as is: 0.65625, the
        -- face read at y 2.934)
        T.near(r.y - r.faceIn, 1.94375, 1e-9, "the face's y at x " .. r.x)
      end
    end
  end
  T.ok(n > 0, "merged kerb records")
  -- through line.bounds: the car's left side stays inside the kerb (it
  -- reached y 2.40 with the face copied as is, the base bound 0.85)
  local st = stage1(0, 100, 0)
  for _, p in ipairs(st) do p.y, p.hw = 0.5, 2.5 end
  local lo = L.bounds("full", CAR2, {
    sideLimit = function(ps, hwE) return E.sideLimits(map, ps, hwE, nil, CAR2.halfWidth) end,
    kerbs = function(ps) return E.kerbLaterals(map, ps) end})(st)
  for i, p in ipairs(st) do
    if p.s >= 10 and p.s <= 90 then
      T.near(0.5 - lo[i] + CAR2.halfWidth, 1.94375 - L.TRACK_LOW, 1e-9, "the body's left side at s " .. p.s)
    end
  end
  -- merged by hand: the innermost face of the two stays; an ok record
  -- turned bad takes the face in its frame, never beyond its own place
  local m = E.newMap()
  E.record(m, 0, 3.0, 0, 1, false, "kerb", 0, "left", {faceIn = 0.5, dz = 0.15})
  E.record(m, 0, 3.4, 0, 1, false, "kerb", 0, "left", {faceIn = 0.2, dz = 0.15})
  local r = E.around(m, 0, 3, function() return true end)
  T.near(r.faceIn, 0.5, 1e-12, "a face further out (y 3.2) leaves the inner one (y 2.5)")
  E.record(m, 0, 2.6, 0, 1, false, "kerb", 0, "left", {faceIn = 0.3, dz = 0.15})
  T.near(r.faceIn, 0.7, 1e-12, "a face further in (y 2.3): 0.7 inside the kept record")
  local ok = E.newMap()
  E.record(ok, 0, 3.0, 0, 1, true, nil, 0, "left")
  E.record(ok, 0, 3.5, 0, 1, false, "kerb", 0, "left", {faceIn = 0.2, dz = 0.15})
  r = E.around(ok, 0, 3, function() return true end)
  T.eq(r.ok, false, "the ok record turned bad")
  T.near(r.faceIn, 0, 1e-12, "a face beyond its clear place (y 3.3): at its place")
end)

T.test("edge sideLimits: a raised centre read with no face rays left keeps CENTRE (budget 40, a 1 m box "
  .. "on the centre line)", function()
  local box = function(x, y) return (math.abs(y) < 1 and x > 33 and x < 37) and 1 or 0 end
  local map = E.newMap()
  local c = caster(box)
  local pr = E.newProbe(road(0, 100), map)
  for _ = 1, 100 do
    E.stepProbe(pr, c.cast, E.BUDGET, 0, 0)
    if pr.state == "done" then break end
  end
  local n = 0
  for _, list in pairs(map.cells) do
    for _, r in ipairs(list) do
      if not r.ok then
        n = n + 1
        -- the frame's budget spent at x 35: no face rays, no spans
        T.eq(r.faceIn, nil, "no face at x " .. r.x)
        T.eq(r.spans, nil, "... and no spans")
      end
    end
  end
  T.ok(n > 0, "the box's sample is bad")
  -- both sides CENTRE beside it (the face-less kerbs' lat - EDGE_BAD_PAD
  -- gave 3.6 - 0.3 - 1.05 = 2.25)
  local pts = stage1(25, 20, 0)
  local l, r = E.sideLimits(map, pts, nil, nil, CAR2.halfWidth)
  for i = 1, #pts do
    T.eq(l[i], L.CENTRE, "left CENTRE at " .. i)
    T.eq(r[i], L.CENTRE, "right CENTRE at " .. i)
  end
  -- a located face caps, a face-less kerb or ditch keeps CENTRE, a step caps at lat - EDGE_BAD_PAD
  for _, k in ipairs({
    {reason = "kerb", info = {faceIn = 0.2, dz = 0.15}, want = 3.6 - 0.2 - L.TRACK_FLOOR - E.FACE_MARGIN - 1.05},
    {reason = "kerb", info = {dz = 0.15}, want = L.CENTRE},
    {reason = "ditch", info = {dz = -0.4}, want = L.CENTRE},
    {reason = "step", info = {dz = 0.1}, want = 3.6 - E.EDGE_BAD_PAD - 1.05},
  }) do
    local m = E.newMap()
    E.record(m, 35, -3.6, 0, -1, false, k.reason, 35, "right", k.info)
    local _, rr = E.sideLimits(m, pts, nil, nil, 1.05)
    T.near(rr[6], k.want, 1e-9, k.reason .. (k.info.faceIn and " with a face" or "") .. " at s 10")
  end
end)
