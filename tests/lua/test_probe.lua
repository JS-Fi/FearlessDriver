-- Evasion probes (docs/v0.3.3-evasion-plan.md 3, 6 "Koetin valesäteillä"):
-- fearless/probe on fake_rays directly, and the wiring in fearless_vobstacle
-- (budget, statistics, window changes) with a stub obj in a vehicle env.
local commonPath = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(commonPath, 1, true) then package.path = commonPath .. package.path end
local T = require("testlib")
local E = require("env")
local R = require("fake_rays")
local P = require("fearless/path")
local PR = require("fearless/probe")
local EV = require("fearless/evade")

local abs, min, max = math.abs, math.min, math.max
local HW = 3.5
local HALF = 0.95 -- the car's half-width in these tests

-- A straight window along +x from x0 (lat > 0 = y < 0) with z = 0, shifted by dy.
local function road(x0, x1, dy)
  local pts = {}
  for x = x0, x1, 5 do pts[#pts + 1] = {x = x, y = dy or 0, z = 0, hw = HW} end
  return P.build(pts)
end

-- A solid at lateral [l0, l1] (on the window at y = 0), x [x0, x1], z [z0, z1].
local function boxLat(world, l0, l1, x0, x1, z0, z1)
  R.addBox(world, {min = {x = x0, y = -l1, z = z0 or 0}, max = {x = x1, y = -l0, z = z1 or 1}})
end

local function fixed(u) return function() return u end end

-- rng value giving the round 1 jitter u1 = rng * 0.14 - 0.07
local function phase(u1) return (u1 + 0.07) / 0.14 end

local function runCell(pb, cast, budget, maxFrames)
  local frames = 0
  while pb.state == "probing" and frames < (maxFrames or 1000) do
    PR.stepCell(pb, cast, budget or 120)
    frames = frames + 1
  end
  return frames
end

local function cellAt(res, lat)
  local best
  for _, c in ipairs(res.cells) do
    if not best or abs(c.lat - lat) < abs(best.lat - lat) then best = c end
  end
  return best
end

-- Cell probe on fake rays ----------------------------------------------------

T.test("probe: a 0.1 m pole with a bad jitter phase is free only after two rounds", function()
  local path = road(0, 200)
  local world = R.newWorld()
  R.addPole(world, {x = 50.05, y = 0, r = 0.05, z0 = 0, z1 = 2})
  local cast = R.caster(world)
  local pb = PR.newCell(path, {id = 7, s = 50, x = 50, y = 0, z = 0.5}, {rng = fixed(phase(0.07))})
  -- the cells sit at -hw - P_MAX + k * 0.15 (+ jitter): with P_MAX = 4 the grid
  -- passes 0, so round 1 at +0.07 straddles the pole (+0.07, -0.08) and round 2 hits it
  T.near(pb.jitter[1], 0.07, 1e-9, "round 1 jitter")
  T.near(pb.jitter[2], -0.005, 1e-9, "round 2 interleaves")
  while pb.round == 1 do PR.stepCell(pb, cast, 1) end -- one cell per call: stop after round 1
  T.eq(pb.rounds, 1, "one round done")
  for _, c in ipairs(pb.cells) do
    T.ok(not c.occ, "round 1 misses the pole at " .. c.lat)
    T.ok(c.cast == 1, "nothing is free yet")
  end
  local mid = PR.cellResult(pb, {shift = 0, s = 50}, 0)
  T.eq(mid.state, "probing", "still probing") T.eq(mid.cells, nil, "no cells before done")
  runCell(pb, cast)
  T.eq(pb.state, "done") T.eq(pb.rounds, 2)
  local res = PR.cellResult(pb, {shift = 0, s = 50}, 0)
  T.eq(res.id, 7) T.eq(res.long, false, "a pole is short")
  local near = 0
  for _, c in ipairs(res.cells) do
    if abs(c.lat) <= 0.15 and c.state == "occ" then near = near + 1 end
    if abs(c.lat) > 0.3 then T.eq(c.state, "free", "free away from the pole at " .. c.lat) end
  end
  T.ok(near >= 1, "an occupied cell at the pole")
  T.near(res.sFront, 50, 0.1, "front face") T.near(res.sBack, 50.1, 0.1, "back face")
  local gaps = EV.gaps(res.cells, {hits = res.hits})
  local left, right = false, false
  for _, g in ipairs(gaps) do
    T.ok(g.hi <= -0.05 or g.lo >= 0.05, "no gap over the pole")
    if g.hi <= 0 then left = true else right = true end
  end
  T.ok(left and right, "gaps on both sides")
  local cands = EV.candidates(gaps, {halfWidth = HALF, hw = HW})
  T.eq(#cands, 2, "a candidate on each side")
  for _, c in ipairs(cands) do
    T.ok(abs(c.off) >= HALF + EV.MARGIN + 0.05, "the car edge clears the pole: " .. c.off)
  end
end)

for _, len in ipairs({1, 4}) do
  T.test("probe: a " .. len .. " m box beside the centre -> occupied there, free elsewhere, faces", function()
    local path = road(0, 200)
    local world = R.newWorld()
    boxLat(world, 0.5, 1.5, 50, 50 + len)
    local pb = PR.newCell(path, {id = 1, s = 50, x = 50, y = -1, z = 0.5}, {rng = fixed(phase(0.03))})
    runCell(pb, R.caster(world))
    local res = PR.cellResult(pb, {shift = 0, s = 50}, 1)
    T.eq(res.long, false, "not long")
    T.near(res.sFront, 50, 0.1, "front face") T.near(res.sBack, 50 + len, 0.1, "back face")
    for _, c in ipairs(res.cells) do
      if c.lat >= 0.5 + 0.08 and c.lat <= 1.5 - 0.08 then T.eq(c.state, "occ", "occupied at " .. c.lat) end
      if c.lat < 0.5 - 0.08 or c.lat > 1.5 + 0.08 then T.eq(c.state, "free", "free at " .. c.lat) end
    end
    T.near(res.cells[1].lat, -HW - PR.P_MAX, 1e-9, "cells from -hw - P_MAX")
    T.ok(res.cells[#res.cells].lat <= HW + PR.P_MAX + 1e-9 and res.cells[#res.cells].lat > HW + PR.P_MAX - 0.15,
      "to hw + P_MAX")
  end)
end

T.test("probe: a long obstacle -> long (back face beyond 5 m, back ray inside the box)", function()
  for _, len in ipairs({6.5, 12}) do
    local path = road(0, 200)
    local world = R.newWorld()
    boxLat(world, -1, 1, 50, 50 + len)
    local pb = PR.newCell(path, {id = 1, s = 50, x = 50, y = 0, z = 0.5}, {rng = fixed(0.2)})
    runCell(pb, R.caster(world))
    local res = PR.cellResult(pb, {shift = 0, s = 50}, 0)
    T.eq(res.own, true, "the own run") T.eq(res.long, true, "long for " .. len .. " m")
    T.eq(#res.runs, 1, "one run")
    if len == 12 then
      for _, c in ipairs(pb.cells) do T.eq(c.uB, nil, "the back rays start inside the box: no back hit") end
    end
  end
end)

T.test("probe: confirmed on the top of a 12 m box, 10.5 m past its front -> long (front rays start inside)", function()
  local path = road(0, 200)
  local world = R.newWorld()
  boxLat(world, -1, 1, 50, 62)
  local pb = PR.newCell(path, {id = 1, s = 60.5, x = 60.5, y = 0, z = 1}, {rng = fixed(0.2)})
  runCell(pb, R.caster(world))
  local res = PR.cellResult(pb, {shift = 0, s = 60.5}, 0)
  T.eq(res.own, true, "the own run") T.eq(#res.runs, 1, "one run")
  for _, c in ipairs(pb.cells) do T.eq(c.uF, nil, "no front hit: the front rays start inside") end
  T.eq(res.long, true, "its front is not seen: long")
end)

T.test("probe: a post before the face on the far shoulder is its own long run", function()
  local path = road(0, 200)
  local world = R.newWorld()
  boxLat(world, -0.5, 0.5, 50, 51)
  R.addPole(world, {x = 48, y = -(HW + 2), r = 0.1, z0 = 0, z1 = 1})
  local pb = PR.newCell(path, {id = 1, s = 50, x = 50, y = 0, z = 0.5}, {rng = fixed(0.5)})
  runCell(pb, R.caster(world))
  local res = PR.cellResult(pb, {shift = 2, s = 60}, 2) -- on a window 2 m to the left, s + 10
  T.eq(res.mapped, true) T.eq(res.own, true)
  T.eq(res.long, false, "the obstacle itself is short")
  T.near(res.sFront, 60, 0.1, "own front face") T.near(res.sBack, 61, 0.1, "own back face")
  T.eq(#res.runs, 2, "the obstacle and the post")
  local post = res.runs[2]
  T.ok(post.lo <= HW + 2 + 2 and post.hi >= HW + 2 + 2 - 0.1, "the post's run at its lat: " .. post.lo)
  T.eq(post.long, true, "its end is not seen: long")
  T.near(post.sFront, 60 - 2.1, 0.1, "the post's front")
end)

T.test("probe: a far-side guard rail is its own long run, the obstacle's faces stay", function()
  local path = road(0, 200)
  local world = R.newWorld()
  boxLat(world, 0.5, 1.5, 50, 51)
  boxLat(world, HW + 2.5, HW + 2.6, 49, 200, 0, 0.8)
  local pb = PR.newCell(path, {id = 1, s = 50, x = 50, y = -1, z = 0.5}, {rng = fixed(0.5)})
  runCell(pb, R.caster(world))
  local res = PR.cellResult(pb, {shift = 0, s = 50}, 1)
  T.eq(res.own, true) T.eq(res.long, false, "the obstacle is short")
  T.near(res.sFront, 50, 0.1) T.near(res.sBack, 51, 0.1)
  local rail
  for _, r in ipairs(res.runs) do
    if r.lo > HW then rail = r end
  end
  T.ok(rail and rail.long, "the rail is a long run")
  T.near(rail.sFront, 49, 0.1, "the rail's start")
  T.eq(PR.cellResult(pb, nil, 1).mapped, false, "done but not mapped")
  T.eq(PR.cellResult(pb, nil, 1).cells, nil, "no cells without a mapping")
  local far = PR.cellResult(pb, {shift = 0, s = 50}, -3)
  T.eq(far.own, false, "no run near the hit")
  T.near(far.sFront, 50, 1e-9) T.near(far.sBack, 55, 1e-9) T.eq(far.long, false)
end)

T.test("probe: no ground beyond the road edge (a cliff) -> unknown cells, never free", function()
  local path = road(0, 200)
  local world = R.newWorld({ground = function(_, y) return -y > HW + 0.5 and -10 or 0 end})
  boxLat(world, -0.5, 0.5, 50, 51)
  local pb = PR.newCell(path, {id = 1, s = 50, x = 50, y = 0, z = 0.5}, {rng = fixed(0.5)})
  runCell(pb, R.caster(world))
  local res = PR.cellResult(pb, {shift = 0, s = 50}, 0)
  local unk = 0
  for _, c in ipairs(res.cells) do
    if c.lat > HW + 0.5 + 0.01 then
      T.eq(c.state, "unk", "unknown over the cliff at " .. c.lat)
      unk = unk + 1
    elseif c.lat < -0.7 then
      T.eq(c.state, "free", "free on the ground at " .. c.lat)
    end
  end
  T.ok(unk >= 15, "cells over the cliff: " .. unk)
  for _, g in ipairs(EV.gaps(res.cells, {hits = res.hits})) do
    T.ok(g.hi <= HW + 0.5 + 0.01, "no gap over the cliff")
  end
end)

T.test("probe: cell probe cost on a 7 m road (budget 120: rays, frames)", function()
  local path = road(0, 200)
  local world = R.newWorld()
  R.addPole(world, {x = 50.05, y = 0, r = 0.05, z0 = 0, z1 = 2})
  local cast = R.caster(world)
  local pb = PR.newCell(path, {id = 1, s = 50, x = 50, y = 0, z = 0.5}, {rng = fixed(0.5)})
  local frames, worst = 0, 0
  while pb.state == "probing" do
    local before = world.casts
    local used = PR.stepCell(pb, cast, 120)
    T.eq(world.casts - before, used, "the rays counted")
    worst = max(worst, used)
    frames = frames + 1
  end
  T.ok(worst <= 120 + 9, "one atomic step of overrun at most: " .. worst)
  T.eq(pb.rays, #pb.cells * 18, "2 surface + 16 rays per cell")
  io.write(string.format("probe: cell probe %d cells, %d rays, %d frames at 120 rays\n", #pb.cells, pb.rays, frames))
end)

-- Length probe on fake rays (0.3.6 8.5, opts.extend) ------------------------

-- The cell probe with the length probe on a straight road for a solid
-- around hit (lat) at s 50; returns the result, frames and the worst frame.
local function runLong(world, lat, extend)
  local path = road(0, 200)
  local pb = PR.newCell(path, {id = 1, s = 50, x = 50, y = -(lat or 0), z = 0.5},
    {rng = fixed(0.5), extend = extend ~= false})
  local cast = R.caster(world)
  local frames, worst = 0, 0
  while pb.state == "probing" and frames < 1000 do
    local before = world.casts
    local used = PR.stepCell(pb, cast, 120)
    T.eq(world.casts - before, used, "the rays counted")
    worst = max(worst, used)
    frames = frames + 1
  end
  return PR.cellResult(pb, {shift = 0, s = 50}, lat or 0), frames, worst, pb
end

T.test("probe: length probe measures 4-39 m obstacles, beyond LONG_MAX long", function()
  for _, len in ipairs({4, 12, 20, 39, 41, 50}) do
    local world = R.newWorld()
    boxLat(world, -0.5, 0.5, 50, 50 + len)
    local res = runLong(world)
    T.eq(res.own, true, "the own run for " .. len .. " m")
    if len <= PR.LONG_MAX then
      T.eq(res.long, false, len .. " m is not long")
      T.near(res.len, len, 1, "len of " .. len .. " m")
      T.near(res.sBack, 50 + len, 1, "back face of " .. len .. " m")
    else
      T.eq(res.long, true, len .. " m is long")
    end
    if len == 4 then
      T.eq(res.nSteps, 0, "a short obstacle needs no step") T.eq(res.steps, nil, "no steps")
    else
      T.ok(res.nSteps >= 1 and #res.steps >= 1, "steps for " .. len .. " m")
      T.near(res.steps[1].sFront, 50, 0.1, "the first step from the front face")
      for k = 2, #res.steps do
        T.near(res.steps[k].sFront, res.steps[k - 1].sBack, 1e-9, "the steps join at " .. k)
      end
    end
  end
  local world = R.newWorld()
  boxLat(world, -0.5, 0.5, 50, 70)
  local res = runLong(world, 0, false)
  T.eq(res.long, true, "20 m without opts.extend stays long (0.3.3)")
  T.eq(res.nSteps, 0, "no length probe without opts.extend")
end)

-- 0.3.6 8.5 part B: the steps end where the window does (beyond it the
-- frame would run on along the end tangent): a run going on past the last
-- step within the window is long, a shorter one is measured.
T.test("probe: the length steps stop at the window's end -> long beyond it", function()
  local path = road(0, 75)
  local function measure(x1)
    local world = R.newWorld()
    boxLat(world, -0.5, 0.5, 50, x1)
    local pb = PR.newCell(path, {id = 1, s = 50, x = 50, y = 0, z = 0.5}, {rng = fixed(0.5), extend = true})
    T.eq(#pb.stepFrames, 2, "steps whose back ray starts within the window (sF + 16 + 3 <= 75)")
    runCell(pb, R.caster(world))
    return PR.cellResult(pb, {shift = 0, s = 50}, 0)
  end
  local res = measure(60)
  T.eq(res.long, false) T.near(res.len, 10, 1)
  res = measure(85)
  T.eq(res.long, true, "on past the window's last step")
  -- the window ends before the first step's back ray: no length probe (0.3.3)
  local pb = PR.newCell(road(0, 60), {id = 1, s = 50, x = 50, y = 0, z = 0.5}, {rng = fixed(0.5), extend = true})
  T.eq(pb.stepFrames, nil)
end)

T.test("probe: a widening obstacle -> each step its own interval", function()
  local world = R.newWorld()
  boxLat(world, -0.5, 0.5, 50, 59)
  boxLat(world, -0.5, 1.5, 59, 70)
  local res = runLong(world)
  T.eq(res.long, false) T.near(res.len, 20, 1)
  T.ok(#res.steps >= 2, "two steps at least")
  T.ok(res.steps[1].hi < 0.6, "step 1 narrow: " .. res.steps[1].hi)
  T.ok(res.steps[2].hi >= 1.4, "step 2 wide: " .. res.steps[2].hi)
  T.ok(res.steps[1].lo > -0.6 and res.steps[2].lo > -0.6, "the left edge stays")
  local own = res.runs[1]
  T.ok(own.hi >= 1.4 and not own.unboundedL and not own.unboundedR, "bounded, the widest interval")
  for _, c in ipairs(res.cells) do
    if c.lat > 0.6 and c.lat < 1.4 then T.eq(c.state, "occ", "the union occupied at " .. c.lat) end
  end
end)

-- 0.3.6 review 4: a tapering obstacle, a wide part x 50..60 and a narrower
-- one on from it (separate solids, touching or overlapping). The steps'
-- rays start inside the narrow part, beyond the wide part's back face: a
-- step without hits is no end, nor is a neighbour's end or a back face
-- with a front face at it (the joint). Low boxes (1 m: the surface rays land on their tops) and
-- tall ones (3 m: a front ray from inside the wide part hits the narrow
-- part's front face at the joint).
local TAPERS = {
  {name = "centred", wide = {-1, 1}, narrow = {-0.5, 0.5}, hit = 0},
  {name = "one side", wide = {-1, 1}, narrow = {0, 1}, hit = 0.5},
  {name = "a thin core", wide = {-1.25, 1.25}, narrow = {-0.2, 0.2}, hit = 0},
}

local function taper(t, x1, top)
  local world = R.newWorld()
  boxLat(world, t.wide[1], t.wide[2], 50, 60, 0, top)
  boxLat(world, t.narrow[1], t.narrow[2], 60, x1, 0, top)
  return runLong(world, t.hit)
end

T.test("probe: a tapering obstacle beyond LONG_MAX stays long (0.3.6 review 4)", function()
  for _, t in ipairs(TAPERS) do
    for _, top in ipairs({1, 3}) do
      local res = taper(t, 110, top)
      local what = t.name .. ", " .. top .. " m high"
      T.eq(res.own, true, "the own run: " .. what)
      T.eq(res.long, true, "60 m is long: " .. what .. " (len " .. res.len .. ")")
    end
  end
end)

T.test("probe: a tapering obstacle within LONG_MAX is measured to its end (0.3.6 review 4)", function()
  for _, t in ipairs(TAPERS) do
    for _, top in ipairs({1, 3}) do
      local res = taper(t, 75, top)
      local what = t.name .. ", " .. top .. " m high"
      T.eq(res.long, false, "25 m is not long: " .. what)
      T.near(res.len, 25, 1, "the whole length: " .. what)
      T.near(res.sBack, 75, 1, "the narrow part's back face: " .. what)
      -- the footprint: joined steps from the front face to the end, the
      -- narrow part inside every step's interval
      T.near(res.steps[1].sFront, 50, 0.1, "from the front face: " .. what)
      T.near(res.steps[#res.steps].sBack, 75, 1, "to the end: " .. what)
      for k, st in ipairs(res.steps) do
        if k > 1 then T.near(st.sFront, res.steps[k - 1].sBack, 1e-9, "joined at " .. k .. ": " .. what) end
        T.ok(st.lo <= t.narrow[1] + 0.1 and st.hi >= t.narrow[2] - 0.1,
          "step " .. k .. " covers the narrow part: " .. st.lo .. " " .. st.hi .. ", " .. what)
      end
    end
  end
end)

T.test("probe: an obstacle reaching the side area's edge -> unbounded side, no gap there", function()
  local world = R.newWorld()
  boxLat(world, -0.5, 0.5, 50, 70)
  boxLat(world, -0.5, HW + PR.P_MAX + 0.1, 59, 70)
  local res = runLong(world)
  local own
  for _, r in ipairs(res.runs) do if r.lo < 0 and r.hi > 0 then own = r end end
  T.ok(own ~= nil, "the own run")
  T.eq(own.unboundedR, true, "unbounded on the right") T.eq(own.unboundedL, false, "bounded on the left")
  T.eq(res.long, false, "measured: not long")
  for _, c in ipairs(res.cells) do
    if c.lat > own.hi then T.eq(c.state, "occ", "occupied beyond the run at " .. c.lat) end
  end
  for _, g in ipairs(EV.gaps(res.cells, {hits = res.hits})) do
    T.ok(g.hi < 0, "no gap on the right: " .. g.lo .. " " .. g.hi)
  end
end)

T.test("probe: a guard rail beside a lorry does not make the lorry long (either side)", function()
  for _, side in ipairs({1, -1}) do
    local world = R.newWorld()
    -- a 10 m lorry 2.5 m wide, a rail 0.9 m beside it from s 55 on
    if side > 0 then
      boxLat(world, 0, 2.5, 50, 60, 0, 3) boxLat(world, -1.0, -0.9, 55, 200, 0, 0.8)
    else
      boxLat(world, -2.5, 0, 50, 60, 0, 3) boxLat(world, 0.9, 1.0, 55, 200, 0, 0.8)
    end
    local res = runLong(world, 1.2 * side)
    T.eq(res.own, true, "the own run")
    T.eq(res.long, false, "the lorry is not long (side " .. side .. ")")
    T.near(res.len, 10, 1, "the lorry's length")
    local rail
    for _, r in ipairs(res.runs) do if r.sFront > 54 then rail = r end end
    T.ok(rail and rail.long, "the rail is its own long run")
    T.ok(rail.hi - rail.lo < 0.5, "the rail's run stays the rail: " .. rail.lo .. " " .. rail.hi)
  end
end)

T.test("probe: a pole in an R 30 bend is not long (the back ray on the front ray's line)", function()
  local rad = 30
  local pts = {}
  for y = 0, 50, 2 do pts[#pts + 1] = {x = 0, y = y, z = 0, hw = HW} end
  for a = 2, 90, 2 do
    local t = math.rad(a)
    pts[#pts + 1] = {x = -rad + rad * math.cos(t), y = 50 + rad * math.sin(t), z = 0, hw = HW}
  end
  for d = 2, 100, 2 do pts[#pts + 1] = {x = -rad - d, y = 50 + rad, z = 0, hw = HW} end
  local path = P.build(pts, {hw = HW, smoothIter = 0, smoothZIter = 0})
  local sP = 50 + rad * math.rad(40)
  local pp = P.pointAt(path, sP)
  for _, lat in ipairs({-2, -2.06, -2.12}) do
    for _, ph in ipairs({0, 0.4, 0.8}) do
      local world = R.newWorld()
      R.addPole(world, {x = pp.x + lat * pp.ty, y = pp.y - lat * pp.tx, r = 0.15, z0 = 0, z1 = 1.5})
      local pb = PR.newCell(path, {id = 1, s = sP - 0.15}, {rng = fixed(ph), extend = true})
      runCell(pb, R.caster(world))
      local res = PR.cellResult(pb, {shift = 0, s = sP - 0.15}, lat)
      T.eq(res.own, true, "the own run at " .. lat)
      T.eq(res.long, false, "a pole is short at lat " .. lat .. " phase " .. ph)
    end
  end
end)

T.test("probe: length probe cost (budget 120: one atomic step of overrun at most)", function()
  for _, len in ipairs({20, 40}) do
    local world = R.newWorld()
    boxLat(world, -0.5, 0.5, 50, 50 + len)
    local res, frames, worst, pb = runLong(world)
    T.eq(res.long, false, len .. " m measured")
    T.ok(worst <= 120 + 9, "one atomic step of overrun at most: " .. worst)
    io.write(string.format("probe: length probe %d m: %d steps, %d rays, %d frames at 120 rays\n",
      len, res.nSteps, pb.rays, frames))
  end
end)

-- Ground probe on fake rays --------------------------------------------------

-- A candidate line, world points {x, y, z, hw, s, lat} every metre from
-- s 20 to 140 on path: a cosine ramp to off over 20-50, a hold to 90, a
-- ramp back over 90-140 (0.3.3's evade.line of such a manoeuvre).
local function candidateLine(path, off)
  local pts = {}
  for s = 20, 140 do
    local lat = off
    if s < 50 then
      lat = off * (1 - math.cos(math.pi * (s - 20) / 30)) / 2
    elseif s > 90 then
      lat = off + (0 - off) * (1 - math.cos(math.pi * (s - 90) / 50)) / 2
    end
    local p = P.pointAt(path, s)
    pts[#pts + 1] = {x = p.x + lat * p.ty, y = p.y - lat * p.tx, z = p.z, hw = p.hw, s = s, lat = lat}
  end
  return pts
end

local function runGround(line, world, budget)
  local gp = PR.newGround(line, HALF, {rng = fixed(0.5)})
  local cast, frames = R.caster(world), 0
  while gp.state == "probing" and frames < 1000 do
    PR.stepGround(gp, cast, budget or 120)
    frames = frames + 1
  end
  return PR.groundResult(gp), frames, gp
end

T.test("probe: ground probe on a flat shoulder -> ok (cost of a 120 m line)", function()
  local path = road(0, 200)
  local line = candidateLine(path, HW)
  local res, frames, gp = runGround(line, R.newWorld())
  T.eq(res.state, "done") T.eq(res.ok, true, "accepted: " .. tostring(res.reason))
  T.near(gp.length, 120, 0.5, "a 120 m line")
  T.ok(gp.step <= 0.5 + 1e-9, "samples every 0.5 m or closer")
  io.write(string.format("probe: ground probe %.0f m, %d rays, %d frames at 120 rays\n", gp.length, res.rays, frames))
end)

T.test("probe: ground probe rejects a ditch, a kerb, a hole, a box and a pole near the line", function()
  local path = road(0, 200)
  local line = candidateLine(path, HW)
  local cases = {
    {name = "ditch 0.4 x 0.4", ground = function(_, y) return (-y >= 3.8 and -y <= 4.2) and -0.4 or 0 end},
    {name = "kerb 0.15", reason = "step", ground = function(_, y) return -y > HW and 0.15 or 0 end},
    {name = "hole > 2 m", reason = "no_ground",
      ground = function(x, y) return (-y > 3.7 and x > 70 and x < 75) and -3 or 0 end},
    {name = "0.3 m box beside the line", reason = "blocked",
      solids = function(w) boxLat(w, HW + HALF + 0.1, HW + HALF + 0.45, 70, 71, 0, 0.3) end},
    {name = "pole 0.2 m outside the edge", reason = "blocked",
      solids = function(w) R.addPole(w, {x = 75, y = -(HW + HALF + 0.25), r = 0.05, z0 = 0, z1 = 2}) end},
    {name = "pole 0.5 m outside the edge", reason = "blocked",
      solids = function(w) R.addPole(w, {x = 75, y = -(HW + HALF + 0.5), r = 0.05, z0 = 0, z1 = 2}) end},
  }
  for _, case in ipairs(cases) do
    local world = R.newWorld({ground = case.ground})
    if case.solids then case.solids(world) end
    local res = runGround(line, world)
    T.eq(res.state, "done", case.name)
    T.eq(res.ok, false, case.name .. " rejected")
    if case.reason then T.eq(res.reason, case.reason, case.name) end
  end
  -- Beyond the scan's margin (0.6 m outside the car's edge) a pole is not seen.
  local world = R.newWorld()
  R.addPole(world, {x = 75, y = -(HW + HALF + 0.8), r = 0.05, z0 = 0, z1 = 2})
  T.eq(runGround(line, world).ok, true, "a pole 0.8 m outside the edge is beyond the margin")
end)

T.test("probe: ground probe slope and step limits", function()
  local path = road(0, 200)
  local line = candidateLine(path, HW)
  -- 10 % cross slope beyond the road edge: inside the limits
  local gentle = R.newWorld({ground = function(_, y) return -y > HW and (-y - HW) * 0.1 or 0 end})
  T.eq(runGround(line, gentle).ok, true, "a gentle shoulder")
  -- 20 % beyond the edge: the low rays of the scan meet the rising ground
  local steep = R.newWorld({ground = function(_, y) return -y > HW and (-y - HW) * 0.2 or 0 end})
  T.eq(runGround(line, steep).ok, false, "a steep shoulder")
  -- an 18 % rise of 0.24 m across the road: 0.09 m steps, 0.18 m over 1 m
  local rise = R.newWorld({ground = function(x) return min(0.24, max(0, 0.18 * (x - 60))) end})
  local res = runGround(line, rise)
  T.eq(res.ok, false, "a steep rise") T.eq(res.reason, "slope")
  T.eq(PR.newGround({{x = 0, y = 0, z = 0}}, HALF), nil, "one point is no line")
  T.eq(PR.newGround(line, 0), nil, "no half-width")
end)

T.test("probe: ground probe catches a step between the wheel tracks, a cross slope passes", function()
  local path = road(0, 200)
  local line = candidateLine(path, 0) -- straight along the centre (y = 0)
  T.ok(line and #line > 10, "a line")
  -- the left half of the line 0.20 m higher all along it: the edges agree with
  -- their tracks, the edges are within the cross-slope limit; only the centre
  -- ray (off the straight line between the tracks) shows the step
  local step = R.newWorld({ground = function(_, y) return y > 0.01 and 0.2 or 0 end})
  local res = runGround(line, step)
  T.eq(res.state, "done") T.eq(res.ok, false, "rejected") T.eq(res.reason, "step")
  -- a uniform 10 % cross slope keeps the centre on the line between the tracks
  local slope = R.newWorld({ground = function(_, y) return 0.1 * y end})
  res = runGround(line, slope)
  T.eq(res.state, "done") T.eq(res.ok, true, "a cross slope is accepted: " .. tostring(res.reason))
end)

-- 0.4.8 fix M (log): a height / step / slope reject carries its failing
-- sample (s along the line, the ray index k, its dz, the failing difference
-- d, zRef and the line's length).
T.test("probe: a ground probe's height and step rejects carry the failing sample", function()
  local path = road(0, 200)
  local line = candidateLine(path, 0) -- along the centre, line s = x - 20
  -- a 0.4 m deep, 3 m long dip under the right half from x 80: the right
  -- track ray (k 3) is the first too low for the reference
  local function dip(depth)
    return R.newWorld({ground = function(x, y) return (x >= 80 and x <= 83 and y < -0.5) and -depth or 0 end})
  end
  local res = runGround(line, dip(0.4))
  T.eq(res.ok, false) T.eq(res.reason, "height")
  T.ok(res.at, "the failing sample")
  T.near(res.at.s, 60, 1e-6, "at the dip's start")
  T.eq(res.at.k, 3, "the right track")
  T.near(res.at.dz, -0.4, 1e-6, "its dz") T.near(res.at.d, -0.4, 1e-6, "the failing value")
  T.near(res.at.zRef, 0, 1e-6, "the reference")
  T.near(res.at.len, 120, 0.5, "the line's length")
  -- 0.15 m deep: within the height, a step from the sample before
  res = runGround(line, dip(0.15))
  T.eq(res.ok, false) T.eq(res.reason, "step")
  T.ok(res.at and res.at.k == 3, "the right track: " .. tostring(res.at and res.at.k))
  T.near(res.at.s, 60, 1e-6, "at the dip's start") T.near(res.at.d, -0.15, 1e-6, "the step")
  -- an accepted probe has none
  T.eq(runGround(line, R.newWorld()).at, nil, "no failing sample when accepted")
end)

-- 0.4.8 fix M: the line's z is a chord between window nodes 10-46 m apart;
-- on a rolling road the real road lies up to ~0.45 m above or below it, and
-- the end-only reference rejected a smooth paved road for its "height". A
-- road probe with opts.refStep takes the centre ground every refStep along
-- the line as its reference; a real ditch or step on the line is still
-- caught; a swept (shoulder) probe keeps the end-only reference.
local function rolling(x) return 0.4 * math.sin(2 * math.pi * (x - 20) / 80) end

-- A straight line from x 20 to 140 on y 0 with nodes every 40 m on the
-- rolling road (z = 0 at every node: the chord 0.4 m off at x 40, 80, 120).
local function sparseLine()
  local pts = {}
  for x = 20, 140, 40 do pts[#pts + 1] = {x = x, y = 0, z = rolling(x)} end
  return pts
end

local function runRef(world, opts)
  local o = {rng = fixed(0.5)}
  for k, v in pairs(opts or {}) do o[k] = v end
  local gp = PR.newGround(sparseLine(), HALF, o)
  local cast, frames, worst = R.caster(world), 0, 0
  while gp.state == "probing" and frames < 1000 do
    worst = max(worst, PR.stepGround(gp, cast, 120))
    frames = frames + 1
  end
  return PR.groundResult(gp), frames, gp, worst
end

T.test("probe: a road probe with refStep follows a rolling road between sparse line nodes (0.4.8 fix M)", function()
  local world = R.newWorld({ground = function(x) return rolling(x) end})
  local before = runRef(world)
  T.eq(before.ok, false, "the end-only reference") T.eq(before.reason, "height", "the chord's height")
  T.ok(before.at and abs(before.at.dz) > 0.25, "the chord error: " .. tostring(before.at and before.at.dz))
  local res, frames, gp, worst = runRef(world, {refStep = 10})
  T.eq(res.ok, true, "the piecewise reference: " .. tostring(res.reason) .. " dz "
    .. tostring(res.at and res.at.dz) .. " s " .. tostring(res.at and res.at.s))
  T.eq(#gp.refS, 13, "a reference every 10 m of the 120 m line")
  T.ok(worst <= 120 + 90, "within the budget + one scan chunk: " .. worst)
  local _, frames0, gp0 = runGround(candidateLine(road(0, 200), 0), R.newWorld())
  io.write(string.format("probe: refStep 10 on a %.0f m line: %d rays, %d frames (end-only on flat: %d rays, %d frames)\n",
    gp.length, res.rays, frames, gp0.rays, frames0))
end)

T.test("probe: a road probe with refStep still rejects a 0.4 m ditch or step on the rolling road (0.4.8 fix M)", function()
  local cases = {
    {name = "ditch 0.4 x 0.4 between references", ground = function(x) return rolling(x) - ((x >= 84.8 and x <= 85.2) and 0.4 or 0) end},
    {name = "ditch 0.4 x 0.4 on a reference (s 60)", ground = function(x) return rolling(x) - ((x >= 79.8 and x <= 80.2) and 0.4 or 0) end},
    {name = "step 0.4 up", ground = function(x) return rolling(x) + (x >= 85 and 0.4 or 0) end},
    {name = "step 0.4 down", ground = function(x) return rolling(x) - (x >= 85 and 0.4 or 0) end},
    {name = "ditch 0.4 under the right half", ground = function(x, y) return rolling(x) - ((x >= 84 and x <= 88 and y < -0.3) and 0.4 or 0) end},
  }
  for _, case in ipairs(cases) do
    local res = runRef(R.newWorld({ground = case.ground}), {refStep = 10})
    T.eq(res.state, "done", case.name)
    T.eq(res.ok, false, case.name .. " rejected")
    T.ok(res.reason == "height" or res.reason == "step" or res.reason == "slope", case.name .. ": " .. tostring(res.reason))
  end
end)

T.test("probe: a swept (shoulder) probe keeps the end-only reference with refStep (0.4.8 fix M)", function()
  local world = R.newWorld({ground = function(x) return rolling(x) end})
  local res, _, gp = runRef(world, {refStep = 10, swept = 0.3})
  T.eq(res.ok, false, "the shoulder over the rolling chord") T.eq(res.reason, "height")
  T.eq(#gp.refS, 2, "the line's two ends")
  local plain = runRef(world, {swept = 0.3})
  T.eq(plain.reason, res.reason, "as without refStep") T.eq(plain.rays, res.rays, "the same rays")
  T.eq(PR.newGround(sparseLine(), HALF, {refStep = 0}), nil, "a bad refStep")
end)

-- 0.4.5 PF fix 2 (Codex on PF 1): a shoulder candidate opened where the road
-- has no room is ground-probed by the swept probe alone; a 14 cm high, 10 cm
-- wide kerb fell between its downward lines (0.5 m apart) and under the
-- scan's lowest ray (0.15 m). The low chords (KERB_H) catch it along the
-- line and across it; flat ground and a gentle cross slope still pass.
T.test("probe: swept ground probe with opts.kerb rejects a 14 x 10 cm kerb between its lines or samples, flat ground passes", function()
  local path = road(0, 200)
  local line = candidateLine(path, HW)
  local function swept(world, ln, plain)
    local gp = PR.newGround(ln or line, HALF, {rng = fixed(0.5), swept = 0.3, kerb = not plain})
    local cast, frames = R.caster(world), 0
    while gp.state == "probing" and frames < 1000 do
      PR.stepGround(gp, cast, 120)
      frames = frames + 1
    end
    return PR.groundResult(gp), frames, gp
  end
  local ok, frames, gp = swept(R.newWorld())
  T.eq(ok.ok, true, "flat ground: " .. tostring(ok.reason))
  io.write(string.format("probe: swept ground probe %.0f m, %d rays, %d frames at 120 rays\n", gp.length, ok.rays, frames))
  -- (along the centre: off it the slope's height leaves MAX_DZ, as the plain probe's test)
  local slope = swept(R.newWorld({ground = function(_, y) return 0.1 * y end}), candidateLine(path, 0))
  T.eq(slope.ok, true, "a 10 % cross slope: " .. tostring(slope.reason))
  -- the line holds lat HW (-y = HW) over x 50-90; its lines at -1.25 .. 1.25 every 0.5 m
  local function kerbAlong(l0) return function(x, y) return (x > 55 and x < 85 and -y >= l0 and -y <= l0 + 0.1) and 0.14 or 0 end end
  for _, o in ipairs({0.45, 0.62, 0.95, -0.62}) do
    local res = swept(R.newWorld({ground = kerbAlong(HW + o)}))
    T.eq(res.ok, false, "a kerb along the line at lateral " .. o .. " (between the lines)")
    T.eq(res.reason, "kerb", "the low chord: " .. tostring(res.reason))
  end
  -- without opts.kerb (a side with road room, the meeting strip) the swept
  -- probe is the 0.4.4 one: no chords, the kerb between the lines unseen
  T.eq(swept(R.newWorld({ground = kerbAlong(HW + 0.45)}), nil, true).ok, true, "no chords without opts.kerb")
  -- across: midway between the two samples around x 70 (the flat run's samples)
  local xm
  for i = 1, #gp.pts - 1 do
    if not xm and gp.pts[i].x < 70 and gp.pts[i + 1].x >= 70 then xm = (gp.pts[i].x + gp.pts[i + 1].x) / 2 end
  end
  local across = R.newWorld({ground = function(x) return (x >= xm - 0.05 and x <= xm + 0.05) and 0.14 or 0 end})
  local res = swept(across)
  T.eq(res.ok, false, "a kerb across the line between two samples") T.eq(res.reason, "kerb")
  -- a 9 cm kerb is under the step limit (MAX_STEP 0.1): accepted as before
  local low = R.newWorld({ground = function(x, y) return (x > 55 and x < 85 and -y >= HW + 0.45 and -y <= HW + 0.55) and 0.09 or 0 end})
  T.eq(swept(low).ok, true, "a 9 cm kerb (under MAX_STEP) passes")
end)

-- 0.4.19 log 20261206_122824: a wide turn probe on a cambered road parked for
-- "height" at its outer lines (0.25-0.31 m off the centre reference) though
-- the cross slope was within MAX_SLOPE. The height limit grows with a line's
-- offset (PR.dzMax); a ditch or step on the shoulder is still rejected.
T.test("probe: a wide swept probe on a 12 % cross slope passes, a 0.3 m drop beside it is still rejected (0.4.19)", function()
  -- (along the centre: an offset candidate line changes its lateral over its
  -- ramps, which the swept probe's end-only reference cannot follow on a slope)
  local line = candidateLine(road(0, 200), 0)
  local function swept(ground)
    local gp = PR.newGround(line, HALF, {rng = fixed(0.5), swept = 2.0, kerb = true})
    local cast, frames = R.caster(R.newWorld({ground = ground})), 0
    while gp.state == "probing" and frames < 1000 do
      PR.stepGround(gp, cast, 120)
      frames = frames + 1
    end
    return PR.groundResult(gp)
  end
  T.near(PR.dzMax(0), PR.MAX_DZ, 1e-9, "the centre keeps MAX_DZ")
  T.ok(PR.dzMax(2.95) > 0.12 * 2.95, "an outer line's limit covers a 12 % slope")
  local res = swept(function(_, y) return 0.12 * y end)
  T.eq(res.ok, true, "a 12 % cross slope over a 6 m wide probe: " .. tostring(res.reason)
    .. " dz " .. tostring(res.at and res.at.dz) .. " k " .. tostring(res.at and res.at.k))
  -- a 0.3 m drop under the outer metre of one side, along x 60-70
  res = swept(function(x, y) return 0.12 * y - ((x > 60 and x < 70 and -y > 2.0) and 0.3 or 0) end)
  T.eq(res.ok, false, "the drop is rejected")
  T.ok(res.reason == "step" or res.reason == "slope" or res.reason == "height" or res.reason == "kerb",
    "a ground reject: " .. tostring(res.reason))
end)

-- (q107) Swept body limits and the crawl terrain checks.
local function bodyProbe(terrain, crawl, useBody, wall)
  local line = {{x = 0, y = 0, z = 0, sl = 1.1, sr = 1.1}, {x = 12, y = 0, z = 0, sl = 1.2, sr = 1.2}}
  if useBody then
    line[1].bl, line[1].br = 1.03, 1.01
    line[2].bl, line[2].br = 1.11, 1.13
  end
  local world = R.newWorld({ground = terrain})
  if wall then boxLat(world, 1.8, 2.3, 5.1, 5.3) end
  local gp = PR.newGround(line, HALF, {rng = fixed(0.5), swept = 0, kerb = true, crawl = crawl, scanSwept = true})
  local cast = R.caster(world)
  for _ = 1, 100 do
    if gp.state ~= "probing" then break end
    local before = world.casts
    T.eq(PR.stepGround(gp, cast, 120), world.casts - before, "all rays counted")
  end
  T.eq(gp.state, "done")
  return PR.groundResult(gp), gp
end

T.test("probe: body limits spare an outside kerb but guard both inside directions (q107)", function()
  local function outside(_, y) return -y > 1.16 and 0.14 or 0 end
  local res, gp = bodyProbe(outside, nil, true)
  T.eq(res.ok, true, "an outside kerb passes with normal limits")
  local mid = gp.pts[13]
  T.near(mid.bl, 1.07, 1e-9, "interpolated left limit")
  T.near(mid.br, 1.07, 1e-9, "interpolated right limit")
  T.near(mid.offs[mid.firstBody], -mid.bl, 1e-9, "ray on left body edge")
  T.near(mid.offs[mid.lastBody], mid.br, 1e-9, "ray on right body edge")
  T.near(mid.offs[#mid.offs], HALF + 1.15, 1e-9, "interpolated survey width")
  local legacy = bodyProbe(outside)
  T.deepEq(legacy, bodyProbe(outside, false, false), "omitting the new fields preserves the legacy result")
  T.eq(legacy.reason, "step", "legacy outer lines use normal limits")
  T.eq(legacy.at.off, nil, "legacy result shape")
  local function outsideAlong(x, y) return x >= 5.5 and x <= 7.5 and -y > 1.16 and 0.14 or 0 end
  T.eq(bodyProbe(outsideAlong, nil, true).ok, true, "an outside kerb also passes lengthwise")
  local function across(_, y) return -y > 0.55 and 0.14 or 0 end
  local function along(x) return x >= 5.5 and x <= 7.5 and 0.14 or 0 end
  for kind, terrain in pairs({along = along, across = across}) do
    local normal = bodyProbe(terrain, nil, true)
    T.eq(normal.reason, "step")
    T.eq(normal.at.kind, kind)
    T.near(math.abs(normal.at.d), 0.14, 1e-6)
    T.near(normal.at.y, -normal.at.off, 1e-9)
    T.near(normal.at.x, normal.at.s, 1e-9)
    T.ok(normal.at.bodyLimit and normal.at.dzRow[normal.at.k] == normal.at.dz, "body and row diagnostics")
    T.eq(bodyProbe(terrain, true, true).ok, true, kind .. " kerb passes at crawl")
  end
end)

T.test("probe: crawl chords allow a thin kerb that normal limits catch (q107)", function()
  local function along(x) return x > 5.2 and x < 5.3 and 0.14 or 0 end
  local function across(_, y) return -y > 0.4 and -y < 0.5 and 0.14 or 0 end
  for kind, terrain in pairs({along = along, across = across}) do
    local normal = bodyProbe(terrain, nil, true)
    T.eq(normal.reason, "kerb")
    T.eq(normal.at.kind, kind)
    T.eq(bodyProbe(terrain, true, true).ok, true, kind .. " thin kerb passes at crawl")
  end
end)

T.test("probe: crawl still rejects drops, missing ground and walls in the survey (q107)", function()
  for _, off in ipairs({0.55, 1.5}) do
    local function dip(x, y, depth)
      return x >= 5.5 and x <= 7.5 and -y > off and -depth or 0
    end
    for _, crawl in ipairs({false, true}) do
      T.eq(bodyProbe(function(x, y) return dip(x, y, 0.3) end, crawl, true).ok, false, "drop at " .. off)
      T.eq(bodyProbe(function(x, y) return dip(x, y, 10) end, crawl, true).reason, "no_ground")
    end
  end
  T.eq(bodyProbe(nil, true, true, true).reason, "blocked", "the static scan still checks the outer survey")
end)

-- (q134c) The over mode: the crawl passes over a low static obstacle.
local function overGround(over)
  local line = {{x = 0, y = 0, z = 0, sl = 1.1, sr = 1.1, bl = 1.03, br = 1.01},
    {x = 12, y = 0, z = 0, sl = 1.2, sr = 1.2, bl = 1.11, br = 1.13}}
  return PR.newGround(line, HALF, {rng = fixed(0.5), swept = 0, kerb = true, crawl = true, scanSwept = true,
    over = over})
end

local function overProbe(world, over)
  local gp = overGround(over)
  local cast = R.caster(world)
  for _ = 1, 100 do
    if gp.state ~= "probing" then break end
    PR.stepGround(gp, cast, 120)
  end
  T.eq(gp.state, "done")
  return PR.groundResult(gp), gp
end

T.test("probe: the over mode passes a 0.45 m box, refuses taller, narrow, and ditches (q134c)", function()
  local function withBox(l0, l1, x0, x1, top)
    local world = R.newWorld()
    boxLat(world, l0, l1, x0, x1, 0, top)
    return world
  end
  local res = overProbe(R.newWorld(), 0.5)
  T.eq(res.ok, true, "flat ground")
  T.eq(res.top, 0, "no top on flat ground")
  res = overProbe(withBox(-4, 4, 5, 6.5, 0.45), 0.5)
  T.eq(res.ok, true, "a full-width 0.45 m box passes: " .. tostring(res.reason))
  T.near(res.top, 0.45, 1e-6, "the measured top")
  res = overProbe(withBox(-0.6, 0.6, 5, 6.5, 0.45), 0.5)
  T.eq(res.ok, true, "a partial-width 0.45 m box passes: " .. tostring(res.reason))
  T.near(res.top, 0.45, 1e-6, "the measured top")
  res = overProbe(withBox(-4, 4, 5, 6.5, 0.7), 0.5)
  T.eq(res.ok, false, "a 0.7 m box is refused")
  T.ok(res.reason == "height" or res.reason == "step" or res.reason == "blocked", "reason " .. tostring(res.reason))
  T.near(res.top, 0.7, 1e-6, "the top is reported on a refusal too")
  -- a 0.65 m post 0.2 m wide between the downward rays (lines <= 0.5 m apart, samples every 0.5 m)
  -- (the gap between two body lines at the sample x = 5)
  local at5 = overGround(0.5).pts[11]
  local mid = (at5.offs[at5.firstBody + 1] + at5.offs[at5.firstBody + 2]) / 2
  res = overProbe(withBox(mid - 0.1, mid + 0.1, 4.9, 5.1, 0.65), 0.5)
  T.eq(res.ok, false, "a narrow 0.65 m post is refused")
  T.ok(res.reason == "kerb" or res.reason == "blocked", "post reason " .. tostring(res.reason))
  local ditch = R.newWorld({ground = function(x) return x >= 5 and x <= 6.5 and -0.5 or 0 end})
  res = overProbe(ditch, 0.5)
  T.eq(res.ok, false, "a 0.5 m ditch is refused")
  -- the same box without opts.over is still refused
  res = overProbe(withBox(-4, 4, 5, 6.5, 0.45), nil)
  T.eq(res.ok, false, "a 0.45 m box without over is refused")
  T.eq(res.top, nil, "no top without over")
  res = overProbe(withBox(-4, 4, 5, 6.5, 0.45), 0)
  T.eq(res.ok, false, "over = 0 is no over mode")
end)

-- fearless_vobstacle wiring --------------------------------------------------

local function vec3(x, y, z) return {x = x, y = y, z = z} end

-- A vehicle env with a stub obj standing at car (front 2 m ahead along +x).
local function newScan(world)
  local car = {x = 0, y = 0}
  local cast = R.caster(world)
  local o = {}
  function o:getFrontPosition() return vec3(car.x + 2, car.y, 0) end
  function o:getPosition() return vec3(car.x, car.y, 0) end
  function o:getDirectionVector() return vec3(1, 0, 0) end
  function o:getVelocity() return vec3(car.vx or 0, 0, 0) end
  function o:getInitialWidth() return 2 * HALF end
  function o:getInitialLength() return 4.5 end
  function o:castRayStatic(origin, dir, len) return cast(origin, dir, len) end
  local env = E.newEnv({obj = o, vec3 = vec3})
  local M = E.loadExtension(env, E.VEHICLE_DIR, "fearless_vobstacle")
  local msgs = {}
  local c = {live = true, simDt = 1 / 60, realDt = 1 / 60,
    send = function(kind, _, fields) msgs[#msgs + 1] = {kind = kind, f = fields} end,
    sendError = function(kind, err) msgs[#msgs + 1] = {kind = "error", f = {kind = kind, err = err}} end}
  return M, c, msgs, car
end

local function scanMsg(msgs)
  for i = #msgs, 1, -1 do
    if msgs[i].kind == "scan" then return msgs[i].f end
  end
  return nil
end

local function totals(s) return s.rays + s.surfaceRays, s.probeRays + s.groundRays end

T.test("probe: vobstacle runs the cell probe within the budget and reports it apart", function()
  local world = R.newWorld()
  boxLat(world, -1, 1, 30, 31)
  local M, c, msgs = newScan(world)
  M.begin("r1", road(-20, 200), {rng = fixed(0.4)})
  local res, frames, probing, worst = nil, 0, 0, 0
  local mainSum, probeSum = 0, 0
  while frames < 200 do
    local s = M.debugState().stats
    local m0, p0, w0 = s.rays + s.surfaceRays, s.probeRays + s.groundRays, world.casts
    res = M.tick("r1", c, 5)
    frames = frames + 1
    local m1, p1 = totals(M.debugState().stats)
    T.eq(world.casts - w0, (m1 - m0) + (p1 - p0), "every cast is counted once")
    worst = max(worst, p1 - p0)
    mainSum, probeSum = mainSum + m1 - m0, probeSum + p1 - p0
    if res and res.probe and res.probe.state == "probing" then probing = probing + 1 end
    if res and res.probe and res.probe.state == "done" then break end
  end
  T.ok(res and res.probe, "a probe result with the obstacle")
  T.ok(res.id ~= nil, "the obstacle has an id")
  local pr = res.probe
  T.eq(pr.id, res.id) T.eq(pr.state, "done") T.eq(pr.long, false)
  T.ok(worst <= 120 + 9, "probe rays per frame within the budget + one step: " .. worst)
  T.ok(probing >= 5, "the probe spans several frames: " .. probing)
  T.near(pr.sFront, 50, 0.1, "front face on the window (x 30 = s 50)")
  T.near(pr.sBack, 51, 0.1, "back face")
  T.near(pr.hits[1], res.lat, 1e-6, "the confirmed face")
  T.ok(pr.t > 0 and pr.age >= 0, "timings: " .. pr.t)
  T.eq(cellAt(pr, 0).state, "occ") T.eq(cellAt(pr, 2.5).state, "free")
  T.eq(M.probeResult("r1", res.id), pr, "the same view by id")
  T.eq(M.probeResult("r1", 999), nil, "unknown id")
  local real = M.debugState().stats.real
  M.finish("r1", c)
  local scan = scanMsg(msgs)
  T.ok(scan, "scan statistics")
  T.eq(scan.probes, 1, "one probe completed")
  T.eq(scan.probe_rays_s, math.floor(probeSum / real + 0.5), "probe rays per second")
  T.eq(scan.rays_s, math.floor(mainSum / real + 0.5), "rays_s is the main scan only")
  T.ok(scan.probe_s_max and scan.probe_s_max > 0, "probe duration")
  T.eq(scan.grounds, 0)
end)

T.test("probe: a window change mid-probe keeps the probe and maps it onto the new window", function()
  for _, offRoad in ipairs({false, true}) do
    local world = R.newWorld()
    boxLat(world, -1, 1, 30, 31)
    local M, c = newScan(world)
    M.begin("r1", road(-20, 200), {rng = fixed(0.4)})
    local pb
    for _ = 1, 100 do
      M.tick("r1", c, 5)
      local _, p = next(M.debugState().probes)
      if p and p.rounds == 0 and p.idx > 20 then pb = p break end
    end
    T.ok(pb, "a probe in progress")
    -- 0.5 m to the left (y + 0.5: world y = 0 is lat +0.5 there); s = x + 10, or
    -- starting ahead of the car (x 10) so that the main scan skips the frames
    local x0 = offRoad and 10 or -10
    M.setPath("r1", road(x0, 200, 0.5))
    local res
    for _ = 1, 100 do
      res = M.tick("r1", c, 5)
      if pb.state == "done" then break end
    end
    T.eq(pb.state, "done", "finished after the change")
    T.eq(M.debugState().probes[pb.id], pb, "the same probe, not restarted")
    T.eq(pb.rays, #pb.cells * 18, "each cell cast once per round")
    local pr = M.probeResult("r1", pb.id)
    if not offRoad then T.eq(res.probe, pr, "tick returns the mapped probe") end
    T.near(pr.sFront, 30 - x0, 0.1, "front face on the new window")
    T.near(pr.cells[1].lat, -HW - PR.P_MAX + 0.5, 1e-6, "cells shifted by the window change")
    local cl = M.debugState().tr.clusters[1]
    T.near(pr.hits[1], 0.5 - cl.y, 1e-6, "the confirmed face on the new window")
    for _, cell in ipairs(pr.cells) do
      if cell.lat >= -0.5 + 0.08 and cell.lat <= 1.5 - 0.08 then T.eq(cell.state, "occ", "occ at " .. cell.lat) end
      if cell.lat < -0.5 - 0.08 or cell.lat > 1.5 + 0.08 then T.eq(cell.state, "free", "free at " .. cell.lat) end
    end
    M.finish("r1", c)
  end
end)

T.test("probe: a probe is dropped with its cluster", function()
  local world = R.newWorld()
  boxLat(world, -1, 1, 30, 31)
  local M, c = newScan(world)
  M.begin("r1", road(-20, 200), {rng = fixed(0.4)})
  for _ = 1, 4 do M.tick("r1", c, 5) end
  T.ok(next(M.debugState().probes), "a probe started")
  world.boxes = {}
  for _ = 1, 90 do M.tick("r1", c, 5) end
  T.eq(next(M.debugState().probes), nil, "dropped when the cluster was lost")
  M.finish("r1", c)
end)

T.test("probe: vobstacle groundProbe forwards opts.refStep (0.4.8 fix M)", function()
  local M, c = newScan(R.newWorld())
  local path = road(-20, 200)
  M.begin("r1", path, {rng = fixed(0.5)})
  local line = candidateLine(path, HW)
  T.eq(M.groundProbe("r1", "a", line, {refStep = 10}), true)
  T.eq(M.groundProbe("r1", "b", line), true)
  local a = M.debugState().grounds.a
  T.eq(#a.refs, math.ceil(a.length / 10 - 1e-9) + 1, "a reference every 10 m or closer: " .. a.length)
  T.eq(#M.debugState().grounds.b.refs, 2, "the ends without refStep")
  M.finish("r1", c)
end)

T.test("probe: vobstacle ground probe API, budget and statistics", function()
  local world = R.newWorld()
  local M, c, msgs = newScan(world)
  local path = road(-20, 200)
  M.begin("r1", path, {rng = fixed(0.5)})
  local line = candidateLine(path, HW)
  T.eq(M.groundProbe("r1", "a", nil), false, "no line")
  T.eq(M.groundProbe("r2", "a", line), false, "another run")
  T.eq(M.groundProbe("r1", nil, line), false, "no key")
  T.eq(M.groundResult("r1", "a"), nil, "unknown key")
  T.eq(M.groundProbe("r1", "a", line), true)
  local gp = M.debugState().grounds.a
  T.eq(M.groundProbe("r1", "a", line), true, "the same key while active")
  T.eq(M.debugState().grounds.a, gp, "not restarted")
  T.eq(M.groundProbe("r1", "b", line), true)
  T.eq(M.groundResult("r1", "a").state, "probing")
  local frames, worst = 0, 0
  while M.groundResult("r1", "b").state == "probing" and frames < 500 do
    local s = M.debugState().stats
    local p0 = s.probeRays + s.groundRays
    M.tick("r1", c, 5)
    local _, p1 = totals(M.debugState().stats)
    worst = max(worst, p1 - p0)
    frames = frames + 1
    if frames == 1 then T.ok(M.debugState().grounds.b.rays == 0, "b waits for a (request order)") end
  end
  T.ok(worst <= 120 + 90, "within the budget + one scan chunk: " .. worst)
  local a, b = M.groundResult("r1", "a"), M.groundResult("r1", "b")
  T.eq(a.state, "done") T.eq(a.ok, true) T.ok(a.rays > 1000, "rays " .. a.rays)
  T.eq(b.ok, true)
  M.groundCancel("r1", "a")
  T.eq(M.groundResult("r1", "a"), nil, "cancelled")
  T.ok(M.groundResult("r1", "b"), "the other kept")
  M.groundCancel("r1")
  T.eq(M.groundResult("r1", "b"), nil, "all cancelled")
  M.finish("r1", c)
  local scan = scanMsg(msgs)
  T.eq(scan.grounds, 2, "two ground probes completed")
  T.ok(scan.ground_rays_s > 0, "ground rays per second")
  T.eq(scan.probes, 0)
end)

-- (q129) The ground probe's budget grows with the speed ------------------------

T.test("probe: vobstacle probe budget grows with the speed while a ground probe runs (q129)", function()
  local M = newScan(R.newWorld())
  local busy = {evade3 = {state = "probing"}}
  T.eq(M.probeBudget(nil, busy), 120, "no speed")
  T.eq(M.probeBudget(10, busy), 120, "slow")
  T.eq(M.probeBudget(30, busy), 120, "30 m/s")
  T.eq(M.probeBudget(40, busy), 230, "40 m/s")
  T.eq(M.probeBudget(60, busy), 450, "60 m/s")
  T.eq(M.probeBudget(86, busy), 720, "capped")
  T.eq(M.probeBudget(86, {evade3 = {state = "done"}}), 120, "no ground probe running")
  T.eq(M.probeBudget(86, {["meet:7:1"] = {state = "probing"}}), 120, "a meeting's probe keeps the base budget")
  T.eq(M.probeBudget(86, {}), 120, "none at all")
  T.eq(M.probeBudget(0 / 0, busy), 120, "nan speed")
end)

T.test("probe: a fast car's ground probe ends in fewer frames within the raised budget (q129)", function()
  local function run(vx)
    local M, c, _, car = newScan(R.newWorld())
    car.vx = vx
    local path = road(-20, 400)
    M.begin("r1", path, {rng = fixed(0.5)})
    T.eq(M.groundProbe("r1", "evade1", candidateLine(path, HW)), true)
    local frames, worst = 0, 0
    while M.groundResult("r1", "evade1").state == "probing" and frames < 2000 do
      local _, p0 = totals(M.debugState().stats)
      M.tick("r1", c, 5)
      local _, p1 = totals(M.debugState().stats)
      worst = max(worst, p1 - p0)
      frames = frames + 1
    end
    T.eq(M.groundResult("r1", "evade1").ok, true, "probed " .. vx)
    return frames, worst
  end
  local slowF, slowW = run(0)
  local fastF, fastW = run(60)
  T.ok(slowW <= 120 + 90, "slow within the base budget: " .. slowW)
  T.ok(fastW <= 450 + 90, "fast within its budget: " .. fastW)
  T.ok(fastF * 2.5 <= slowF, "fast " .. fastF .. " frames, slow " .. slowF)
end)

