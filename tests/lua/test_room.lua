-- Tests for the profiling space check, pure (fearless/room;
-- docs/v0.3.7-profiling-plan.md 3.2 and 10.7; docs/briefs/task-9.3-design.md
-- 1 and 6; task 9.3): a fake_rays world, the fake car's priors.
local T = require("testlib")
local E = require("env")
local R = require("fake_rays")

local env = E.newEnv()
local ROOM = env.require("fearless/room")
local MAN = env.require("fearless/maneuver")

local P = {g0 = 0.21, kappaMax = 0.24, aAccel = 4, aBrake = 0.8 * 0.95 * 9.81, carLen = 4.6, carWidth = 1.8, mu = 1}
local POSE = {x = 0, y = 0, z = 0, fx = 1, fy = 0}

-- The M2 scan length (maneuver's m2 inverted at M2_SCAN_V).
local function lmax(p)
  local v = ROOM.M2_SCAN_V
  local A = 1 / (2 * p.aAccel) + MAN.M2_BRAKE_FACTOR / (2 * p.aBrake)
  return A * v * v + MAN.M2_REACT_S * v + MAN.M2_MARGIN + p.carLen
end

-- Runs a whole scan in steps of budget rays; returns the result, the scanner
-- and the largest number of rays one step cast.
local function scan(world, budget, pose, p)
  local sc = ROOM.new(pose or POSE, p or P)
  local caster = R.caster(world)
  local inStep, most = 0, 0
  local function cast(o, d, len)
    inStep = inStep + 1
    return caster(o, d, len)
  end
  local steps = 0
  repeat
    inStep = 0
    local done = ROOM.step(sc, cast, budget or 300)
    most = math.max(most, inStep)
    steps = steps + 1
  until done or steps > 100000
  return ROOM.result(sc), sc, most
end

local function kinds(plans)
  local out = {}
  for _, plan in ipairs(plans) do
    out[#out + 1] = plan.kind .. (plan.r and ("/" .. plan.r .. "/" .. plan.side) or "")
  end
  return table.concat(out, " ")
end

local function box(world, x0, y0, z0, x1, y1, z1)
  R.addBox(world, {min = {x = x0, y = y0, z = z0}, max = {x = x1, y = y1, z = z1}})
end

T.test("room: flat field: M1, M2a, M2b and M3 20/40/80/150 planned", function()
  local res, sc, most = scan(R.newWorld())
  T.ok(res and res.ok, "ok")
  T.eq(res.why, nil, "why")
  T.near(res.L, lmax(P), 1e-6, "L = Lmax")
  T.ok(res.m1, "m1 fits")
  T.eq(kinds(res.plans), "m1 m2a m2b m3/20/1 m3/40/1 m3/80/1 m3/150/1", "plans")
  for _, r in ipairs(MAN.M3_RADII) do T.eq(res.m3[r].side, 1, "tie: left " .. r) end
  T.near(res.plans[2].L, res.L, 1e-9, "m2a on L")
  T.ok(res.rays <= 45000, "rays " .. res.rays) -- 0.3.7 review: + M1's g0 ladder (~5 k)
  T.eq(res.rays, sc.rays, "rays counted")
  T.ok(most <= 300, "budget per step " .. most)
  T.ok(res.t > 1, "several steps")
  print(string.format("  room flat field: %d rays in %d steps", res.rays, res.t))
  -- after M1 (a measured kappaMax 0.06 drops r 20: 1.5 / 0.06 = 25) and after M2a
  local after1 = ROOM.plansFor(sc, P, {steer = {kappaMax = 0.06}})
  T.eq(kinds(after1), "m2a m2b m3/40/1 m3/80/1 m3/150/1", "after M1")
  local after2 = ROOM.plansFor(sc, P, {steer = {kappaMax = 0.06}}, {brakeA = 5})
  T.eq(kinds(after2), "m2b m3/40/1 m3/80/1 m3/150/1", "after M2a")
  T.near(after2[1].aBrake, 5, 1e-9, "m2b with the measured brake")
end)

T.test("room: a box on the M3 r = 80 rim: both sides blocked drops r 80, one side picks the other", function()
  local both = R.newWorld()
  box(both, 79, 79, -1, 81, 81, 2)
  box(both, 79, -81, -1, 81, -79, 2)
  local res = scan(both)
  T.ok(res.ok, "ok")
  T.eq(res.m3[80], nil, "r 80 dropped")
  T.eq(kinds(res.plans), "m1 m2a m2b m3/20/1 m3/40/1 m3/150/1", "plans")

  local one = R.newWorld()
  box(one, 79, 79, -1, 81, 81, 2)
  local res1 = scan(one)
  T.eq(res1.m3[80].side, -1, "right side")
  T.ok(res1.m3[80].clear > 100, "right clear " .. res1.m3[80].clear)
  T.eq(kinds(res1.plans), "m1 m2a m2b m3/20/1 m3/40/1 m3/80/-1 m3/150/1", "plans")
end)

T.test("room: an 80 m wide strip: no circle fits sideways, M2 only; 80 m long too: no_room", function()
  local strip = R.newWorld()
  box(strip, -300, 40, -1, 800, 41, 3)
  box(strip, -300, -41, -1, 800, -40, 3)
  local res = scan(strip)
  T.ok(res.ok, "ok")
  T.eq(next(res.m3), nil, "no circle")
  T.near(res.L, lmax(P), 1e-6, "L")
  T.eq(kinds(res.plans), "m1 m2a m2b", "plans: M1's steps and lock fit, M2")

  box(strip, 80, -40, -1, 81, 40, 3)
  local short = scan(strip)
  T.eq(short.ok, false, "not ok")
  T.eq(short.why, "no_room", "why")
  T.ok(short.L <= 80 and short.L > 70, "L " .. short.L)
end)

T.test("room: a 2.5 degree slope -> slope; a 0.3 m bump inside the corridor is ground", function()
  local tilt = math.tan(2.5 * math.pi / 180)
  local res = scan(R.newWorld({ground = function(x) return x * tilt end}))
  T.eq(res.ok, false, "slope not ok")
  T.eq(res.why, "slope", "why")
  -- sideways too
  local res2 = scan(R.newWorld({ground = function(_, y) return y * tilt end}))
  T.eq(res2.why, "slope", "sideways")

  -- a smooth 0.3 m bump (radius 20 m, slope < 2 degrees) on the straight and the M3 r 20 rim
  local function bump(x, y)
    local function one(cx, cy)
      local d = math.sqrt((x - cx) ^ 2 + (y - cy) ^ 2)
      return d < 20 and 0.15 * (1 + math.cos(math.pi * d / 20)) or 0
    end
    return one(40, 0) + one(20, 20)
  end
  local res3 = scan(R.newWorld({ground = bump}))
  T.ok(res3.ok, "bump ok")
  T.near(res3.L, lmax(P), 1e-6, "L through the bump")
  T.ok(res3.m3[20] and res3.m3[40], "circles kept")
end)

T.test("room: a low 0.6 m box on the M2 lane shortens L to the box", function()
  local w = R.newWorld()
  box(w, 200, -0.5, -1, 201, 0.5, 0.6)
  local res = scan(w)
  T.ok(res.ok, "ok")
  T.ok(res.L <= 200 + 1e-6 and res.L >= 200 - ROOM.GRID, "L " .. res.L)
  T.eq(res.plans[2].kind, "m2a", "m2a")
  T.near(res.plans[2].L, res.L, 1e-9, "m2a on the shortened L")
  -- the 1.0 m ray alone: a box 0.5..1.2 m over the lane (an overhang) stops L too
  local w2 = R.newWorld()
  box(w2, 150, -0.5, 0.8, 151, 0.5, 1.2)
  local res2 = scan(w2)
  T.ok(res2.L <= 150 + 1e-6 and res2.L >= 148, "overhang L " .. res2.L)
end)

T.test("room: budget: a step never casts more than its budget", function()
  local strip = R.newWorld()
  box(strip, -300, 40, -1, 800, 41, 3)
  box(strip, -300, -41, -1, 800, -40, 3)
  for _, budget in ipairs({1, 7, 300}) do
    local res, _, most = scan(strip, budget)
    T.ok(res ~= nil, "done " .. budget)
    T.ok(most <= budget, "budget " .. budget .. ": " .. most)
    if budget == 300 then
      local again = scan(strip, 300)
      T.eq(again.rays, res.rays, "deterministic")
      T.eq(kinds(again.plans), kinds(res.plans), "same plans")
    end
  end
  local sc = ROOM.new(POSE, P)
  T.eq(ROOM.result(sc), nil, "nil before done")
  T.eq(ROOM.step(sc, R.caster(strip), 0), false, "no budget: nothing")
  T.eq(sc.rays, 0, "no rays")
end)

T.test("room: a caster error ends the scan with why error", function()
  local sc = ROOM.new(POSE, P)
  local done = ROOM.step(sc, function() error("boom") end, 300)
  T.ok(done, "done")
  local res = ROOM.result(sc)
  T.eq(res.ok, false, "not ok")
  T.eq(res.why, "error", "why")
  T.ok(tostring(res.err):find("boom") ~= nil, "err")
end)

T.test("room: a rotated and moved pose scans in its own frame", function()
  -- facing +y from (100, 50, 3): the low box 200 m ahead is at y = 250
  local w = R.newWorld({ground = function() return 3 end})
  box(w, 99.5, 250, 2, 100.5, 251, 3.6)
  local res = scan(w, 300, {x = 100, y = 50, z = 3, fx = 0, fy = 2})
  T.ok(res.ok, "ok")
  T.ok(res.L <= 200 + 1e-6 and res.L >= 195, "L " .. res.L)
end)
