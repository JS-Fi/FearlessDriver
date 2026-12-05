-- Obstacles on the road (docs/v0.3-plan.md 5.6, 10): fearless_main with the
-- real vehicle side on the fake car, solids in the fake world's
-- castRayStatic (fake_rays.lua). The own AI stops 5 m before an obstacle and
-- parks ("obstacle"); the game AI (fake_ai.lua drives straight) is stopped
-- ("obstacle"). Bumps, roofs, hills and curves stop nothing.
local T = require("testlib")
local W = require("fake_world")
local FC = require("fake_car")
local R = require("fake_rays")
local H = require("ge_drive")
local main, newGame, stepUntil, events, screenHas, trail, startOwn, geState, sentCmds =
  H.main, H.newGame, H.stepUntil, H.events, H.screenHas, H.trail, H.startOwn, H.geState, H.sentCmds

local FPS = 60

-- The front bumper's centre (fake_car.lua getFrontPosition).
local function front(game)
  local car = game.car
  local f = car.p.wheelbase * (1 - car.p.frontWeight) + FC.OVERHANG
  return car.x + math.cos(car.th) * f, car.y + math.sin(car.th) * f
end

local function msg(game, kind, reason)
  for _, m in ipairs(game.msgs) do
    if m.kind == kind and (reason == nil or m.reason == reason) then return m end
  end
  return nil
end

local function phases(game, phase)
  local out = {}
  for _, e in ipairs(events(game, "obstacle")) do
    if e.rec.phase == phase then out[#out + 1] = e end
  end
  return out
end

local function ended(game)
  local s = geState(game)
  return s == "parked" or s == "manual"
end

-- Steps until parked or manual; records reverse gear and the closest approach.
local function drive(game, maxS)
  local st = {reverse = false}
  local n = stepUntil(game, function(g)
    if g.car.gear < 0 then st.reverse = true end
    return ended(g)
  end, maxS * FPS)
  return n ~= nil, st
end

-- These tests check the 0.3.2 stop, now the behaviour with evasion off
-- (the menu setting, sent in the own AI's start options).
local function noEvasion(game)
  main(game).setEvasion(false, true)
end

local function box(world, x0, x1, y0, y1, z0, z1)
  R.addBox(world, {min = {x = x0, y = y0, z = z0}, max = {x = x1, y = y1, z = z1}})
end

-- The own AI --------------------------------------------------------------------------

T.test("obstacle, own AI: a box on the road -> stops 5 m before it and parks (obstacle)", function()
  local world = R.newWorld()
  box(world, -1, 1, 150, 151, 0, 1)
  local game = newGame({car = {world = world}, segments = {{len = 300}}})
  noEvasion(game)
  startOwn(game)
  local ok, st = drive(game, 60)
  T.ok(ok, "the run ended: " .. trail(game))
  T.eq(geState(game), "parked", "parked: " .. trail(game))
  T.ok(msg(game, "parked", "obstacle"), "parked for the obstacle: " .. trail(game))
  T.eq(msg(game, "stopping"), nil, "no stop on the way: " .. trail(game))
  local _, y = front(game)
  T.ok(150 - y > 3.5 and 150 - y < 7, "the front stopped about 5 m before the box: " .. (150 - y))
  T.ok(not st.reverse, "never in reverse")
  T.ok(screenHas(game, "obstacle on the road - stopped"), "notice: " .. trail(game))
  local conf = phases(game, "confirmed")[1]
  T.ok(conf, "obstacle event (confirmed) in the log")
  T.ok(conf and conf.rec.d > 20 and conf.rec.h and conf.rec.pos and conf.rec.hits >= 2,
    "obstacle event fields d, h, pos, hits")
  local scan = events(game, "scan")[1]
  T.ok(scan and scan.rec.rays_s > 0 and scan.rec.frames > 0, "scan statistics at the run's end")
  T.eq(scan and scan.rec.surface_miss_s, 0, "no missed surface on a road at its navgraph height")
  T.ok(#sentCmds(game, "setPath") >= 2, "windows were re-sent on the way (the cluster moved onto them)")
end)

for _, lateral in ipairs({-0.8, -0.3, 0.4, 0.8}) do
  T.test("obstacle, own AI: a 0.25 m pole at lateral " .. lateral .. " m -> stops before it", function()
    local world = R.newWorld()
    R.addPole(world, {x = lateral, y = 120, r = 0.125, z0 = 0, z1 = 1.2})
    local game = newGame({car = {world = world}, segments = {{len = 250}}})
    noEvasion(game)
    startOwn(game)
    local ok = drive(game, 60)
    T.ok(ok and msg(game, "parked", "obstacle"), "parked for the pole: " .. trail(game))
    local _, y = front(game)
    T.ok(120 - y > 3 and 120 - y < 7.5, "the front stopped about 5 m before the pole: " .. (120 - y))
  end)
end

T.test("obstacle, own AI: a 0.4 m bump and roofs from 1.3 m and 2.2 m stop nothing", function()
  local world = R.newWorld()
  box(world, -4, 4, 80, 81, 0, 0.4)
  box(world, -4, 4, 130, 140, 1.3, 2.3)
  box(world, -4, 4, 180, 190, 2.2, 3.2)
  local game = newGame({car = {world = world}, segments = {{len = 250}}})
  startOwn(game)
  local ok = drive(game, 90)
  T.ok(ok and msg(game, "parked", "arrived"), "drove to the goal: " .. trail(game))
  T.eq(#phases(game, "confirmed"), 0, "nothing confirmed")
end)

for _, offset in ipairs({-0.3, 0.3}) do
  T.test("obstacle, own AI: hills and curves (navgraph z " .. offset .. " m) give no hits", function()
    local world = R.newWorld({ground = function(x, y) return 4 * math.sin(y / 40) + 0.03 * x end})
    local game = newGame({car = {world = world}, navOffset = offset,
      segments = {{len = 80}, {r = 60, deg = 90, right = true}, {len = 60}, {r = 40, deg = 90}, {len = 80}}})
    startOwn(game)
    local ok = drive(game, 120)
    T.ok(ok and msg(game, "parked", "arrived"), "drove to the goal: " .. trail(game))
    T.eq(#phases(game, "hit"), 0, "the road surface gave no hits")
  end)
end

T.test("obstacle, own AI: the obstacle goes away -> the run goes on to the goal", function()
  local world = R.newWorld()
  box(world, -1, 1, 150, 151, 0, 1)
  local game = newGame({car = {world = world}, segments = {{len = 300}}})
  startOwn(game)
  local removedAt = nil
  stepUntil(game, function(g)
    if not removedAt and #phases(g, "confirmed") > 0 and select(2, front(g)) > 110 then
      world.boxes, removedAt = {}, g.t
    end
    return removedAt ~= nil
  end, 60 * FPS)
  T.ok(removedAt, "confirmed, then removed: " .. trail(game))
  local ok = drive(game, 90)
  T.ok(ok and msg(game, "parked", "arrived"), "went on to the goal: " .. trail(game))
  T.eq(msg(game, "parked", "obstacle"), nil, "no obstacle stop")
  T.ok(#phases(game, "lost") >= 1, "obstacle event (lost) in the log")
end)

-- The game AI -------------------------------------------------------------------------

T.test("obstacle, game AI: the window comes with the start; a box -> stopping (obstacle) before it", function()
  local world = R.newWorld()
  box(world, -1, 1, 150, 151, 0, 1)
  local game = newGame({car = {world = world}, segments = {{len = 300}}})
  main(game).setDriver("game", true)
  local n0 = #game.sent
  main(game).toggle()
  local starts, paths = sentCmds(game, "start", n0 + 1), sentCmds(game, "setPath", n0 + 1)
  T.eq(#starts, 1, "one start")
  T.ok(paths[1] and paths[1].frame == starts[1].frame, "the window right after the start")
  local ok, st = drive(game, 60)
  T.ok(ok and geState(game) == "parked", "parked: " .. trail(game))
  T.ok(msg(game, "stopping", "obstacle"), "stopping for the obstacle: " .. trail(game))
  T.ok(screenHas(game, "obstacle on the road, stopping"), "stop notice: " .. trail(game))
  T.ok(screenHas(game, "obstacle on the road - stopped"), "parked notice: " .. trail(game))
  local _, y = front(game)
  T.ok(y < 150, "stopped before the box: " .. y)
  T.ok(not st.reverse, "never in reverse")
  T.ok(#sentCmds(game, "setPath", n0 + 1) >= 2, "windows every 0.5 s while driving")
end)

T.test("obstacle, game AI: nothing on the road -> no obstacle stop, the AI drives on", function()
  local game = newGame({car = {world = R.newWorld()}, segments = {{len = 300}}})
  main(game).setDriver("game", true)
  main(game).toggle()
  stepUntil(game, function(g) return g.car.y > 150 end, 60 * FPS)
  T.ok(game.car.y > 150, "drove on: " .. trail(game))
  T.eq(msg(game, "stopping"), nil, "no stop: " .. trail(game))
  local scan = rawget(game.venv, "fearless_vobstacle").debugState()
  T.ok(scan and scan.path and scan.stats.rays > 0, "the game AI's run scans its window")
end)

T.test("obstacle, game AI: the GPS route moves to another road -> that road's box stops nothing", function()
  local world = R.newWorld()
  box(world, 29, 31, 150, 151, 0, 1)
  local game = newGame({car = {world = world}, segments = {{len = 300}}})
  main(game).setDriver("game", true)
  main(game).toggle()
  stepUntil(game, function(g) return g.car.y > 40 end, 30 * FPS)
  -- A parallel road 30 m east: the GPS follows it, the AI keeps its nodes.
  local names = {}
  for i = 0, 60 do
    local name = "p" .. i
    game.mapNodes[name] = {pos = W.vec3(30, i * 5, 0), radius = H.HW, links = {}}
    names[#names + 1] = name
  end
  W.setGpsRoute(game, names)
  stepUntil(game, function(g) return g.car.y > 170 end, 30 * FPS)
  T.ok(game.car.y > 170, "drove past the other road's box: " .. trail(game))
  T.eq(msg(game, "stopping"), nil, "no stop: " .. trail(game))
  T.eq(#phases(game, "hit"), 0, "the other road was not scanned")
end)

-- docs/v0.3.4-topspeed-plan.md 3.4: the own AI's speed relies on the scan,
-- so a scan that fails mid-run stops it; the game AI drives on without it.
T.test("obstacle: a ray cast failing mid-run turns the scan off; the own AI stops (scan_failed) and parks", function()
  local game = newGame({car = {world = R.newWorld()}, segments = {{len = 800}}})
  startOwn(game)
  T.ok(stepUntil(game, function(g) return g.car.y > 100 end, 30 * FPS), "under way: " .. trail(game))
  local ob = rawget(game.venv, "fearless_vobstacle")
  local runId = main(game).getState().run_id
  T.eq(ob.limits(runId).failed, false, "the scan works")
  local v0 = FC.speed(game.car)
  game.car.cast = function() return nil end
  local ok, st = drive(game, 60)
  T.ok(ok and geState(game) == "parked", "parked: " .. trail(game))
  T.ok(msg(game, "stopping", "scan_failed"), "stopping for the failed scan: " .. trail(game))
  T.ok(screenHas(game, "obstacle scan failed, stopping"), "the notice: " .. trail(game))
  T.ok(not st.reverse, "never in reverse")
  T.ok(game.car.y < 800, "stopped on the road before the goal: " .. game.car.y)
  local errs = events(game, "vehicle_error")
  T.ok(#errs == 1 and errs[1].rec.where == "obstacle_scan", "one error in the log")
  T.ok(v0 > 15, "it was at speed: " .. v0)
  T.eq(ob.debugState(), nil, "the scan state ended with the run")
end)

T.test("obstacle, game AI: a ray cast failing mid-run turns the scan off; the AI drives on", function()
  local game = newGame({car = {world = R.newWorld()}, segments = {{len = 400}}})
  main(game).setDriver("game", true)
  main(game).toggle()
  T.ok(stepUntil(game, function(g) return g.car.y > 60 end, 30 * FPS), "under way: " .. trail(game))
  game.car.cast = function() return nil end
  stepUntil(game, function(g) return g.car.y > 250 end, 60 * FPS)
  T.ok(game.car.y > 250, "drove on: " .. trail(game))
  T.eq(msg(game, "stopping"), nil, "no stop: " .. trail(game))
  local errs = events(game, "vehicle_error")
  T.ok(#errs == 1 and errs[1].rec.where == "obstacle_scan", "one error in the log")
  T.eq(rawget(game.venv, "fearless_vobstacle").debugState().failed, true, "the scan is off")
end)
