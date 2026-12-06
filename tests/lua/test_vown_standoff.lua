local T = require("testlib")
local H = require("ge_drive")
local FC = require("fake_car")
local FT = require("fake_traffic")
local R = require("fake_rays")
local W = require("fake_world")

local ID, S = 25985, 56.9

local function run(ground)
  local world = R.newWorld({ground = ground})
  local game = H.newGame({links = true, car = {x = 0.8, y = 50, track = 1.98, world = world,
    surfaceAt = function() return FC.DIRT end}, setup = function(g)
    for _, n in pairs(g.mapNodes) do
      n.radius = 2.5
      for _, edge in pairs(n.links) do edge.lanes = "-+" end
    end
  end})
  FT.install(game, {{id = ID, path = {{0, 600}, {0, 0}}, offset = 1.18, s0 = 600 - S,
    len = 5, wid = 1.97, speed = 0}})
  -- Begin where the two cars are already waiting for each other.
  local accel = game.car.p.accelMax
  game.car.p.accelMax = 0
  H.startOwn(game)
  local start, frame = game.t, game.frame
  local result = {game = game, gap = math.huge}
  local EV = game.venv.require("fearless/evade")
  local other = EV.corners(-1.18, S, 0, -1, 2.5, 2.5, 1.97 / 2)
  while game.t < start + 12 do
    H.step(game)
    local car = game.car
    if H.vown(game).debugState().ev.rec then car.p.accelMax = accel end
    if not result.depart and FC.speed(car) > 0.3 then result.depart = game.t - start end
    local fx, fy = math.cos(car.th), math.sin(car.th)
    local own = EV.corners(car.x - 0.14 * fx, car.y - 0.14 * fy, fx, fy, 2.3, 2.3, 2.23 / 2)
    result.gap = math.min(result.gap, EV.quadGap(own, other))
    if car.y > S + 5 then result.past = game.t - start break end
  end
  local trail = {}
  for _, e in ipairs(H.events(game, "evade")) do
    local a = e.rec
    if a.id == "veh:" .. ID then
      local elapsed = (e.frame - frame) * W.FRAME_DT
      trail[#trail + 1] = string.format("%.2f %s %s %s", elapsed, a.phase, a.reason or "", a.reasons or "")
      if a.phase == "start" then result.start, result.shoulder = elapsed, a.shoulder end
      if a.phase == "reject" then
        result.moved = result.moved or a.reason == "moved"
        result.ground = result.ground or a.reason == "kerb" or a.reason == "height" or a.reason == "step"
      end
    end
  end
  result.trail = table.concat(trail, " | ") .. string.format(" x %.2f y %.2f gap %.2f", game.car.x, game.car.y, result.gap)
  return result
end

T.test("vown standoff: a close stopped oncoming car is passed from rest on a flat dirt shoulder", function()
  local r = run()
  local limit = r.game.venv.require("fearless/evader").DECIDE_HOLD + 2
  T.ok(r.start and r.start <= limit and r.shoulder, r.trail)
  T.ok(r.depart and r.depart <= limit, "started rolling within the hold budget: " .. tostring(r.depart))
  T.ok(r.past and r.gap > 0 and not r.moved, r.trail)
  io.write(string.format("standoff: commit %.2f s, rolling %.2f s, past %.2f s, body gap %.2f m\n",
    r.start, r.depart, r.past, r.gap))
end)

T.test("vown standoff: a shoulder ditch still refuses the sidestep", function()
  local r = run(function(x) return math.abs(x) > 2.5 and -0.5 or 0 end)
  T.ok(not r.start and not r.past and r.ground and r.gap > 0, r.trail)
end)

T.test("vown standoff: a raised shoulder still refuses the sidestep", function()
  local r = run(function(x) return math.abs(x) > 2.5 and 0.18 or 0 end)
  T.ok(not r.start and not r.past and r.ground and r.gap > 0, r.trail)
end)
