-- Tests for the fake car (fake_car.lua): the own driver's tests rely on it
-- behaving like a car in the game, or they prove nothing.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local FC = require("fake_car")
local R = require("fake_rays")

local G = FC.G

local function newCar(opts, mode)
  local game = W.gameLikeGE({car = opts or {}})
  game.controller.setGearboxMode(mode or "arcade")
  return game
end

-- A stub extension writing `cmd` (table or function(game) -> table) in its
-- updateGFX, like the own driver will: FILTER_AI, source "fearless".
local function drive(game, cmd)
  local M = {updateGFX = function()
    local c = type(cmd) == "function" and cmd(game) or cmd
    for k, v in pairs(c) do game.venv.input.event(k, v, "FILTER_AI", nil, nil, nil, "fearless") end
  end}
  rawset(game.venv, "testDriver", M)
  local loaded = E.loadedNames(game.venv)
  loaded[#loaded + 1] = "testDriver"
end

-- Removes the stub driver (W.reloadVehicle reloads extensions from disk).
local function undrive(game)
  local loaded = E.loadedNames(game.venv)
  for i = #loaded, 1, -1 do
    if loaded[i] == "testDriver" then table.remove(loaded, i) end
  end
end

local function forward(game) return (FC.body(game.car)) end

-- Throttle holding forward speed `v` with steering `steer`.
local function hold(v, steer)
  return function(game)
    local err = v - forward(game)
    return {throttle = math.min(math.max(0.05 + 2 * err, 0), 1), brake = 0, steering = steer or 0, parkingbrake = 0}
  end
end

local function seconds(game, s) S.runUntil(game, function(g) return g.t >= s - 1e-9 end, 100000) end

-- Steps until the car first stops; returns the distance travelled.
local function stopDistance(game, maxSeconds)
  local x0, y0 = game.car.x, game.car.y
  S.runUntil(game, function(g) return FC.speed(g.car) < 0.05 end, math.floor(maxSeconds * 60))
  return math.sqrt((game.car.x - x0) ^ 2 + (game.car.y - y0) ^ 2)
end

local function kinematicCurvature(car, steer, u)
  local p = car.p
  return math.tan(steer * p.maxWheelAngle) / (p.wheelbase * (1 + p.understeerK * u * u))
end

T.test("fake car: a FILTER_AI write moves the car only in the next frame", function()
  local game = newCar({}, "arcade")
  drive(game, {throttle = 1, brake = 0, steering = 0, parkingbrake = 0})
  S.step(game)
  T.eq(game.electrics.values.throttle, 0, "throttle after the write frame")
  T.eq(FC.speed(game.car), 0, "speed after the write frame")
  T.eq(game.venv.input.state.throttle.source, "fearless", "input.state source")
  S.step(game)
  T.eq(game.electrics.values.throttle, 1, "throttle one frame later")
  T.ok(forward(game) > 0, "the car moves one frame later")
end)

T.test("fake car: steering right turns clockwise and the yaw rate is positive", function()
  local game = newCar({speed = 10})
  drive(game, hold(10, 0.2))
  local th0 = game.car.th
  seconds(game, 2)
  T.ok(game.car.x > 3, "moved east from a north heading: " .. game.car.x)
  T.ok(game.car.th < th0, "heading turned clockwise")
  T.ok(game.venv.obj:getYawAngularVelocity() > 0.1, "getYawAngularVelocity > 0 turning right")
  T.near(game.venv.obj:getYawAngularVelocity(), game.car.r, 1e-12, "yaw rate is the car's r")
end)

T.test("fake car: curvature follows the kinematic bicycle with understeer", function()
  local game = newCar({speed = 5})
  drive(game, hold(5, 0.3))
  seconds(game, 4)
  local u = forward(game)
  T.near(u, 5, 0.1, "held speed")
  T.near(game.car.r / u, kinematicCurvature(game.car, 0.3, u), 0.002, "curvature at 5 m/s")

  local fast = newCar({speed = 20})
  drive(fast, hold(20, 0.05))
  seconds(fast, 4)
  local uf = forward(fast)
  T.near(uf, 20, 0.2, "held speed")
  local expected = kinematicCurvature(fast.car, 0.05, uf)
  T.near(fast.car.r / uf / expected, 1, 0.03, "curvature at 20 m/s")
  local p = fast.car.p
  T.ok(1 + p.understeerK * uf * uf > 1.5, "understeer is significant at 20 m/s")
end)

T.test("fake car: lateral acceleration saturates at the friction circle (plow)", function()
  for _, case in ipairs({{surface = FC.ASPHALT, mu = 1.0}, {surface = FC.ICE, mu = 0.2}}) do
    local game = newCar({speed = 25, surfaceAt = function() return case.surface end})
    drive(game, {throttle = 0, brake = 0, steering = 1, parkingbrake = 0})
    local peak, maxBeta = 0, 0
    for _ = 1, 120 do
      S.step(game)
      peak = math.max(peak, math.abs(game.car.ay))
      maxBeta = math.max(maxBeta, math.abs(FC.sideslip(game.car)))
    end
    T.ok(peak <= case.mu * G * 1.02, "lateral accel within mu*g: " .. peak)
    T.ok(peak >= case.mu * G * 0.9, "and uses the grip: " .. peak)
    local u = forward(game)
    T.ok(game.car.r / u < kinematicCurvature(game.car, 1, u) * 0.6, "the car plows wide")
    T.ok(maxBeta < math.rad(5), "no spin in a plow: " .. math.deg(maxBeta))
  end
end)

T.test("fake car: wheel angle from the nodes gives the steering gain at a standstill", function()
  local game = newCar({}, "realistic")
  drive(game, {throttle = 0, brake = 0, steering = 0.4, parkingbrake = 0})
  seconds(game, 1)
  local obj, wheels = game.venv.obj, game.venv.wheels.wheels
  local dmax = game.car.p.maxWheelAngle
  T.near(game.electrics.values.steering_input, 0.4, 1e-9, "settled steering input")
  -- esc.lua:262-268: acos of (node1, node2), folded above pi/2.
  for i = 0, 1 do
    local a = math.acos(obj:nodeVecPlanarCosRightForward(wheels[i].node1, wheels[i].node2))
    if a > math.pi / 2 then a = math.pi - a end
    T.near(a, 0.4 * dmax, 1e-4, wheels[i].name .. " wheel angle")
  end
  T.near(math.acos(obj:nodeVecPlanarCosRightForward(wheels[3].node1, wheels[3].node2)), 0, 1e-6, "rear wheel")
  local L = game.car.p.wheelbase
  local g0 = math.tan(0.4 * dmax) / (0.4 * L)
  T.near(g0, math.tan(0.4 * dmax) / (0.4 * 2.8), 1e-12, "G0 from the measured angle")
  -- Wheelbase from the wheel nodes (ai.lua:370): front minus rear along dir.
  local dir = obj:getDirectionVector()
  local front = obj:getNodePosition(wheels[0].node1):dot(dir)
  local rear = obj:getNodePosition(wheels[2].node1):dot(dir)
  T.near(front - rear, L, 1e-9, "wheelbase from the nodes")
  T.eq(game.venv.v.data.input.steeringWheelLock, W.STEERING_LOCK, "steering wheel lock")
  T.eq(FC.speed(game.car), 0, "steering at a standstill does not move the car")
end)

T.test("fake car: the wheel angle lags the FILTER_AI rate limit", function()
  local game = newCar({}, "realistic")
  drive(game, {throttle = 0, brake = 0, steering = 1, parkingbrake = 0})
  S.steps(game, 2)
  local input = game.electrics.values.steering_input
  T.ok(input > 0 and input < 0.1, "rate-limited input: " .. input)
  T.ok(game.car.delta < input * game.car.p.maxWheelAngle, "wheel behind the input")
  seconds(game, 1)
  T.near(game.car.delta, game.car.p.maxWheelAngle, 1e-3, "full lock reached")
end)

T.test("fake car: ABS braking keeps the wheels turning and the steering working", function()
  local game = newCar({speed = 25}, "realistic")
  drive(game, {throttle = 0, brake = 1, steering = 0.05, parkingbrake = 0})
  S.steps(game, 30)
  local wheels = game.venv.wheels.wheels
  T.eq(game.electrics.values.hasABS, true, "hasABS")
  T.eq(game.electrics.values.absActive, true, "absActive")
  T.ok(wheels[0].absActive and wheels[0].wheelSpeed > 5, "front wheel turns under ABS")
  T.ok(game.car.r > 0.02, "still steers: " .. game.car.r)
  T.ok(stopDistance(game, 10) < 30, "stops while steering")
  local straight = newCar({speed = 25}, "realistic")
  drive(straight, {throttle = 0, brake = 1, steering = 0, parkingbrake = 0})
  local ds = stopDistance(straight, 10)
  local p = straight.car.p
  local ideal = 25 * 25 / (2 * (p.absGrip * G + p.rolling))
  T.ok(ds > ideal * 0.97 and ds < ideal * 1.1, "ABS stopping distance " .. ds .. " vs " .. ideal)
end)

T.test("fake car: braking without ABS locks the wheels and loses the steering", function()
  local game = newCar({speed = 25, abs = false}, "realistic")
  drive(game, {throttle = 0, brake = 1, steering = 0.1, parkingbrake = 0})
  S.steps(game, 30)
  local wheels = game.venv.wheels.wheels
  T.eq(game.electrics.values.hasABS, false, "hasABS")
  T.ok(game.car.front.locked and game.car.rear.locked, "both axles locked")
  T.eq(wheels[0].wheelSpeed, 0, "front wheel stopped")
  T.near(wheels[0].lastSlip, forward(game), 1e-9, "slip velocity = speed")
  T.ok(math.abs(game.car.r) < 0.01, "no steering with locked fronts: " .. game.car.r)

  local locked = newCar({speed = 25, abs = false}, "realistic")
  drive(locked, {throttle = 0, brake = 1, steering = 0, parkingbrake = 0})
  local abs = newCar({speed = 25}, "realistic")
  drive(abs, {throttle = 0, brake = 1, steering = 0, parkingbrake = 0})
  local dLocked, dAbs = stopDistance(locked, 10), stopDistance(abs, 10)
  T.ok(dLocked > dAbs * 1.1, "locked wheels stop later: " .. dLocked .. " vs " .. dAbs)

  local light = newCar({speed = 25, abs = false}, "realistic")
  drive(light, {throttle = 0, brake = 0.3, steering = 0, parkingbrake = 0})
  S.steps(light, 60)
  T.ok(not light.car.front.locked and light.venv.wheels.wheels[0].wheelSpeed > 15, "30 % brake rolls")
end)

T.test("fake car: arcade selects reverse with the brake held at a standstill", function()
  local game = newCar({}, "arcade")
  drive(game, {throttle = 0, brake = 0.5, steering = 0, parkingbrake = 0})
  S.steps(game, 12)
  T.eq(game.car.gear, -1, "reverse selected")
  T.eq(game.electrics.values.gear, "R", "electrics gear")
  seconds(game, 2)
  T.ok(forward(game) < -0.5, "the brake pedal drives backwards: " .. forward(game))
  T.ok(game.car.arcadeSwitched, "pedals swapped")

  local real = newCar({}, "realistic")
  drive(real, {throttle = 0, brake = 0.5, steering = 0, parkingbrake = 0})
  seconds(real, 2)
  T.eq(real.car.gear, 1, "realistic stays in gear")
  T.eq(FC.speed(real.car), 0, "realistic stays put")
end)

T.test("fake car: arcade reverse also triggers on locked wheels sliding under 2 m/s", function()
  local game = newCar({speed = 3, abs = false, surfaceAt = function() return FC.ICE end}, "arcade")
  drive(game, {throttle = 0, brake = 1, steering = 0, parkingbrake = 0})
  local movingInReverse = false
  S.runUntil(game, function(g)
    if g.car.gear == -1 and FC.speed(g.car) > 0.3 and forward(g) > 0 then movingInReverse = true end
    return movingInReverse or FC.speed(g.car) < 0.01
  end, 600)
  T.ok(movingInReverse, "reverse selected while still sliding forward")
end)

T.test("fake car: arcade auto brake and the parking brake hold the car out of reverse", function()
  local game = newCar({}, "arcade")
  drive(game, {throttle = 0, brake = 0, steering = 0, parkingbrake = 1})
  seconds(game, 3)
  T.eq(game.electrics.values.brake, game.car.p.arcadeAutoBrake, "auto brake below |AV| 5")
  T.eq(game.car.gear, 1, "no reverse without the brake pedal")
  T.eq(FC.speed(game.car), 0, "the car stays put")
  T.ok(math.abs(game.electrics.values.smoothShiftLogicAV) < 3, "the AI's AV gate (ai.lua:5171) is closed")

  local real = newCar({}, "realistic")
  drive(real, {throttle = 0, brake = 0, steering = 0, parkingbrake = 0})
  S.steps(real, 5)
  T.eq(real.electrics.values.brake, 0, "no auto brake in realistic")
end)

T.test("fake car: smoothShiftLogicAV follows the driven wheels", function()
  local game = newCar({speed = 10}, "arcade")
  drive(game, hold(10, 0))
  S.step(game)
  local first = game.electrics.values.smoothShiftLogicAV
  seconds(game, 3)
  local p = game.car.p
  local target = game.venv.wheels.wheels[2].wheelSpeed / p.wheelRadius * p.finalDrive
  T.ok(first > 0 and first < target * 0.2, "smoothed from 0: " .. first)
  T.near(game.electrics.values.smoothShiftLogicAV / target, 1, 0.01, "settles at wheel AV * final drive")
  T.ok(target > 100, "AV units: " .. target)
end)

T.test("fake car: surface friction, contact material and braking on ice", function()
  local surface = function(x, y) return y > 20 and FC.ICE or FC.ASPHALT end
  local game = newCar({speed = 15, surfaceAt = surface}, "realistic")
  drive(game, hold(15, 0))
  local obj, wheels = game.venv.obj, game.venv.wheels.wheels
  S.step(game)
  T.near(obj:getStaticFrictionCoef(), 1.0, 1e-12, "asphalt")
  T.eq(game.venv.particles.getMaterialsParticlesTable()[wheels[0].contactMaterialID1].name, "ASPHALT", "material")
  seconds(game, 2)
  T.near(obj:getStaticFrictionCoef(), 0.2, 1e-12, "ice")
  T.eq(game.venv.particles.getMaterialsParticlesTable()[wheels[1].contactMaterialID2].name, "ICE", "material")
  local ice = newCar({speed = 15, surfaceAt = function() return FC.ICE end}, "realistic")
  drive(ice, {throttle = 0, brake = 1, steering = 0, parkingbrake = 0})
  local peak = 0
  for _ = 1, 60 do S.step(ice) peak = math.max(peak, -ice.car.ax) end
  T.ok(peak <= 0.2 * G * 1.05 and peak > 0.2 * G * 0.7, "braking decel on ice: " .. peak)
  T.ok(stopDistance(ice, 20) > 30, "long stop on ice")
end)

T.test("fake car: driven wheels spin above their grip", function()
  local game = newCar({surfaceAt = function() return FC.ICE end}, "arcade")
  drive(game, {throttle = 1, brake = 0, steering = 0, parkingbrake = 0})
  local peak = 0
  for _ = 1, 60 do S.step(game) peak = math.max(peak, game.car.ax) end
  local wheels = game.venv.wheels.wheels
  T.ok(wheels[2].wheelSpeed > forward(game) + 1, "rear wheels spin")
  T.ok(wheels[2].lastSlip > 1, "slip velocity")
  T.ok(wheels[0].lastSlip < 0.1, "front wheels roll")
  T.ok(peak <= 0.2 * G * 0.45 * 1.2, "traction limited to the rear axle's grip: " .. peak)
end)

-- docs/v0.3.4-topspeed-plan.md 5: the fast car's reference top speed (full
-- throttle on a straight, until the acceleration falls under 0.05 m/s^2).
T.test("fake car: FC.FAST tops out at ~115 m/s on flat asphalt", function()
  local game = newCar(FC.FAST, "arcade")
  drive(game, {throttle = 1, brake = 0, steering = 0, parkingbrake = 0})
  local prev, t0 = 0, 0
  S.runUntil(game, function(g)
    if g.t - t0 < 1 then return false end
    local v = forward(g)
    local a = (v - prev) / (g.t - t0)
    prev, t0 = v, g.t
    return a < 0.05
  end, 60 * 400)
  local top = forward(game)
  -- measured 114.6 m/s after 86 s and 7.9 km (the asymptote: 115.4 m/s)
  print(string.format("fake car: FC.FAST reference top speed %.2f m/s after %.0f s, %.0f m", top, game.t,
    game.car.y))
  T.ok(top >= 112 and top <= 118, "reference top speed 112-118 m/s: " .. top)
  T.ok(math.abs(game.car.x) < 1, "straight: " .. game.car.x)
end)

T.test("fake car: variable frame time 24-68 fps keeps the path", function()
  local gen = FC.frameDts(7)
  local lo, hi = math.huge, 0
  for _ = 1, 2000 do
    local dt = gen()
    lo, hi = math.min(lo, dt), math.max(hi, dt)
  end
  T.ok(lo >= 1 / 68 - 1e-12 and hi <= 1 / 24 + 1e-12, "within 24-68 fps")
  T.ok(lo < 1 / 55 and hi > 1 / 30, "and actually varies: " .. 1 / hi .. "-" .. 1 / lo)

  local function maneuver(g)
    return {throttle = g.t < 3 and 1 or 0.3, brake = 0, steering = g.t > 1.5 and 0.15 or 0, parkingbrake = 0}
  end
  local steady = newCar({}, "arcade")
  drive(steady, maneuver)
  local track = {}
  S.runUntil(steady, function(g)
    track[#track + 1] = {t = g.t, x = g.car.x, y = g.car.y, v = FC.speed(g.car)}
    return g.t >= 6.2
  end, 1000)
  local jitter = newCar({}, "arcade")
  jitter.frameDt = FC.frameDts(11)
  drive(jitter, maneuver)
  seconds(jitter, 6)
  local t = jitter.t
  local a, b
  for i = 2, #track do
    if track[i].t >= t then a, b = track[i - 1], track[i] break end
  end
  local k = (t - a.t) / (b.t - a.t)
  local x, y, v = a.x + (b.x - a.x) * k, a.y + (b.y - a.y) * k, a.v + (b.v - a.v) * k
  local miss = math.sqrt((jitter.car.x - x) ^ 2 + (jitter.car.y - y) ^ 2)
  T.ok(miss < 1.0, "position within 1 m of the 60 fps run: " .. miss)
  T.near(FC.speed(jitter.car), v, 0.3, "speed")
end)

T.test("fake car: grade from the ground and castRayStatic along the road", function()
  local world = R.newWorld({ground = function(x, y) return 0.05 * y end})
  R.addPole(world, {x = 0, y = 30, r = 0.125, z0 = 0, z1 = 5})
  local game = newCar({speed = 5, world = world}, "realistic")
  drive(game, {throttle = 0, brake = 0, steering = 0, parkingbrake = 0})
  local obj = game.venv.obj
  S.step(game)
  local pos, dir, up = obj:getPosition(), obj:getDirectionVector(), obj:getDirectionVectorUp()
  T.near(pos.z, 0.05 * pos.y, 1e-9, "on the ground")
  T.near(dir.z, 0.05 / math.sqrt(1.0025), 1e-6, "direction follows the slope")
  T.near(dir:dot(up), 0, 1e-9, "up is normal to the direction")
  local origin = pos + up * 0.5
  local hit = obj:castRayStatic(origin, dir, 100)
  T.near(hit, (30 - 0.125 - origin.y) / dir.y, 1e-3, "the pole along the road")
  local decel = -game.car.ax
  T.near(decel, G * 0.05 / math.sqrt(1.0025) + game.car.p.rolling, 0.05, "uphill decel")
  seconds(game, 12)
  T.ok(forward(game) < -0.2, "rolls back without brakes: " .. forward(game))
end)

T.test("fake car: a handbrake in a turn or a kick spins the car past 25 degrees", function()
  local game = newCar({speed = 20}, "realistic")
  drive(game, function(g)
    return {throttle = 0, brake = 0, steering = 0.15, parkingbrake = g.t > 1 and 1 or 0}
  end)
  local maxBeta = 0
  S.runUntil(game, function(g)
    maxBeta = math.max(maxBeta, math.abs(FC.sideslip(g.car)))
    return g.t > 3
  end, 1000)
  T.ok(game.car.rear.locked, "rear locked by the parking brake")
  T.ok(maxBeta > math.rad(25), "sideslip " .. math.deg(maxBeta))

  local straight = newCar({speed = 20}, "realistic")
  drive(straight, {throttle = 0, brake = 0, steering = 0, parkingbrake = 1})
  local beta = 0
  for _ = 1, 120 do S.step(straight) beta = math.max(beta, math.abs(FC.sideslip(straight.car))) end
  T.ok(beta < math.rad(1), "no spin from a straight handbrake")

  local kicked = newCar({speed = 20}, "realistic")
  drive(kicked, hold(20, 0))
  S.steps(kicked, 10)
  FC.kick(kicked.car, 1.5, 0.8)
  local kb = 0
  for _ = 1, 90 do S.step(kicked) kb = math.max(kb, math.abs(FC.sideslip(kicked.car))) end
  T.ok(kb > math.rad(25), "kick sideslip " .. math.deg(kb))
end)

T.test("fake car: reset stops the car where it is; reload keeps the car", function()
  local game = newCar({speed = 15}, "arcade")
  drive(game, hold(15, 0.1))
  seconds(game, 1)
  local x, y = game.car.x, game.car.y
  W.resetVehicle(game)
  T.eq(FC.speed(game.car), 0, "stopped")
  T.eq(game.car.r, 0, "no yaw")
  T.eq(game.car.x, x, "same x")
  T.eq(game.car.y, y, "same y")
  T.deepEq(game.veh.vel, {0, 0, 0}, "obj velocity")

  undrive(game)
  W.reloadVehicle(game)
  drive(game, hold(10, 0))
  seconds(game, 4)
  T.ok(forward(game) > 8, "drives after a reload: " .. forward(game))
  T.ok(game.venv.obj:getYawAngularVelocity() ~= nil, "car APIs in the new VM")
  T.eq(game.car.electrics, game.venv.electrics, "physics reads the new electrics")
end)
