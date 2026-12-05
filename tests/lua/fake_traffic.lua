-- Fake traffic for the vehicle VM (docs/v0.4-traffic-plan.md 5, 10.1): other
-- cars on scripted tracks behind mapmgr.getObjects() with the mailbox's
-- fields (api-notes "0.4.0 liikenne": a table id -> {id, active, damage, pos,
-- vel, dirVec, dirVecUp, isParked, ...}, the own car included), and the
-- obj:getObjectInitialLength / Width / CenterPositionXYZ lookups by id.
--
--   FT.install(game, cars, opts) -> F   in game.venv; opts.clock() -> s (default
--                                       game.t), opts.rhd (mapmgr.rules)
--   car = {id, path = {{x, y, z}, ...} (polyline), s0 (m along it, default 0),
--          speed = m/s or function(t), offset (m, right-positive), parked,
--          active (default false: a traffic car has nobody in it), len, wid
--          (nil: the lookups fail), noCenter (no getObjectCenterPositionXYZ),
--          gone (true: not there until FT.respawn brings it in), yaw (rad: the
--          body turned this much from its path's heading, its motion along
--          the path: a long car's body at an angle to the road), vlat (m/s,
--          right-positive: a sideways speed added to vel only; the test moves
--          offset itself)}
--   FT.remove(F, id) / FT.respawn(F, id, s)   the car leaves / jumps to s
--   FT.boxes(F) -> {id = {x, y, z, yaw, hl, hw}}   the cars' bodies now
--   FT.touching(F, box) -> ids               cars whose body overlaps box
--                                            (fearless/traffic overlap; 10.2+)
local W = require("fake_world")

local FT = {}

local sqrt, atan2 = math.sqrt, math.atan2

local function prep(car)
  local S = {0}
  for i = 2, #car.path do
    local a, b = car.path[i - 1], car.path[i]
    S[i] = S[i - 1] + sqrt((b[1] - a[1]) ^ 2 + (b[2] - a[2]) ^ 2)
  end
  car.S = S
end

-- The car's place at s along its path: x, y, z, heading x, y.
local function at(car, s)
  local P, S = car.path, car.S
  local i = 1
  while i < #P - 1 and S[i + 1] < s do i = i + 1 end
  local a, b = P[i], P[i + 1]
  local l = S[i + 1] - S[i]
  local tx, ty = (b[1] - a[1]) / l, (b[2] - a[2]) / l
  local t = (s - S[i]) / l
  local off = car.offset or 0
  return a[1] + (b[1] - a[1]) * t + off * ty, a[2] + (b[2] - a[2]) * t - off * tx,
    (a[3] or 0) + ((b[3] or 0) - (a[3] or 0)) * t, tx, ty
end

local function speedOf(car, t)
  if type(car.speed) == "function" then return car.speed(t) end
  return car.speed or 0
end

-- s at time t: the speed program integrated from the car's last (re)start,
-- incrementally (midpoint steps of at most INTEG_DT, kept in car.integ and
-- restarted when the start moves or t goes back): a piecewise program (a
-- stop and a start, an emergency stop) stays exact to centimetres however
-- long the run.
local INTEG_DT = 0.005
local function sAt(car, t)
  local s0, t0 = car.sBase or car.s0 or 0, car.tBase or 0
  if type(car.speed) ~= "function" then return s0 + (car.speed or 0) * (t - t0) end
  local c = car.integ
  if not c or c.s0 ~= s0 or c.t0 ~= t0 or t < c.t then
    c = {s0 = s0, t0 = t0, t = t0, s = s0}
    car.integ = c
  end
  while c.t < t - 1e-12 do
    local h = math.min(INTEG_DT, t - c.t)
    c.s = c.s + speedOf(car, c.t + h / 2) * h
    c.t = c.t + h
  end
  return c.s
end

local function state(F, car, t)
  local s = sAt(car, t)
  local x, y, z, tx, ty = at(car, s)
  local v = speedOf(car, t)
  -- (bx, by: the body's heading, car.yaw from the motion's)
  local a = car.yaw or 0
  local bx, by = tx * math.cos(a) - ty * math.sin(a), tx * math.sin(a) + ty * math.cos(a)
  return {x = x, y = y, z = z, tx = tx, ty = ty, v = v, bx = bx, by = by}
end

local function getObjects(F)
  local t = F.clock()
  local out = {}
  local g = F.game
  out[W.VEH_ID] = {id = W.VEH_ID, active = true, damage = 0, pos = W.vec3(g.veh.pos), vel = W.vec3(g.veh.vel),
    dirVec = W.vec3(g.veh.dir), dirVecUp = W.vec3(0, 0, 1), isParked = false}
  for _, car in ipairs(F.cars) do
    if not car.gone then
      local p = state(F, car, t)
      local vl = car.vlat or 0
      out[car.id] = {id = car.id, active = car.active == true, damage = 0, pos = W.vec3(p.x, p.y, p.z),
        vel = W.vec3(p.tx * p.v + vl * p.ty, p.ty * p.v - vl * p.tx, 0), dirVec = W.vec3(p.bx, p.by, 0), dirVecUp = W.vec3(0, 0, 1),
        isParked = car.parked == true, states = {}, objectCollisions = {}}
      car.last = p
    end
  end
  F.calls = F.calls + 1
  return out
end

local function byId(F, id)
  for _, car in ipairs(F.cars) do if car.id == id then return car end end
  return nil
end

function FT.install(game, cars, opts)
  opts = opts or {}
  local F = {game = game, cars = cars, calls = 0, clock = opts.clock or function() return game.t end}
  for _, car in ipairs(cars) do prep(car) end
  rawset(game.venv, "mapmgr", {getObjects = function() return getObjects(F) end,
    rules = {rightHandDrive = opts.rhd == true}})
  local o = game.venv.obj
  function o:getObjectInitialLength(id)
    local car = byId(F, id)
    if not car or not car.len then error("no length for " .. tostring(id)) end
    return car.len - 0.3
  end
  function o:getObjectInitialWidth(id)
    local car = byId(F, id)
    if not car or not car.wid then error("no width for " .. tostring(id)) end
    return car.wid
  end
  function o:getObjectCenterPositionXYZ(id)
    local car = byId(F, id)
    if not car or car.noCenter or car.gone then error("no centre for " .. tostring(id)) end
    local p = state(F, car, F.clock())
    return p.x, p.y, p.z
  end
  F.byId = function(id) return byId(F, id) end
  return F
end

function FT.remove(F, id) byId(F, id).gone = true end

function FT.respawn(F, id, s)
  local car = byId(F, id)
  car.gone, car.sBase, car.tBase = false, s, F.clock()
end

function FT.boxes(F)
  local out, t = {}, F.clock()
  for _, car in ipairs(F.cars) do
    if not car.gone then
      local p = state(F, car, t)
      local vl = car.vlat or 0
      out[car.id] = {x = p.x, y = p.y, z = p.z, yaw = atan2(p.by, p.bx), hl = (car.len or 4.5) / 2,
        hw = (car.wid or 1.9) / 2}
    end
  end
  return out
end

function FT.touching(F, box)
  local TR = F.game.venv.require("fearless/traffic")
  local ids = {}
  for id, b in pairs(FT.boxes(F)) do
    if TR.overlap(box, b, 0) then ids[#ids + 1] = id end
  end
  return ids
end

return FT
