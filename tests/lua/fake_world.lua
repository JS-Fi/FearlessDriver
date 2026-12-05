-- Stub game environments for the offline tests.
-- Every stub follows docs/api-notes.md: only APIs documented there exist,
-- and APIs marked unverified are left out so the mod's fallbacks run.
-- `game` holds everything the tests inspect afterwards.
local ffi = require("ffi")
local json = require("json")
local E = require("env")
local FI = require("fake_input")
local FA = require("fake_ai")
local FC = require("fake_car")
local R = require("fake_rays")

local W = {}

W.FRAME_DT = 1 / 60
W.VEH_ID = 101
W.OTHER_ID = 102
W.WALL_T0 = 1700000000 -- socket.gettime() base (wall clock)
W.USER_PATH = "/home/player/.local/share/BeamNG/BeamNG.drive/current/"
-- Steering lock (jbeam half range, degrees): electrics.steering is
-- -steering_input * lock (bx measured in game: -550 deg per unit).
W.STEERING_LOCK = 550
W.SPAWN_GEARBOX = "realistic"
-- Opt-in kinematics (game.physics = true), m/s^2 at full input.
W.PHYS = {accel = 4, brake = 8, parkingbrake = 5, rolling = 0.2}

-- vec3 is cdata in the game (indexing a missing field raises there too).
ffi.cdef("typedef struct { double x, y, z; } fearless_test_vec3;")
local Vec3
-- Methods as in lua/common/mathlib.lua (0.40.6): length/len, squaredLength,
-- dot, cross, distance, normalized (a zero vector stays zero), vec * number.
local vec3Methods = {
  length = function(v) return math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z) end,
  squaredLength = function(v) return v.x * v.x + v.y * v.y + v.z * v.z end,
  dot = function(a, b) return a.x * b.x + a.y * b.y + a.z * b.z end,
  cross = function(a, b) return Vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x) end,
  distance = function(a, b)
    local dx, dy, dz = a.x - b.x, a.y - b.y, a.z - b.z
    return math.sqrt(dx * dx + dy * dy + dz * dz)
  end,
}
vec3Methods.len = vec3Methods.length
vec3Methods.normalized = function(v)
  local l = vec3Methods.length(v)
  if l < 1e-30 then return Vec3(0, 0, 0) end
  return Vec3(v.x / l, v.y / l, v.z / l)
end
Vec3 = ffi.metatype("fearless_test_vec3", {
  __index = vec3Methods,
  __add = function(a, b) return Vec3(a.x + b.x, a.y + b.y, a.z + b.z) end,
  __sub = function(a, b) return Vec3(a.x - b.x, a.y - b.y, a.z - b.z) end,
  __unm = function(a) return Vec3(-a.x, -a.y, -a.z) end,
  __mul = function(a, b)
    if type(a) == "number" then a, b = b, a end
    assert(type(b) == "number", "fake vec3 only supports vec3 * number")
    return Vec3(a.x * b, a.y * b, a.z * b)
  end,
  __tostring = function(v) return string.format("vec3(%g, %g, %g)", v.x, v.y, v.z) end,
})

function W.vec3(x, y, z)
  if type(x) == "table" then x, y, z = x[1], x[2], x[3] end
  return Vec3(x or 0, y or 0, z or 0)
end

local function newGame()
  return {
    t = 0, frame = 0, files = {}, logs = {}, screen = {},
    vehQueue = {}, geQueue = {}, manual = {},
    sockets = {}, opened = 0, brainLog = {}, brainMsgs = {}, brainFrames = {}, brainInbox = {}, brainSeq = 0,
    -- brain.v: protocol version the scripted brain puts in its replies.
    brain = {mode = "ok", v = 0}, inputLog = {}, injecting = false, findFilesCalls = {},
    -- rpyMode: "numbers3" (forum example: roll, pitch, yaw) or "vec3".
    rpyMode = "numbers3",
    -- Player vehicle physics: at the origin, facing +Y (north), stopped.
    veh = {pos = {0, 0, 0}, vel = {0, 0, 0}, dir = {0, 1, 0}, up = {0, 0, 1}},
    -- Vehicle model knobs (see fake_input.lua / fake_ai.lua).
    steeringLock = W.STEERING_LOCK,
    steeringAutocenter = true,   -- the customer's setting: keyboard steering holds at standstill
    spawnGearboxMode = W.SPAWN_GEARBOX,
    gearboxCalls = {}, vehicleReloads = 0, vehicleResets = 0,
    aiLog = {driveUsingPath = {}, setStopPoint = {}, setMode = {}, modeChanges = {}, routes = {},
      routeDone = {}, routeErrors = {}},
  }
end

local function logFn(game)
  return function(level, origin, msg)
    game.logs[#game.logs + 1] = {level = level, origin = origin, msg = msg}
  end
end

-- Bare GE env: only log, JSON and file writes ---------------------------------

local function fileStubs(game)
  return {
    log = logFn(game),
    jsonEncode = json.encode,
    jsonDecode = json.decode,
    writeFile = function(path, s)
      assert(type(s) == "string", "writeFile expects a string")
      game.files[path] = s
      return true
    end,
    jsonWriteFile = function(path, tbl, pretty)
      game.files[path] = json.encode(tbl) -- strict: raises on NaN/cdata/functions
      return true
    end,
  }
end

function W.bareGE()
  local game = newGame()
  game.genv = E.newEnv(fileStubs(game))
  return game
end

-- Scripted brain (answers like brain/ v0.1, one frame later) -------------------

-- Replies go to the inbox of the socket that sent the datagram (like the
-- brain answering the source address), so two sockets never
-- read each other's replies. game.brainInbox is the inbox of the first socket.
local function brainReply(game, fields, s)
  game.brainSeq = game.brainSeq + 1
  fields.v, fields.seq = game.brain.v, game.brainSeq
  s.inbox[#s.inbox + 1] = {frame = game.frame + 1, data = json.encode(fields)}
end

-- `event` and `bye` get no answer (like brain/).
local function brainReceive(game, data, s)
  assert(#data <= 16384, "datagram over the protocol hard limit")
  local msg = json.decode(data) -- strict decode: the brain must get valid JSON
  game.brainLog[#game.brainLog + 1] = msg.type
  game.brainMsgs[#game.brainMsgs + 1] = msg
  game.brainFrames[#game.brainMsgs] = game.frame
  s.msgs[#s.msgs + 1] = msg
  local mode = game.brain.mode
  if mode == "silent" then return end
  if msg.type == "hello" then
    brainReply(game, {type = "hello_ack", session = msg.session, ok = mode ~= "reject",
      error = mode == "reject" and "version mismatch" or nil, brain_version = "0.1.0", rate_hz = 20}, s)
  elseif msg.type == "ping" then
    brainReply(game, {type = "pong", session = msg.session, ping_seq = msg.seq, t0 = msg.t0, t_brain = 5}, s)
  elseif msg.type == "state" then
    brainReply(game, {type = "cmd", session = msg.session, state_seq = msg.seq, mode = "echo",
      steer = 0, throttle = 0, brake = 0, debug = {}}, s)
  end
end

-- Fake LuaSocket (GE) ----------------------------------------------------------

local function newUdp(game)
  -- s.inbox: replies for this socket; s.msgs: what this socket sent.
  local s = {closed = false, peer = nil, inbox = {}, msgs = {}}
  if #game.sockets == 0 then s.inbox = game.brainInbox end
  local udp = {}
  function udp:setsockname(host, port) s.bound = {host, port} return 1 end
  function udp:setpeername(host, port)
    s.peer = {host, port}
    return 1
  end
  function udp:settimeout(t) s.timeout = t return 1 end
  function udp:send(data)
    if s.closed then return nil, "closed" end
    if not s.peer then return nil, "not connected" end
    -- Connected UDP on Linux: ICMP port unreachable fails later calls.
    if game.brain.mode == "refused" and s.sent then return nil, "connection refused" end
    s.sent = true
    brainReceive(game, data, s)
    return #data
  end
  function udp:receive()
    if s.closed then return nil, "closed" end
    if game.brain.mode == "refused" then return nil, "connection refused" end
    local inbox = s.inbox
    if inbox[1] and inbox[1].frame <= game.frame then
      return table.remove(inbox, 1).data
    end
    return nil, "timeout"
  end
  function udp:close() s.closed = true return 1 end
  game.sockets[#game.sockets + 1] = s
  return udp
end

local function fakeSocket(game)
  return {
    gettime = function() return W.WALL_T0 + game.t end,
    udp = function()
      game.opened = game.opened + 1
      return newUdp(game)
    end,
  }
end

-- GE-side world -----------------------------------------------------------------

local function geVehicle(game)
  local v = {JBeam = "etk800", partConfig = "vehicles/etk800/854t_A.pc"}
  function v:getID() return W.VEH_ID end
  function v:getJBeamFilename() return "etk800" end
  function v:getPosition() return W.vec3(game.veh.pos) end
  function v:getDirectionVector() return W.vec3(game.veh.dir) end
  function v:getDirectionVectorUp() return W.vec3(game.veh.up or {0, 0, 1}) end
  function v:getVelocity() return W.vec3(game.veh.vel) end
  function v:getActive() return true end
  function v:queueLuaCommand(code)
    assert(type(code) == "string", "queueLuaCommand expects a string")
    game.vehQueue[#game.vehQueue + 1] = code
  end
  return v
end

local function fakeMap(game)
  -- game.mapNodes is shared with the vehicle-side fake AI (waypoint checks).
  local edgeAB = {drivability = 1, oneWay = false, lanes = "-+", speedLimit = 13.9,
    inNode = "a", outNode = "b", inPos = W.vec3(0, 0, 0), outPos = W.vec3(0, 50, 0)}
  local edgeBC = {drivability = 0.8, oneWay = true, lanes = "+", inNode = "b", outNode = "c"}
  local nodes = {
    a = {pos = W.vec3(0, 0, 0), radius = 3.5, links = {b = edgeAB}},
    b = {pos = W.vec3(0, 50, 0), radius = 3.5, links = {a = edgeAB, c = edgeBC}},
    c = {pos = W.vec3(-20, 80, 0), radius = 3, links = {b = edgeBC}},
  }
  game.mapNodes = nodes
  return {
    getMap = function() return {nodes = game.mapNodes} end,
    findClosestRoad = function(pos)
      assert(type(pos) == "cdata", "findClosestRoad expects a vec3")
      return "a", "b"
    end,
    findBestRoad = function(pos, dir) return W.findBestRoad(game, pos, dir) end,
    getPointToPointPath = function(a, b, cut, dirMult) return W.pointToPointPath(game, a, b, dirMult) end,
    objects = {
      [W.VEH_ID] = {pos = W.vec3(0, 0, 0), vel = W.vec3(0, 0, 0), dirVec = W.vec3(0, 1, 0), damage = 0},
      [W.OTHER_ID] = {pos = W.vec3(-3, 40, 0), vel = W.vec3(0, -10, 0), dirVec = W.vec3(0, -1, 0), damage = 0},
    },
  }
end

-- core_groundMarkers: the GPS route (W.setGpsRoute / W.clearGpsRoute).
local function fakeGroundMarkers()
  local gm = {endWP = {"c"}}
  gm.routePlanner = {path = {
    {pos = W.vec3(0, 0, 0), wp = nil, distToTarget = 500, fixed = false},
    {pos = W.vec3(0, 10, 0), wp = "a", distToTarget = 490},
    {pos = W.vec3(-5, 20, 0), wp = "b", distToTarget = 479},
  }}
  function gm.currentlyHasTarget() return gm.routePlanner.path[1] ~= nil end
  function gm.getPathLength()
    local first = gm.routePlanner.path[1]
    return first and first.distToTarget or 0
  end
  return gm
end

local function fakeFS(game)
  local fs = {}
  function fs:getUserPath() return W.USER_PATH end
  function fs:fileExists(path) return game.files[path] ~= nil end
  function fs:directoryCreate(path) return true end
  -- 0 = success, like the game's FS:renameFile.
  function fs:renameFile(from, to)
    if game.files[from] == nil then return -1 end
    game.files[to], game.files[from] = game.files[from], nil
    return 0
  end
  -- Only (path, pattern) is documented; extra args are accepted and ignored
  -- (but logged so tests can check what the mod asked for).
  function fs:findFiles(path, pattern, ...)
    game.findFilesCalls[#game.findFilesCalls + 1] = {path = path, pattern = pattern, n = select("#", ...), ...}
    if path == "/lua/" then return {"/lua/ge/extensions/beamngEarth/core.lua"} end
    return {}
  end
  return fs
end

-- game.playerVeh is the vehicle the player drives (W.switchPlayer changes it);
-- lookups by id still find every spawned vehicle.
local function byId(game, id)
  if id == W.VEH_ID then return game.gveh end
  if game.otherVeh and id == W.OTHER_ID then return game.otherVeh end
  for _, v in ipairs(game.extraVehs or {}) do
    if v:getID() == id then return v end
  end
  return nil
end

-- Every vehicle in the scene (getAllVehicles / be:getObject order): the
-- player's car, the switched-to car, then W.addVehicle's.
local function allVehicles(game, veh)
  local out = {veh}
  if game.otherVeh then out[#out + 1] = game.otherVeh end
  for _, v in ipairs(game.extraVehs or {}) do out[#out + 1] = v end
  return out
end

local function fakeBe(game, veh)
  local be = {}
  function be:getPlayerVehicle(i) return game.playerVeh end
  function be:getPlayerVehicleID(i) return game.playerVeh:getID() end
  function be:getObjectByID(id) return byId(game, id) end
  function be:getObjectCount() return #allVehicles(game, veh) end
  function be:getObject(i) return allVehicles(game, veh)[i + 1] end
  return be
end

-- GE io.open (gameplay/rally/vehicleCapture.lua writes JSONL with "a").
-- Files live in game.files (shared with writeFile); every open is logged in
-- game.ioOpens. game.ioFail = true makes every open fail like the game's
-- (nil, message). game.ioWriteFail = true makes file:write return
-- (nil, message) without writing; game.ioCloseFail = true makes file:close
-- return (nil, message) and drops what that handle wrote (failed flush).
-- Each write advances the fake os.clockhp by game.ioWriteCost seconds
-- (default 0), so write timings can be tested.
local function fakeIo(game)
  game.ioOpens, game.clockOffset = {}, 0
  local io = {}
  function io.open(path, mode)
    assert(type(path) == "string", "io.open expects a path string")
    mode = mode or "r"
    game.ioOpens[#game.ioOpens + 1] = {path = path, mode = mode}
    if game.ioFail then return nil, path .. ": Permission denied" end
    local kind = mode:sub(1, 1)
    local closed = false
    local f = {}
    local before = game.files[path]
    function f:close()
      closed = true
      if game.ioCloseFail and kind ~= "r" then
        game.files[path] = before
        return nil, path .. ": No space left on device"
      end
      return true
    end
    if kind == "r" then
      local data = game.files[path]
      if data == nil then return nil, path .. ": No such file or directory" end
      function f:read() assert(not closed, "read on a closed file") local d = data data = nil return d end
      return f
    end
    assert(kind == "w" or kind == "a", "fake io.open: unsupported mode " .. mode)
    if kind == "w" or game.files[path] == nil then game.files[path] = "" end
    function f:write(...)
      assert(not closed, "write on a closed file")
      if game.ioWriteFail then return nil, path .. ": No space left on device" end
      if game.ioWritePartial then
        -- The first n bytes reach the file, then the write fails (disk full).
        local parts = {}
        for i = 1, select("#", ...) do parts[i] = tostring((select(i, ...))) end
        game.files[path] = game.files[path] .. table.concat(parts):sub(1, game.ioWritePartial)
        return nil, path .. ": No space left on device"
      end
      for i = 1, select("#", ...) do
        local s = select(i, ...)
        assert(type(s) == "string" or type(s) == "number", "file:write expects strings")
        game.files[path] = game.files[path] .. tostring(s)
      end
      game.clockOffset = game.clockOffset + (game.ioWriteCost or 0)
      return self
    end
    function f:flush() return self end
    return f
  end
  return io
end

-- GE os with os.clockhp (seconds, high resolution; game.t + write costs).
local function fakeOs(game)
  local o = {}
  for k, v in pairs(os) do o[k] = v end
  o.clockhp = function() return game.t + (game.clockOffset or 0) end
  return o
end

local function gameLikeGEStubs(game, veh)
  local s = fileStubs(game)
  s.io = fakeIo(game)
  s.os = fakeOs(game)
  s.ui_message = function(msg, ttl, category) game.screen[#game.screen + 1] = msg end
  s.readFile = function(path) return game.files[path] end
  s.jsonReadFile = function(path)
    local data = game.files[path]
    if data == nil then return nil end
    return json.decode(data)
  end
  s.FS = fakeFS(game)
  s.be = fakeBe(game, veh)
  s.getPlayerVehicle = function(i) return game.playerVeh end
  s.getAllVehicles = function() return allVehicles(game, veh) end
  -- The profiler's return (docs/briefs/task-9.3-design.md 5): quatFromDir
  -- keeps its arguments, safeTeleport is W.teleport; castRayStatic casts in
  -- the fake car's world (or game.rayWorld; none = no hit).
  s.quatFromDir = function(dir, up) return {dir = dir, up = up} end
  s.spawn = {safeTeleport = function(_, pos, rot) W.teleport(game, pos, rot.dir) end}
  s.castRayStatic = function(o, d, len)
    local world = game.car and game.car.world or game.rayWorld
    if not world then return len end
    if game.rayCasterWorld ~= world then game.rayCaster, game.rayCasterWorld = R.caster(world), world end
    return game.rayCaster(o, d, len)
  end
  s.getObjectByID = function(id) return byId(game, id) end
  s.getCurrentLevelIdentifier = function() return "west_coast_usa" end
  s.vec3 = W.vec3
  s.map = fakeMap(game)
  s.core_groundMarkers = fakeGroundMarkers()
  -- lua/ge/main.lua globals the vehicle AI calls through queueGameEngineLua.
  s.onAiModeChange = function(vehicleID, newAiMode) E.hook(game.genv, "onAiModeChange", vehicleID, newAiMode) end
  s.onAiRouteDone = function(vehicleID) E.hook(game.genv, "onAiRouteDone", vehicleID) end
  -- lua/common/extensions.lua hook (the vehicle's mapmgr queues it to GE).
  s.extensions = {hook = function(name, ...) E.hook(game.genv, name, ...) end}
  s.core_modmanager = {updateZipMod = function() end} -- list getter name is unverified
  s.beamng_versiond = "0.40.0.0"
  s.beamng_versionb = "0.40.0.0.12345"
  s.setExtensionUnloadMode = function(name, mode) game.manual[#game.manual + 1] = {name, mode} end
  game.socketModule = fakeSocket(game) -- require("socket"), see W.gameLikeGE
  return s
end

-- Vehicle VM ----------------------------------------------------------------------

local function vehicleObj(game)
  local o = {}
  local v = game.veh
  function o:queueGameEngineLua(code)
    assert(type(code) == "string", "queueGameEngineLua expects a string")
    game.geQueue[#game.geQueue + 1] = code
  end
  function o:getID() return W.VEH_ID end
  function o:getPosition() return W.vec3(v.pos) end
  function o:getVelocity() return W.vec3(v.vel) end
  function o:getDirectionVector() return W.vec3(v.dir) end
  function o:getDirectionVectorUp() return W.vec3(v.up) end
  -- Return shape is not documented: three numbers in the forum example.
  function o:getRollPitchYawAngularVelocity()
    if game.rpyMode == "vec3" then return W.vec3(0, 0, 0) end
    return 0, 0, 0
  end
  return o
end

-- The injected (player) call itself, not own calls the wrapper makes
-- synchronously while handling it (e.g. the release on override).
local function isInjected(game, itype, ivalue, filter, source)
  local inj = game.injecting
  if inj ~= false and inj[1] == "*" then return source == "local" end
  return inj ~= false and inj[1] == itype and inj[2] == ivalue and inj[3] == filter
end

local function speedOf(game)
  local v = game.veh.vel
  return math.sqrt(v[1] * v[1] + v[2] * v[2] + v[3] * v[3])
end

local function forwardSpeed(game)
  local v, d = game.veh.vel, game.veh.dir
  return v[1] * d[1] + v[2] * d[2] + v[3] * d[3]
end

local function clamp01(x) return math.min(math.max(x or 0, 0), 1) end

-- electrics: its own updateGFX (parking brake) and reset, like electrics.lua.
local function newElectrics(game)
  local electrics = {values = {steering_input = 0, throttle_input = 0, brake_input = 0, clutch_input = 0,
    parkingbrake_input = 0, steering = 0, throttle = 0, brake = 0, wheelspeed = 0, airspeed = 0,
    gear = "N", gearIndex = 0, rpm = 800, gearboxMode = game.spawnGearboxMode}}
  function electrics.updateGFX(dt)
    local vals = electrics.values
    vals.parkingbrake = vals.parkingbrake_input
  end
  function electrics.updateGFXSecondStep(dt) end
  function electrics.reset()
    local vals = electrics.values
    vals.throttle, vals.brake, vals.steering, vals.clutch = 0, 0, 0, 0
    vals.wheelspeed, vals.airspeed = 0, 0
  end
  return electrics
end

-- controller.mainController (vehicleController): copies the mapped pedals
-- to electrics and publishes the gearbox mode the AI saves and restores.
-- Arcade pedal swapping when reversing is not modelled.
local function newController(game, electrics, input)
  local main = {gearboxMode = game.spawnGearboxMode}
  function main.setGearboxMode(mode)
    main.gearboxMode = mode
    game.gearboxCalls[#game.gearboxCalls + 1] = {mode = mode, frame = game.frame}
  end
  local controller = {mainController = main}
  function controller.updateGFX(dt)
    local vals = electrics.values
    vals.throttle = clamp01(input.throttle)
    vals.brake = clamp01(input.brake)
    vals.clutch = clamp01(input.clutch)
    vals.gearboxMode = main.gearboxMode
  end
  return controller
end

-- hydros: the steering wheel angle in degrees, sign inverted (runs after the
-- extension hooks, so extensions read last frame's value). Hydro speed limits
-- are not modelled.
local function newHydros(game, electrics)
  return {updateGFX = function(dt)
    electrics.values.steering = -(electrics.values.steering_input or 0) * game.steeringLock
  end}
end

local function vehicleStubs(game)
  local electrics = newElectrics(game)
  local sensors = {gx = 0, gy = 0, gz = 0, gx2 = 0, gy2 = 0, gz2 = 0}
  local obj = vehicleObj(game)
  local logf = logFn(game)
  local input = FI.new(game, {electrics = electrics, sensors = sensors, log = logf,
    speed = function() return speedOf(game) end,
    isInjected = function(...) return isInjected(game, ...) end})
  local controller = newController(game, electrics, input)
  local wheels = {wheels = {}}
  for i = 0, 3 do wheels.wheels[i] = {name = "W" .. i, radius = 0.33, wheelSpeed = 0, hasTire = true} end
  local ai = FA.new(game, {input = input, electrics = electrics, controller = controller, obj = obj,
    wheels = wheels, log = logf, mapNodes = function() return game.mapNodes or {} end,
    speed = function() return speedOf(game) end, forwardSpeed = function() return forwardSpeed(game) end})
  game.origEntry = {kbdSteer = input.kbdSteer, padAccelerateBrake = input.padAccelerateBrake,
    toggleEvent = input.toggleEvent}
  game.origInputEvent = input.event
  game.electrics = electrics
  game.controller = controller.mainController
  local stubs = {
    log = logf,
    obj = obj,
    electrics = electrics,
    sensors = sensors,
    input = input,
    ai = ai,
    controller = controller,
    hydros = newHydros(game, electrics),
    wheels = wheels,
    beamstate = {},          -- vehicle-side damage is unverified: not stubbed
    -- ve_utils.lua HighPerfTimer: milliseconds of real (wall) time. game.t
    -- advances one frame per sim.step whatever game.vehDtScale is.
    HighPerfTimer = function()
      local t0 = game.t
      local timer = {}
      function timer:reset() t0 = game.t end
      function timer:stop() return (game.t - t0) * 1000 end
      function timer:stopAndReset() local ms = (game.t - t0) * 1000 t0 = game.t return ms end
      return timer
    end,
    FILTER_KBD = FI.FILTER_KBD, FILTER_PAD = FI.FILTER_PAD, FILTER_DIRECT = FI.FILTER_DIRECT,
    FILTER_KBD2 = FI.FILTER_KBD2,
  }
  -- game.car (W.gameLikeGE{car = ...}): the fake car's physics and APIs.
  if game.car then FC.install(game.car, stubs, W.vec3) end
  return stubs
end

function W.vehicleEnv(game)
  local venv = E.newEnv(vehicleStubs(game))
  rawset(venv, "extensions", {load = function(name) E.loadExtension(venv, E.VEHICLE_DIR, name) end})
  return venv
end

-- Vehicle frame phases (sim.step runs them in lua/vehicle/main.lua order) -----

function W.aiPhase(game, dt) rawget(game.venv, "ai").updateGFX(dt) end

function W.inputPhase(game, dt)
  -- game.inputStuck: the input module stops mapping input.state to electrics
  -- (models a broken input phase; *_input keep their last values).
  if game.inputStuck then return end
  rawget(game.venv, "input").updateGFX(dt)
end

function W.electricsPhase(game, dt) rawget(game.venv, "electrics").updateGFX(dt) end

function W.controllerPhase(game, dt)
  local venv = game.venv
  rawget(venv, "controller").updateGFX(dt)
  rawget(venv, "electrics").updateGFXSecondStep(dt)
end

function W.hydrosPhase(game, dt) rawget(game.venv, "hydros").updateGFX(dt) end

-- Opt-in kinematics (game.physics = true): forward speed along veh.dir from
-- the electrics pedals (no reverse gear, no steering dynamics). With
-- game.car the fake car (fake_car.lua) moves instead. Without either the
-- tests own game.veh.vel.
function W.physicsStep(game, dt)
  if game.car then return FC.step(game.car, dt) end
  if not game.physics then return end
  local vals = rawget(game.venv, "electrics").values
  local P = W.PHYS
  local v = forwardSpeed(game) + P.accel * clamp01(vals.throttle) * dt
  local decel = (P.brake * clamp01(vals.brake) + P.parkingbrake * clamp01(vals.parkingbrake) + P.rolling) * dt
  if v > 0 then v = math.max(0, v - decel) else v = math.min(0, v + decel) end
  local d, pos = game.veh.dir, game.veh.pos
  game.veh.vel = {d[1] * v, d[2] * v, d[3] * v}
  game.veh.pos = {pos[1] + d[1] * v * dt, pos[2] + d[2] * v * dt, pos[3] + d[3] * v * dt}
  vals.wheelspeed, vals.airspeed = v, math.abs(v)
end

-- opts.car: fake car options (fake_car.lua FC.new); game.car is the car.
function W.gameLikeGE(opts)
  local game = newGame()
  if opts and opts.car then game.car = FC.new(game, opts.car) end
  local veh = geVehicle(game)
  game.gveh, game.playerVeh = veh, veh
  game.genv = E.newEnv(gameLikeGEStubs(game, veh))
  -- require: "socket" is the fake socket, lua/common modules load as in the
  -- game (package.path lua/common/?.lua), anything else fails.
  local commonRequire = rawget(game.genv, "require")
  rawset(game.genv, "require", function(name)
    if name == "socket" then return game.socketModule end
    return commonRequire(name)
  end)
  game.venv = W.vehicleEnv(game)
  return game
end

-- The player switches to a second car (id OTHER_ID). Its vehicle VM is not
-- simulated: commands sent to it are only collected in game.otherVehQueue.
function W.switchPlayer(game)
  local other = {}
  function other:getID() return W.OTHER_ID end
  function other:getJBeamFilename() return "pickup" end
  function other:getPosition() return W.vec3(-3, 40, 0) end
  function other:getDirectionVector() return W.vec3(0, -1, 0) end
  function other:getVelocity() return W.vec3(0, 0, 0) end
  function other:queueLuaCommand(code)
    assert(type(code) == "string", "queueLuaCommand expects a string")
    game.otherVehQueue[#game.otherVehQueue + 1] = code
  end
  game.otherVeh, game.otherVehQueue, game.playerVeh = other, {}, other
end

-- Runs modScript.lua in the GE env (as the mod manager would).
function W.runModScript(game)
  local chunk = assert(loadfile("mod/fearless_driver/scripts/fearless/modScript.lua"))
  setfenv(chunk, game.genv)
  chunk()
end

-- Vehicle lifecycle (lua/vehicle/main.lua) ------------------------------------

-- Light reset ("I", onVehicleReset): extension onReset hooks first, then
-- ai.reset (the mode survives), electrics.reset and input.reset (smoothers
-- and lastInputs only). The car stops where it is. Runs immediately, i.e.
-- between two sim.step frames.
-- opts.parkingBrake (or game.resetParkingBrake): the game's
-- setParkingBrakeOnSpawn after input.reset (controller.resetLastStage:
-- parkingbrake 1, FILTER_DIRECT, no source = "local", through the input
-- wrappers; docs/api-notes.md "0.3.7 profiler"). Off by default.
function W.resetVehicle(game, retainDebug, opts)
  local venv = game.venv
  E.hook(venv, "onReset", retainDebug)
  rawget(venv, "ai").reset()
  rawget(venv, "electrics").reset()
  rawget(venv, "input").reset()
  if (opts and opts.parkingBrake) or game.resetParkingBrake then
    rawget(venv, "input").event("parkingbrake", 1, FI.FILTER_DIRECT)
  end
  game.veh.vel = {0, 0, 0}
  if game.car then FC.reset(game.car) end
  game.vehicleResets = game.vehicleResets + 1
end

-- The game's safeTeleport with resetVehicle (repair, move, ground): a reset
-- with the spawn's parking brake, then the car at pos facing dir (vec3s or
-- {x, y, z} tables); without the fake car game.veh moves. Logged in
-- game.teleports.
function W.teleport(game, pos, dir)
  W.resetVehicle(game, nil, {parkingBrake = true})
  local x, y, z = pos.x or pos[1], pos.y or pos[2], pos.z or pos[3]
  local dx, dy, dz = dir.x or dir[1], dir.y or dir[2], dir.z or dir[3]
  if game.car then
    FC.place(game.car, x, y, math.atan2(dy, dx), 0)
  else
    game.veh.pos, game.veh.vel, game.veh.dir = {x, y, z}, {0, 0, 0}, {dx, dy, dz}
  end
  game.teleports = game.teleports or {}
  game.teleports[#game.teleports + 1] = {frame = game.frame, t = game.t, x = x, y = y, z = z}
end

-- Another vehicle in the scene (getAllVehicles, be:getObject) at pos; its
-- commands are dropped. Returns it.
function W.addVehicle(game, id, pos, active)
  local v = {}
  function v:getID() return id end
  function v:getJBeamFilename() return "pickup" end
  function v:getPosition() return W.vec3(pos) end
  function v:getDirectionVector() return W.vec3(0, 1, 0) end
  function v:getVelocity() return W.vec3(0, 0, 0) end
  function v:getActive() return active ~= false end
  function v:queueLuaCommand(code) end
  game.extraVehs = game.extraVehs or {}
  game.extraVehs[#game.extraVehs + 1] = v
  return v
end

local function mergeExceptFunc(dst, src)
  for k, v in pairs(src) do dst[k] = type(v) ~= "function" and v or nil end
end

-- extensions.getSerializationData: onSerialize("reload"), else M.state, else M.
local function serializedExtension(M)
  if type(M.onSerialize) == "function" then return M.onSerialize("reload") end
  if M.state then return M.state end
  return M
end

-- Ctrl+R: exportPersistentData (packages first: ai has no onSerialize and no
-- state, so its plain fields are saved; then every extension with
-- onSerialize/onDeserialize(d); then all extensions are unloaded) -> a fresh
-- vehicle VM (fresh input, electrics, controller, ai) -> importPersistentData
-- (extensions reloaded, their onDeserialize/onDeserialized; then ai's fields
-- merged and ai.onDeserialized). Queued vehicle commands are kept.
function W.reloadVehicle(game)
  local old = game.venv
  local aiData = FA.copyPlain(rawget(old, "ai"))
  local names, data = {}, {}
  for _, name in ipairs(E.loadedNames(old)) do
    names[#names + 1] = name
    local M = rawget(old, name)
    if type(M) == "table" and (M.onDeserialized ~= nil or M.onDeserialize ~= nil or M.onSerialize ~= nil) then
      data[name] = FA.copyPlain(serializedExtension(M))
    end
  end
  E.unloadAll(old)
  local venv = W.vehicleEnv(game)
  game.venv = venv
  game.vehicleReloads = game.vehicleReloads + 1
  for _, name in ipairs(names) do E.loadExtension(venv, E.VEHICLE_DIR, name) end
  for _, name in ipairs(names) do
    local M, d = rawget(venv, name), data[name]
    if type(M) == "table" and d ~= nil and (M.onDeserialized ~= nil or M.onDeserialize ~= nil) then
      if type(M.onDeserialize) == "function" then M.onDeserialize(d)
      elseif type(M.state) == "table" then mergeExceptFunc(M.state, d)
      else mergeExceptFunc(M, d) end
      if type(M.onDeserialized) == "function" then M.onDeserialized(d) end
    end
  end
  local ai = rawget(venv, "ai")
  mergeExceptFunc(ai, aiData)
  ai.onDeserialized(aiData)
end

-- The fake AI reaches its route end now (see fake_ai.lua).
function W.endAiRoute(game)
  local route = game.aiInternal.route()
  assert(route, "the fake AI has no route to end")
  route.atEnd = true
end

-- mapmgr.setMap in the player's car: a new map object (the fake AI drops its
-- route on its next updateGFX) and the GE hook onVehicleMapmgrUpdate queued.
function W.rebuildMap(game)
  game.mapSerial = (game.mapSerial or 0) + 1
  game.geQueue[#game.geQueue + 1] = "extensions.hook('onVehicleMapmgrUpdate', " .. W.VEH_ID .. ")"
end

-- GPS route (core_groundMarkers.routePlanner.path) ---------------------------

-- `points`: waypoint names of the fake map (path points at the node
-- positions) or ready path entries ({pos=, wp=, distToTarget=}). An empty
-- list means no route.
function W.setGpsRoute(game, points)
  local gm = game.genv.core_groundMarkers
  local path = {}
  for i, p in ipairs(points) do
    if type(p) == "string" then
      local node = assert(game.mapNodes[p], "unknown map node " .. p)
      path[i] = {pos = W.vec3(node.pos.x, node.pos.y, node.pos.z), wp = p}
    else
      path[i] = p
    end
  end
  local dist = 0
  for i = #path, 1, -1 do
    if path[i].distToTarget == nil then
      if path[i + 1] then dist = dist + (path[i + 1].pos - path[i].pos):length() end
      path[i].distToTarget = dist
    else
      dist = path[i].distToTarget
    end
  end
  gm.routePlanner.path = path
  local last = path[#path]
  gm.endWP = last and last.wp and {last.wp} or {}
end

function W.clearGpsRoute(game) W.setGpsRoute(game, {}) end

-- core_groundMarkers' per-frame tracking of the player's car (route.lua
-- updatePathForPos, 0.40.6): the segment nearest to the car (first local
-- minimum) becomes the first one, the passed points are dropped, and path[1]
-- moves to the car's projection on it (wp nil, like fixStartEnd). Tests call
-- it before each frame; the stub never recalculates an off-route path.
function W.trackGpsRoute(game)
  local path = game.genv.core_groundMarkers.routePlanner.path
  if #path < 2 then return end
  local pos = W.vec3(game.veh.pos)
  local function project(a, b)
    local ab = b - a
    local l2 = ab:squaredLength()
    local t = l2 > 1e-12 and (pos - a):dot(ab) / l2 or 0
    return t, (a + ab * math.max(0, math.min(1, t)) - pos):length()
  end
  local idx, best = 1, math.huge
  for i = 1, #path - 1 do
    local _, d = project(path[i].pos, path[i + 1].pos)
    if d > best then break end
    idx, best = i, d
  end
  for _ = 2, idx do table.remove(path, 1) end
  local a, b = path[1], path[2]
  local t = project(a.pos, b.pos)
  if t > 0 then
    a.pos = a.pos + (b.pos - a.pos) * math.min(t, 1)
    a.wp = nil
  end
  a.distToTarget = (b.pos - a.pos):length() + (b.distToTarget or 0)
end

-- Road graph queries on game.mapNodes' links (ge/map.lua 0.40.6) ---------------

-- Every edge once: {a, b, edge, pa, pb}.
local function mapEdges(game)
  local sig = 0
  for _, n in pairs(game.mapNodes or {}) do
    sig = sig + 1
    for _ in pairs(n.links or {}) do sig = sig + 1000 end
  end
  if game.edgeCache and game.edgeCache.sig == sig and game.edgeCache.nodes == game.mapNodes then
    return game.edgeCache.edges
  end
  local out, seen = {}, {}
  for a, n in pairs(game.mapNodes or {}) do
    for b, e in pairs(n.links or {}) do
      local key = a < b and a .. "|" .. b or b .. "|" .. a
      if not seen[key] and game.mapNodes[b] then
        seen[key] = true
        out[#out + 1] = {a = a, b = b, edge = e, pa = n.pos, pb = game.mapNodes[b].pos}
      end
    end
  end
  table.sort(out, function(p, q) return p.a .. "|" .. p.b < q.a .. "|" .. q.b end) -- deterministic
  game.edgeCache = {sig = sig, nodes = game.mapNodes, edges = out}
  return out
end

-- (xnorm unclamped, squared 2D distance to the segment, squared distance with
-- the height weighted by wZ: 1 = 3D, like vec3:squaredDistanceToLineSegment)
local function segProj(pos, pa, pb, wZ)
  local ex, ey, ez = pb.x - pa.x, pb.y - pa.y, (pb.z or 0) - (pa.z or 0)
  local l2 = ex * ex + ey * ey + ez * ez
  local t = l2 > 1e-12 and ((pos.x - pa.x) * ex + (pos.y - pa.y) * ey + ((pos.z or 0) - (pa.z or 0)) * ez) / l2 or 0
  local tc = math.max(0, math.min(1, t))
  local dx, dy = pa.x + ex * tc - pos.x, pa.y + ey * tc - pos.y
  local dz = ((pa.z or 0) + ez * tc - (pos.z or 0)) * (wZ or 1)
  return t, dx * dx + dy * dy, dx * dx + dy * dy + dz * dz
end

-- map.findBestRoad: the edges whose road (the larger radius) holds pos in 3D
-- (squaredDistanceToLineSegment: a road a level above or below is not a
-- candidate) within their ends, the best aligned with dir; else the closest
-- edge (findClosestRoad, kept 2D here). Returns n1, n2, distance.
function W.findBestRoad(game, pos, dir)
  local best, bestDot, close, closeD = nil, -1, nil, math.huge
  for _, e in ipairs(mapEdges(game)) do
    local t, d2xy, d2 = segProj(pos, e.pa, e.pb)
    if d2xy < closeD then close, closeD = e, d2xy end
    local r = math.max(game.mapNodes[e.a].radius or 0, game.mapNodes[e.b].radius or 0)
    if t >= 0 and t <= 1 and d2 <= r * r then
      local ex, ey = e.pb.x - e.pa.x, e.pb.y - e.pa.y
      local l = math.sqrt(ex * ex + ey * ey)
      local dot = l > 0 and math.abs((ex * dir.x + ey * dir.y) / l) or 0
      if dot >= bestDot then best, bestDot = {e, d2}, dot end
    end
  end
  if best then return best[1].a, best[1].b, math.sqrt(best[2]) end
  if close then return close.a, close.b, math.sqrt(closeD) end
  return nil
end

-- map.getPointToPointPath: the shortest road path (Dijkstra, the edge
-- length; oneWay against its direction * dirMult) from the edge nearest a to
-- the edge nearest b (the height weighted by wZ = 4, the game's default), as
-- node names: from a's edge's node behind a (graphpath's start link, when a
-- lies inside its edge), the first node ahead of a, to the node beyond b on
-- b's edge (like graphpath's targetMinCostLink).
function W.pointToPointPath(game, a, b, dirMult)
  local nodes = game.mapNodes
  local function nearest(pos)
    local best, bd, bt = nil, math.huge, 0
    for _, e in ipairs(mapEdges(game)) do
      local t, _, d2 = segProj(pos, e.pa, e.pb, 4)
      if d2 < bd then best, bd, bt = e, d2, math.max(0, math.min(1, t)) end
    end
    return best, bt
  end
  local se, st = nearest(a)
  local te, tt = nearest(b)
  if not (se and te) then return {} end
  local function len(e) return (e.pb - e.pa):length() end
  local function cost(from, to)
    local e = nodes[from].links[to]
    local c = (nodes[to].pos - nodes[from].pos):length()
    if type(e) == "table" and e.oneWay and e.inNode == to then c = c * (dirMult or 1) end
    return c
  end
  -- graphpath's start link (_getPointToPointPathImpl, "add the starNode link
  -- to the path"): from a source inside its edge (not at a node) the path
  -- begins with that edge's other node, the one it does not leave by: the
  -- node behind a
  local inside = st > 0 and st < 1
  if se.a == te.a and se.b == te.b then
    local ahead, behind = se.a, se.b
    if tt >= st then ahead, behind = se.b, se.a end
    return inside and {behind, ahead} or {ahead}
  end
  local dist, parent, done = {}, {}, {}
  dist[se.a], dist[se.b] = len(se) * st, len(se) * (1 - st)
  while true do
    local n, nd = nil, math.huge
    for k, d in pairs(dist) do
      if not done[k] and d < nd then n, nd = k, d end
    end
    if not n or (done[te.a] and done[te.b]) then break end
    done[n] = true
    for m in pairs(nodes[n].links or {}) do
      if nodes[m] and not done[m] then
        local d = nd + cost(n, m)
        if d < (dist[m] or math.huge) then dist[m], parent[m] = d, n end
      end
    end
  end
  local viaA = (dist[te.a] or math.huge) + len(te) * tt
  local viaB = (dist[te.b] or math.huge) + len(te) * (1 - tt)
  if viaA == math.huge and viaB == math.huge then return {} end
  local entry, child = te.a, te.b
  if viaB < viaA then entry, child = te.b, te.a end
  local path = {child}
  local n = entry
  while n do
    table.insert(path, 1, n)
    n = parent[n]
  end
  if inside then
    if path[1] == se.a and path[2] ~= se.b then
      table.insert(path, 1, se.b)
    elseif path[1] == se.b and path[2] ~= se.a then
      table.insert(path, 1, se.a)
    end
  end
  return path
end

return W
