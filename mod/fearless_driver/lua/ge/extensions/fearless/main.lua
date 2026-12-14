-- fearless_main: GE side of the Fearless Driver drive (docs/v0.2-plan.md 5, 5.2;
-- docs/v0.3-plan.md 4, 5.1, 5.5).
--
-- The truth is in the car (fearless_vdrive). This module only mirrors the
-- run state from the car's messages and never decides about control on the
-- car's behalf: in particular it never answers an `override` with a
-- command. Responsibilities:
--   * the input actions (toggle, level -/+ under the old aggression ids), the settings the menu
--     changes (fearless_menu keeps them in /fearless/settings.json): driver
--     (own AI or game AI, for the next run), the driving level (30-150 %,
--     fearless/level: the own AI's experiments and the game AI's aggression), obstacle detection and the own AI's obstacle evasion (both for
--     the next run) and the driving line (the car's
--     fearless_vdraw); GE-side refusals (the own driver also refuses with
--     traffic or parked cars on);
--   * the route window cut from the GPS route (fearless/window), sent with
--     the start and then every 0.5 s or 50 m (the own driver also at once
--     after the car's map rebuild); the car takes only a newer seq. The own
--     driver drives it, and both drivers' obstacle scan follows it;
--   * game AI: GPS route -> AI waypoint list (like gameplay/taxi.lua) and the
--     arrival phase (setStopPoint every frame near the run's own goal; a
--     destination changed mid-run, or a run adopted from a `status` reply
--     whose goal GE never saw, leaves the stop to the AI's route end);
--   * the heartbeat every frame while the car drives for us;
--   * the data-collection mode (fearless/datamode, HANDOFF 76; key fearless_data_mode,
--     a saved setting, default off): the own AI's park is retried, a stuck or broken
--     car is recovered (teleport + repair) and the AI goes on to a new random destination;
--   * game hooks (vehicle switch/spawn/destroy, level start/end, AI route
--     end, the car's map rebuild) and Ctrl+L / Ctrl+R recovery;
--   * the route re-sent to the car after a map rebuild or a stall request
--     (the game AI drops its route whenever mapmgr builds a new map);
--   * screen notices and the JSONL log (fearless_log);
--   * samples and events for the optional brain link (fearless_link),
--     handed over through rawget and pcall only (no dependency);
--   * the car's profile (fearless_profiles, docs/v0.3.5-grip-plan.md 3.1):
--     read at every start (both drivers) and sent as the start's
--     opts.profile; the car's `profile` messages (every 30 s and at the end
--     of the run) are saved when their run, car and key match the start,
--     never after the run's `profile_frozen` (damage);
--   * the self-tuning thresholds (fearless_tunestore, docs/self-tune-plan.md 9):
--     the own run's meet_sample / stand_sample / knob_sample events are classified
--     (fearless/tune classify) and recorded; the own run's start carries the
--     applied values as opts.tune (a value changes only at the next start);
local M = {}
M.dependencies = {"fearless_util", "fearless_log", "fearless_profiles", "fearless_profiler", "fearless_tunestore"}

local MOD_VERSION = "0.4.39"
local LOG_TAG = "fearless"
local NOTICE_CATEGORY = "fearless"
local NOTICE_TTL = 5
local MANUAL, STARTING, DRIVING, STOPPING, PARKED = "manual", "starting", "driving", "stopping", "parked"
local OWNED_DRIVING = {[STARTING] = true, [DRIVING] = true, [STOPPING] = true}
local KNOWN_STATES = {[MANUAL] = true, [STARTING] = true, [DRIVING] = true, [STOPPING] = true, [PARKED] = true}

local ACK_TIMEOUT_S = 1.0           -- real time GE waits for `started`
local ARRIVAL_DECEL = 3             -- m/s^2: arrival when dist < v^2/(2*3) + margin
local ARRIVAL_MARGIN = 50           -- m
local RECLAIM_MAX_AGE_S = 5         -- Ctrl+R fallback: GE's run info at most this old
local LV = require("fearless/level") -- the driving level (q103): the settings' one driving dial, 30-150 %
local AGGRESSION_DEFAULT = LV.aggression(LV.DEFAULT) -- the game AI's aggression follows the level
local CAP_DEFAULT = 1.0   -- own AI: the limit share f is always full (the level replaced the menu's cap, q103)
local DRAW_CMD = "if fearless_vdraw then fearless_vdraw.setEnabled(%s) end"
local ROUTE_POINTS = 10             -- route points per sample
local ROUTE_LOG_EVERY = 5            -- the log keeps the route preview on every Nth sample
local NO_ROUTE = {route = true}
local routeLogCount = 0
local releasedLoggedRun = nil        -- run id whose "released" GE already logged itself
local FIRST_WP_FALLBACK_M = 25      -- taxi.lua: first waypoint at least this far along
local GOAL_TOLERANCE_M = 15         -- GPS goal farther than this from the run's goal = changed
local MAX_DT = 0.25
local REROUTE_COALESCE_S = 0.5      -- map updates closer than this share one reroute
-- The game AI's route end before the goal (0.4.3 5i): farther than RADIUS_M
-- from the run's goal the AI gets the next route; MAX_TRIES route ends without
-- PROGRESS_M of progress park; a second route end within SAME_S of the last
-- one handled (the hook and the car's own detection) is the same one, unless
-- a route was sent since (rerouteT): a new route's end is a new route end.
local ROUTE_END = {RADIUS_M = 30, MAX_TRIES = 3, PROGRESS_M = 50, SAME_S = 1.5}
local DRIVERS = {own = true, game = true}
-- Drivers a run can have: the menu's two and the profiler's ("profile",
-- docs/briefs/task-9.3-design.md 3; never the next run's driver setting).
local RUN_DRIVERS = {own = true, game = true, profile = true}
local DEFAULT_DRIVER = "own"
local DRIVER_NAME = {own = "own AI", game = "game AI"}
local WINDOW_PERIOD_S = 0.5         -- own driver: a new route window this often ...
local WINDOW_MOVE_M = 50            -- ... or when the car has moved this far
local VDRIVE = "fearless_vdrive"
local LOAD_VDRIVE = 'extensions.load("fearless_vdrive")'
local CMD_PREFIX = "if fearless_vdrive then fearless_vdrive."
local CMD_SUFFIX = " end"

local WIN = require("fearless/window")
local FAR = require("fearless/farroute")
local SNAP = require("fearless/snap")
local LANES = require("fearless/lanes")
local PROFILE = require("fearless/profile")
M.cost = require("fearless/cost").new(nil, {"update", "run", "window", "materials", "polls", "log_tick", "vehicle_message",
  "log_encode", "log_write"}, "update")
M.cost.rows, M.cost.bytes = 0, 0
local PROFILE_RUNS_KEPT = 8     -- started runs whose late profile messages are still saved

local floor, sqrt, huge = math.floor, math.sqrt, math.huge

-- Run mirror (kept after the run ends so late messages can still be matched).
local state = MANUAL
local runId = nil
local runVehId = nil
local gearboxSaved = nil
local runInfoT = nil          -- geT of the last message from the run's car (or the start)
local ackTimer = 0
local arrival = false
-- false once GE ended the run itself (button, no ack, switch, level end):
-- late messages of that run are then only logged, not mirrored.
local attached = false
local level = LV.DEFAULT     -- the driving level of the next run and of the running one (q103)
local aggression = AGGRESSION_DEFAULT -- the game AI's, derived from the level (setLevel)
local driver = DEFAULT_DRIVER  -- the driver of the next run
local obstacles = true         -- obstacle detection of the next run (both drivers)
local evasion = true           -- obstacle evasion of the next run (own AI)
local showLine = false         -- the car draws its route (fearless_vdraw)
-- the own AI's driving line of the next run (fearless/line): "full" = the
-- whole road's width, "centre" = the road's centre line of 0.3.5
local line = "full"
local runDriver = nil          -- the driver of the run GE mirrors ("own" / "game")
-- The route window: last seq sent, geT and car position of the last send,
-- missing = the GPS route was gone at the last try (logged once), sent =
-- windows sendWindow sent in this run (win_dump, docs/v0.3.4-topspeed-plan.md 3.8);
-- want, wantT: the window length the car's sight scan asks for (win_want) and its geSimT,
-- held wantHold s of simulation time (the car repeats it every second of its own,
-- simulation, time while wanted: in slow motion a real-time hold ran out between repeats).
-- watch: the shadow log of manual driving (fearless_vwatch, 0.4.4 P5a; the bindable
-- fearless_watch action, default off, not saved): on, id (the car's watch, nil until
-- the first window of a manual stretch), n (ids given), veh (the car watched), t (geT of
-- the last window try), skip (the w_skip reason logged in this stretch), len (m: the
-- floor of its window's length, the sight scan's reach; the speed-based length is used
-- when longer, e.g. 1155 m at 70 m/s; never the run's want state); watchLog: GE's events
-- while a watch window is built carry run_id = false (no run's) and the watched car's
-- veh_id.
local win = {seq = 0, t = nil, pos = nil, missing = false, sent = 0, want = nil, wantT = nil, wantHold = 2,
  watch = {on = false, n = 0, len = 700}, watchLog = false}
local WIN_DUMP_EVERY = 20       -- the 1st, 21st, 41st ... window of a run goes to the log
-- 0.4.3 (finding H): also a window whose route_kind differs from the previous
-- window's or with a height step over WIN_DUMP_DZ m between two points, at most
-- one such extra dump every WIN_DUMP_EXTRA_S s (win.kind, win.dumpT)
local WIN_DUMP_DZ = 3
local WIN_DUMP_EXTRA_S = 2
-- BeamNG.Earth (docs/v0.3.4-topspeed-plan.md 3.9): its addRest adds the rest
-- of the trip to every local path point's distToTarget, so a local end
-- farther than this from the target is not the goal.
local GOAL_TOL_M = 30
local ROUTE_SOURCE_LOG_S = 2    -- route_source changes are logged at most this often
local routeSrcLog = {key = nil, t = nil}

local geFrame = 0
local geT = 0
local geSimT = 0 -- s: GE's simulation time (onUpdate's dtSim; still while paused)
local runSerial = 0
local reqSerial = 0
local sessionTag = "s"
local pendingStatus = {}      -- reqId -> {runId = runId or false, gen = runGen} at request time
-- Bumped whenever GE's view of the run is replaced (detach, a new start, a
-- vehicle switch): a status reply requested before that is not adopted.
local runGen = 0
local frameCache = {frame = -1}
local goalPos = nil           -- last route point (destination), {x, y, z}
local runGoal = nil           -- the run's goal (last route point at its start), {x, y, z}
local goalChangedLogged = false
local runGoalUnknown = false  -- adopted run: GE never saw its goal (no arrival phase)
local goalUnknownLogged = false
local stopReason = nil        -- the run's last "stopping" reason (the game AI parks as "stopped")
local ignoredMessages = 0
local lastNodes = nil         -- route nodes last sent from the GPS (start or GPS reroute)
local lastProgress = 1        -- segment lastNodes[i] -> [i + 1] the car was last matched to
local rerouteT = nil          -- geT of the last reroute sent
local reroutePending = false  -- a map update arrived within REROUTE_COALESCE_S of the last reroute
local routeEnd = {}           -- the run's route ends: {run =, tries =, refDist =, t =}
-- runId -> {key, vehId, frozen} of the runs GE started with a profile (also
-- after GE ended a run itself: the car's final profile comes after that).
local profileRuns, profileOrder = {}, {}

local function G(name) return rawget(_G, name) end
local function U() return G("fearless_util") end
local function L() return G("fearless_log") end
-- Optional brain link: used through rawget only (no dependency).
local function K() return G("fearless_link") end

-- Output ------------------------------------------------------------------------

local function logMsg(level, msg)
  local f = G("log")
  if type(f) == "function" then pcall(f, level, LOG_TAG, msg) end
end

local function errText(e)
  local u = U()
  if u then return u.errText(e) end
  return tostring(e)
end

local function notice(msg, ttl)
  logMsg("I", msg)
  local f = G("ui_message")
  if type(f) == "function" then pcall(f, msg, ttl or NOTICE_TTL, NOTICE_CATEGORY) end
end

-- The same record goes to the log and to the brain link (if loaded);
-- logOnly keeps a large record (win_dump) off the link's 16 kB datagrams.
local function logEvent(name, fields, logOnly)
  pcall(function()
    local l, k = L(), K()
    if not l and not k then return end
    local rec = {ge_frame = geFrame, ge_t = geT, veh_id = runVehId, run_id = runId, ge_state = state, drv = runDriver}
    for key, v in pairs(fields or {}) do rec[key] = v end
    if win.watchLog then
      rec.run_id, rec.watch = false, rec.watch or win.watch.id
      if not (fields and fields.veh_id ~= nil) then rec.veh_id = win.watch.veh end
    end
    if l then pcall(l.event, name, rec) end
    if k and not logOnly and type(k.event) == "function" then pcall(k.event, name, rec) end
  end)
end

-- Numbers and literals -------------------------------------------------------------

local function isFinite(n) return type(n) == "number" and n == n and n ~= huge and n ~= -huge end

local function quote(s)
  local u = U()
  if u then return u.quote(s) end
  return string.format("%q", tostring(s))
end

local function num(n)
  if not isFinite(n) then return nil end
  if n == floor(n) and n > -1e15 and n < 1e15 then return string.format("%d", n) end
  return string.format("%.6g", n)
end

local function round1(x) return floor(x * 10 + 0.5) / 10 end

local function round2(x) return floor(x * 100 + 0.5) / 100 end

local function nodesLiteral(nodes)
  local parts = {}
  for i, n in ipairs(nodes) do parts[i] = quote(n) end
  return "{" .. table.concat(parts, ", ") .. "}"
end

-- Vehicles ------------------------------------------------------------------------

local function playerVehicle()
  local ok, v = pcall(function()
    local f = G("getPlayerVehicle")
    if type(f) == "function" then return f(0) end
    local be = G("be")
    return be and be:getPlayerVehicle(0)
  end)
  if ok then return v end
  return nil
end

local function vehicleById(id)
  if id == nil then return nil end
  local ok, v = pcall(function()
    local f = G("getObjectByID")
    if type(f) == "function" then return f(id) end
    local be = G("be")
    return be and be:getObjectByID(id)
  end)
  if ok then return v end
  return nil
end

local function idOf(veh)
  if not veh then return nil end
  local ok, id = pcall(function() return veh:getID() end)
  if ok then return id end
  return nil
end

local function jbeamOf(veh)
  if not veh then return nil end
  local ok, j = pcall(function() return veh:getJBeamFilename() end)
  if ok and type(j) == "string" then return j end
  return nil
end

local function vecOf(veh, method)
  local ok, v = pcall(function() return veh[method](veh) end)
  if not ok or v == nil then return nil end
  local u = U()
  return u and u.vec(v) or nil
end

-- Queues `code` in a car. Never raises (a failure is logged).
local function queue(veh, code)
  if not veh then return false end
  local ok, err = pcall(function() veh:queueLuaCommand(code) end)
  if not ok then logMsg("E", "queueLuaCommand failed: " .. errText(err)) end
  return ok
end

local function command(veh, call)
  return queue(veh, CMD_PREFIX .. call .. CMD_SUFFIX)
end

local function loadVdrive(veh) return queue(veh, LOAD_VDRIVE) end

local function runVehicle() return vehicleById(runVehId) end

-- Level and log ---------------------------------------------------------------------

local function levelId()
  local f = G("getCurrentLevelIdentifier")
  if type(f) ~= "function" then return nil end
  local ok, l = pcall(f)
  if ok and type(l) == "string" and l ~= "" then return l end
  return nil
end

-- BeamNG.Earth's weather (docs/api-notes.md 11c): one `wx` event when the
-- log has none yet, when the weather turns on or off, or when the weather
-- code, rain, snow or temperature change noticeably. Logging only: nothing
-- reads it back. One table on M (the file is at Lua's limit of 200 locals):
-- period = read at most this often (geT), last = the last logged values
-- (nil = the log has no wx yet), pollT = geT of the last read.
M.wx = {period = 5, last = nil, pollT = -huge}

function M.wx.changed(a, b, step)
  if a == nil and b == nil then return false end
  if a == nil or b == nil then return true end
  if step == nil then return a ~= b end
  return math.abs(a - b) >= step - 1e-9
end

function M.wx.fields(w)
  local out = {on = 1}
  local function put(key, v, round)
    if isFinite(v) then out[key] = round and round(v) or v end
  end
  put("rain", w.rain, round2)
  put("snow", w.snow, round2)
  put("code", w.code)
  put("tempC", w.tempC, round1)
  put("windMs", w.windMs, round1)
  put("gustMs", w.gustMs, round1)
  put("visM", w.visibilityM, function(x) return floor(x + 0.5) end)
  put("rainMmH", w.rainMmH, round1)
  put("snowCmH", w.snowCmH, round1)
  return out
end

-- force = log whatever the weather is (why = the reason, e.g. "run").
function M.wx.poll(force, why)
  M.wx.pollT = geT
  local api = G("beamngEarth_api")
  if type(api) ~= "table" or type(api.has) ~= "function" or type(api.weather) ~= "function" then return end
  local okHas, has = pcall(api.has, "weather")
  if not okHas or has ~= true then return end
  local ok, w = pcall(api.weather)
  if not ok then return end
  local f = type(w) == "table" and M.wx.fields(w) or {on = 0}
  local last = M.wx.last
  local changed = last == nil or last.on ~= f.on
  if not changed and f.on == 1 then
    changed = M.wx.changed(last.code, f.code) or M.wx.changed(last.rain, f.rain, 0.1)
      or M.wx.changed(last.snow, f.snow, 0.1) or M.wx.changed(last.tempC, f.tempC, 1)
  end
  if not (force or changed) then return end
  f.why = force and (why or "forced") or (last == nil and "first" or "change")
  M.wx.last = f
  logEvent("wx", f)
end

-- Track the Earth destination in geographic coordinates across origin shifts.
M.route = {period = 2, pollT = -huge}

function M.route.coordinates(p)
  return type(p) == "table" and isFinite(p.lat) and isFinite(p.lon)
    and math.abs(p.lat) <= 90 and math.abs(p.lon) <= 180
end

function M.route.poll(why)
  if M.route.resetDue then return end
  M.route.pollT = geT
  local api = G("beamngEarth_api")
  if type(api) ~= "table" or type(api.gps) ~= "function" or type(api.pose) ~= "function" then return end
  local ok, gps = pcall(api.gps)
  if not ok or not M.route.coordinates(gps) then return end
  local last = M.route.last
  if not why and last then
    local dy = math.rad(gps.lat - last.lat)
    local dx = math.rad((gps.lon - last.lon + 180) % 360 - 180)
      * math.cos(math.rad((gps.lat + last.lat) / 2))
    local newDest = gps.lat ~= last.lat or gps.lon ~= last.lon
    local newVersion = gps.routeVersion ~= nil and last.routeVersion ~= nil and gps.routeVersion ~= last.routeVersion
    if dx * dx + dy * dy <= (50 / 6371000)^2 and not (newDest and newVersion) then
      last.routeVersion = gps.routeVersion
      return
    end
  end
  local okPose, pose = pcall(api.pose)
  if not okPose or not M.route.coordinates(pose) then return end
  local function round6(x) return floor(x * 1e6 + 0.5) / 1e6 end
  M.route.last = {lat = gps.lat, lon = gps.lon, routeVersion = gps.routeVersion}
  logEvent("route", {
    dest_lat = round6(gps.lat), dest_lon = round6(gps.lon),
    dest_name = type(gps.name) == "string" and gps.name or nil,
    start_lat = round6(pose.lat), start_lon = round6(pose.lon),
    remaining = isFinite(gps.remaining) and gps.remaining >= 0 and gps.remaining or nil,
    why = why or (last and "dest" or "first"),
    veh_id = idOf(playerVehicle()),
  })
end

function M.route.vehicleReset()
  -- Earth can still report the pre-reset pose when the reset arrives.
  M.route.resetDue = geT + 1.0
end

function M.cost.flushEvent()
  local cost, l = M.cost, L()
  local secs = cost.seconds
  local row = cost:flush()
  if not row then return end
  if not l or not l.isOpen() then return end
  local rows, bytes = l.costCounts()
  row.rows_written, row.bytes_written = rows - cost.rows, bytes - cost.bytes
  cost.rows, cost.bytes = rows, bytes
  if secs > 0 then
    row.rows_per_s = round2(row.rows_written / secs)
    row.bytes_per_s = round2(row.bytes_written / secs)
  end
  row.side, row.driver = "ge", cost.driver or "manual"
  row.run_id, row.veh_id = cost.runId or false, cost.vehId
  logEvent("cost", row, true)
end

local function openLog(veh)
  M.wx.last = nil -- each log file gets its own first wx row
  M.route.last, M.route.pollT, M.route.resetDue = nil, -huge, nil
  pcall(function()
    local l = L()
    if not l then return end
    veh = veh or playerVehicle()
    if l.isOpen() and M.cost.frames > 0 then
      l.flush()
      M.cost.flushEvent()
    end
    l.open(levelId(), {veh_id = idOf(veh), jbeam = jbeamOf(veh), mod_version = MOD_VERSION})
    M.cost:reset()
    M.cost.rows, M.cost.bytes, M.cost.vehId = 0, 0, idOf(veh)
    -- Each log file must be self-describing: the car restarts its input_meta baseline.
    if veh then command(veh, "resetSampling()") end
  end)
end

local function closeLog()
  pcall(function()
    local l = L()
    if l then
      if l.isOpen() and M.cost.frames > 0 then
        l.flush()
        M.cost.flushEvent()
      end
      l.close()
    end
  end)
end

-- Foreign AI owners (missions, scenarios, taxi): a missing extension = not active.
local function foreignActive()
  local function check(extName, fnName)
    local ext = G(extName)
    if type(ext) ~= "table" or type(ext[fnName]) ~= "function" then return false end
    local ok, r = pcall(ext[fnName])
    return ok and r ~= nil and r ~= false
  end
  if check("gameplay_missions_missionManager", "getForegroundMissionId") then return "mission" end
  if check("scenario_scenarios", "getScenario") then return "scenario" end
  if check("gameplay_taxi", "isTaxiRideActive") then return "taxi" end
  return nil
end

-- Route ------------------------------------------------------------------------------

local function routePath()
  local ok, path = pcall(function()
    local gm = G("core_groundMarkers")
    return gm and gm.routePlanner and gm.routePlanner.path
  end)
  if ok and type(path) == "table" and path[1] ~= nil then return path end
  return nil
end

-- taxi.lua getAiPath: the waypoints from the first one ahead of the car
-- (local maximum of the direction dot product), else those 25 m along.
local function aiPathNodes(path, veh)
  local out = {}
  local vehPos, vehFwd = veh:getPosition(), veh:getDirectionVector()
  local startDist = path[1].distToTarget or 0
  local firstAdded, prevDot, prevWp = false, nil, nil
  for _, marker in ipairs(path) do
    if marker.wp then
      if not firstAdded then
        local dot = (marker.pos - vehPos):normalized():dot(vehFwd)
        if prevDot and dot < prevDot and prevDot > 0 then
          out[#out + 1] = prevWp
          firstAdded = true
        end
        prevDot, prevWp = dot, marker.wp
      else
        out[#out + 1] = marker.wp
      end
    end
  end
  if not firstAdded and prevDot and prevDot > 0 then
    out[#out + 1] = prevWp
    firstAdded = true
  end
  if not firstAdded then
    for _, marker in ipairs(path) do
      if marker.wp and startDist - (marker.distToTarget or 0) > FIRST_WP_FALLBACK_M then out[#out + 1] = marker.wp end
    end
  end
  return out
end

-- taxi.lua appendTargetApproach: the list ends by passing through the
-- destination's road segment (approach node, then the node past it).
local function appendTargetApproach(out, path, veh, targetPos)
  local m = G("map")
  if not m then return out end
  local n1, n2 = m.findClosestRoad(targetPos)
  local nodes = m.getMap().nodes
  if not (n1 and n2 and nodes[n1] and nodes[n2]) then return out end
  -- (0.4.2: a goal under a bridge: the closest road may be the bridge's; a
  -- road off the goal's level by more than SNAP.Z_TOL is not approached)
  local okZ, dz = pcall(function()
    local a, b = nodes[n1].pos, nodes[n2].pos
    local ex, ey = b.x - a.x, b.y - a.y
    local l2 = ex * ex + ey * ey
    local t = l2 > 1e-9 and math.max(0, math.min(1, ((targetPos.x - a.x) * ex + (targetPos.y - a.y) * ey) / l2)) or 0
    return math.abs(a.z + (b.z - a.z) * t - targetPos.z)
  end)
  if okZ and isFinite(dz) and dz > SNAP.Z_TOL then return out end
  local approachFrom
  for i = #path, 1, -1 do
    local wp = path[i].wp
    if wp and nodes[wp] then approachFrom = nodes[wp].pos break end
  end
  approachFrom = approachFrom or veh:getPosition()
  local travelDir = targetPos - approachFrom
  if travelDir:length() < 1e-3 then travelDir = targetPos - veh:getPosition() end
  travelDir = travelDir:normalized()
  local approachWp, overshootWp = n1, n2
  if (nodes[n1].pos - targetPos):dot(travelDir) > (nodes[n2].pos - targetPos):dot(travelDir) then
    approachWp, overshootWp = n2, n1
  end
  if out[#out] ~= approachWp then out[#out + 1] = approachWp end
  if out[#out] ~= overshootWp then out[#out + 1] = overshootWp end
  return out
end

-- Waypoint names for driveUsingPath, or nil + reason.
local function routeNodes(veh)
  local path = routePath()
  if not path then return nil end
  local ok, nodes = pcall(function()
    local out = aiPathNodes(path, veh)
    local target = path[#path].pos
    local okA, res = pcall(appendTargetApproach, out, path, veh, target)
    if not okA then logMsg("W", "route approach failed: " .. errText(res)) end
    return out
  end)
  if not ok then
    logMsg("W", "route conversion failed: " .. errText(nodes))
    return nil
  end
  local clean = {}
  for _, n in ipairs(nodes) do
    if type(n) == "string" or type(n) == "number" then clean[#clean + 1] = tostring(n) end
  end
  if #clean == 0 then return nil end
  return clean
end

local function pathGoal(path)
  local u = U()
  if not (u and path and path[#path]) then return nil end
  return u.vec(path[#path].pos)
end

local function dist3(a, b)
  local dx, dy, dz = a[1] - b[1], a[2] - b[2], a[3] - b[3]
  return sqrt(dx * dx + dy * dy + dz * dz)
end

-- Per-frame route facts (cached): distance to the goal along the GPS route
-- (taxi.lua routeDistanceLeft), speed, car position and up to 10 route
-- points relative to the car ({forward, left, up} m). Without a GPS path
-- (the game drops it within ~7 m of the goal) the distance is the straight
-- line to the run's goal (else the last known destination), marked
-- distFallback. goalChanged: the GPS goal is no longer the run's goal.
local function routeInfo(veh)
  if frameCache.frame == geFrame and frameCache.veh == veh then return frameCache end
  local info = {frame = geFrame, veh = veh}
  frameCache = info
  if not veh then return info end
  pcall(function()
    local u = U()
    local vel = vecOf(veh, "getVelocity")
    if vel then info.speed = sqrt(vel[1] * vel[1] + vel[2] * vel[2] + vel[3] * vel[3]) end
    local pos = vecOf(veh, "getPosition")
    info.pos = pos
    local path = routePath()
    local target = runGoal or goalPos
    if path then
      local last = pathGoal(path)
      if last then
        goalPos = last
        if runGoal and dist3(last, runGoal) > GOAL_TOLERANCE_M then info.goalChanged = true end
      end
      local okD, d = pcall(function() return veh:getPosition():distance(path[1].pos) + path[1].distToTarget end)
      if okD and isFinite(d) then info.dist = d end
    elseif target and pos then
      info.dist = dist3(target, pos)
      info.distFallback = true
    end
    if path and pos then
      local b = u.basis(vecOf(veh, "getDirectionVector"), vecOf(veh, "getDirectionVectorUp"))
      if b then
        local pts = {}
        for i = 1, #path do
          if #pts >= ROUTE_POINTS then break end
          local p = u.vec(path[i].pos)
          if p then
            local l = u.pointToLocal(p, pos, b)
            pts[#pts + 1] = {round2(l[1]), round2(l[2]), round2(l[3])}
          end
        end
        info.route = pts
      end
    end
  end)
  return info
end

-- Traffic or parked cars (gameplay_traffic, gameplay_parking): the own driver
-- does not see other cars yet (v0.4). A missing extension counts as off.
local function extCall(extName, fnName)
  local ext = G(extName)
  if type(ext) ~= "table" or type(ext[fnName]) ~= "function" then return nil end
  local ok, r = pcall(ext[fnName])
  if ok then return r end
  return nil
end

local function trafficActive()
  local call = extCall
  local ts, tn = call("gameplay_traffic", "getState"), call("gameplay_traffic", "getTrafficAmount")
  if (type(ts) == "string" and ts ~= "off") or (isFinite(tn) and tn > 0) then return "traffic" end
  local pn = call("gameplay_parking", "getParkedCarsAmount")
  if isFinite(pn) and pn > 0 then return "parked" end
  return nil
end

-- The run start's traffic record (docs/v0.4-traffic-plan.md 3.10): what
-- trafficActive sees and the game's traffic and parked car amounts.
local function logTraffic()
  pcall(function()
    local ts, tn = extCall("gameplay_traffic", "getState"), extCall("gameplay_traffic", "getTrafficAmount")
    local pn = extCall("gameplay_parking", "getParkedCarsAmount")
    logEvent("traffic", {source = "ge", active = trafficActive() or "off",
      state = type(ts) == "string" and ts or nil, traffic = isFinite(tn) and tn or nil,
      parked = isFinite(pn) and pn or nil})
  end)
end

-- Own driver: route window (docs/v0.3-plan.md 5.1) ---------------------------------------

-- Left-hand traffic on this map (map.getRoadRules().rightHandDrive, default
-- false); an error counts as false.
local function rightHandDrive()
  local ok, r = pcall(function() return G("map").getRoadRules().rightHandDrive end)
  return ok and r == true
end

-- The map edge between nodes a and b, in either order, or nil (q112). BeamNG
-- keeps an edge on one of its two nodes only (map.lua convertToSingleSided:
-- nodes[outNode].links[inNode]), so a road driven inNode -> outNode (every
-- one-way road driven the right way) is found on b.
function M.mapEdge(nodes, a, b)
  local na, nb = nodes[a], nodes[b]
  local e = na and type(na.links) == "table" and na.links[b] or nil
  if type(e) ~= "table" then e = nb and type(nb.links) == "table" and nb.links[a] or nil end
  return type(e) == "table" and e or nil
end

-- The directed lane counts lf, lb of the map edge a -> b (docs/v0.4-traffic-
-- plan.md 10.8): the edge's lanes string, or the game's lanes from the node
-- radii when it has none, as seen driving from a. nil when a and b are not
-- linked.
local function edgeLanes(nodes, a, b, rhd)
  local ok, lf, lb = pcall(function()
    local edge = M.mapEdge(nodes, a, b)
    if not edge then return nil end
    local lanes = edge.lanes
    if type(lanes) ~= "string" or lanes == "" then
      local inN, outN = edge.inNode or a, edge.outNode or b
      lanes = LANES.fromRadius(nodes[inN].radius, nodes[outN].radius, edge.oneWay == true, rhd)
    end
    local f, k = LANES.count(LANES.forTravel(lanes, edge.inNode or a, a))
    if f + k == 0 then return nil end
    return f, k
  end)
  if ok and lf then return lf, lb end
  return nil
end

-- (q112) The lanes of the car's own segment: out[1], the car's place, is no
-- map node, and the window gave it the next edge's lanes: a car on a two-way
-- road before a one-way one would pass without the oncoming sight. The map
-- edge at out[1] when it leads to the route's first node wps[2]; else none.
function M.headLanes(nodes, out, wps, rhd)
  local p, q, to = out[1], out[2], wps[2]
  if not (p and q and wps[1] == nil and to ~= nil) or type(nodes) ~= "table" then return end
  pcall(function()
    local V = G("vec3")
    local a, b = G("map").findBestRoad(V(p.x, p.y, p.z), V(q.x - p.x, q.y - p.y, 0))
    local from = nil
    if a == to then from = b elseif b == to then from = a end
    if from == nil then return end
    -- (the edge behind the car, not the one past the node)
    local f, n = nodes[from].pos, nodes[to].pos
    if (n.x - f.x) * (q.x - p.x) + (n.y - f.y) * (q.y - p.y) <= 0 then return end
    p.lf, p.lb = edgeLanes(nodes, from, to, rhd)
    if p.lf then p.edgeA, p.edgeB = from, to end
  end)
end

-- The neighbours of map node n as a table keyed by node (q112): the graph's
-- (map.getGraphpath().graph, both ends of every edge), else the node's own
-- links (a single-sided map has only some of them there).
function M.mapLinks(nodes, n)
  local ok, l = pcall(function() return G("map").getGraphpath().graph[n] end)
  if ok and type(l) == "table" then return l end
  return nodes[n].links
end

-- Whether map node n is a junction (0.4.0 10.5 decision 7): 3 or more links.
local function isJunction(nodes, n)
  local ok, j = pcall(function()
    local k = 0
    for _ in pairs(M.mapLinks(nodes, n)) do k = k + 1 end
    return k >= 3
  end)
  return ok and j == true
end

-- One-way roads driven against their direction cost this much more in the
-- graph's path search (map.getPointToPointPath's dirMult).
SNAP.DIR_MULT = 1e4

-- Fix A of the 0.4.2 play test (docs/briefs/v0.4.2-playtest-route.md):
-- the window's route from its first point without a map node on (Earth's
-- OSRM line, or its tail after the nodes) snapped onto the loaded road graph
-- (fearless/snap), its points the graph's nodes with their widths, lanes and
-- junctions; beyond the snapped chain the route's points continue shifted by
-- the join's offset. Returns the route, its kind ("graph": nodes only,
-- "snapped", "line": not snapped), the number of points from a map node and
-- why a line was not snapped. out[i]: {x, y, z, hw, lf, lb, junction};
-- wps[i]: the map node of out[i] or nil; veh: the car (out[1] is its place
-- on the route): the start and the height reference of a chain from out[1].
local function snapRoute(out, wps, nodes, rhd, veh)
  local first = nil
  for i = 2, #out - 1 do -- (the last point is the goal or the window's end, never a node)
    if wps[i] == nil then first = i break end
  end
  local nWp = 0
  for i = 1, #out do if wps[i] ~= nil then nWp = nWp + 1 end end
  if not first then return out, "graph", nWp end
  local mp, V = G("map"), G("vec3")
  if type(nodes) ~= "table" or type(mp) ~= "table" or type(mp.findBestRoad) ~= "function"
    or type(mp.getPointToPointPath) ~= "function" or V == nil then return out, "line", nWp, "no_map" end
  local function pos(name)
    local n = nodes[name]
    local p = n and n.pos
    if p == nil then return nil end
    return p.x, p.y, p.z
  end
  local function radius(name)
    local ok, r = pcall(function() return nodes[name].radius end)
    return ok and isFinite(r) and r or nil
  end
  local map = {
    best = function(x, y, z, dx, dy) return mp.findBestRoad(V(x, y, z), V(dx, dy, 0)) end,
    path = function(p, q) return mp.getPointToPointPath(V(p.x, p.y, p.z), V(q.x, q.y, q.z), 0, SNAP.DIR_MULT) end,
    pos = pos,
    radius = radius,
    -- (findBestRoad's pair comes in either order: looked up both ways)
    edge = function(a, b)
      local e = M.mapEdge(nodes, a, b)
      if e then return e.oneWay == true, e.inNode end
      return nil
    end,
  }
  -- hysteresis (0.4.3 5a): a snapped route stays snapped down to SNAP.MIN_LEN_KEEP
  local opts = {node = wps[first - 1], minLen = win.kind == "snapped" and SNAP.MIN_LEN_KEEP or nil}
  if not opts.node and first == 2 and veh then
    pcall(function()
      local p, d = veh:getPosition(), veh:getDirectionVector()
      opts.car = {x = p.x, y = p.y, z = p.z, dx = d.x, dy = d.y}
    end)
  end
  local ok, chain, why = pcall(SNAP.snap, out, first - 1, map, opts)
  if not ok then return out, "line", nWp, "error" end
  -- 0.4.3 5j-B: a "short" line's points without a map node take the width
  -- of the map road they run along: windowRoute runs SNAP.nearWidths with
  -- this map once the line's heights are final
  if not chain then return out, "line", nWp, why, why == "short" and map or nil end
  local res, nNode = {}, 0
  for i = 1, first - 2 do
    res[i] = out[i]
    if wps[i] ~= nil then nNode = nNode + 1 end
  end
  -- the map edge (from, to) a chain point is driven along
  local function along(i)
    local c, nx, pv = chain[i], chain[i + 1], chain[i - 1]
    if c.name then
      if nx and nx.name then return c.name, nx.name end
      if nx and (nx.a == c.name or nx.b == c.name) then return c.name, nx.a == c.name and nx.b or nx.a end
      return nil
    end
    local ax, ay = pos(c.a)
    local bx, by = pos(c.b)
    local o = nx or c
    local p = nx and c or pv
    if not (ax and bx and p) then return nil end
    if (bx - ax) * (o.x - p.x) + (by - ay) * (o.y - p.y) >= 0 then return c.a, c.b end
    return c.b, c.a
  end
  for i, c in ipairs(chain) do
    local e = {x = c.x, y = c.y, z = c.z}
    if c.name then
      e.hw, e.junction, nNode = radius(c.name), isJunction(nodes, c.name) or nil, nNode + 1
      -- (its crossing legs: not the links to the chain's nodes before and
      -- after it, each side on its own; at the chain's start its predecessor
      -- is the route's point before the chain (its node, else the link
      -- pointing back at it), at its end the link pointing on to the route's
      -- next point: a chain starting at a junction made the route's own legs
      -- side roads and the corner wait stopped 39.5 m early, stop-047 P-M2)
      if e.junction then
        local skip = {}
        local function add(d)
          if not d then return false end
          if d.name then skip[d.name] = true elseif d.a then skip[d.a], skip[d.b] = true, true end
          return true
        end
        -- (the link of c's node heading most nearly at point q, or along
        -- direction dir = {x, y} when given: within ~20 deg)
        local function toward(q, dir)
          if dir then q = dir end
          if not (q and isFinite(q.x) and isFinite(q.y)) then return end
          local best, bd = nil, 0.94
          pcall(function()
            local p0 = nodes[c.name].pos
            local qx, qy = q.x - p0.x, q.y - p0.y
            if dir then qx, qy = dir.x, dir.y end
            local ql = math.sqrt(qx * qx + qy * qy)
            if ql < 0.5 then return end
            for m in pairs(M.mapLinks(nodes, c.name)) do
              local mp = nodes[m] and nodes[m].pos
              local mx, my = mp and mp.x - p0.x, mp and mp.y - p0.y
              local ml = mx and math.sqrt(mx * mx + my * my) or 0
              if ml > 1e-6 and (mx * qx + my * qy) / (ml * ql) > bd then best, bd = m, (mx * qx + my * qy) / (ml * ql) end
            end
          end)
          if best ~= nil then skip[best] = true end
        end
        if not add(chain[i - 1]) and i == 1 then
          if wps[first - 2] ~= nil then skip[wps[first - 2]] = true else toward(out[first - 2]) end
        end
        if not add(chain[i + 1]) and i == #chain and isFinite(c.s) then
          -- (the direction of the route's segment past the node: from its
          -- first point past the node to the next one at least 0.5 m on;
          -- the vector node -> that point was > 20 deg off with the GPS
          -- line 2 m beside the road and took a 14 deg side road for the
          -- own continuation, stop-047 Q-M1. A segment starting before the
          -- node would span the turn there. Without one: the point vector)
          local s, beyond, dir = 0, nil, nil
          for k = 2, #out do
            s = s + math.sqrt((out[k].x - out[k - 1].x) ^ 2 + (out[k].y - out[k - 1].y) ^ 2)
            if k >= first and s > c.s + SNAP.MIN_STEP then
              beyond = out[k]
              for j = k + 1, #out do
                local dx, dy = out[j].x - beyond.x, out[j].y - beyond.y
                if dx * dx + dy * dy > 0.25 then
                  dir = {x = dx, y = dy}
                  break
                end
              end
              break
            end
          end
          toward(beyond, dir)
        end
        e.jlegs = WIN.junctionLegs(nodes, c.name, skip, M.mapLinks(nodes, c.name))
      end
    else
      local ra, rb = radius(c.a), radius(c.b)
      if ra and rb then e.hw = ra + (rb - ra) * c.t end
    end
    local a, b = along(i)
    if a and b then
      e.lf, e.lb = edgeLanes(nodes, a, b, rhd)
      e.edgeA, e.edgeB = a, b
    end
    res[#res + 1] = e
  end
  -- beyond the chain: the route's points shifted by the join's offset, their
  -- height Earth's (the ground's, a bridge deck's, interpolated, or 0 where
  -- Earth has not loaded it) put right by SNAP.heights (0.4.3): a point more
  -- than SNAP.Z_EXC off the robust local line (Theil-Sen) of the route's
  -- heights within SNAP.EXC_M takes the line's value (a deck's one or two
  -- points at a 2D crossing), and in one forward pass a missing height
  -- (non-finite or 0) continues the previous point's final height at the
  -- grade of the unchanged heights before it, each point at most Z_RATE per
  -- metre from the previous point's (0.4.2 re-review 1): a real hill or hump
  -- up to that grade is followed exactly, a longer deck-height step next to a
  -- truncated chain becomes a ramp in the window's far part (the next window
  -- snaps from the car again, and the snap itself keeps the chain's level).
  -- No level test or hold here: each patch of one made a new failure (a hump's
  -- descent taken for another level); the local line keeps no state and
  -- follows a slope exactly and a smooth hump closely.
  local Z_RATE = SNAP.GRADE_MAX -- m/m: the steep-road limit the chain's grade uses
  local last = chain[#chain]
  local s, sx, sy = 0, nil, nil
  local free = {}
  for i = 1, #out do
    if i > 1 then s = s + math.sqrt((out[i].x - out[i - 1].x) ^ 2 + (out[i].y - out[i - 1].y) ^ 2) end
    if i >= first - 1 and s > last.s + SNAP.MIN_STEP then
      if not sx then
        local a, b = out[i - 1], out[i]
        local sa = s - math.sqrt((b.x - a.x) ^ 2 + (b.y - a.y) ^ 2)
        local t = s - sa > 1e-9 and (last.s - sa) / (s - sa) or 0
        sx, sy = last.x - (a.x + (b.x - a.x) * t), last.y - (a.y + (b.y - a.y) * t)
      end
      local o = out[i]
      res[#res + 1] = {x = o.x + sx, y = o.y + sy, z = o.z, hw = o.hw, lf = o.lf, lb = o.lb, junction = o.junction,
        jlegs = o.jlegs, edgeA = o.edgeA, edgeB = o.edgeB}
      free[#res] = true
      if wps[i] ~= nil then nNode = nNode + 1 end
    end
  end
  SNAP.heights(res, free, Z_RATE)
  return res, "snapped", nNode
end

-- The raw lanes string and oneWay of the first map edge the route uses
-- (route[i].edgeA -> edgeB: windowRoute, snapRoute), for the path event's
-- log (0.4.3: why the snap fails, finding H); nil when there is none.
local function firstEdge(nodes, route)
  for _, q in ipairs(route) do
    if q.edgeA ~= nil and q.edgeB ~= nil then
      local ok, lanes, oneWay = pcall(function()
        local edge = M.mapEdge(nodes, q.edgeA, q.edgeB)
        return edge.lanes, edge.oneWay
      end)
      if not ok then return nil end
      if type(lanes) ~= "string" then lanes = nil end
      if type(oneWay) ~= "boolean" then oneWay = nil end
      return lanes, oneWay
    end
  end
  return nil
end

-- (q110) BeamNG.Earth's local path may leave the road: a straight leg of
-- 534 m across a slope where the loaded graph lacks the road, or a hop to
-- the road beside. M.fix.route puts Earth's full route in its place there
-- (fearless/farroute repair), centred on the road the terrain material shows
-- (fearless/roadline), at the terrain's height. cache: the cross-sections
-- measured on one route version and coordinate frame (key); BUDGET: material
-- lookups a window (~3-4 us each), the nearest sections first, the rest in
-- the next windows.
M.fix = {ROAD = require("fearless/roadline"), BUDGET = 500, HEAD_DROP = 10, OLD_MIN = 3.5}

-- The level's TerrainBlock or nil.
function M.terrainBlock()
  local sc = G("scenetree")
  local names = sc and sc.findClassObjects("TerrainBlock")
  return type(names) == "table" and names[1] and sc.findObject(names[1]) or nil
end

-- out, wps: windowRoute's points and their map nodes; len: the window's m.
-- Returns out and wps (the same tables when nothing is repaired: no Earth, no
-- bad leg, any doubt) and repair's info (fixed, reason, n, at, why, rejoin;
-- centred = points on the sensed road, shift: roadline run). The points where
-- the run begins and ends keep no lanes and no junction: those belong to
-- the map edge that was left out. The run's points and the one before it are
-- marked laneNone (fearless/window: no neighbour's lanes).
function M.fix.route(out, wps, len, veh)
  local fix = M.fix
  local api = G("beamngEarth_api")
  if type(api) ~= "table" then return out, wps, {fixed = false, reason = "no_api"} end
  local cp, cd = vecOf(veh, "getPosition"), vecOf(veh, "getDirectionVector")
  local hl = cd and sqrt(cd[1] * cd[1] + cd[2] * cd[2]) or 0
  if not cp or hl < 1e-6 then return out, wps, {fixed = false, reason = "no_car"} end
  local car = {x = cp[1], y = cp[2], z = cp[3], ux = cd[1] / hl, uy = cd[2] / hl}
  local res, info = FAR.repair(out, api, car, {len = len + 20, headDrop = fix.HEAD_DROP})
  if not info.fixed then return out, wps, info end
  local ok, r, w = pcall(function()
    local nodes = {}
    for i = 1, #res do nodes[i] = info.loc[i] and wps[info.loc[i]] or nil end
    local a, b = info.first and info.first - 1 or #res, info.last and info.last + 1 or 0
    for _, i in ipairs({a, b}) do
      if res[i] then
        local p = res[i]
        res[i] = {x = p.x, y = p.y, z = p.z, hw = p.hw}
        -- (the edge after the rejoin point is the route's own)
        if i == b then res[i].lf, res[i].lb, res[i].edgeA, res[i].edgeB = p.lf, p.lb, p.edgeA, p.edgeB end
      end
    end
    if info.first then
      for i = math.max(a, 1), info.last do res[i].laneNone = true end
    end
    local key = tostring(info.version) .. "|" .. tostring(info.frame)
    if not fix.cache or fix.cache.key ~= key then fix.cache = {key = key, sec = {}} end
    local v3, ct = G("vec3"), G("core_terrain")
    local tb = v3 and M.terrainBlock()
    local mat = tb and M.MX.materialWith(tb, v3)
    local old = state ~= MANUAL and M.hold.last and M.hold.last.run == runId and M.hold.near(M.hold.last, cp) or nil
    if old and (old.d > 6 or old.ux * car.ux + old.uy * car.uy < 0.9) then old = nil end
    local cinfo
    info.centred, info.shift, cinfo = fix.ROAD.run(res, info, FAR.at, mat and function(x, y) return mat(x, y, car.z) end,
      {budget = fix.BUDGET, cache = fix.cache.sec, corners = FAR.corners, old = old, oldMin = fix.OLD_MIN})
    info.lookups = cinfo and cinfo.lookups
    if info.first then
      local before = res[info.first - 1]
      fix.ROAD.heights(res, info.first, info.last, function(x, y)
        return ct and ct.getTerrainHeight and ct.getTerrainHeight(v3(x, y, 0)) or nil
      end, before and before.z or car.z)
      local free = {}
      for i = 2, #res do free[i] = nodes[i] == nil end
      if info.first == 1 and not (math.abs(res[1].z) >= SNAP.Z_NONE) then res[1].z = car.z end
      SNAP.heights(res, free)
    end
    return res, nodes
  end)
  if not ok then
    logMsg("W", "route repair failed: " .. errText(r))
    return out, wps, {fixed = false, reason = "error", err = errText(r)}
  end
  return r, w, info
end

-- (q110) The last route sent to the run's car, held when Earth's local path
-- jumps to another road and Earth's full route cannot repair it (none, or the
-- car is off it): "if it just drove on, the route would come back". last =
-- {pts, run, key, goal, src, s}: the window as sent, its run and
-- destination, whether it ends at the goal, the car's place on it (m).
M.hold = {SECS = 8, START_LEFT = 150, MIN_LEFT = 100, HW_MIN = 4, GAP = 2, BACK_DOT = -0.5, JUMP_M = 15, last = nil, t0 = nil}

-- The place on the sent route l nearest to pos ({x, y}), looked for around
-- the last one (a route passing near itself): {x, y, d, i, s, left, ux, uy,
-- hw} or nil.
function M.hold.near(l, pos)
  local pts, acc, best = l.pts, 0, nil
  for i = 1, #pts - 1 do
    local a, b = pts[i], pts[i + 1]
    local dx, dy = b.x - a.x, b.y - a.y
    local seg = sqrt(dx * dx + dy * dy)
    if seg > 1e-6 and acc + seg >= l.s - 20 and acc <= l.s + 150 then
      local t = math.max(0, math.min(1, ((pos[1] - a.x) * dx + (pos[2] - a.y) * dy) / (seg * seg)))
      local x, y = a.x + dx * t, a.y + dy * t
      local d = sqrt((x - pos[1]) ^ 2 + (y - pos[2]) ^ 2)
      if not best or d < best.d then
        best = {x = x, y = y, z = a.z + (b.z - a.z) * t, d = d, i = i, s = acc + seg * t, ux = dx / seg, uy = dy / seg,
          hw = a.hw or b.hw}
      end
    end
    acc = acc + seg
  end
  if best then best.left = acc - best.s end
  return best
end

-- (q128) The last sent window's edge at the car: {lf, lb, hw}, or nil (none
-- for this run, or the car is off it).
function M.hold.edge(veh)
  local l, pos = M.hold.last, vecOf(veh, "getPosition")
  local n = l and l.run == runId and pos and M.hold.near(l, pos)
  if not n or n.d > math.max(n.hw or 0, M.hold.HW_MIN) then return nil end
  local p = l.pts[n.i]
  return {lf = p.lf, lb = p.lb, hw = p.hw}
end

-- What names the destination: Earth's (its place and route version: a new
-- one is the owner's change), else the local path's end.
function M.hold.key()
  local ok, g = pcall(function() return G("beamngEarth_api").gps() end)
  if ok and M.route.coordinates(g) then return string.format("%.6f|%.6f|%s", g.lat, g.lon, tostring(g.routeVersion)) end
  return M.dm.routeStamp()
end

-- A window went to the run's car (a held one leaves the sent route as it is).
function M.hold.sent(w)
  if w.held then return end
  M.hold.last = {pts = w.pts, run = runId, key = M.hold.key(), goal = w.goalDist ~= nil, src = w.src, s = WIN.BACK}
  M.hold.t0 = nil
end

-- Why the car may not take window w: it lies farther from the car than its
-- half width (HW_MIN at least) + GAP ("aside", the distance), or leads back
-- ("back"); nil: it may.
function M.hold.bad(w, pos, ux, uy)
  local n = M.hold.near({pts = w.pts, s = WIN.BACK}, pos)
  if not n then return nil end
  if n.d > math.max(n.hw or 0, M.hold.HW_MIN) + M.hold.GAP then return "aside", n.d end
  local a, b = w.pts[2], nil
  for i = 3, #w.pts do
    b = w.pts[i]
    if (b.x - a.x) ^ 2 + (b.y - a.y) ^ 2 >= 100 then break end
  end
  if not b then return nil end
  local dx, dy = b.x - a.x, b.y - a.y
  local l = sqrt(dx * dx + dy * dy)
  if l > 1e-6 and (dx * ux + dy * uy) / l < M.hold.BACK_DOT then return "back", n.d end
  return nil
end

-- w: the run's new window. The last sent route cut at the car instead, when
-- w jumps away (M.hold.bad) and the car is on the last one with START_LEFT m
-- of it ahead; for SECS s (simulation time) or until MIN_LEFT m are left.
-- Never without Earth, for another run or destination, after the car jumped
-- (reset, teleport, recovery), or when Earth's route repaired w.
function M.routeHold(w, veh)
  local h = M.hold
  local l, t0 = h.last, h.t0
  local pos, cd = vecOf(veh, "getPosition"), vecOf(veh, "getDirectionVector")
  local p0, tp = h.pos, h.posT
  h.pos, h.posT = pos, geSimT
  if not (w and l and pos and cd) or type(G("beamngEarth_api")) ~= "table" then return w end
  h.t0 = nil
  if l.run ~= runId or runDriver ~= "own" or not (state == STARTING or state == DRIVING) then return w end
  local moved = p0 and dist3(p0, pos) or 0
  if moved > h.JUMP_M + 2 * (routeInfo(veh).speed or 0) * math.max(0, geSimT - (tp or geSimT)) or l.key ~= h.key() then
    h.last = nil
    return w
  end
  local n = h.near(l, pos)
  if not n then return w end
  l.s = n.s
  if w.src and w.src.fix and w.src.fix.fixed then return w end
  local hl = sqrt(cd[1] * cd[1] + cd[2] * cd[2])
  if hl < 1e-6 then return w end
  local ux, uy = cd[1] / hl, cd[2] / hl
  local why, d = h.bad(w, pos, ux, uy)
  if not why then return w end
  if n.d > math.max(n.hw or 0, h.HW_MIN) + h.GAP or n.ux * ux + n.uy * uy < 0.5
    or n.left < (t0 and h.MIN_LEFT or h.START_LEFT) or (t0 and geSimT - t0 > h.SECS) then return w end
  -- (a width filled in from a neighbour is filled in again)
  local route = {{x = n.x, y = n.y, z = n.z}}
  for i = n.i, #l.pts do
    local p = l.pts[i]
    local hw = p.hwGiven ~= false and p.hw or nil
    if i == n.i then
      route[1].hw, route[1].hwNone, route[1].lf, route[1].lb, route[1].laneNone = hw, p.hwNone, p.lf, p.lb, p.laneNone
    else
      route[#route + 1] = {x = p.x, y = p.y, z = p.z, hw = hw, hwNone = p.hwNone, lf = p.lf, lb = p.lb, laneNone = p.laneNone,
        junction = p.junction, jlegs = p.jlegs}
    end
  end
  local held = WIN.cut(route, WIN.MAX_LEN, {open = not l.goal})
  if not held then return w end
  h.t0 = t0 or geSimT
  held.held, held.src = true, {}
  for k, v in pairs(l.src or {}) do held.src[k] = v end
  held.src.route_ms, held.src.fix = w.src and w.src.route_ms, nil
  held.src.route_hold = {why = why, d = round1(d), t = round1(geSimT - h.t0)}
  return held
end

-- The GPS route from the car's place on it (path[1]) as {x, y, z, hw} (hw =
-- the map node's radius; the start and end points are not nodes), converted
-- only as far as a window of `len` m can reach, and its source: a local path
-- shorter than that is continued with BeamNG.Earth's full route
-- (fearless/farroute) unless Earth's destination is that end (reason
-- "goal"). src.open: the route's last point is not the goal. src.route_n,
-- wp_n, hw_n (0.4.2 9a, the path event): the planner's points converted, how
-- many of them came with a map node (wp) and how many got a width from it;
-- route_kind (snapRoute): "graph", "snapped" or "line" (snap_why: why not
-- snapped), hw_near: how many of hw_n came from the map road beside a line's
-- point (SNAP.nearWidths, 0.4.3 5j-B; nil for none), route_ms: the
-- conversion's GE time (ms). route_head (PE 28.11.): the planner's path had
-- dropped the car's own segment, its first point (a junction node) lay 2 to
-- 15 m ahead of the car (less than half of that aside) on the map road the
-- car is on (headOnRoad, PE fix 1): the car's place was put before it as
-- the route's first point (no map node, no width), so the first leg runs
-- from the car to that point instead of along the next road (a leg at 90
-- degrees to the car clamped it to s = 0, heading lost); the
-- distance to that first point (m), nil when the route started at the car.
-- A repaired route (q110, M.fix.route; route_kind "fixed") is not snapped:
-- the graph there is what led off the road. src.fix: repair's info.
local function windowRoute(len, veh)
  local path, u = routePath(), U()
  if not (path and u) then return nil end
  local src = {source = "local", reason = "covered"}
  local nodes = nil
  pcall(function() nodes = G("map").getMap().nodes end)
  local out, acc, prev = {}, 0, nil
  local rhd = rightHandDrive()
  src.rhd = rhd
  local t0 = (os.clockhp or os.clock)()
  local wps, full, kind, nWp, snapWhy, head, fix = {}, false, nil, 0, nil, nil, nil
  local function counts(s)
    local nHw, nNear = 0, 0
    for _, q in ipairs(out) do
      if q.hw ~= nil then nHw = nHw + 1 end
      if q.hwFrom == "graph_near" then nNear = nNear + 1 end
    end
    s.route_n, s.wp_n, s.hw_n, s.route_kind, s.snap_why = #out, nWp, nHw, kind, snapWhy
    s.hw_near = nNear > 0 and nNear or nil
    s.edge_lanes, s.edge_one_way = firstEdge(nodes, out)
    s.route_ms = ((os.clockhp or os.clock)() - t0) * 1000
    s.route_head, s.fix = head, fix
    return s
  end
  -- PE fix 1 (Codex): whether the straight head car -> p1 (map node wp, the
  -- route's first point, `along` m ahead) runs on the map road the car is on:
  -- the car within the width (+ 1 m) of the road edge map.findBestRoad gives,
  -- that edge within 30 deg of the head, and from its node ahead the road's
  -- nodes (graphpath's two-sided graph, else the nodes' links) lead to wp,
  -- each next node farther along the head, each edge within 30 deg of it and
  -- each node within its width (+ 1 m) of the head's line. A detached road
  -- beside the car (no road between) gets no head: off_route as before.
  local function headOnRoad(cp, p1, wp, along)
    local mp, V = G("map"), G("vec3")
    if wp == nil or type(nodes) ~= "table" or type(nodes[wp]) ~= "table" or type(mp) ~= "table"
      or type(mp.findBestRoad) ~= "function" or V == nil then return false end
    local MARGIN, COS = 1, math.cos(math.rad(30))
    local dx, dy = p1[1] - cp[1], p1[2] - cp[2]
    local l = sqrt(dx * dx + dy * dy)
    if l < 1e-6 then return false end
    local ux, uy = dx / l, dy / l
    local graph = nil
    pcall(function() graph = mp.getGraphpath().graph end)
    local function at(n)
      local q = nodes[n]
      local p = type(q) == "table" and q.pos or nil
      if p == nil or not (isFinite(p.x) and isFinite(p.y)) then return nil end
      return p, isFinite(q.radius) and q.radius or 0
    end
    -- a point's distance along the head and off its line
    local function rel(p)
      local qx, qy = p.x - cp[1], p.y - cp[2]
      return qx * ux + qy * uy, math.abs(qx * uy - qy * ux)
    end
    -- an edge p -> q within COS of the head
    local function aligned(p, q, signed)
      local ex, ey = q.x - p.x, q.y - p.y
      local el = sqrt(ex * ex + ey * ey)
      if el < 1e-6 then return false end
      local c = (ex * ux + ey * uy) / el
      return (signed and c or math.abs(c)) >= COS
    end
    local okB, a, b = pcall(function() return mp.findBestRoad(V(cp[1], cp[2], cp[3]), V(ux, uy, 0)) end)
    if not (okB and a ~= nil and b ~= nil) then return false end
    local pa, ra = at(a)
    local pb, rb = at(b)
    if not (pa and pb and aligned(pa, pb, false)) then return false end
    local ex, ey = pb.x - pa.x, pb.y - pa.y
    local t = math.max(0, math.min(1, ((cp[1] - pa.x) * ex + (cp[2] - pa.y) * ey) / (ex * ex + ey * ey)))
    local ox, oy = pa.x + ex * t - cp[1], pa.y + ey * t - cp[2]
    if sqrt(ox * ox + oy * oy) > math.max(ra, rb) + MARGIN then return false end
    local za, zb = isFinite(pa.z) and pa.z or cp[3], isFinite(pb.z) and pb.z or cp[3]
    if math.abs(za + (zb - za) * t - cp[3]) > 3 then return false end -- (a deck above or below)
    local cur = rel(pa) >= rel(pb) and a or b
    for _ = 1, 16 do
      if cur == wp then return true end
      local cpos = at(cur)
      local cs = rel(cpos)
      local links = type(graph) == "table" and graph[cur] or nil
      if type(links) ~= "table" then links = type(nodes[cur].links) == "table" and nodes[cur].links or {} end
      local nxt, nOff = nil, huge
      for m in pairs(links) do
        local q, r = at(m)
        if q then
          local s, off = rel(q)
          if s > cs + 0.1 and s <= along + MARGIN and off <= r + MARGIN and aligned(cpos, q, true) then
            if m == wp then return true end
            if off < nOff then nxt, nOff = m, off end
          end
        end
      end
      if nxt == nil then return false end
      cur = nxt
    end
    return false
  end
  local p1 = u.vec(path[1].pos)
  local cp, cd = vecOf(veh, "getPosition"), vecOf(veh, "getDirectionVector")
  if p1 and cp and cd and isFinite(cp[1]) and isFinite(cp[2]) and isFinite(cp[3]) then
    local dx, dy, hl = p1[1] - cp[1], p1[2] - cp[2], sqrt(cd[1] * cd[1] + cd[2] * cd[2])
    local along = hl > 1e-6 and (dx * cd[1] + dy * cd[2]) / hl or 0
    local aside = hl > 1e-6 and math.abs(dx * cd[2] - dy * cd[1]) / hl or 0
    -- (a junction's reach only: a car farther from the route still has to drive onto it, off_route)
    if along > 2 and along <= 15 and aside < 0.5 * along and headOnRoad(cp, p1, path[1].wp, along) then
      -- (at the route's height there when it has one: the car's reference is above the road)
      local z = isFinite(p1[3]) and p1[3] or cp[3]
      out[1] = {x = cp[1], y = cp[2], z = z}
      prev = {cp[1], cp[2], z}
      head = round1(sqrt(dx * dx + dy * dy))
    end
  end
  for i, e in ipairs(path) do
    local p = u.vec(e.pos)
    if p then
      if prev then acc = acc + dist3(prev, p) end
      local hw, lf, lb, ea, eb = nil, nil, nil, nil, nil
      if e.wp ~= nil and type(nodes) == "table" then
        local okR, r = pcall(function() return nodes[e.wp].radius end)
        if okR and isFinite(r) then hw = r end
        local nx = path[i + 1]
        if nx and nx.wp ~= nil then
          lf, lb = edgeLanes(nodes, e.wp, nx.wp, rhd)
          ea, eb = e.wp, nx.wp
        end
      end
      local jn = e.wp ~= nil and type(nodes) == "table" and isJunction(nodes, e.wp) or nil
      out[#out + 1] = {x = p[1], y = p[2], z = p[3], hw = hw, lf = lf, lb = lb, edgeA = ea, edgeB = eb,
        junction = jn, jlegs = jn and WIN.junctionLegs(nodes, e.wp, {[path[i - 1] and path[i - 1].wp or 0] = true,
          [path[i + 1] and path[i + 1].wp or 0] = true}, M.mapLinks(nodes, e.wp)) or nil}
      wps[#out] = e.wp
      prev = p
      if acc > len then full = true break end
    end
  end
  local nearMap
  out, wps, fix = M.fix.route(out, wps, len, veh)
  if fix.fixed then
    kind = "fixed"
    for i = 1, #out do if wps[i] ~= nil then nWp = nWp + 1 end end
    local m = 0
    for i = 2, #out do m = m + dist3({out[i - 1].x, out[i - 1].y, out[i - 1].z}, {out[i].x, out[i].y, out[i].z}) end
    full = m > len
  else
    M.headLanes(nodes, out, wps, rhd)
    out, kind, nWp, snapWhy, nearMap = snapRoute(out, wps, nodes, rhd, veh)
  end
  if kind == "line" then
    -- a line's own points (no map node): SNAP.heights as beyond a chain, no rate
    -- clamp (a real hump may be steeper than SNAP.GRADE_MAX). The first point
    -- is the car's place, a trusted reference (0.4.3 re-review: a deck's two
    -- points at the window's start outvote any one-sided fit): at the car's
    -- own height when its route height is more than SNAP.Z_EXC off it (or
    -- none: the car is under a deck), else as it is; free without the car.
    local free = {}
    for i = 1, #out do free[i] = wps[i] == nil end
    local carPos = free[1] and vecOf(veh, "getPosition") or nil
    if carPos and isFinite(carPos[3]) then
      local z = out[1].z
      if not (isFinite(z) and math.abs(z) >= SNAP.Z_NONE and math.abs(z - carPos[3]) <= SNAP.Z_EXC) then
        out[1].z = carPos[3]
      end
      free[1] = false
    end
    SNAP.heights(out, free)
    -- 0.4.3 5j-B: the widths of the map road beside a "short" line's points
    -- (hwFrom "graph_near", none: "graph_none"), after the heights: the
    -- level check needs the point's final height
    if nearMap then pcall(SNAP.nearWidths, out, nearMap) end
  end
  if full then return out, counts(src) end
  local last = path[#path].distToTarget
  if fix.fixed and not fix.rejoin then last = 1e9 end -- (the local end was left out: not the goal)
  local localGoal = not isFinite(last) or last <= GOAL_TOL_M
  local ok, ext, info = pcall(FAR.extend, out, len, G("beamngEarth_api"),
    {localGoal = isFinite(last) and last <= GOAL_TOL_M})
  if not ok then
    info = {source = "local", reason = "error", err = errText(ext)}
    ext = out
  end
  src = counts(info)
  src.rhd = rhd
  src.open = not (info.source == "earth" and info.goal or info.source ~= "earth" and localGoal)
  return ext, src
end

-- Logs a change of the window's route source (at most every 2 s after the first).
local function logRouteSource(src)
  local key = tostring(src.source) .. ":" .. tostring(src.reason)
  if key == routeSrcLog.key or (routeSrcLog.t and geT - routeSrcLog.t < ROUTE_SOURCE_LOG_S) then return end
  routeSrcLog.key, routeSrcLog.t = key, geT
  logEvent("route_source", {source = src.source, reason = src.reason, version = src.version,
    join_d = src.join_d and round1(src.join_d) or nil, far_m = src.far_m and round1(src.far_m) or nil,
    rebases = src.rebases, err = src.err})
end

-- The window for the car's speed now, or nil (no GPS route ahead). minLen
-- (m): a floor of its own (the shadow log's) instead of the run's want state.
local function buildWindow(veh, minLen)
  local speed = routeInfo(veh).speed
  local len = WIN.length(speed)
  local want = minLen
  if want == nil and win.want and win.wantT and geSimT - win.wantT <= win.wantHold then want = win.want end
  if want then len = math.min(math.max(len, want), WIN.MAX_LEN) end
  local ok, w = pcall(function()
    local route, src = windowRoute(len, veh)
    local cut = WIN.cut(WIN.bridgeNarrow(route, {at = M.hold.edge(veh)}), len, src and {open = src.open}) -- (q128)
    if cut and src then
      cut.src = src
      logRouteSource(src)
    end
    if cut then cut.speed = speed end -- (the material extents' range, M.materialExtents)
    return cut and minLen == nil and M.routeHold(cut, veh) or cut
  end)
  if ok then return w end
  logMsg("W", "route window failed: " .. errText(w))
  return nil
end

-- Window seq: GE's real clock in ms (os.clockhp keeps running when GE's Lua
-- is reloaded mid-run, so a re-adopted run's car still takes the next one).
local function nextSeq()
  local s = 0
  pcall(function()
    local c = os.clockhp or os.clock
    s = floor(c() * 1000)
  end)
  if not isFinite(s) or s <= win.seq then s = win.seq + 1 end
  win.seq = s
  return s
end

-- lanes_n: the window's points with a lane count (0.4.3 logging, finding H);
-- edge_lanes, edge_one_way: the first map edge's raw lanes and oneWay.
local function windowFields(w, seq)
  local src = w.src or {}
  local fix = src.fix and src.fix.fixed and src.fix or nil -- (q110)
  local lanesN = 0
  for _, p in ipairs(w.pts) do if type(p.lf) == "number" then lanesN = lanesN + 1 end end
  return {seq = seq, lanes_n = lanesN, edge_lanes = src.edge_lanes, edge_one_way = src.edge_one_way,
    pts = #w.pts, len = round1(w.length), goal_dist = w.goalDist and round1(w.goalDist) or nil,
    route_source = src.source, far_m = src.source == "earth" and src.far_m and round1(src.far_m) or nil,
    route_n = src.route_n, wp_n = src.wp_n, hw_n = src.hw_n, route_kind = src.route_kind,
    snap_why = src.snap_why, hw_near = src.hw_near, route_ms = src.route_ms and round2(src.route_ms) or nil,
    route_head = src.route_head, route_hold = src.route_hold,
    -- (q113: the points with a one-way carriageway's paved room, the m beyond hw at the first)
    way_n = w.way and w.way.way, way_l = w.way and round1(w.way.wayL), way_r = w.way and round1(w.way.wayR),
    route_fix = fix and fix.n, fix_at = fix and round1(fix.at), fix_w = fix and fix.centred, fix_why = fix and fix.why,
    fix_shift = fix and fix.shift and fix.shift > 0 and round1(fix.shift) or nil, fix_look = fix and fix.lookups}
end

-- The window's points as one flat Lua array for the car, {x1, y1, z1, hw1,
-- x2, ...} at 1 cm and hw 0.1 m (0 = none, negative = a width cut filled in
-- from a neighbour, hwGiven = false; WIN.HW_NONE_LIT = none and never filled
-- in, hwNone), decoded by fearless/window
-- unpack: a 600-point window (2.6 km) must stay within 24 kB (~30 bytes a
-- point; named fields took ~52).
local function ptsLiteral(w)
  local parts = {}
  for i, p in ipairs(w.pts) do
    parts[i] = string.format("%.2f,%.2f,%.2f,%s", p.x, p.y, p.z, p.hw and string.format("%.1f", p.hwGiven == false and -p.hw or p.hw) or p.hwNone and WIN.HW_NONE_LIT or "0")
  end
  return "{" .. table.concat(parts, ",") .. "}"
end

-- The window's material extents for the car (fearless/matext: per point
-- with a given width and side, the run of the route's own terrain
-- groundmodel beyond hw with no mesh above the terrain, measured on
-- cross-sections every <= MX.SECTION m between the points and along each
-- point's bisector, L3a-2) as pack's runs literal; "nil" without a terrain
-- or any extent, or on a failure mid-window (no partial extents; an older
-- car side ignores it). The lookups: the TerrainBlock's getMaterialIdxWs
-- and its material's groundmodel (editor/rallyEditor/drivelineTab's
-- surface probe; cached per index; false: unknown, a break), the static
-- surface (be:getSurfaceHeightBelow from the route's height + START_DZ)
-- against the terrain's height (core_terrain.getTerrainHeight); a route
-- point off the terrain's height (a bridge deck) has none.
-- Only the first MX.RANGE m of a window within MX.BUDGET lookups (the
-- rest: none this window); M.matCache keeps the segments' and bisectors'
-- results across a run's windows (cleared at a run's start and a map's
-- load and end), so a window resent every 0.5 s / 50 m measures only its
-- new segments.
-- (M.MX, M.matsLiteral, M.matCache: the main chunk's locals are full)
-- (q113) A known one-way road's extents never reach past half way to another
-- road's centre line (fearless/matext carriageway): map.findClosestRoad,
-- M.roadCache keeps its results while the graph (a new one per map load:
-- Earth's grows, the opposite carriageway may load later) and M.matCache are
-- the same.
M.MX = require("fearless/matext")
function M.materialExtents(pts, rhd, speed)
  local MX = M.MX
  local t0 = os.clock()
  local okCall, n, st = pcall(function()
    local sc, v3, be_, ct = G("scenetree"), G("vec3"), G("be"), G("core_terrain")
    if not (sc and v3 and be_ and ct and ct.getTerrainHeight and type(pts) == "table") then return 0, nil end
    local tb = M.terrainBlock()
    if not tb then return 0, nil end
    local materialAt = MX.materialWith(tb, v3)
    local onTerrain = MX.onTerrainWith(function(x, y) return ct.getTerrainHeight(v3(x, y, 0)) end,
      function(x, y, z) return be_:getSurfaceHeightBelow(v3(x, y, z)) end)
    M.matCache = M.matCache or MX.newCache()
    local mp, nodes, gp = G("map"), nil, nil
    pcall(function() nodes, gp = mp.getMap().nodes, mp.getGraphpath() end)
    local rc = M.roadCache
    if not rc or rc.gp ~= gp or rc.mat ~= M.matCache then M.roadCache = {gp = gp, mat = M.matCache, seg = {}, n = 0} end
    -- (its search radius starts at the map's widest road and doubles up to the limit: 2 r covers r)
    local closest = nodes and gp and type(mp.findClosestRoad) == "function" and function(x, y, z, r)
      local n1, n2 = mp.findClosestRoad(v3(x, y, z), 2 * r)
      local p, q = nodes[n1 or 0], nodes[n2 or 0]
      if not (p and q) then return nil end
      -- (in plan: the route's height may be off the map's)
      p, q = p.pos, q.pos
      local dx, dy = q.x - p.x, q.y - p.y
      local l2 = dx * dx + dy * dy
      local t = l2 > 1e-9 and math.max(0, math.min(1, ((x - p.x) * dx + (y - p.y) * dy) / l2)) or 0
      return sqrt((p.x + t * dx - x) ^ 2 + (p.y + t * dy - y) ^ 2)
    end or nil
    local cnt, s, err = MX.safeExtents(pts, materialAt, onTerrain,
      {cache = M.matCache, closest = closest, rhd = rhd, roads = M.roadCache, range = MX.rangeAt(speed), rangeWay = MX.wayRange(speed)})
    if err then logMsg("W", "fearless: material extents failed: " .. tostring(err)) end
    return cnt, s
  end)
  if not okCall then
    if type(pts) == "table" then for _, p in ipairs(pts) do p.mxL, p.mxR, p.way, p.sxL, p.sxR = nil, nil, nil, nil, nil end end
    st = {err = tostring(n)}
    n = 0
  end
  if st then st.ms = (os.clock() - t0) * 1000 end
  return n, st
end

-- The literal and the stats (nil: no terrain). (q136) w.smatsL: the shoulder extents' literal, sent beside the
-- mats or alone (M.smatsArg).
function M.matsLiteral(w)
  local _, st = M.materialExtents(w.pts, w.src and w.src.rhd == true, w.speed)
  w.way = st and (st.way or 0) > 0 and st or nil
  w.smatsL = M.MX.literalShoulder(w.pts)
  return M.MX.literal(w.pts), st
end

-- The shoulder extents' part of a command (q136): nothing without shoulder extents ("nil"), so a window without
-- grass or dirt beside the road is byte-identical to the older wire (the car reads the missing argument or field as
-- nil); else sep .. s. The shoulder goes on its own, without mats too: pos (setPath's positional arguments) then
-- holds the mats' place with nil when m is none.
function M.smatsArg(m, s, sep, pos)
  if s == nil or s == "nil" then return "" end
  if pos and (m == nil or m == "nil") then return sep .. "nil" .. sep .. s end
  return sep .. s
end

-- One "mats" event per run window with the extents' stats (fearless/matext
-- windowExtents; dropped: the mats left off the command for its size).
function M.logMats(st, seq, dropped)
  if not st then return end
  local gms = type(st.gms) == "table" and table.concat(st.gms, "|") or nil
  logEvent("mats", {seq = seq, pts = st.pts, given = st.given, on = st.on, mesh = st.mesh,
    gms = gms ~= "" and gms or nil, sides = st.sides, beyond = st.beyond, lookups = st.lookups,
    cached = st.cached, cut = st.cut and st.cut > 0 and st.cut or nil, roads = st.roads, sx = st.shoulder,
    ms = st.ms and round2(st.ms) or nil, dropped = dropped or nil, err = st.err})
end

local function goalLiteral(w) return w.goalDist and string.format("%.2f", w.goalDist) or "nil" end

-- The window's lane counts for the car (fearless/window packLanes runs) and
-- the map's driving side: "nil" and false without lanes (an older car side
-- ignores both).
local function lanesLiteral(w)
  local runs = WIN.packLanes(w.pts)
  if not runs then return "nil" end
  local parts = {}
  for i, n in ipairs(runs) do parts[i] = string.format("%d", n) end
  return "{" .. table.concat(parts, ",") .. "}"
end

local function rhdLiteral(w) return tostring(w.src and w.src.rhd == true or false) end

-- The window's junction points (fearless/window packJunctions: their
-- indices, with their legs {i, x, y, dx, dy, hw, ...} where known), "nil"
-- without any; and how many junctions' legs were left out. room (bytes, nil:
-- no limit) is what the rest of the command leaves of WIN.CMD_BYTES: in a
-- dense junction network the legs doubled a 2.6 km start command to 34 kB
-- (stop-047 P-M1), so every junction is listed by its index and the legs
-- go to the nearest junctions along the window from route[1] (pts[2], the
-- car's place) while they fit; a junction without them keeps the corner
-- wait's own stop (VEH.legRooms unknown). "nil" when not even the indices fit.
-- Third value: the junction data kept (marks listed + junctions with legs).
local function junctionsLiteral(w, room)
  local list = WIN.packJunctions(w.pts)
  if not list then return "nil", 0, 0 end
  local plain, legs, order = {}, {}, {}
  for _, n in ipairs(list) do
    local i = type(n) == "table" and n[1] or n
    if not plain[i] then
      plain[i] = string.format("%d", i)
      order[#order + 1] = i
    end
    if type(n) == "table" then
      local f = {string.format("%d,%.2f,%.2f", n[1], n[2], n[3])}
      for k = 4, #n - 2, 3 do f[#f + 1] = string.format("%.3f,%.3f,%.2f", n[k], n[k + 1], n[k + 2]) end
      legs[i] = (legs[i] and legs[i] .. "," or "") .. "{" .. table.concat(f, ",") .. "}"
    end
  end
  local used = 1 + #order
  for _, i in ipairs(order) do used = used + #plain[i] end
  if room and used > room then return "nil", #order, 0 end
  local pts, cum = w.pts, {0}
  for k = 2, #pts do cum[k] = cum[k - 1] + math.sqrt((pts[k].x - pts[k - 1].x) ^ 2 + (pts[k].y - pts[k - 1].y) ^ 2) end
  local s0 = cum[2] or 0
  local near = {}
  for _, i in ipairs(order) do if legs[i] then near[#near + 1] = i end end
  table.sort(near, function(a, b)
    local da, db = math.abs((cum[a] or 0) - s0), math.abs((cum[b] or 0) - s0)
    if da ~= db then return da < db end
    return a < b
  end)
  local take, cut, nTake = {}, 0, 0
  for _, i in ipairs(near) do
    local more = #legs[i] - #plain[i]
    if cut == 0 and (not room or used + more <= room) then
      take[i], used, nTake = true, used + more, nTake + 1
    else
      cut = cut + 1
    end
  end
  local parts = {}
  for k, i in ipairs(order) do parts[k] = take[i] and legs[i] or plain[i] end
  return "{" .. table.concat(parts, ",") .. "}", cut, #order + nTake
end

-- The bytes a command call leaves for its junctions literal: call(j) is
-- the command's call with junctions literal j (WIN.CMD_BYTES, the
-- command's prefix and suffix and the call with "nil" counted).
function M.junctionRoom(call)
  return WIN.CMD_BYTES - #CMD_PREFIX - #CMD_SUFFIX - (#call("nil") - 3)
end

-- The mats part of a command: nothing without mats ("nil"), so a window
-- without material data is byte-identical to the pre-L3a wire (the car
-- reads the missing argument or field as nil); else sep .. m.
function M.matsArg(m, sep)
  if m == nil or m == "nil" then return "" end
  return sep .. m
end

-- The command call(j, m, sm) with the junctions literal j, the mats literal m and the shoulder literal sm fitted to
-- WIN.CMD_BYTES (smatsL: the shoulder extents', q136, nil/"nil" none): when the whole command is over the limit or
-- the extents cost junction legs, the shoulder goes first, then the mats (L3a-2), then junctionsLiteral cuts legs
-- as before. Returns the call, the junctions cut and whether the mats were dropped (and whether the shoulder was).
function M.fitCall(w, matsL, call, smatsL)
  local function none(v) return v == nil or v == "nil" end
  local function with(m, sm) return function(j) return call(j, m, sm) end end
  local hasM, hasS = not none(matsL), not none(smatsL)
  local c = with(hasM and matsL or "nil", hasS and smatsL or "nil")
  local jL, jCut, kept = junctionsLiteral(w, M.junctionRoom(c))
  local full = c(jL)
  if not (hasM or hasS) then return full, jCut, false, false end
  local c0 = with("nil", "nil")
  local jL0, jCut0, kept0 = junctionsLiteral(w, M.junctionRoom(c0))
  local function fits(cc, jl, k)
    -- (kept: the junction marks listed plus the legs: dropping the extents wins whenever it keeps more junction
    -- data, marks or legs)
    return #CMD_PREFIX + #cc(jl) + #CMD_SUFFIX <= WIN.CMD_BYTES and k >= kept0
  end
  if fits(c, jL, kept) then return full, jCut, false, false end
  if hasM and hasS then
    local c1 = with(matsL, "nil")
    local jL1, jCut1, kept1 = junctionsLiteral(w, M.junctionRoom(c1))
    if fits(c1, jL1, kept1) then
      logMsg("W", string.format("fearless: shoulder mats dropped (%d bytes, %d junction legs cut)", #full, jCut))
      return c1(jL1), jCut1, false, true
    end
  end
  logMsg("W", string.format("fearless: mats dropped (%d bytes, %d junction legs cut)", #full, jCut))
  return c0(jL0), jCut0, hasM, hasS
end

-- The window's points for the log at the car's precision (win_dump): x, y, z
-- in integer cm, the first absolute and the rest relative to the point
-- before; hw in integer dm, -1 when missing (a nil would end the array).
local function dumpFields(w, seq)
  local xs, ys, zs, hws = {}, {}, {}, {}
  local px, py, pz = 0, 0, 0
  for i, p in ipairs(w.pts) do
    local x, y, z = floor(p.x * 100 + 0.5), floor(p.y * 100 + 0.5), floor(p.z * 100 + 0.5)
    xs[i], ys[i], zs[i] = x - px, y - py, z - pz
    px, py, pz = x, y, z
    hws[i] = p.hw and floor(p.hw * 10 + 0.5) or -1
  end
  return {seq = seq, n = #w.pts, x = xs, y = ys, z = zs, hw = hws}
end

-- The window's largest height step between two consecutive points (m).
local function zStep(pts)
  local worst = 0
  for i = 2, #pts do
    local dz = math.abs(pts[i].z - pts[i - 1].z)
    if dz > worst then worst = dz end
  end
  return worst
end

local function markWindow(veh)
  win.t, win.pos = geT, routeInfo(veh).pos
end

-- Sends the run's car a new window (fearless_vdrive.setPath), or with wveh
-- the watched car (fearless_vdrive.watchPath, logged as w_path). Returns the
-- seq sent, or nil (no GPS route: the car stops at the end of the last one).
local function sendWindow(why, wveh)
  local veh = wveh or runVehicle()
  if not veh then return nil end
  markWindow(veh)
  local w = buildWindow(veh, wveh and win.watch.len or nil)
  if not w then
    if not win.missing then logEvent("path_missing", {why = why}) end
    win.missing = true
    return nil
  end
  win.missing = false
  local seq = nextSeq()
  local ptsL, goalL, lanesL, rhdL = ptsLiteral(w), goalLiteral(w), lanesLiteral(w), rhdLiteral(w)
  local matsL, mst = "nil", nil
  if not wveh then matsL, mst = M.cost:measure("materials", M.matsLiteral, w) end
  local function call(j, m, sm)
    return string.format("%s(%s, %s, %s, %s, %s, %s, %s%s)", wveh and "watchPath" or "setPath",
      quote(wveh and win.watch.id or runId), num(seq), ptsL, goalL, lanesL, rhdL, j,
      M.matsArg(m, ", ") .. M.smatsArg(m, sm, ", ", true))
  end
  local full, jCut, dropped = M.fitCall(w, matsL, call, w.smatsL)
  command(veh, full)
  if not wveh then M.hold.sent(w) end
  local fields = windowFields(w, seq)
  fields.why = why
  if jCut > 0 then fields.j_cut = jCut end
  fields.mat = M.windowMaterials(w.pts)
  logEvent(wveh and "w_path" or "path", fields)
  M.logMats(mst, seq, dropped)
  win.sent = win.sent + 1
  local kind = fields.route_kind
  local extra = nil
  if win.sent > 1 and kind ~= win.kind then extra = "kind" elseif zStep(w.pts) > WIN_DUMP_DZ then extra = "z_step" end
  win.kind = kind
  -- (q110) a repair or a hold that appears or goes is always dumped
  local mark = fields.route_hold and "hold" or fields.route_fix and "fix" or nil
  if win.sent > 1 and mark ~= win.mark then extra, win.dumpT = mark or "fix_end", nil end
  win.mark = mark
  if win.sent % WIN_DUMP_EVERY == 1 then
    logEvent("win_dump", dumpFields(w, seq), true)
  elseif extra and (win.dumpT == nil or geT - win.dumpT >= WIN_DUMP_EXTRA_S) then
    win.dumpT = geT
    local d = dumpFields(w, seq)
    d.why = extra
    logEvent("win_dump", d, true)
  end
  return seq
end

-- Why a new window is due now, or nil.
local function windowDue(veh)
  if win.t == nil then return "adopted" end
  if geT - win.t >= WINDOW_PERIOD_S then return "timer" end
  local pos = routeInfo(veh).pos
  if win.pos and pos and dist3(win.pos, pos) >= WINDOW_MOVE_M then return "moved" end
  return nil
end

-- Run state ---------------------------------------------------------------------------

local function newRunId()
  runSerial = runSerial + 1
  return string.format("r%s_%d", sessionTag, runSerial)
end

function M.cost.syncRun(s)
  local cost = M.cost
  local id = s ~= MANUAL and runId or nil
  if id ~= cost.runId or (s == PARKED and state ~= PARKED) then
    if cost.inUpdate then
      cost.endWindow = true
    else
      cost.flushEvent()
      cost.runId, cost.driver = id, cost.driverName(id and runDriver)
    end
  end
end

local function setState(s)
  M.cost.syncRun(s)
  state = s
  if s ~= STARTING then ackTimer = 0 end
  if s ~= DRIVING then reroutePending = false end
  if s == MANUAL then runGoal, runGoalUnknown = nil, false end
end

-- GE ends the run itself (the command to the car is already queued).
local function detach()
  setState(MANUAL)
  attached = false
  runGen = runGen + 1
end

local function enterStarting()
  setState(STARTING)
  ackTimer = 0
  arrival = false
end

local function adoptRun(id, vehId, s, gearbox, drv)
  local changed = id ~= runId
  runId, runVehId = id, vehId
  if gearbox ~= nil then gearboxSaved = gearbox end
  if RUN_DRIVERS[drv] then runDriver = drv elseif changed then runDriver = "game" end
  if changed then
    arrival = false
    win.t, win.pos, win.missing, win.sent, win.kind, win.dumpT = nil, nil, false, 0, nil, nil -- an own run gets a window at once
    -- GE did not see this run start, so its goal is unknown: the current GPS
    -- goal may have moved since. No arrival phase; the AI's route end parks.
    runGoal, goalChangedLogged = nil, false
    runGoalUnknown, goalUnknownLogged, stopReason = true, false, nil
    lastNodes, lastProgress, rerouteT, reroutePending = nil, 1, nil, false
  end
  attached = true
  if s == STARTING then enterStarting() else setState(s) end
  runInfoT = geT
end

local function sendStatus(veh)
  if not veh then return end
  reqSerial = reqSerial + 1
  local reqId = string.format("q%s_%d", sessionTag, reqSerial)
  pendingStatus[reqId] = {runId = runId or false, gen = runGen}
  command(veh, "status(" .. quote(reqId) .. ")")
end

local REFUSAL_NOTICE = {
  no_vehicle = "Fearless Driver: no player vehicle",
  foreign_ai = "Fearless Driver: another system controls the car (mission, scenario or taxi)",
  no_route = "Fearless Driver: set a GPS destination first (big map, M)",
  no_ack = "Fearless Driver: the car is not responding - AI not started",
  input_held = "Fearless Driver: release the controls first",
  busy = "Fearless Driver: the car is busy with another AI run",
  no_nodes = "Fearless Driver: could not start (no route nodes)",
  route_failed = "Fearless Driver: could not start the AI on this route",
  off_route = "Fearless Driver: drive onto the GPS route first",
  input_blocked = "Fearless Driver: the car did not take the AI's inputs - AI not started",
}

-- quiet: no notice (a profile run: fearless_profiler words its own end).
local function refuse(reason, source, extra, quiet)
  if not quiet then notice(REFUSAL_NOTICE[reason] or ("Fearless Driver: could not start (" .. tostring(reason) .. ")")) end
  local fields = {reason = reason, source = source}
  for k, v in pairs(extra or {}) do fields[k] = v end
  logEvent("ai_refused", fields)
end

-- Reroute -------------------------------------------------------------------------------

-- Car position projected on segment a -> b: parameter t (clamped 0..1) and distance.
local function projectOnSegment(pos, a, b)
  local d = {b[1] - a[1], b[2] - a[2], b[3] - a[3]}
  local len2 = d[1] * d[1] + d[2] * d[2] + d[3] * d[3]
  local t = 0
  if len2 > 1e-9 then
    t = ((pos[1] - a[1]) * d[1] + (pos[2] - a[2]) * d[2] + (pos[3] - a[3]) * d[3]) / len2
    if t < 0 then t = 0 elseif t > 1 then t = 1 end
  end
  return t, dist3(pos, {a[1] + d[1] * t, a[2] + d[2] * t, a[3] + d[3] * t})
end

-- The rest of `nodes` by progress along them: the car is projected on the
-- node polyline (segments i -> i + 1, never one before `fromSeg`, so a
-- passed node next to a return leg does not win) and the list starts at
-- node i + 1. Returns rest, i; nil when the car is past the last node (the
-- route end: no reroute) or the nodes are not on the map.
local function remainingNodes(nodes, veh, fromSeg)
  local u, m = U(), G("map")
  local pos = vecOf(veh, "getPosition")
  if not (u and m and pos and nodes and nodes[2]) then return nil end
  local okM, mapNodes = pcall(function() return m.getMap().nodes end)
  if not okM or type(mapNodes) ~= "table" then return nil end
  local pts = {}
  for i, n in ipairs(nodes) do
    pts[i] = mapNodes[n] and u.vec(mapNodes[n].pos)
    if not pts[i] then return nil end
  end
  local best, bestT, bestD = nil, 0, huge
  for i = math.max(fromSeg or 1, 1), #nodes - 1 do
    local t, d = projectOnSegment(pos, pts[i], pts[i + 1])
    if d < bestD then best, bestT, bestD = i, t, d end
  end
  if not best or (best == #nodes - 1 and bestT >= 1) then return nil end
  local out = {}
  for i = best + 1, #nodes do out[#out + 1] = nodes[i] end
  return out, best
end

-- The route for a reroute: the GPS route from the car's position while its
-- goal is still the run's goal, else the rest of the nodes last sent (a
-- changed GPS destination keeps the run's own nodes, like the AI did
-- before). Returns nodes, source ("gps" / "last") or nil.
local function rerouteNodes(veh)
  if not routeInfo(veh).goalChanged then
    local nodes = routeNodes(veh)
    if nodes then return nodes, "gps" end
  end
  local rest, seg = remainingNodes(lastNodes, veh, lastProgress)
  if rest then return rest, "last", seg end
  return nil
end

-- Sends the run's car the route again (fearless_vdrive.reroute). Returns
-- the fields for the log event.
local function sendReroute()
  local veh = runVehicle()
  local nodes, source, seg = nil, nil, nil
  if veh then nodes, source, seg = rerouteNodes(veh) end
  reroutePending = false
  if not nodes then return {rerouted = false, nodes = 0} end
  rerouteT = geT
  -- A GPS list is the new reference; a fallback keeps the old one and its progress.
  if source == "gps" then lastNodes, lastProgress = nodes, 1 else lastProgress = seg end
  command(veh, string.format("reroute(%s, %s, {aggression = %s})", quote(runId), nodesLiteral(nodes),
    num(aggression) or num(AGGRESSION_DEFAULT)))
  return {rerouted = true, nodes = #nodes, source = source}
end

local function rerouteSoon() return rerouteT ~= nil and geT - rerouteT < REROUTE_COALESCE_S end

-- The game AI's route ended (onAiRouteDone, by = "hook", or the car's own
-- detection, by = "car"; ai.lua ends the route at the last waypoint of its
-- list). While DRIVING and farther than ROUTE_END.RADIUS_M from the run's
-- goal (along the GPS route, else the straight line), the car gets the
-- next route from its position; near the goal, with an unknown or changed
-- goal, without a new route or after MAX_TRIES ends without progress, it
-- parks as before (routeDone -> "route_end"). Returns the log fields, nil
-- for the same route end once more.
local function routeEnded(by)
  local re = routeEnd
  if re.run ~= runId then
    re = {run = runId, tries = 0}
    routeEnd = re
  end
  if re.t and geT - re.t < ROUTE_END.SAME_S and not (rerouteT and rerouteT >= re.t) then return nil end
  re.t = geT
  local veh = runVehicle()
  local d = nil
  if state == DRIVING and veh and not runGoalUnknown then
    local info = routeInfo(veh)
    if info.goalChanged then
      d = nil
    elseif info.dist and not info.distFallback then
      d = info.dist
    elseif runGoal and info.pos then
      d = dist3(runGoal, info.pos)
    end
  end
  local fields = {by = by, dist_to_goal = d, tries = re.tries}
  if d and d > ROUTE_END.RADIUS_M then
    if re.refDist and d < re.refDist - ROUTE_END.PROGRESS_M then re.tries, re.refDist = 0, nil end
    if re.tries < ROUTE_END.MAX_TRIES then
      local r = sendReroute()
      if r.rerouted then
        re.tries, re.refDist = re.tries + 1, re.refDist or d
        logEvent("route_continue", {dist_to_goal = d, nodes = r.nodes, source = r.source, tries = re.tries, by = by})
        fields.action, fields.tries = "continue", re.tries
        return fields
      end
      fields.why = "no_route"
    else
      fields.why = "no_progress"
    end
  end
  command(veh, "routeDone(" .. quote(runId) .. ")")
  fields.action = "park"
  return fields
end

-- Profile ----------------------------------------------------------------------------------

local function P() return G("fearless_profiles") end

-- k / g0 / ksurf: the profile's steering start values (fearless/profile
-- steerStart without a surface: the entry with the most steady seconds; the
-- car re-chooses K by its start surface, plan.steer_k).
local function profileFields(what, p, key, why)
  local s = type(p) == "table" and type(p.stats) == "table" and p.stats or {}
  local k, g0, ksurf = PROFILE.steerStart(p, nil)
  return {what = what, key = key or (type(p) == "table" and p.key) or nil, runs = s.runs, km = s.km, why = why,
    k = k, g0 = g0, ksurf = ksurf}
end

local function rememberProfileRun(id, key, vehId)
  profileRuns[id] = {key = key, vehId = vehId}
  profileOrder[#profileOrder + 1] = id
  while #profileOrder > PROFILE_RUNS_KEPT do profileRuns[table.remove(profileOrder, 1)] = nil end
end

-- The start's `profile = <literal>` option (", profile = {...}"), or "" when
-- the car has no key; a read error gives the defaults (never blocks the run).
-- Also the profile events, logged after ai_start_sent.
local function profileOption(veh, id, vehId)
  local pr = P()
  if not pr then return "", {} end
  local ok, p, info = pcall(pr.forVehicle, veh)
  if not ok or type(p) ~= "table" then
    return "", {{what = "invalid", why = ok and type(info) == "table" and info.why or errText(p)}}
  end
  local lit, why = PROFILE.encode(p)
  local evs = {}
  if why then evs[#evs + 1] = profileFields("invalid", p, info.key, why) end
  evs[#evs + 1] = profileFields(info.what, p, info.key, info.why)
  rememberProfileRun(id, info.key, vehId)
  return ", profile = " .. lit, evs
end

-- The own run's start option `tune = <literal>` (", tune = {...}"): the
-- applied values of the "*" key plus `tuned` (the tuned ones, differing for a
-- shadow param), from fearless_tunestore, and the `tune` start event's fields.
-- "" and no event without the store; never raises.
function M.tuneOption()
  local ts = G("fearless_tunestore")
  local u = U()
  if type(ts) ~= "table" or type(ts.values) ~= "function" or not u then return "", nil end
  local ok, vals = pcall(ts.values, "*")
  if not ok or type(vals) ~= "table" then return "", nil end
  local okL, lit = pcall(u.literal, vals)
  if not okL then return "", nil end
  local applied = {}
  for _, name in ipairs(require("fearless/tune").NAMES) do applied[name] = vals[name] end
  return ", tune = " .. lit, {what = "start", applied = applied, tuned = vals.tuned}
end

-- A meet_sample / stand_sample / knob_sample of the own driver's run into the tuning store
-- (key "*"); the classification is fearless/tune's. The game AI's runs and
-- the shadow watch (w_* events never get here) tune nothing.
function M.tuneSample(kind, msg)
  local ts = G("fearless_tunestore")
  if runDriver ~= "own" or type(ts) ~= "table" or type(ts.record) ~= "function" then return end
  local ok, list = pcall(require("fearless/tune").classify, kind, msg)
  if not ok then
    logMsg("E", "tune classify failed: " .. errText(list))
    return
  end
  for _, c in ipairs(list) do pcall(ts.record, c.kind, c.name, "*", c.arg) end
end

-- The car's profile messages: saved for a run GE started on that car with
-- that key, until the run's profile_frozen.
local function onProfileMessage(kind, msg)
  local entry = profileRuns[msg.run_id]
  local fields = {run_id = msg.run_id, veh_id = msg.veh_id}
  if not entry or entry.vehId ~= msg.veh_id then
    ignoredMessages = ignoredMessages + 1
    fields.what, fields.why = "invalid", "unknown_run"
    logEvent("profile", fields)
    return
  end
  fields.key = entry.key
  if kind == "profile_frozen" then
    entry.frozen = true
    fields.what, fields.why = "frozen", msg.why
    logEvent("profile", fields)
    return
  end
  local p = msg.profile
  local s = type(p) == "table" and type(p.stats) == "table" and p.stats or {}
  fields.runs, fields.km, fields.final = s.runs, s.km, msg.final
  -- the final message ends the run: its steering as the run left it
  if msg.final then fields.k, fields.g0, fields.ksurf = PROFILE.steerStart(p, nil) end
  if entry.frozen or entry.forgotten then
    fields.what, fields.why = "invalid", entry.frozen and "frozen" or "forgotten"
  elseif type(p) ~= "table" or p.key ~= entry.key then
    fields.what, fields.why = "invalid", "key"
  else
    local pr = P()
    local ok, saved, why = false, false, "no_profiles"
    if pr then ok, saved, why = pcall(pr.save, p) end
    if not ok then saved, why = false, errText(saved) end
    fields.what, fields.why = saved and "saved" or "invalid", not saved and why or nil
  end
  logEvent("profile", fields)
end

-- The menu's "Forget this car's learning": refused while a run drives.
function M.forgetProfile()
  if OWNED_DRIVING[state] then return false, "running" end
  local pr, veh = P(), playerVehicle()
  if not pr or not veh then return false, "no_vehicle" end
  local ok, done, why = pcall(pr.forget, veh)
  if not ok then return false, errText(done) end
  if done then
    -- A late profile message of an earlier run must not bring the learning back.
    local key = pr.keyOf(veh)
    for _, e in pairs(profileRuns) do if e.key == key then e.forgotten = true end end
    -- (L1, Codex review D) nor the car's in-memory envelope: the next run with the same key skips its
    -- load (fearless_vown powerLoad) and would write it back into the fresh profile
    queue(veh, "if fearless_vown and fearless_vown.powerForget then fearless_vown.powerForget() end")
  end
  return done, why
end

-- Actions -------------------------------------------------------------------------------

local function startRun()
  local veh = playerVehicle()
  local vehId = idOf(veh)
  local drv = driver
  if not veh or vehId == nil then refuse("no_vehicle", "ge", {drv = drv}) return end
  local foreign = foreignActive()
  if foreign then refuse("foreign_ai", "ge", {owner = foreign, drv = drv}) return end
  local nodes, w = nil, nil
  if drv == "own" then
    -- (traffic and parked cars: the own AI drives among them since 0.4.0
    -- 10.6; the run start logs them, fearless_profiler still refuses them)
    -- the start window snaps without the previous run's kind (hysteresis)
    local kindBefore = win.kind
    win.kind = nil
    M.hold.last, M.hold.t0, M.fix.cache = nil, nil, nil -- (q110: a start takes the route as it is)
    w = M.cost:measure("window", buildWindow, veh)
    if not w then
      win.kind = kindBefore
      refuse("no_route", "ge", {drv = drv})
      return
    end
  else
    nodes = routeNodes(veh)
    if not nodes then refuse("no_route", "ge", {drv = drv}) return end
  end
  local id = newRunId()
  runId, runVehId, gearboxSaved, runInfoT, runDriver = id, vehId, nil, geT, drv
  runGen = runGen + 1
  M.matCache = nil -- the material extents' cache is the run's
  win.sent, win.want, win.kind, win.dumpT = 0, nil, nil, nil
  win.watch.id, win.watch.t, win.watch.skip = nil, nil, nil -- the car's start stops its watch (a new one after the run)
  attached = true
  enterStarting()
  runGoal, goalChangedLogged = pathGoal(routePath()), false
  runGoalUnknown, stopReason = false, nil
  lastNodes, lastProgress, rerouteT, reroutePending = nodes, 1, nil, false
  loadVdrive(veh)
  queue(veh, string.format(DRAW_CMD, tostring(showLine)))
  local profileOpt, profileEvents = profileOption(veh, id, vehId)
  local tuneOpt, tuneEvent = "", nil
  -- (q103) the level decides the experiments (the car draws them above 100 %), not data mode
  local levelOpt = ", level = " .. num(level)
  if w then tuneOpt, tuneEvent = M.tuneOption() end
  if w then
    local seq = nextSeq()
    markWindow(veh)
    win.missing = false
    local ptsL, goalL, lanesL, rhdL = ptsLiteral(w), goalLiteral(w), lanesLiteral(w), rhdLiteral(w)
    local matsL, mst = M.cost:measure("materials", M.matsLiteral, w)
    local function call(j, m, sm)
      return string.format(
        "start(%s, {}, {driver = %q, cap = %s, obstacles = %s, evasion = %s, line = %q, "
          .. "path = {seq = %s, goalDist = %s, pts = %s, lanes = %s, rhd = %s, junctions = %s%s}%s})",
        quote(id), "own", num(CAP_DEFAULT), tostring(obstacles), tostring(evasion), line, num(seq), goalL,
        ptsL, lanesL, rhdL, j, M.matsArg(m, ", mats = ") .. M.smatsArg(m, sm, ", smats = "),
        profileOpt .. tuneOpt .. levelOpt)
    end
    local full, jCut, dropped = M.fitCall(w, matsL, call, w.smatsL)
    command(veh, full)
    M.hold.sent(w)
    local f = windowFields(w, seq)
    win.mark = f.route_fix and "fix" or nil
    if jCut > 0 then f.j_cut = jCut end
    win.kind = f.route_kind -- the first update's hysteresis starts from the start window
    f.cap, f.obstacles, f.evasion, f.line, f.level = CAP_DEFAULT, obstacles, evasion, line, level
    logEvent("ai_start_sent", f)
    M.logMats(mst, seq, dropped)
    if tuneEvent then logEvent("tune", tuneEvent) end
  else
    command(veh, string.format("start(%s, %s, {aggression = %s, obstacles = %s%s})", quote(id), nodesLiteral(nodes),
      num(aggression) or num(AGGRESSION_DEFAULT), tostring(obstacles), profileOpt))
    logEvent("ai_start_sent", {nodes = #nodes, aggression = aggression, obstacles = obstacles, level = level})
    M.cost:measure("window", sendWindow, "start") -- the obstacle scan's window, queued after the start
  end
  for _, f in ipairs(profileEvents) do logEvent("profile", f) end
  logTraffic()
  if M.dm.on then logEvent("data_mode", {on = true, why = "run_start"}) end
  pcall(M.wx.poll, true, "run")
  pcall(M.route.poll, "run")
end

local function releaseRun()
  local veh = runVehicle()
  local runIdBeforeDetach = runId
  command(veh, string.format("release(%s, %q)", quote(runId), "button"))
  detach()
  notice("Fearless Driver: AI off")
  releasedLoggedRun = runIdBeforeDetach
  logEvent("released", {reason = "button", source = "ge"})
end

function M.toggle()
  local ok, err = pcall(function()
    local pf = G("fearless_profiler")
    if pf and pf.active() then
      pf.stop("button")
      return
    end
    M.dm.cancelPending()
    if OWNED_DRIVING[state] then
      releaseRun()
    else
      startRun()
      local dm = M.dm.inst
      if state == STARTING and dm and dm.phase == "gave_up" then dm:reset() end
    end
  end)
  if not ok then logMsg("E", "toggle failed: " .. errText(err)) end
end

-- The GE profiler's runs (docs/briefs/task-9.3-design.md 3): one move per
-- run, driver "profile", through the same run mirror (heartbeat, ack
-- timeout, profile saving, stale filtering). Returns the run id or nil, why.
function M.startProfileRun(plan, g0)
  if OWNED_DRIVING[state] then return nil, "busy" end
  local veh = playerVehicle()
  local vehId = idOf(veh)
  if not veh or vehId == nil then return nil, "no_vehicle" end
  if foreignActive() then return nil, "foreign_ai" end
  local u = U()
  if type(plan) ~= "table" or not u then return nil, "no_plan" end
  local id = newRunId()
  runId, runVehId, gearboxSaved, runInfoT, runDriver = id, vehId, nil, geT, "profile"
  runGen = runGen + 1
  M.matCache = nil -- the material extents' cache is the run's
  win.sent, win.want, win.kind, win.dumpT = 0, nil, nil, nil
  win.watch.id, win.watch.t, win.watch.skip = nil, nil, nil -- the car's start stops its watch (a new one after the run)
  attached = true
  enterStarting()
  runGoal, goalChangedLogged, runGoalUnknown, stopReason = nil, false, false, nil
  lastNodes, lastProgress, rerouteT, reroutePending = nil, 1, nil, false
  loadVdrive(veh)
  local profileOpt, profileEvents = profileOption(veh, id, vehId)
  command(veh, string.format("start(%s, {}, {driver = %q, plan = %s, g0 = %s, cap = %s, obstacles = true%s})",
    quote(id), "profile", u.literal(plan), num(g0) or "nil", num(CAP_DEFAULT) or "nil", profileOpt))
  logEvent("ai_start_sent", {drv = "profile", move = plan.kind})
  for _, f in ipairs(profileEvents) do logEvent("profile", f) end
  return id
end

-- Ends the profiler's run runId (PARKED or still owned) silently. Returns
-- whether there was such a run.
function M.endProfileRun(id, reason)
  if id == nil or id ~= runId or state == MANUAL then return false end
  command(runVehicle(), string.format("release(%s, %q)", quote(runId), tostring(reason or "profile")))
  releasedLoggedRun = runId
  detach()
  return true
end

function M.runInfo() return {id = runId, state = state, driver = runDriver, attached = attached} end
-- fearless_profiler's events with the run's fields (ge_frame, run_id, drv ...).
function M.logEvent(name, fields) logEvent(name, fields) end

-- The terrain's materials beside a window's first points (0.4.3 5j-A, log
-- only: does Earth's terrain tell the asphalt from the sand?): on up to
-- MAT_SAMPLES points with a given width, both sides at the laterals of
-- MAT_LATS from the route (i = hw - 0.3, o = hw + 0.3, f = hw + 0.8), the
-- terrain block's material names, deduplicated per lateral, cut to
-- MAT_NAME chars and joined by "|": {i =, o =, f =}, or nil (no terrain,
-- no width, a failure). Everything under pcall.
M.MAT_SAMPLES, M.MAT_NAME = 3, 24
M.MAT_LATS = {{"i", -0.3}, {"o", 0.3}, {"f", 0.8}}
function M.windowMaterials(pts)
  local okCall, out = pcall(function()
    local sc, v3 = G("scenetree"), G("vec3")
    if not (sc and v3 and type(pts) == "table") then return nil end
    local names = sc.findClassObjects("TerrainBlock")
    local tb = type(names) == "table" and names[1] and sc.findObject(names[1]) or nil
    if not tb then return nil end
    local seen, lists, used = {}, {}, 0
    for i = 1, #pts - 1 do
      local p, q = pts[i], pts[i + 1]
      if used >= M.MAT_SAMPLES then break end
      local tx, ty = q.x - p.x, q.y - p.y
      local len = math.sqrt(tx * tx + ty * ty)
      if isFinite(p.hw) and p.hw > 0 and p.hwGiven ~= false and len > 1e-6 then
        used = used + 1
        local rx, ry = ty / len, -tx / len
        for _, lat in ipairs(M.MAT_LATS) do
          local key, d = lat[1], p.hw + lat[2]
          for sg = -1, 1, 2 do
            local idx = tb:getMaterialIdxWs(v3(p.x + sg * d * rx, p.y + sg * d * ry, p.z or 0))
            local name = type(idx) == "number" and idx >= 0 and tb:getMaterialName(idx) or nil
            if type(name) == "string" and name ~= "" then
              name = name:sub(1, M.MAT_NAME)
              seen[key] = seen[key] or {}
              if not seen[key][name] then
                seen[key][name] = true
                lists[key] = lists[key] or {}
                lists[key][#lists[key] + 1] = name
              end
            end
          end
        end
      end
    end
    local r = nil
    for key, list in pairs(lists) do
      r = r or {}
      r[key] = table.concat(list, "|")
    end
    return r
  end)
  return okCall and out or nil
end
function M.trafficState() return trafficActive() end

-- Data-collection mode -------------------------------------------------------------
-- The state machine is fearless/datamode; this is its env: the run mirror, the
-- owner's start path (startRun), the car's teleport + repair, a random GPS
-- destination, and the log. Only the own driver's runs are served. (Kept in the
-- table M.dm: this file is at Lua's limit of 200 local variables.)
M.dm = {on = false, inst = nil, DEST_MIN_M = 400, DEST_FALLBACK_M = 150, DEST_MAX_M = 4000, DEST_CONE = 0.5,
  BACK_AT_M = 25,
  FORWARD_STEP_M = 50, FORWARD_MAX_M = 400,
  FORWARD_GROUND_TOL = 1.5, FORWARD_LANE_M = 1.6, -- (q87 review) ground within this of the route point; lane offset without a road width
  END_STOPPED = {driver_error = true, stop_stalled = true, reversing = true}}

-- A random drivable map node DEST_MIN_M..DEST_MAX_M from the car (else any beyond
-- DEST_FALLBACK_M), set as the GPS destination like the big map's click does
-- (core_groundMarkers.setPath, docs/api-notes.md 4b). The route appears when the
-- game has planned it (datamode waits for it). Returns whether a node was set and
-- its name; `keep` (a node name) is set instead of a random one (a forward recovery
-- goes on to the same destination).
-- (0.4.19 game test: a node behind the car made the run start with a U-turn
-- right after a recovery, and the car stopped turning round.) Nodes within
-- DEST_CONE of the car's heading come first, so the car drives on forward.
function M.dm.setDestination(keep)
  local dm = M.dm
  M.hold.last = nil -- (q110: the new route is taken at once)
  local ok, res = pcall(function()
    local m, gm = G("map"), G("core_groundMarkers")
    local veh = vehicleById(runVehId) or playerVehicle()
    if not (m and gm and veh) then return nil end
    if type(keep) == "string" and m.getMap().nodes[keep] then
      gm.setPath(keep, {clearPathOnReachingTarget = false})
      return keep
    end
    local p, f = veh:getPosition(), veh:getDirectionVector()
    local fl = sqrt(f.x * f.x + f.y * f.y)
    local ahead, near, far = {}, {}, {}
    for name, n in pairs(m.getMap().nodes) do
      if n.pos and n.links and next(n.links) then
        local dx, dy = n.pos.x - p.x, n.pos.y - p.y
        local d = sqrt(dx * dx + dy * dy)
        if d >= dm.DEST_MIN_M and d <= dm.DEST_MAX_M then
          if fl > 1e-6 and (dx * f.x + dy * f.y) / (d * fl) >= dm.DEST_CONE then ahead[#ahead + 1] = name end
          near[#near + 1] = name
        elseif d >= dm.DEST_FALLBACK_M then
          far[#far + 1] = name
        end
      end
    end
    local pool = #ahead > 0 and ahead or #near > 0 and near or far
    if #pool == 0 then return nil end
    local name = pool[math.random(#pool)]
    gm.setPath(name, {clearPathOnReachingTarget = false})
    return name
  end)
  if not ok then logMsg("E", "data mode destination failed: " .. errText(res)) end
  return ok and res ~= nil, ok and res or nil
end

-- (q144) The game's current GPS destination as a string (the last target of
-- core_groundMarkers.endWP: a node name or a position); nil without one. datamode compares
-- it before and after the teleport to see whether someone set another destination meanwhile.
function M.dm.destKey()
  local ok, key = pcall(function()
    local gm = G("core_groundMarkers")
    local list = gm and gm.endWP
    local t = type(list) == "table" and list[#list] or nil
    if t == nil then return nil end
    if type(t) == "string" then return t end
    if t.x ~= nil and t.y ~= nil then return string.format("%.1f|%.1f", t.x, t.y) end
    return tostring(t)
  end)
  return ok and key or nil
end

-- (q144) The planned GPS route's goal (its last point: Earth's end point too) before the
-- release may drop the route: {pos = {x, y, z}, wp = node name, stamp, key = destKey()}; nil without one.
function M.dm.routeGoal()
  local ok, out = pcall(function()
    local path = routePath()
    local q = path and path[#path]
    local p = q and q.pos
    if not p then return nil end
    return {pos = {p.x, p.y, p.z}, wp = q.wp, stamp = M.dm.routeStamp(), key = M.dm.destKey()}
  end)
  if not ok then logMsg("E", "data mode route goal failed: " .. errText(out)) return nil end
  return out
end

-- The distance (m) of pos ({x, y, z}) from the planned route's lines (segments), also up to
-- behindM behind its first point along the first segment (the game cuts the route at the car,
-- which stood beyond the teleport point); nil without a route.
function M.dm.routeOff(pos, behindM)
  local ok, best = pcall(function()
    local path = routePath()
    if not (path and type(pos) == "table") then return nil end
    local best = math.huge
    local function seg(a, b, lo)
      local abx, aby = b.x - a.x, b.y - a.y
      local l2 = abx * abx + aby * aby
      local t = l2 > 1e-9 and ((pos[1] - a.x) * abx + (pos[2] - a.y) * aby) / l2 or 0
      t = math.min(math.max(t, lo), 1)
      local dx, dy = a.x + abx * t - pos[1], a.y + aby * t - pos[2]
      best = math.min(best, sqrt(dx * dx + dy * dy))
    end
    for i = 1, #path - 1 do
      local a, b = path[i].pos, path[i + 1].pos
      if a and b then
        local lo = 0
        if i == 1 then
          local l = sqrt((b.x - a.x) ^ 2 + (b.y - a.y) ^ 2)
          lo = l > 1e-6 and -(behindM or 0) / l or 0
        end
        seg(a, b, lo)
      end
    end
    if #path == 1 and path[1].pos then
      local p = path[1].pos
      best = sqrt((p.x - pos[1]) ^ 2 + (p.y - pos[2]) ^ 2)
    end
    return best < math.huge and best or nil
  end)
  if not ok then logMsg("E", "data mode route offset failed: " .. errText(best)) return nil end
  return best
end

-- The GPS destination = the position {x, y, z} (the remembered goal; core_groundMarkers.setPath
-- takes a position as the big map's click does, docs/api-notes.md 4b); the game plans the route
-- from the car to it. Returns whether the call went through.
function M.dm.setGoal(pos)
  M.hold.last = nil -- (q110: the new route is taken at once)
  local ok, res = pcall(function()
    local gm, v3 = G("core_groundMarkers"), G("vec3")
    if not (gm and v3 and type(pos) == "table" and pos[1] and pos[2]) then return nil end
    gm.setPath(v3(pos[1], pos[2], pos[3] or 0), {clearPathOnReachingTarget = false})
    return true
  end)
  if not ok then logMsg("E", "data mode goal set failed: " .. errText(res)) end
  return ok and res == true, nil
end

-- A free pose on the planned GPS route at least forwardM along it beyond the route
-- point nearest to pos ({x, y, z}), else forwardM + FORWARD_STEP_M ... up to
-- FORWARD_MAX_M: on a route point with ground below it, facing along the route, not
-- occupied by another car. Second result: the route's goal node (the last point's
-- waypoint). nil without a route or when the route ends sooner (a recovery from
-- a repeated problem goes forward past it instead of back to the same road).
function M.dm.routeAhead(pos, forwardM)
  local dm = M.dm
  local ok, pose, goal = pcall(function()
    local path = routePath()
    if not (path and type(pos) == "table" and type(forwardM) == "number") then return nil end
    local near, best = nil, math.huge
    for i, q in ipairs(path) do
      local qp = q.pos
      if qp then
        local dx, dy, dz = qp.x - pos[1], qp.y - pos[2], qp.z - (pos[3] or 0)
        local d = dx * dx + dy * dy + dz * dz
        if d < best then near, best = i, d end
      end
    end
    if not near then return nil end
    local v3, be_ = G("vec3"), G("be")
    -- (q87 review) the surface height below (x, y) within FORWARD_GROUND_TOL of the
    -- route point's z (a broken bridge has terrain far below: not ground), else nil
    local function ground(x, y, z)
      if not (v3 and be_ and be_.getSurfaceHeightBelow) then return z end
      local h = be_:getSurfaceHeightBelow(v3(x, y, z + 1.5))
      if type(h) == "number" and h > -1e5 and math.abs(h - z) <= dm.FORWARD_GROUND_TOL then return h end
      return nil
    end
    -- a quarter of the road's width (half the point's or its map node's radius), else FORWARD_LANE_M
    local function laneOffset(q)
      local r = q.radius
      if not (type(r) == "number" and r > 0) and q.wp then
        local okN, nr = pcall(function() return G("map").getMap().nodes[q.wp].radius end)
        r = okN and nr or nil
      end
      if type(r) == "number" and r > 0 and r < 1e5 then return r * 0.5 end
      return dm.FORWARD_LANE_M
    end
    -- the pose on the driving lane (left of the heading in left-hand traffic, else right),
    -- its own ground checked; the centerline point when the lane point has no ground
    local function lanePose(b, q, fx, fy, fz, fl)
      local px, py = b.x, b.y
      local off = laneOffset(q)
      local hl = sqrt(fx * fx + fy * fy)
      if hl > 1e-6 then
        local side = rightHandDrive() and 1 or -1 -- +1 = left of the heading
        px, py = b.x + side * (-fy / hl) * off, b.y + side * (fx / hl) * off
      end
      local h = ground(px, py, b.z)
      if not h then px, py, h = b.x, b.y, ground(b.x, b.y, b.z) end
      if not h then return nil end
      return {pos = {px, py, h}, dir = {fx / fl, fy / fl, fz / fl}}
    end
    local acc, target = 0, forwardM
    for j = near + 1, #path do
      local a, b = path[j - 1].pos, path[j].pos
      if not (a and b) then break end
      local sx, sy, sz = b.x - a.x, b.y - a.y, b.z - a.z
      acc = acc + sqrt(sx * sx + sy * sy + sz * sz)
      while acc >= target and target <= dm.FORWARD_MAX_M do
        local nx = path[j + 1] and path[j + 1].pos
        local fx, fy, fz = sx, sy, sz
        if nx then fx, fy, fz = nx.x - b.x, nx.y - b.y, nx.z - b.z end
        local fl = sqrt(fx * fx + fy * fy + fz * fz)
        if fl < 1e-6 then break end
        local cand = lanePose(b, path[j], fx, fy, fz, fl)
        if cand and not dm.occupied(cand) then return cand, path[#path].wp end
        target = target + dm.FORWARD_STEP_M
      end
      if target > dm.FORWARD_MAX_M then break end
    end
    return nil
  end)
  if not ok then logMsg("E", "data mode forward pose failed: " .. errText(pose)) return nil end
  return pose, goal
end

-- Identifies the planned GPS route by its end point (a new destination changes it);
-- nil without a route. datamode waits for it to change after a new destination.
function M.dm.routeStamp()
  local path = routePath()
  local q = path and path[#path]
  local p = q and q.pos
  if not p then return nil end
  return string.format("%s|%.1f|%.1f|%.1f", tostring(q.wp), p.x, p.y, p.z)
end

-- Whether the planned GPS route leaves backwards: its first point at least
-- BACK_AT_M from the car lies behind the car's heading (the run would start
-- with a U-turn). False without a route or a car.
function M.dm.routeBack()
  local ok, res = pcall(function()
    local path = routePath()
    local veh = vehicleById(runVehId) or playerVehicle()
    if not (path and veh) then return false end
    local p, f = veh:getPosition(), veh:getDirectionVector()
    for _, q in ipairs(path) do
      local pos = q.pos
      if pos then
        local dx, dy = pos.x - p.x, pos.y - p.y
        if dx * dx + dy * dy >= M.dm.BACK_AT_M * M.dm.BACK_AT_M then return dx * f.x + dy * f.y < 0 end
      end
    end
    return false
  end)
  if not ok then logMsg("E", "data mode route check failed: " .. errText(res)) return false end
  return res == true
end

function M.dm.transform(pose)
  local v3, p, d = G("vec3"), pose.pos, pose.dir
  return v3(p[1], p[2], p[3] or 0), G("quatFromDir")(v3(d[1], d[2], d[3] or 0), v3(0, 0, 1))
end

-- Check the requested spot before safeTeleport, which would move the car to
-- another spot itself. Use the repaired bounds and the same ref-node offset as spawn.lua.
-- A failed check (no bounds on an odd vehicle) reads as free: safeTeleport still moves off a car.
function M.dm.occupied(pose)
  local ok, res = pcall(M.dm.overlaps, pose)
  if not ok then logMsg("E", "data mode occupied check failed: " .. errText(res)) return false end
  return res == true
end

function M.dm.overlaps(pose)
  local veh = vehicleById(runVehId) or playerVehicle()
  local pos, rot, half, center
  for _, other in ipairs(G("getAllVehicles")()) do
    if idOf(other) ~= idOf(veh) and other:getActive() then
      local v3 = G("vec3")
      if not center then
        pos, rot = M.dm.transform(pose)
        rot = G("quat")(0, 0, 1, 0) * rot
        local bounds = veh.initialCollidableNodePosBB
        half = bounds:getExtents() * 0.5
        center = pos + rot * (bounds:getCenter() - veh:getInitialNodePosition(veh:getRefNodeId()))
      end
      local box = other:getWorldBox()
      local h = box:getExtents() * 0.5
      if G("overlapsOBB_OBB")(center, rot * v3(half.x, 0, 0), rot * v3(0, half.y, 0), rot * v3(0, 0, half.z),
          box:getCenter(), v3(h.x, 0, 0), v3(0, h.y, 0), v3(0, 0, h.z)) then return true end
    end
  end
  return false
end

-- The car at pose ({pos, dir}) and repaired: spawn.safeTeleport with resetVehicle, as the profiler's.
function M.dm.teleport(pose)
  local ok, err = pcall(function()
    local veh = vehicleById(runVehId) or playerVehicle()
    local pos, rot = M.dm.transform(pose)
    G("spawn").safeTeleport(veh, pos, rot, false, nil, false, false, true)
  end)
  if not ok then logMsg("E", "data mode teleport failed: " .. errText(err)) end
  return ok
end

function M.dm.instance()
  local dm = M.dm
  if not dm.inst then
    dm.inst = require("fearless/datamode").new({
      state = function() return state end,
      startRun = startRun,
      release = function()
        local id = runId
        command(runVehicle(), string.format("release(%s, %q)", quote(id), "data_mode"))
        releasedLoggedRun = id
        detach()
      end,
      occupied = dm.occupied,
      teleport = dm.teleport,
      setDestination = dm.setDestination,
      routeGoal = dm.routeGoal,
      routeOff = dm.routeOff,
      setGoal = dm.setGoal,
      destKey = dm.destKey,
      hasRoute = function() return routePath() ~= nil end,
      routeBack = dm.routeBack,
      routeAhead = dm.routeAhead,
      routeStamp = dm.routeStamp,
      event = function(name, fields) logEvent(name == "data_mode" and name or "data_recover", fields) end,
      notice = function(msg) notice(msg) end,
    })
    dm.inst:setOn(dm.on)
  end
  return dm.inst
end

-- A run of the own AI ended (parked / the AI fell over): the mode decides what next.
function M.dm.runEnded(kind, reason)
  local dm = M.dm
  if not dm.on or runDriver ~= "own" then return end
  local ok, err = pcall(function() dm.instance():runEnded(kind, reason) end)
  if not ok then logMsg("E", "data mode failed: " .. errText(err)) end
end

function M.dm.sample(msg)
  local dm = M.dm
  if not dm.on or runDriver ~= "own" or msg.veh_id ~= runVehId then return end
  local ok, err = pcall(function()
    dm.instance():sample({pos = msg.pos, dir = msg.dir, speed = msg.speed, damage = msg.damage})
  end)
  if not ok then logMsg("E", "data mode sample failed: " .. errText(err)) end
end

-- Whatever the mode had pending ends (vehicle switch, level end): never on another car or map.
function M.dm.stop()
  if M.dm.inst then M.dm.inst:reset() end
end

function M.dm.cancelPending()
  if M.dm.on and M.dm.inst then M.dm.inst:cancelPending() end
end

function M.dm.update(dtSim)
  local dm = M.dm
  if not dm.on or not dm.inst then return end
  local ok, err = pcall(dm.inst.update, dm.inst, isFinite(dtSim) and dtSim > 0 and math.min(dtSim, MAX_DT) or 0)
  if not ok then logMsg("E", "data mode update failed: " .. errText(err)) end
end

-- Settings ---------------------------------------------------------------------------
-- Every setter takes silent = no notice, no log event and no save (a saved
-- setting restored by fearless_menu); it returns false for an invalid value.

-- fearless_menu saves the settings file (soft: the menu may be absent).
local function settingsChanged()
  local m = G("fearless_menu")
  if m and type(m.save) == "function" then
    local ok, err = pcall(m.save)
    if not ok then logMsg("E", "settings save failed: " .. errText(err)) end
  end
end

local function drivingRun(drv)
  return (state == STARTING or state == DRIVING) and (drv == nil or runDriver == drv)
end

-- The driving level (q103, fearless/level): 30-150 % in 10 % steps, the one dial of both drivers. A running own
-- run takes it at once (the car re-draws its experiments, an accepted pass keeps its own); a running game AI gets
-- the aggression the level means. A number is rounded to a step and held inside the range; anything else is refused.
function M.setLevel(value, silent)
  local v = LV.valid(value)
  if not v then return false end
  local from = level
  level, aggression = v, LV.aggression(v)
  if drivingRun("own") then command(runVehicle(), string.format("setLevel(%s, %s)", quote(runId), num(v))) end
  if drivingRun("game") then command(runVehicle(), string.format("setAggression(%s, %s)", quote(runId), num(aggression))) end
  if silent then return true end
  notice(string.format("Fearless Driver: level %d%%", v))
  logEvent("level", {value = v, from = from, aggression = aggression, driver = runDriver})
  settingsChanged()
  return true
end

local function changeLevel(delta)
  local ok, err = pcall(M.setLevel, LV.step(level, delta))
  if not ok then logMsg("E", "level change failed: " .. errText(err)) end
end

function M.levelUp() changeLevel(1) end

function M.levelDown() changeLevel(-1) end

-- The input actions' ids and function names stay (the bindings survive): they change the level.
M.aggressionUp, M.aggressionDown = M.levelUp, M.levelDown

-- Obstacle detection of the next run (a run keeps the setting it started with).
function M.setObstacles(on, silent)
  if type(on) ~= "boolean" then return false end
  obstacles = on
  if silent then return true end
  local later = OWNED_DRIVING[state] and " (from the next run)" or ""
  notice("Fearless Driver: obstacle detection " .. (on and "on" or "off") .. later)
  logEvent("obstacles", {value = on})
  settingsChanged()
  return true
end

-- Obstacle evasion of the own AI's next run (docs/v0.3.3-evasion-plan.md 5):
-- off -> the own AI stops in front of an obstacle as in 0.3.2.
function M.setEvasion(on, silent)
  if type(on) ~= "boolean" then return false end
  evasion = on
  if silent then return true end
  local later = OWNED_DRIVING[state] and " (from the next run)" or ""
  notice("Fearless Driver: obstacle evasion " .. (on and "on" or "off") .. later)
  logEvent("evasion", {value = on})
  settingsChanged()
  return true
end

-- The own AI's driving line of the next run (docs/v0.3.6-line-plan.md):
-- "full" uses the road's width, "centre" drives its centre line as 0.3.5.
-- Not switched mid-run: from a line at the road's side, a centre-line
-- window would jump sideways under the car (its anchor reaches only the
-- 0.75 m corridor).
function M.setLine(value, silent)
  if value ~= "full" and value ~= "centre" then return false end
  line = value
  if silent then return true end
  local later = OWNED_DRIVING[state] and " (from the next run)" or ""
  notice("Fearless Driver: driving line " .. (value == "full" and "full road" or "road centre") .. later)
  logEvent("line", {value = value, why = "menu"})
  settingsChanged()
  return true
end

-- The driving line: sent to the run's car now and to every car at its start.
function M.setShowLine(on, silent)
  if type(on) ~= "boolean" then return false end
  showLine = on
  local veh = state ~= MANUAL and runVehicle() or nil
  if veh then queue(veh, string.format(DRAW_CMD, tostring(on))) end
  if silent then return true end
  notice("Fearless Driver: driving line " .. (on and "shown" or "hidden"))
  logEvent("show_line", {value = on})
  settingsChanged()
  return true
end

-- The shadow log of manual driving (fearless_vwatch): on / off for this
-- game session (not saved), the on-screen notice and shadow_on / shadow_off.
function M.setWatch(on)
  if type(on) ~= "boolean" then return false end
  local wt = win.watch
  if on == wt.on then return true end
  wt.on = on
  if not on and wt.id then
    command(vehicleById(wt.veh), string.format("watchStop(%q)", "off"))
  end
  wt.id, wt.t, wt.skip = nil, nil, nil
  notice("Fearless Driver: shadow log " .. (on and "on" or "off"))
  logEvent(on and "shadow_on" or "shadow_off", {run_id = false})
  return true
end

function M.toggleWatch() return M.setWatch(not win.watch.on) end

function M.getWatch() return {on = win.watch.on, id = win.watch.id} end

-- The data-collection mode (key fearless_data_mode, a saved setting, default off).
function M.setDataMode(on, silent)
  if type(on) ~= "boolean" then return false end
  M.dm.on = on
  M.dm.instance():setOn(on)
  if silent then return true end
  notice("Fearless Driver: data mode " .. (on and "on" or "off"))
  logEvent("data_mode", {on = on, why = "toggle"})
  settingsChanged()
  return true
end

function M.toggleDataMode() return M.setDataMode(not M.dm.on) end

-- The mode's state machine (tests, diagnostics).
function M.dataInfo() return M.dm.instance() end

-- The owner's "this moment was good / bad" key (fearless_mark_good / _bad): one
-- `mark` event with who drives, the run state and the car's place and speed; the
-- dataset tooling links it to the ~20 s before it. Works with no run, driving by
-- hand or with either AI; it changes nothing else. With no log open the event
-- goes nowhere, and the notice says so.
local MARK_KINDS = {good = true, bad = true}

function M.mark(kind)
  if not MARK_KINDS[kind] then return false end
  local running = state ~= MANUAL
  local veh = (running and runVehicle()) or playerVehicle()
  local pos, vel = vecOf(veh, "getPosition"), vecOf(veh, "getVelocity")
  local fields = {value = kind, drv = running and (runDriver or "game") or "player", state = state,
    run_id = running and runId or false}
  if pos then fields.x, fields.y, fields.z = round2(pos[1]), round2(pos[2]), round2(pos[3]) end
  if vel then fields.speed = round2(sqrt(vel[1] * vel[1] + vel[2] * vel[2] + vel[3] * vel[3])) end
  logEvent("mark", fields)
  local l = L()
  local saved = l and type(l.isOpen) == "function" and l.isOpen()
  notice("Fearless Driver: marked " .. kind .. (saved and "" or " (not saved - logging is off)"))
  return true
end

function M.getSettings()
  return {driver = driver, level = level, obstacles = obstacles, evasion = evasion,
    showLine = showLine, line = line, dataMode = M.dm.on}
end

function M.getState()
  return {state = state, run_id = runId, veh_id = runVehId, aggression = aggression, driver = driver,
    run_driver = runDriver}
end

function M.getDriver() return driver end

-- The driver of the next run ("own" or "game"); a run in progress keeps its
-- own. silent: no notice and no log event (a saved choice restored).
function M.setDriver(name, silent)
  if not DRIVERS[name] then
    logMsg("W", "unknown driver " .. tostring(name))
    return false
  end
  driver = name
  if silent then return true end
  local later = OWNED_DRIVING[state] and runDriver ~= name and " (from the next run)" or ""
  notice("Fearless Driver: driver " .. DRIVER_NAME[name] .. later)
  logEvent("driver", {value = name})
  settingsChanged()
  return true
end

function M.isRunning() return state ~= MANUAL end

-- Vehicle messages ------------------------------------------------------------------------

local function copyFields(msg, skip)
  local out = {}
  for k, v in pairs(msg) do
    if not skip[k] then out[k] = v end
  end
  return out
end

local EVENT_SKIP = {kind = true, run_id = true, veh_id = true}

local function msgEvent(name, msg, extra)
  local fields = copyFields(msg, EVENT_SKIP)
  if name == "dec" then fields.kind, fields.decision_kind = msg.decision_kind, nil end
  if name == "maneuver" then fields.kind, fields.maneuver_kind = msg.maneuver_kind, nil end
  fields.car_state, fields.state = msg.state, nil
  fields.run_id, fields.veh_id = msg.run_id, msg.veh_id
  for k, v in pairs(extra or {}) do fields[k] = v end
  logEvent(name, fields)
end

-- Player-vehicle samples only, enriched, to the log and the brain link.
local function logSample(msg)
  local l, k = L(), K()
  if not l and not k then return end
  local playerId = idOf(playerVehicle())
  if playerId ~= nil and msg.veh_id ~= playerId then
    ignoredMessages = ignoredMessages + 1
    return
  end
  local veh = vehicleById(msg.veh_id) or playerVehicle()
  local info = routeInfo(veh)
  msg.kind = nil
  msg.ge_frame, msg.ge_t, msg.ge_state = geFrame, geT, state
  msg.dist_to_goal = info.dist
  msg.route = info.route
  -- The brain link gets the route on every sample; the log only on every Nth.
  if l then
    local rec = msg
    if routeLogCount % ROUTE_LOG_EVERY ~= 0 then rec = copyFields(msg, NO_ROUTE) end
    routeLogCount = routeLogCount + 1
    pcall(l.sample, rec)
  end
  if k and type(k.sample) == "function" then pcall(k.sample, msg) end
end

-- Stop reasons with their own notice (others: "AI stopping (<reason>)").
local STOP_NOTICE = {
  ai_stalled = "Fearless Driver: AI lost its route, stopping",
  crash = "Fearless Driver: crash detected, stopping",
  lost_control = "Fearless Driver: AI lost control, stopping",
  off_road = "Fearless Driver: AI left the road, stopping",
  obstacle = "Fearless Driver: obstacle on the road, stopping",
  scan_failed = "Fearless Driver: obstacle scan failed, stopping",
}
local STOPPED_NOTICE = {
  stop_stalled = "Fearless Driver: AI not responding - control returned to you",
  reversing = "Fearless Driver: AI was reversing - control returned to you",
  driver_error = "Fearless Driver: AI error - control returned to you",
}
-- The own driver parks for its own reasons ("arrived" uses the common notice);
-- the game AI parks as "stopped" after any stop, so its stop reason counts.
local OWN_PARKED_NOTICE = {
  path_end = "Fearless Driver: no route ahead - stopped, parking brake on (throttle releases it)",
  stopped = "Fearless Driver: stopped - parking brake on (throttle releases it)",
  obstacle = "Fearless Driver: obstacle on the road - stopped, parking brake on (throttle releases it)",
  turn_room = "Fearless Driver: sharp turn does not fit - stopped, parking brake on (throttle releases it)",
}

-- A notice of the run GE mirrors; none for a profile run (fearless_profiler
-- shows the session's own notices: docs/briefs/task-9.4-brief.md 3).
local function runNotice(msg)
  if runDriver ~= "profile" then notice(msg) end
end

local function parkedNotice() runNotice("Fearless Driver: arrived - parking brake on (throttle releases it)") end

-- State changes from a message of the run GE mirrors.
local function applyRunMessage(kind, msg)
  if kind == "started" then
    if msg.gearbox_saved ~= nil then gearboxSaved = msg.gearbox_saved end
    if RUN_DRIVERS[msg.drv] then runDriver = msg.drv end
    setState(DRIVING)
    if runDriver == "own" then
      runNotice("Fearless Driver: own AI driving")
    else
      runNotice(string.format("Fearless Driver: AI driving (aggression %.1f)", aggression))
    end
    msgEvent("ai_on", msg)
  elseif kind == "refused" then
    setState(MANUAL)
    refuse(msg.reason, "car", {car_state = msg.state, vframe = msg.vframe}, runDriver == "profile")
    if msg.reason == "busy" then sendStatus(vehicleById(msg.veh_id)) end
  elseif kind == "override" then
    -- Never answered with a command (a disable would undo the player's input).
    M.dm.cancelPending()
    setState(MANUAL)
    runNotice("Fearless Driver: control returned to you")
    msgEvent("override", msg)
  elseif kind == "stopping" then
    setState(STOPPING)
    stopReason = msg.reason
    runNotice(STOP_NOTICE[msg.reason] or ("Fearless Driver: AI stopping (" .. tostring(msg.reason) .. ")"))
    msgEvent("stopping", msg)
  elseif kind == "recover" then
    setState(DRIVING)
    stopReason = nil
    msgEvent("recover", msg)
  elseif kind == "parked" then
    setState(PARKED)
    local why = runDriver == "own" and msg.reason or (stopReason == "obstacle" and stopReason)
    local own = why and OWN_PARKED_NOTICE[why]
    if own then
      runNotice(own)
    elseif runDriver == "own" and why and why ~= "arrived" then
      runNotice("Fearless Driver: stopped (" .. tostring(why) .. ") - parking brake on (throttle releases it)")
    else
      parkedNotice()
    end
    msgEvent("parked", msg)
    M.dm.runEnded("parked", msg.reason)
  elseif kind == "released" then
    local was = state
    M.dm.cancelPending()
    setState(MANUAL)
    if msg.reason == "button" then
      if was ~= MANUAL then runNotice("Fearless Driver: AI off") end
    else
      runNotice("Fearless Driver: parking brake released")
    end
    msgEvent("released", msg)
  elseif kind == "stopped" then
    local was = state
    setState(MANUAL)
    if was ~= MANUAL then
      runNotice(STOPPED_NOTICE[msg.reason] or ("Fearless Driver: AI off (" .. tostring(msg.reason) .. ")"))
    end
    msgEvent("stopped", msg)
    if was ~= MANUAL and M.dm.END_STOPPED[msg.reason] then M.dm.runEnded("stopped", msg.reason) end
    if msg.reason == "reset" then M.route.vehicleReset() end
  elseif kind == "reroute_request" then
    -- The car has seen no AI input for a while: send the route once more.
    local fields = {rerouted = false, nodes = 0}
    if state == DRIVING then fields = sendReroute() end
    msgEvent("reroute_request", msg, fields)
  elseif kind == "route_end_request" then
    -- The car's own route-end check holds the car until GE decides.
    local fields = {action = "ignored"}
    if runDriver == "game" and (state == DRIVING or state == STOPPING) then fields = routeEnded("car") or {action = "same"} end
    msgEvent("route_end_request", msg, fields)
  elseif kind == "takeover_effective" then
    msgEvent("takeover_effective", msg)
  elseif kind == "win_want" then
    -- the car's sight scan wants a longer window (len 0: no longer)
    local len = isFinite(msg.len) and msg.len > 0 and msg.len or nil
    if len ~= win.want then msgEvent("win_want", msg) end
    win.want, win.wantT = len, geSimT
  elseif kind == "line" and msg.why == "edge_unclear" then
    -- the own driver's edge guard (0.3.6 8.3): the centre for the rest of the run
    runNotice("Fearless Driver: road edge unclear, driving the centre")
    msgEvent("line", msg)
  else
    msgEvent(tostring(kind), msg)
    if kind == "meet_sample" or kind == "stand_sample" or kind == "knob_sample" then M.tuneSample(kind, msg) end
  end
end

local function onStatus(msg)
  local reqId = msg.req_id
  local req = pendingStatus[reqId]
  if req == nil then
    msgEvent("status", msg, {own = false})
    return
  end
  pendingStatus[reqId] = nil
  local r = msg.run
  if type(r) == "table" and type(r.id) == "string" and KNOWN_STATES[r.state] and r.state ~= MANUAL then
    if req.gen ~= runGen then
      -- GE started, ended or switched runs since the request: a late reply
      -- (e.g. from the previous car) must not replace that.
      msgEvent("status", msg, {own = true, superseded = true})
      return
    end
    adoptRun(r.id, msg.veh_id, r.state, r.gearbox_saved, r.drv)
  elseif attached and (req.runId or nil) == runId and msg.veh_id == runVehId then
    -- Nothing owned in the car; ignored when a newer run started meanwhile.
    setState(MANUAL)
  end
  msgEvent("status", msg, {own = true})
end

-- The GE profiler (fearless_profiler) gets its runs' messages; soft (pcall).
local function toProfiler(fnName, ...)
  local pf = G("fearless_profiler")
  if type(pf) ~= "table" or type(pf[fnName]) ~= "function" then return end
  local ok, err = pcall(pf[fnName], ...)
  if not ok then logMsg("E", "profiler " .. fnName .. " failed: " .. errText(err)) end
end

local function handleMessage(msg)
  local kind = msg.kind
  if kind == "cost" then
    local logVehId = M.cost.vehId or idOf(playerVehicle())
    if logVehId ~= nil and msg.veh_id == logVehId then
      local fields = copyFields(msg, EVENT_SKIP)
      fields.side, fields.run_id, fields.veh_id = "veh", msg.run_id or false, msg.veh_id
      fields.car_state, fields.state = fields.state, nil
      logEvent("cost", fields, true)
    end
    return
  end
  if kind == "sample" then
    -- A sample of the attached run keeps GE's run info fresh (the Ctrl+R
    -- fallback's 5 s limit) during long steady stretches without messages.
    if attached and msg.run_id ~= nil and msg.run_id == runId and msg.veh_id == runVehId then runInfoT = geT end
    M.dm.sample(msg)
    logSample(msg)
    return
  end
  if kind == "error" then
    logMsg("W", "vehicle error in " .. tostring(msg.where) .. ": " .. tostring(msg.msg))
    msgEvent("vehicle_error", msg)
    return
  end
  if kind == "status" then onStatus(msg) return end
  -- the shadow log (fearless_vwatch): log only, never a run's, never stale
  if type(kind) == "string" and kind:sub(1, 2) == "w_" then
    local fields = copyFields(msg, EVENT_SKIP)
    fields.car_state, fields.state = msg.state, nil
    fields.run_id, fields.veh_id = false, msg.veh_id
    logEvent(kind, fields, true)
    -- the car ended GE's watch by itself (a reset, a reload, an error, an id it
    -- does not know): the next frame starts a new one, after an error the next
    -- window try (WINDOW_PERIOD_S: no restart every frame); "off" / "run" are GE's own
    local wt, why = win.watch, msg.why
    if kind == "w_stop" and (why == "reset" or why == "reload" or why == "error" or why == "new" or why == "unknown")
      and wt.id ~= nil and msg.watch == wt.id
      and (msg.veh_id == nil or msg.veh_id == wt.veh) then
      wt.id, wt.skip = nil, nil
      if why ~= "error" then wt.t = nil end
      if why == "reset" and wt.veh == idOf(playerVehicle()) then M.route.vehicleReset() end
    end
    return
  end
  local ours = attached and msg.run_id ~= nil and msg.run_id == runId and msg.veh_id == runVehId
  if kind == "profile" or kind == "profile_frozen" then
    onProfileMessage(kind, msg)
    -- the profiler counts a move's damage
    if kind == "profile_frozen" and ours and runDriver == "profile" then toProfiler("onRunMessage", kind, msg) end
    return
  end
  if kind == "priors" then
    toProfiler("onPriors", msg)
    return
  end
  if ours then
    runInfoT = geT
    applyRunMessage(kind, msg)
    if runDriver == "profile" then toProfiler("onRunMessage", kind, msg) end
  else
    ignoredMessages = ignoredMessages + 1
    if kind == "released" and msg.run_id ~= nil and msg.run_id == releasedLoggedRun then return end
    msgEvent(tostring(kind), msg, {stale = true})
  end
end

-- Car -> GE entry point (fearless_vdrive sends a Lua table literal).
function M.onVehicleMessage(msg)
  if type(msg) ~= "table" then
    ignoredMessages = ignoredMessages + 1
    return
  end
  local ok, err = M.cost:measure("vehicle_message", pcall, handleMessage, msg)
  if not ok then logMsg("E", "vehicle message failed: " .. errText(err)) end
end

-- Per frame ---------------------------------------------------------------------------------

-- The run's distance to its own goal, or nil when unknown: the run was
-- adopted from a `status` reply (GE never saw its goal), the GPS goal
-- changed mid-run (in both cases the AI still drives its own nodes and its
-- route end parks the car), or no GPS path before the arrival phase (a
-- straight line of a few metres can be hundreds by road). The straight line
-- to the run's goal is used only once the arrival phase is on.
local function runDistance(info)
  if runGoalUnknown then
    if not goalUnknownLogged then
      goalUnknownLogged = true
      logEvent("goal_unknown", {arrival = arrival})
    end
    return nil
  end
  if info.goalChanged then
    if not goalChangedLogged then
      goalChangedLogged = true
      logEvent("goal_changed", {arrival = arrival})
    end
    return nil
  end
  if info.distFallback and not arrival then return nil end
  return info.dist
end

local function frame(dtReal)
  if OWNED_DRIVING[state] then
    local veh = runVehicle()
    command(veh, string.format("heartbeat(%s, %d)", quote(runId), geFrame))
    -- Both drivers get the window; STOPPING keeps the one it started on.
    -- A profiling move drives its own path: no window.
    local why = runDriver ~= "profile" and state ~= STOPPING and veh and windowDue(veh)
    if why then M.cost:measure("window", sendWindow, why) end
    if runDriver == "game" and state == DRIVING then
      local info = routeInfo(veh)
      local d, v = runDistance(info), info.speed or 0
      if d and not arrival and d < v * v / (2 * ARRIVAL_DECEL) + ARRIVAL_MARGIN then
        arrival = true
        logEvent("arrival", {dist = d, speed = v})
      end
      if arrival and d then command(veh, string.format("setStopPoint(%s, %s)", quote(runId), num(d) or "0")) end
      if reroutePending and not rerouteSoon() then
        local fields = sendReroute()
        fields.coalesced = true
        logEvent("map_update", fields)
      end
    end
  elseif state == MANUAL and win.watch.on then
    -- the shadow log: the player's car gets a long window every WINDOW_PERIOD_S
    -- while traffic runs and the GPS has a route (else one w_skip a stretch)
    local wt, veh = win.watch, playerVehicle()
    local vid = idOf(veh)
    if veh and vid ~= nil and (wt.t == nil or geT - wt.t >= WINDOW_PERIOD_S) then
      wt.t = geT
      if wt.veh ~= vid then
        -- a vehicle change: the old car's watch ends (its records carry its own veh_id)
        if wt.id then command(vehicleById(wt.veh), string.format("watchStop(%q)", "vehicle")) end
        wt.id, wt.veh, wt.skip = nil, vid, nil
      end
      win.watchLog = true
      local ok, err = pcall(function()
        local why = trafficActive() ~= "traffic" and "traffic" or not routePath() and "route" or nil
        if why then
          if wt.skip ~= why then
            wt.skip = why
            logEvent("w_skip", {why = why})
          end
          return
        end
        if not wt.id then
          local id = string.format("w-%s-%d", sessionTag, wt.n + 1)
          loadVdrive(veh)
          local lit, pr = "nil", P()
          if pr then
            local okP, p = pcall(pr.forVehicle, veh)
            if okP and type(p) == "table" then lit = PROFILE.encode(p) or "nil" end
          end
          -- not queued: no id, the next window try starts it again
          if not command(veh, string.format("watchStart(%s, {profile = %s})", quote(id), lit)) then return end
          wt.n, wt.id = wt.n + 1, id
        end
        if M.cost:measure("window", sendWindow, "watch", veh) then wt.skip = nil end
      end)
      win.watchLog = false
      if not ok then logMsg("E", "watch window failed: " .. errText(err)) end
    end
  end
  if state == STARTING then
    ackTimer = ackTimer + dtReal
    if ackTimer >= ACK_TIMEOUT_S then
      command(runVehicle(), string.format("stop(%s, %q)", quote(runId), "no_ack"))
      detach()
      refuse("no_ack", "ge", nil, runDriver == "profile")
    end
  end
end

function M.onUpdate(dtReal, dtSim)
  local cost = M.cost
  cost:frame(dtReal)
  cost.inUpdate = true
  cost:start("update")
  geFrame = geFrame + 1
  if not isFinite(dtReal) or dtReal < 0 then dtReal = 0 end
  if dtReal > MAX_DT then dtReal = MAX_DT end
  geT = geT + dtReal
  if isFinite(dtSim) and dtSim > 0 then geSimT = geSimT + math.min(dtSim, MAX_DT) end
  local ok, err = cost:measure("run", pcall, frame, dtReal)
  if not ok then logMsg("E", "onUpdate failed: " .. errText(err)) end
  M.dm.update(dtSim)
  cost:start("polls")
  if geT - M.wx.pollT >= M.wx.period then pcall(M.wx.poll, false) end
  if M.route.resetDue then
    if geT >= M.route.resetDue then
      M.route.resetDue = nil
      pcall(M.route.poll, "reset")
    end
  elseif geT - M.route.pollT >= M.route.period then
    pcall(M.route.poll)
  end
  cost:stop("polls")
  local l = L()
  if l then cost:measure("log_tick", pcall, l.tick, dtReal) end
  cost:stop("update")
  cost.inUpdate = false
  if cost.endWindow then
    cost.endWindow = false
    cost.flushEvent()
    cost.syncRun(state)
  elseif cost.seconds >= cost.INTERVAL then
    cost.flushEvent()
  end
end

-- Hooks ---------------------------------------------------------------------------------------

local function guardedHook(name, fn)
  return function(...)
    local ok, err = pcall(fn, ...)
    if not ok then logMsg("E", name .. " failed: " .. errText(err)) end
  end
end

-- Only the run's car and the player's car are logged (traffic AI is noise).
local function isLogVehicle(vehId)
  if vehId == nil then return false end
  return vehId == runVehId or vehId == idOf(playerVehicle())
end

M.onVehicleResetted = guardedHook("onVehicleResetted", function(vehId)
  if vehId == runVehId then M.hold.last = nil end -- (q110)
  -- Owned runs and active watches log their stop before opening the next lap.
  if vehId == nil or vehId ~= idOf(playerVehicle()) or state ~= MANUAL then return end
  if win.watch.id and win.watch.veh == vehId then return end
  -- Both reset signals share one pending route row.
  M.route.vehicleReset()
end)

M.onAiRouteDone = guardedHook("onAiRouteDone", function(vehId)
  local fields = {ai_veh_id = vehId}
  if vehId == runVehId and runDriver == "game" and (state == DRIVING or state == STOPPING) then
    for k, v in pairs(routeEnded("hook") or {action = "same"}) do fields[k] = v end
  end
  if isLogVehicle(vehId) then logEvent("route_done", fields) end
end)

-- mapmgr.setMap built a new map in that car (BeamNG.Earth rebuilds the road
-- network while driving): the game AI has dropped its route, so the run's
-- car gets it again. Updates within REROUTE_COALESCE_S of the last reroute
-- are coalesced into one reroute when that time is up.
M.onVehicleMapmgrUpdate = guardedHook("onVehicleMapmgrUpdate", function(vehId)
  if vehId == nil or vehId ~= runVehId or not attached or state == MANUAL then return end
  if runDriver == "profile" then return end -- the move's path is not the map's
  if runDriver == "own" then
    -- The GPS route may have changed with the map: a new window at once.
    local seq = (state == STARTING or state == DRIVING) and M.cost:measure("window", sendWindow, "map_update") or nil
    logEvent("map_update", {window = seq ~= nil, seq = seq})
    return
  end
  if state ~= DRIVING then
    logEvent("map_update", {rerouted = false, nodes = 0})
    return
  end
  if rerouteSoon() then
    if not reroutePending then logEvent("map_update", {rerouted = false, nodes = 0, pending = true}) end
    reroutePending = true
    return
  end
  logEvent("map_update", sendReroute())
end)

M.onAiModeChange = guardedHook("onAiModeChange", function(vehId, mode)
  if isLogVehicle(vehId) then logEvent("ai_mode", {ai_veh_id = vehId, mode = mode}) end
end)

M.onVehicleSwitched = guardedHook("onVehicleSwitched", function(oldId, newId)
  runGen = runGen + 1
  M.dm.stop()
  if state ~= MANUAL then
    command(vehicleById(runVehId) or vehicleById(oldId), string.format("stop(%s, %q)", quote(runId), "vehicle_switch"))
    detach()
  end
  logEvent("vehicle_switch", {old_id = oldId, new_id = newId})
  local veh = vehicleById(newId) or playerVehicle()
  openLog(veh)
  loadVdrive(veh)
end)

-- BeamNG.Earth moved its coordinate anchor: its route's game coordinates are stale.
-- The car moves with the world (_095313: a 15 km jump): the own driver's
-- window is in the old frame until a new one comes, and the car brakes
-- without steering meanwhile (fearless_vown projectionHold), so a new window
-- goes at once instead of up to WINDOW_PERIOD_S later.
M.onBeamNGEarthRebased = guardedHook("onBeamNGEarthRebased", function(info)
  FAR.invalidate()
  M.hold.last = nil -- (q110: the sent route is in the old frame)
  if M.dm.inst then M.dm.inst:clearPositions() end
  M.matCache = nil -- the material extents' cache is keyed by world coordinates
  local own = runDriver == "own" and (state == STARTING or state == DRIVING)
  local seq = own and M.cost:measure("window", sendWindow, "rebase") or nil
  logEvent("rebase", {distance = type(info) == "table" and isFinite(info.distance) and round1(info.distance) or nil,
    window = seq ~= nil, seq = seq})
end)

M.onClientStartMission = guardedHook("onClientStartMission", function()
  FAR.reset()
  M.matCache = nil
  -- A run still mirrored here (normally ended at mission end) keeps no goal.
  goalPos, runGoal, runGoalUnknown = nil, nil, state ~= MANUAL
  openLog(nil)
end)

M.onClientEndMission = guardedHook("onClientEndMission", function()
  FAR.reset()
  M.dm.stop()
  M.matCache = nil
  if state ~= MANUAL then
    command(runVehicle(), string.format("disable(%s, %q)", quote(runId), "mission_end"))
    detach()
    logEvent("stopped", {reason = "mission_end", source = "ge"})
  end
  goalPos, runGoal, runGoalUnknown = nil, nil, false
  closeLog()
end)

M.onVehicleDestroyed = guardedHook("onVehicleDestroyed", function(vehId)
  if vehId ~= nil and vehId == runVehId and state ~= MANUAL then
    detach()
    logEvent("stopped", {reason = "vehicle_destroyed", source = "ge"})
  end
end)

-- Ctrl+R fallback (6.5): the car part may not have restored itself, so GE
-- (if its run info is fresh) asks the reloaded car to stop the AI. The car
-- refuses when its own run came back.
M.onVehicleSpawned = guardedHook("onVehicleSpawned", function(vehId)
  local veh = vehicleById(vehId)
  local isRunCar = vehId ~= nil and vehId == runVehId and state ~= MANUAL
  if isRunCar or (vehId ~= nil and vehId == idOf(playerVehicle())) then loadVdrive(veh) end
  if not isRunCar then return end
  if runDriver == "own" or runDriver == "profile" then
    -- Nothing drives a reloaded car without its own run (the game AI stays
    -- disabled): the car's answer either keeps its restored run or ends ours.
    sendStatus(veh)
    logEvent("reclaim_status", {})
    return
  end
  local age = runInfoT and (geT - runInfoT) or huge
  if age <= RECLAIM_MAX_AGE_S then
    local gb = gearboxSaved ~= nil and quote(gearboxSaved) or "nil"
    command(veh, string.format("reclaimStop(%s, %s, %s)", num(vehId) or quote(vehId), quote(runId), gb))
    logEvent("reclaim_sent", {age = age})
  else
    logEvent("reclaim_skipped", {age = age})
  end
end)

function M.onExtensionLoaded()
  local ok, err = pcall(function()
    local u = U()
    local rnd = 0
    pcall(function() rnd = math.random(1000, 9999) end)
    local frac = 0
    pcall(function()
      local c = os.clockhp or os.clock
      frac = floor((c() % 1) * 1000)
    end)
    sessionTag = string.format("%s_%d%03d", u and u.timestamp() or "t", rnd, frac)
    if levelId() then openLog(nil) end
    local veh = playerVehicle()
    if veh then
      loadVdrive(veh)
      sendStatus(veh)
    end
    logMsg("I", "fearless_main " .. MOD_VERSION .. " loaded")
  end)
  if not ok then logMsg("E", "fearless_main load failed: " .. errText(err)) end
end

function M.onExtensionUnloaded()
  closeLog()
end

return M
