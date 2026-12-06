-- fearless_link: optional UDP link from the v0.2 drive to the brain
-- (docs/v0.2-plan.md 5.3, protocol v0 in docs/protocol.md).
--
-- The drive works exactly the same without this module, without an address
-- and without a running brain. The link only reports: it never sends
-- anything to the car and never applies a `cmd` (v0.2 commands are always
-- `echo` and are only timed). Responsibilities:
--   * the brain address from /fearless/config.json (re-read at every open)
--     or from the console (connect/reconnect);
--   * one session per level / vehicle: `hello` until `hello_ack`, `bye`
--     when the level ends, the vehicle changes or the
--     extension unloads;
--   * `state` (<= 20 Hz, only from new samples) and a 1 Hz keepalive,
--     `event` for every fearless_main log event (<= 32 per frame);
--   * state -> cmd latency and the `link_stats` log event.
-- fearless_main hands samples and events over through rawget(_G,
-- "fearless_link") inside pcall, so it never depends on this module. Tables
-- handed over are never modified. Every network call is non-blocking and
-- guarded; a failure is logged, the session is closed and a new one is
-- tried 5 s later. Nothing here raises into the caller.
local M = {}
M.dependencies = {"fearless_util", "fearless_net"}

local MOD_VERSION = "0.4.20"
local LOG_TAG = "fearless"
local CONFIG_PATH = "/fearless/config.json"
local OLD_CONFIG_PATH = "/rajalla/config.json"  -- pre-0.3.0 location, read as a fallback
local PROTOCOL_VERSION = 0

local HELLO_FAST_TRIES = 5      -- hello tries 0.4 s apart ...
local HELLO_FAST_S = 0.4
local HELLO_SLOW_S = 5          -- ... then one every 5 s until hello_ack
local RETRY_S = 5               -- after a network failure
local STATE_MIN_S = 0.05        -- state at most 20 Hz (real time)
local TIME_EPS = 1e-6           -- 3 frames of 1/60 s may sum to 0.04999...
local IDLE_AFTER_S = 1          -- keepalive when no new sample for this long
local IDLE_EVERY_S = 1          -- ... and then once per second
local EVENTS_PER_FRAME = 32
local STATS_EVERY_S = 60        -- link_stats while a session is open
local RTT_RING = 64             -- send times of the last states (by seq)
local RTT_KEEP = 2000           -- latencies kept for p50/p95
local SESSION_RAND_MIN, SESSION_RAND_MAX = 1000, 9999
local MAX_DT = 0.25
local MS = 1000

local huge, floor = math.huge, math.floor

local client = nil              -- fearless_net client, created on the first open
local session = nil             -- the open session (see openSession)
local override = nil            -- {host, port} from connect(), this game run only
local rejected = false          -- hello_ack ok:false: off until reconnect()
local missionClosed = false     -- between onClientEndMission and the next start
local oldConfigNoted = false    -- the old-path hint is logged once
local pendingOpen = false       -- open a session at the next allowed frame
local retryTimer = nil          -- seconds left before the retry after a failure
local lastFailText = nil        -- repeated identical failures are not re-logged
local lastSessionId = nil

local realT, simT = 0, 0
local pendingSample = nil       -- newest sample not sent yet (acked session only)
local sampleAge = huge          -- real time since the last sample
local lastSampleT = nil
local eventsThisFrame = 0
local gettime = nil

local counters = {}
local rttRing, rttMs = {}, {}

local function U() return rawget(_G, "fearless_util") end
local function N() return rawget(_G, "fearless_net") end

local function resetCounters()
  counters = {state_sent = 0, idle_sent = 0, events_sent = 0, events_dropped = 0, cmd_received = 0,
    cmd_unmatched = 0, foreign_session = 0, unknown_received = 0, hello_sent = 0, sessions = 0,
    failures = 0, send_failed = 0}
  rttRing, rttMs = {}, {}
end
resetCounters()

-- Output ------------------------------------------------------------------------

local function logMsg(level, msg)
  local f = rawget(_G, "log")
  if type(f) == "function" then pcall(f, level, LOG_TAG, msg) end
end

local function errText(e)
  local u = U()
  if u then return u.errText(e) end
  return tostring(e)
end

local function isFinite(n) return type(n) == "number" and n == n and n ~= huge and n ~= -huge end

-- Wall clock for t_send and latencies: socket.gettime, os.clock as the fallback.
local function now()
  if gettime == nil then
    gettime = false
    pcall(function()
      local mod = N().loadSocket()
      if mod and type(mod.gettime) == "function" then gettime = mod.gettime end
    end)
  end
  if gettime then
    local ok, t = pcall(gettime)
    if ok and isFinite(t) then return t end
  end
  local ok, t = pcall(os.clock)
  if ok and isFinite(t) then return t end
  return realT
end

-- Game state ----------------------------------------------------------------------

local function mainMode()
  local m = rawget(_G, "fearless_main")
  if type(m) ~= "table" or type(m.getState) ~= "function" then return nil end
  local ok, s = pcall(m.getState)
  if ok and type(s) == "table" and type(s.state) == "string" then return s.state end
  return nil
end

local function levelLoaded()
  local f = rawget(_G, "getCurrentLevelIdentifier")
  if type(f) ~= "function" then return false end
  local ok, id = pcall(f)
  return ok and id ~= nil and id ~= ""
end

local function playerVehicle()
  local ok, veh = pcall(function()
    local be = rawget(_G, "be")
    if be then return be:getPlayerVehicle(0) end
    local f = rawget(_G, "getPlayerVehicle")
    if type(f) == "function" then return f(0) end
    return nil
  end)
  if ok then return veh end
  return nil
end

local function vehicleInfo()
  local veh = playerVehicle()
  local u = U()
  local model, config
  if veh then
    pcall(function() model = veh.JBeam end)
    if model == nil then pcall(function() model = veh:getJBeamFilename() end) end
    pcall(function() config = veh.partConfig end)
  end
  return {model = u.safeToString(model or "unknown"), config = u.safeToString(config or "unknown")}
end

-- Configuration ------------------------------------------------------------------------

local function readJson(path)
  local jr = rawget(_G, "jsonReadFile")
  if type(jr) == "function" then
    local ok, t = pcall(jr, path)
    if ok and type(t) == "table" then return t end
  end
  local rf, jd = rawget(_G, "readFile"), rawget(_G, "jsonDecode")
  if type(rf) ~= "function" or type(jd) ~= "function" then return nil end
  local ok, s = pcall(rf, path)
  if not ok or type(s) ~= "string" then return nil end
  local okD, t = pcall(jd, s)
  if okD and type(t) == "table" then return t end
  return nil
end

-- Returns ip, port or nil + reason.
local function validate(host, port)
  local u = U()
  local ip, err = u.validateHost(host)
  if not ip then return nil, err end
  local p, perr = u.validatePort(port)
  if not p then return nil, perr end
  return ip, p
end

local function address()
  if override then return override.host, override.port end
  local path = CONFIG_PATH
  local cfg = readJson(path)
  if not cfg then
    cfg = readJson(OLD_CONFIG_PATH)
    if cfg then
      path = OLD_CONFIG_PATH
      if not oldConfigNoted then
        oldConfigNoted = true
        logMsg("I", "using the old " .. OLD_CONFIG_PATH .. "; move it to " .. CONFIG_PATH)
      end
    end
  end
  if not cfg then return nil, CONFIG_PATH .. " missing or unreadable" end
  local ip, p = validate(cfg.host, cfg.port)
  if not ip then return nil, path .. ": " .. tostring(p) end
  return ip, p
end

-- Stats ---------------------------------------------------------------------------------------

local function rttSummary()
  local s = U().stats(rttMs)
  return {n = s.n, p50 = s.p50, p95 = s.p95, max = s.max}
end

local function snapshot()
  local net = nil
  if client then
    local ok, s = pcall(client.stats)
    if ok then net = s end
  end
  local out = {
    active = session ~= nil and session.acked == true,
    host = session and session.host or nil, port = session and session.port or nil,
    session = session and session.id or nil,
    rtt_ms = rttSummary(), net = net,
    rejected = rejected, override = override ~= nil,
    retry_in = retryTimer,
  }
  for k, v in pairs(counters) do out[k] = v end
  return out
end

-- link_stats goes straight to the log (not through fearless_main).
local function writeStats(reason)
  local l = rawget(_G, "fearless_log")
  if type(l) ~= "table" or type(l.event) ~= "function" then return end
  local rec = snapshot()
  rec.reason = reason
  pcall(l.event, "link_stats", rec)
end

-- Session ---------------------------------------------------------------------------------------

local function newSessionId()
  local id
  for _ = 1, 5 do
    local rnd = 0
    pcall(function() rnd = math.random(SESSION_RAND_MIN, SESSION_RAND_MAX) end)
    id = string.format("link_%s_%d", U().timestamp(), rnd)
    if id ~= lastSessionId then break end
  end
  lastSessionId = id
  return id
end

local function send(msgType, fields)
  local ok, info = client.send(msgType, fields)
  if not ok then counters.send_failed = counters.send_failed + 1 end
  return ok, info
end

-- Ends the session (if any): link_stats, optional bye, socket closed.
local function closeSession(reason, bye)
  local s = session
  if not s then
    if client then pcall(client.close) end
    return
  end
  writeStats(reason)
  if bye and client.isOpen() then pcall(send, "bye", {reason = reason}) end
  pcall(client.close)
  session = nil
  pendingSample = nil
end

local function fail(err)
  local text = errText(err)
  counters.failures = counters.failures + 1
  if text ~= lastFailText then
    logMsg("W", "brain link failed (retry in " .. RETRY_S .. " s): " .. text)
    lastFailText = text
  end
  closeSession("error", true)
  retryTimer = RETRY_S
  pendingOpen = true
end

local function reject(err)
  logMsg("E", "brain link rejected by the brain (off until fearless_link.reconnect()): " .. errText(err))
  rejected = true
  pendingOpen = false
  closeSession("rejected", false)
end

local function netErrorCount()
  local ok, s = pcall(client.stats)
  if not ok or type(s) ~= "table" then return 0, nil end
  local last = s.recv_errors and s.recv_errors[#s.recv_errors] or s.send_errors and s.send_errors[#s.send_errors]
  return (s.send_error_count or 0) + (s.recv_error_count or 0), last
end

local function openSession()
  pendingOpen = false
  local ip, port = address()
  if not ip then
    logMsg("I", "brain link off: " .. tostring(port))
    return
  end
  client = client or N().newClient()
  local ok, info = client.open(ip, port)
  if not ok then
    fail("open " .. ip .. ":" .. tostring(port) .. ": " .. tostring(info and info.error))
    return
  end
  local id = newSessionId()
  client.startSession(id)
  session = {id = id, host = ip, port = port, acked = false, t = 0, tries = 0, nextHello = 0,
    sinceState = huge, statsTimer = 0, errorBase = netErrorCount()}
  counters.sessions = counters.sessions + 1
  logMsg("I", "brain link: session " .. id .. " to " .. ip .. ":" .. tostring(port))
end

local function sendHello()
  local s = session
  s.tries = s.tries + 1
  s.nextHello = s.nextHello + (s.tries < HELLO_FAST_TRIES and HELLO_FAST_S or HELLO_SLOW_S)
  counters.hello_sent = counters.hello_sent + 1
  send("hello", {mod_version = MOD_VERSION,
    game_version = U().safeToString(rawget(_G, "beamng_versiond") or "unknown"),
    vehicle = vehicleInfo(), t_game = lastSampleT or simT})
end

-- Outgoing state ---------------------------------------------------------------------------------

local function finite3(v)
  if type(v) ~= "table" then return nil end
  local x, y, z = v[1], v[2], v[3]
  if isFinite(x) and isFinite(y) and isFinite(z) then return {x, y, z} end
  return nil
end

local function finiteList(v)
  if type(v) ~= "table" or #v == 0 then return nil end
  local out = {}
  for i = 1, #v do
    if not isFinite(v[i]) then return nil end
    out[i] = v[i]
  end
  return out
end

local function gearOf(g)
  if isFinite(g) then return g end
  if type(g) == "string" and #g <= 8 then return g end
  return nil
end

local function nonEmpty(t) return next(t) ~= nil and t or nil end

local function vehFields(sm)
  local elec = type(sm.elec) == "table" and sm.elec or {}
  local veh = {}
  if isFinite(sm.speed) then veh.speed = sm.speed end
  veh.vel_local = finite3(sm.vel_local)
  veh.acc_local = finite3(sm.acc_local)
  if isFinite(sm.yaw_rate) then veh.yaw_rate = sm.yaw_rate end
  if isFinite(elec.steering_input) then veh.steer = elec.steering_input end
  if isFinite(elec.throttle_input) then veh.throttle = elec.throttle_input end
  if isFinite(elec.brake_input) then veh.brake = elec.brake_input end
  veh.wheel_speeds = finiteList(sm.wheel_speeds)
  veh.gear = gearOf(sm.gear)
  if isFinite(sm.rpm) then veh.rpm = sm.rpm end
  if isFinite(sm.damage) then veh.damage = sm.damage end
  return nonEmpty(veh)
end

-- {forward, left, up} route points -> 2-D points_local; nil without a route.
local function routeFields(sm)
  local pts = sm.route
  if type(pts) ~= "table" or #pts == 0 then return nil end
  local out = {}
  for i = 1, #pts do
    local p = pts[i]
    if type(p) == "table" and isFinite(p[1]) and isFinite(p[2]) then out[#out + 1] = {p[1], p[2]} end
  end
  if #out == 0 then return nil end
  local route = {points_local = out}
  if isFinite(sm.dist_to_goal) then route.dist_to_goal = sm.dist_to_goal end
  return route
end

local function remember(seq)
  if not isFinite(seq) then return end
  rttRing[seq % RTT_RING + 1] = {seq = seq, t = now()}
end

local function sendStateMsg(fields, idle)
  fields.t_send = now()
  fields.mode = mainMode()
  local ok, info = send("state", fields)
  if not ok then return end
  session.sinceState = 0
  remember(info.seq)
  counters.state_sent = counters.state_sent + 1
  if idle then counters.idle_sent = counters.idle_sent + 1 end
end

local function sendSample(sm)
  local fields = {veh = vehFields(sm), route = routeFields(sm)}
  if isFinite(sm.t) then fields.t_game = sm.t end
  if sm.driver == "ai" or sm.driver == "player" then fields.driver = sm.driver end
  if type(sm.run_id) == "string" then fields.run_id = sm.run_id end
  if isFinite(sm.vframe) then fields.vframe = sm.vframe end
  if isFinite(sm.ge_frame) then fields.ge_frame = sm.ge_frame end
  sendStateMsg(fields, false)
end

local function flushSample()
  local sm = pendingSample
  if not sm or session.sinceState < STATE_MIN_S - TIME_EPS then return end
  pendingSample = nil
  sendSample(sm)
end

local function stateTick()
  flushSample()
  if session and pendingSample == nil and sampleAge >= IDLE_AFTER_S - TIME_EPS
    and session.sinceState >= IDLE_EVERY_S - TIME_EPS then
    sendStateMsg({idle = true}, true)
  end
end

-- Incoming --------------------------------------------------------------------------------------------

local function onCmd(msg)
  -- Never applied: only the state -> cmd latency is measured.
  counters.cmd_received = counters.cmd_received + 1
  local seq = msg.state_seq
  local e = isFinite(seq) and rttRing[seq % RTT_RING + 1]
  if not e or e.seq ~= seq or e.seen then
    counters.cmd_unmatched = counters.cmd_unmatched + 1
    return
  end
  e.seen = true
  local ms = (now() - e.t) * MS
  if #rttMs >= RTT_KEEP then table.remove(rttMs, 1) end
  rttMs[#rttMs + 1] = ms
end

-- The session is checked first: a message of another session (whatever
-- its protocol version) is only counted, it never switches the link off.
local function onMessage(msg)
  if msg.session ~= session.id then
    counters.foreign_session = counters.foreign_session + 1
    return
  end
  if msg.v ~= PROTOCOL_VERSION then
    reject("protocol version " .. tostring(msg.v))
    return
  end
  if msg.type == "hello_ack" then
    if msg.ok ~= true then
      reject(msg.error or "hello_ack ok:false")
    elseif not session.acked then
      session.acked = true
      session.sinceState = huge
      lastFailText = nil
      logMsg("I", "brain link up: session " .. session.id .. ", brain " .. tostring(msg.brain_version))
    end
  elseif msg.type == "cmd" then
    onCmd(msg)
  else
    counters.unknown_received = counters.unknown_received + 1
  end
end

local function pollReplies()
  for _, msg in ipairs(client.poll()) do
    onMessage(msg)
    if not session then return end
  end
end

-- Per frame ---------------------------------------------------------------------------------------------

local function allowed() return not rejected and not missionClosed end

local function frame(dtReal, dtSim)
  realT = realT + dtReal
  simT = simT + dtSim
  sampleAge = sampleAge + dtReal
  eventsThisFrame = 0
  if retryTimer then
    retryTimer = retryTimer - dtReal
    if retryTimer > 0 then return end
    retryTimer = nil
  end
  if not session and pendingOpen and allowed() then openSession() end
  local s = session
  if not s then return end
  s.t = s.t + dtReal
  s.sinceState = s.sinceState + dtReal
  if not s.acked and s.t >= s.nextHello - TIME_EPS then sendHello() end
  pollReplies()
  if not session then return end
  if s.acked then stateTick() end
  s.statsTimer = s.statsTimer + dtReal
  if s.statsTimer >= STATS_EVERY_S then
    s.statsTimer = s.statsTimer - STATS_EVERY_S
    writeStats("periodic")
  end
  local n, last = netErrorCount()
  if n > s.errorBase then fail(last or "network error") end
end

local function safeDt(dt)
  if not isFinite(dt) or dt < 0 then return 0 end
  if dt > MAX_DT then return MAX_DT end
  return dt
end

function M.onUpdate(dtReal, dtSim)
  local ok, err = pcall(frame, safeDt(dtReal), safeDt(dtSim))
  if not ok then
    logMsg("E", "brain link frame failed: " .. errText(err))
    pcall(fail, err)
  end
end

-- Data from fearless_main -------------------------------------------------------------------------------

-- The enriched sample of the player vehicle (never modified here).
function M.sample(msg)
  pcall(function()
    if type(msg) ~= "table" then return end
    sampleAge = 0
    if isFinite(msg.t) then lastSampleT = msg.t end
    if not (session and session.acked) then return end
    pendingSample = msg
    flushSample()
  end)
end

-- A fearless_main log event: the same record the log gets.
function M.event(name, rec)
  pcall(function()
    if type(name) ~= "string" or not (session and session.acked) then return end
    if eventsThisFrame >= EVENTS_PER_FRAME then
      counters.events_dropped = counters.events_dropped + 1
      return
    end
    eventsThisFrame = eventsThisFrame + 1
    local ok = send("event", {event = name, t_send = now(), data = U().sanitize(rec)})
    if ok then counters.events_sent = counters.events_sent + 1 end
  end)
end

-- Console -------------------------------------------------------------------------------------------------

-- Uses host:port for this game run (not saved); a new session starts at
-- the next frame. Returns true, or false + reason.
function M.connect(host, port)
  local ok, ip, p = pcall(validate, host, port)
  if not ok then return false, errText(ip) end
  if not ip then
    logMsg("W", "fearless_link.connect: " .. tostring(p))
    return false, p
  end
  override = {host = ip, port = p}
  rejected, retryTimer, pendingOpen = false, nil, true
  pcall(closeSession, "reconnect", true)
  return true
end

-- Drops the console address, re-reads the config file and starts a new
-- session (also after a rejection).
function M.reconnect()
  override = nil
  rejected, retryTimer, pendingOpen = false, nil, true
  pcall(closeSession, "reconnect", true)
  return true
end

function M.stats()
  local ok, s = pcall(snapshot)
  if ok then return s end
  return {active = false, error = errText(s)}
end

-- Hooks ------------------------------------------------------------------------------------------------------

local function guardedHook(name, fn)
  return function(...)
    local ok, err = pcall(fn, ...)
    if not ok then logMsg("E", "fearless_link." .. name .. " failed: " .. errText(err)) end
  end
end

M.onClientStartMission = guardedHook("onClientStartMission", function()
  closeSession("level_start", true)
  missionClosed, pendingOpen = false, true
end)

M.onClientEndMission = guardedHook("onClientEndMission", function()
  closeSession("mission_end", true)
  missionClosed, pendingOpen = true, true
end)

M.onVehicleSwitched = guardedHook("onVehicleSwitched", function()
  closeSession("vehicle_switch", true)
  pendingOpen = true
end)

function M.onExtensionLoaded()
  local ok, err = pcall(function()
    resetCounters()
    missionClosed = not levelLoaded()
    pendingOpen = true
    logMsg("I", "fearless_link " .. MOD_VERSION .. " loaded")
  end)
  if not ok then logMsg("E", "fearless_link load failed: " .. errText(err)) end
end

function M.onExtensionUnloaded()
  pcall(closeSession, "unload", true)
  session, client, pendingSample = nil, nil, nil
end

return M
