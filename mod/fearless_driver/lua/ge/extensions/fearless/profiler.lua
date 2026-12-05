-- fearless_profiler: the GE profiling session (docs/v0.3.7-profiling-plan.md
-- 3.2, 3.7, 10.1; docs/briefs/task-9.3-design.md 4). From a standstill it
-- asks the car for its priors (fearless_vdrive.priors), scans the start
-- pose's surroundings with static rays (fearless/room, RAYS_PER_FRAME a
-- frame), then drives each manoeuvre that fits as its own run (driver
-- "profile", through fearless_main: heartbeat, ack timeout, profile saving),
-- returns the car to the start pose by teleport (repair included), waits for
-- it to settle and starts the next move.
--   * M.start() -> true or false, reason: busy, running, no_vehicle, moving,
--     tilt, traffic, cars, no_raycast.
--   * M.stop(reason) -> bool (idempotent): a run of ours still owned ends
--     (fearless_main.endProfileRun); the results so far are kept. The
--     session's own stop reasons: done, no_ack (no priors), no_priors,
--     no_room, slope, no_ground, error, cars, traffic, player, crash, area,
--     stuck, lost, return_failed, the car's stop reasons (reset, ...), the
--     start refusals of fearless_main, button, vehicle, level.
--   * M.state() -> a copy {phase, reason, i, n, plans (kinds), results, rays}.
--   * fearless_main hands over M.onPriors(msg) and M.onRunMessage(kind, msg)
--     (the profile runs' messages after its own mirror).
--   * M.setWorld(w) / M.setRunner(r): test adapters; their missing fields
--     (and nil) fall back to the game's.
-- Every finished move's profile is saved by fearless_main as for any run.
-- Task 9.4 (docs/briefs/task-9.4-brief.md): the session's notices (texts in
-- fearless/pnotice: start refusals, checking, the check's result, each move,
-- the return, done / stopped; fearless_main stays silent on profile runs),
-- the log events profile_check, maneuver_start (at the run's `started`, with
-- the car's M3 start gear from `gear_start`), maneuver_end, steer_check
-- (after M1), return_request, return_done and profile_end, and the
-- profile's `profiled` stamp {at, surf, moves, mu} at the session's end when
-- a move finished (runner.stamp: fearless_profiles, saved at once).
local ROOM = require("fearless/room")
local PROFILE = require("fearless/profile")
local PN = require("fearless/pnotice")

local M = {}

local RAYS_PER_FRAME = 300
local STILL_V = 0.2             -- m/s: the start needs a standing car
local TILT_MAX = math.rad(3)    -- the start pose's pitch and roll
local CAR_BAN_M = 300           -- m: no other vehicle this close
local PRIORS_TIMEOUT_S = 2
local SETTLE_DIST = 2           -- m from the start pose ...
local SETTLE_V = 0.2            -- ... under this speed ...
local SETTLE_S = 0.5            -- ... this long: the car is back
local SETTLE_MAX_S = 5
local MOVED_DIST = 3            -- m / m/s: once back, the car moved away (the player)
local MOVED_V = 1
local START_HEAD = math.rad(10) -- a move starts only from the checked pose (2 m, this heading, under MOVED_V)
local START_DZ = 2              -- m: ... and this height (not the road under a bridge)
local DAMAGE_STREAK = 2         -- damaged moves in a row end the session
local MAX_DT = 0.25
-- GE frames between the release of a parked move and the teleport: the car
-- runs the release first (a reset of a PARKED run would send `stopped reset`)
local RETURN_WAIT_FRAMES = 2
local CMD_PREFIX = "if fearless_vdrive then fearless_vdrive."
local CMD_SUFFIX = " end"
local LOAD_VDRIVE = 'extensions.load("fearless_vdrive")'
local ENDED = {idle = true, done = true, stopped = true}
local NOTICE_TTL, NOTICE_CATEGORY = 5, "fearless"

local sqrt, abs, asin, max, min = math.sqrt, math.abs, math.asin, math.max, math.min

local function G(name) return rawget(_G, name) end
local function num(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end

local function logMsg(level, msg)
  local f = G("log")
  if type(f) == "function" then pcall(f, level, "fearless", msg) end
end

local function notice(msg)
  logMsg("I", msg)
  local f = G("ui_message")
  if type(f) == "function" then pcall(f, msg, NOTICE_TTL, NOTICE_CATEGORY) end
end

local function errText(e)
  local u = G("fearless_util")
  if u and u.errText then return u.errText(e) end
  return tostring(e)
end

local function xyz(v)
  if v == nil then return nil end
  local x, y, z = v.x, v.y, v.z
  if not (num(x) and num(y) and num(z)) then return nil end
  return {x = x, y = y, z = z}
end

local function vec3(t)
  local f = G("vec3")
  return f(t.x, t.y, t.z)
end

-- Adapters ------------------------------------------------------------------------------

local function playerVeh()
  local f = G("getPlayerVehicle")
  if type(f) == "function" then return f(0) end
  local be = G("be")
  return be and be:getPlayerVehicle(0)
end

local rayO, rayD = nil, nil -- reused vec3s (castRayStatic's arguments)

local DEFAULT_WORLD = {
  player = function()
    local ok, p = pcall(function()
      local veh = playerVeh()
      if not veh then return nil end
      local up
      pcall(function() up = xyz(veh:getDirectionVectorUp()) end)
      return {veh = veh, id = veh:getID(), pos = xyz(veh:getPosition()), dir = xyz(veh:getDirectionVector()),
        up = up or {x = 0, y = 0, z = 1}, vel = xyz(veh:getVelocity())}
    end)
    if ok and p and p.pos and p.dir and p.vel then return p end
    return nil
  end,
  vehicles = function()
    local out = {}
    pcall(function()
      for _, veh in ipairs(G("getAllVehicles")() or {}) do
        local id, pos, active = nil, nil, true
        pcall(function() id = veh:getID() end)
        pcall(function() pos = xyz(veh:getPosition()) end)
        pcall(function() active = veh:getActive() ~= false end)
        out[#out + 1] = {id = id, pos = pos, active = active}
      end
    end)
    return out
  end,
  cast = function(o, d, len)
    if not rayO then rayO, rayD = vec3(o), vec3(d) end
    rayO.x, rayO.y, rayO.z = o.x, o.y, o.z
    rayD.x, rayD.y, rayD.z = d.x, d.y, d.z
    return G("castRayStatic")(rayO, rayD, len)
  end,
  teleport = function(veh, pose)
    local ok, err = pcall(function()
      local rot = G("quatFromDir")(vec3(pose.dir), vec3(pose.up))
      G("spawn").safeTeleport(veh, vec3(pose.pos), rot, true, nil, false, false, true)
    end)
    if not ok then logMsg("E", "profiler teleport failed: " .. errText(err)) end
    return ok
  end,
  traffic = function()
    local m = G("fearless_main")
    if not (m and m.trafficState) then return nil end
    local ok, t = pcall(m.trafficState)
    return ok and t or nil
  end,
  hasRays = function() return type(G("castRayStatic")) == "function" end,
}

local function queue(veh, code)
  local ok, err = pcall(function() veh:queueLuaCommand(code) end)
  if not ok then logMsg("E", "profiler queueLuaCommand failed: " .. errText(err)) end
  return ok
end

local function main() return G("fearless_main") end

-- fearless_main's log event (the run's fields added), else fearless_log's.
local function logEvent(name, fields)
  local m = main()
  if m and type(m.logEvent) == "function" then
    pcall(m.logEvent, name, fields)
    return
  end
  local l = G("fearless_log")
  if type(l) == "table" and type(l.event) == "function" then pcall(l.event, name, fields) end
end

local DEFAULT_RUNNER = {
  start = function(plan, g0)
    local m = main()
    if not (m and m.startProfileRun) then return nil, "no_main" end
    return m.startProfileRun(plan, g0)
  end,
  finish = function(id, reason)
    local m = main()
    return m and m.endProfileRun and m.endProfileRun(id, reason) or false
  end,
  info = function()
    local m = main()
    return m and m.runInfo and m.runInfo() or {}
  end,
  isRunning = function()
    local m = main()
    return m and m.isRunning and m.isRunning() or false
  end,
  -- The car's priors for its saved profile (fearless_profiles).
  priors = function(veh, reqId)
    local opt = ""
    local pr = G("fearless_profiles")
    if pr and pr.forVehicle then
      local ok, p = pcall(pr.forVehicle, veh)
      if ok and type(p) == "table" then
        local lit = PROFILE.encode(p)
        if type(lit) == "string" then opt = "profile = " .. lit end
      end
    end
    queue(veh, LOAD_VDRIVE)
    return queue(veh, CMD_PREFIX .. string.format("priors(%q, {%s})", reqId, opt) .. CMD_SUFFIX)
  end,
  -- The stored profile with the session's stamp, saved at once; returns it.
  stamp = function(veh, stamp)
    local pr = G("fearless_profiles")
    if not (pr and pr.forVehicle and pr.save) then return nil end
    local p = pr.forVehicle(veh)
    if type(p) ~= "table" then return nil end
    p.profiled = stamp
    local ok, why = pr.save(p)
    if not ok then logMsg("E", "profiler: the profiled stamp was not saved: " .. tostring(why)) end
    return p
  end,
}

local world, runner = DEFAULT_WORLD, DEFAULT_RUNNER

local function withDefaults(over, base)
  if over == nil then return base end
  local out = {}
  for k, v in pairs(base) do out[k] = v end
  for k, v in pairs(over) do out[k] = v end
  return out
end

function M.setWorld(w) world = withDefaults(w, DEFAULT_WORLD) end
function M.setRunner(r) runner = withDefaults(r, DEFAULT_RUNNER) end

-- Session -------------------------------------------------------------------------------

-- {phase, reason, pose, priors, sc, plans (still to drive, the current one
-- first), i, runId, moveRes, hit, results, damaged, t, still, arrived,
-- reqId, m1Res, m2aRes, g0, kinds (the moves started), inMove}
local S = {phase = "idle", results = {}, kinds = {}}
local reqSerial = 0

local function kindOf(plan)
  return plan.kind .. (plan.r and ("/" .. tostring(plan.r) .. "/" .. tostring(plan.side)) or "")
end

function M.active() return not ENDED[S.phase] end

local function round(x, k) return num(x) and math.floor(x * k + 0.5) / k or nil end

-- The plans as log fields.
local function planFields(plans)
  local out = {}
  for _, p in ipairs(plans or {}) do out[#out + 1] = {kind = p.kind, r = p.r, side = p.side, L = round(p.L, 10)} end
  return out
end

-- The session's end: the profiled stamp (a move finished), profile_end and
-- the notice (done: the start surface's lateral limit from the stamped profile).
local function finishSession(reason)
  local finished, surf, results = 0, nil, {}
  for _, r in ipairs(S.results) do
    if not r.void then
      finished = finished + 1
      surf = surf or r.surf
    end
    results[#results + 1] = {move = r.move, r = r.r, why = r.why, void = r.void, n = r.n}
  end
  local mu = S.priors and num(S.priors.mu) and S.priors.mu or nil
  local prof = nil
  if finished > 0 and S.veh then
    local ok, p = pcall(runner.stamp, S.veh, {at = os.time(), surf = surf, moves = finished, mu = mu})
    if ok then prof = p else logMsg("E", "profiler stamp failed: " .. errText(p)) end
  end
  local lim = prof and PN.latLimit(prof, surf, mu) or nil
  logEvent("profile_end", {reason = reason, moves = finished, results = results, surf = surf,
    lat_g = lim and round(lim.g, 1000) or nil, conf = lim and lim.c or nil, stamped = prof ~= nil})
  notice(reason == "done" and PN.doneText(lim) or PN.stopText(reason))
end

function M.stop(reason)
  if ENDED[S.phase] then return false end
  reason = reason or "stopped"
  if S.phase == "running" and S.runId then pcall(runner.finish, S.runId, reason) end
  S.runId = nil
  S.phase = reason == "done" and "done" or "stopped"
  S.reason = reason
  local ok, err = pcall(finishSession, reason)
  if not ok then logMsg("E", "profiler end failed: " .. errText(err)) end
  return true
end

function M.state()
  local plans = {}
  for _, k in ipairs(S.kinds) do plans[#plans + 1] = k end
  -- S.plans[1] is the move being driven while inMove (it is in kinds)
  for j = S.inMove and 2 or 1, #(S.plans or {}) do plans[#plans + 1] = kindOf(S.plans[j]) end
  local results = {}
  for j, r in ipairs(S.results) do
    local c = {}
    for k, v in pairs(r) do c[k] = v end
    results[j] = c
  end
  return {phase = S.phase, reason = S.reason, i = S.i or 0, n = #plans, plans = plans, results = results,
    rays = S.sc and S.sc.rays or 0}
end

-- Another vehicle (not the player's, not inactive) within CAR_BAN_M of pos.
local function carNear(pos, playerId)
  for _, v in ipairs(world.vehicles()) do
    if v.id ~= playerId and v.active ~= false and v.pos then
      local dx, dy, dz = v.pos.x - pos.x, v.pos.y - pos.y, v.pos.z - pos.z
      if dx * dx + dy * dy + dz * dz < CAR_BAN_M * CAR_BAN_M then return true end
    end
  end
  return false
end

local function speed(v) return sqrt(v.x * v.x + v.y * v.y + v.z * v.z) end

local function begin()
  if M.active() then return false, "busy" end
  if runner.isRunning() then return false, "running" end
  local p = world.player()
  if not p then return false, "no_vehicle" end
  if speed(p.vel) >= STILL_V then return false, "moving" end
  local d, u = p.dir, p.up
  local dl = sqrt(d.x * d.x + d.y * d.y + d.z * d.z)
  if dl < 1e-6 then return false, "no_vehicle" end
  local fx, fy, fz = d.x / dl, d.y / dl, d.z / dl
  -- (dir x up).z: the sideways axis' rise = sin(roll)
  local sz = fx * u.y - fy * u.x
  local ul = sqrt(u.x * u.x + u.y * u.y + u.z * u.z)
  if ul > 1e-6 then sz = sz / ul end
  local pitch, roll = asin(max(-1, min(1, fz))), asin(max(-1, min(1, sz)))
  if abs(pitch) >= TILT_MAX or abs(roll) >= TILT_MAX then return false, "tilt" end
  if world.traffic() then return false, "traffic" end
  if carNear(p.pos, p.id) then return false, "cars" end
  if not world.hasRays() then return false, "no_raycast" end
  local hl = sqrt(fx * fx + fy * fy)
  reqSerial = reqSerial + 1
  S = {phase = "priors", results = {}, kinds = {}, i = 0, damaged = 0, t = 0, reqId = "pf_" .. reqSerial,
    pose = {x = p.pos.x, y = p.pos.y, z = p.pos.z, fx = fx / hl, fy = fy / hl, pos = p.pos, dir = p.dir, up = p.up},
    vehId = p.id, veh = p.veh}
  if not runner.priors(p.veh, S.reqId) then
    S.phase = "stopped"
    S.reason = "no_vehicle"
    return false, "no_vehicle"
  end
  return true
end

-- The menu's "Profile car": a refusal or "checking space" on screen.
function M.start()
  local ok, why = begin()
  if ok then
    notice(PN.CHECKING)
  else
    notice(PN.refusal(why))
    logEvent("profile_refused", {reason = why})
  end
  return ok, why
end

function M.onPriors(msg)
  if S.phase ~= "priors" or type(msg) ~= "table" or msg.req_id ~= S.reqId then return end
  if type(msg.priors) ~= "table" then
    M.stop("no_priors")
    return
  end
  S.priors = msg.priors
  S.sc = ROOM.new({x = S.pose.x, y = S.pose.y, z = S.pose.z, fx = S.pose.fx, fy = S.pose.fy}, S.priors)
  S.phase, S.checkT0 = "checking", S.t
end

-- The next move (S.plans[1]) as its own run, or the session's end.
local function startMove()
  local plan = S.plans[1]
  if not plan then
    M.stop("done")
    return
  end
  local p = world.player()
  if not p then M.stop("no_vehicle") return end
  if world.traffic() then M.stop("traffic") return end
  if carNear(p.pos, p.id) then M.stop("cars") return end
  -- the space check is valid only for its pose: a reset or a drive during the
  -- check (no run is active then) or a return that ended elsewhere stops here
  if p.id ~= S.vehId then M.stop("vehicle") return end
  local dx, dy = p.pos.x - S.pose.x, p.pos.y - S.pose.y
  local d = p.dir
  local hl = d and sqrt(d.x * d.x + d.y * d.y) or 0
  local cosH = hl > 1e-6 and (d.x * S.pose.fx + d.y * S.pose.fy) / hl or -1
  local dz = p.pos.z - S.pose.z
  if dx * dx + dy * dy > SETTLE_DIST * SETTLE_DIST or abs(dz) > START_DZ or speed(p.vel) >= MOVED_V
      or cosH < math.cos(START_HEAD) then
    M.stop("moved")
    return
  end
  local id, why = runner.start(plan, S.g0)
  if not id then
    M.stop(why or "error")
    return
  end
  S.i = S.i + 1
  S.kinds[#S.kinds + 1] = kindOf(plan)
  S.runId, S.moveRes, S.hit, S.phase, S.inMove = id, nil, false, "running", true
  S.startGear, S.startLogged = nil, false
  notice(PN.moveText(plan))
end

local function steerFields(steer)
  if type(steer) ~= "table" then return nil end
  local out = {}
  for k, v in pairs(steer) do
    if type(v) == "boolean" then out[k] = v elseif num(v) then out[k] = round(v, 1e5) end
  end
  return out
end

-- The run parked: the move's result, then the return (or the session's end).
local function endMove()
  local plan = table.remove(S.plans, 1)
  S.inMove = false
  local res = S.moveRes or {move = plan.kind, why = "ended", void = true}
  local why = res.why
  S.results[#S.results + 1] = {move = plan.kind, r = plan.r, side = plan.side, why = why, void = res.void == true,
    n = res.n, steer = res.steer, brakeA = res.brakeA, hit = S.hit or nil, surf = res.surf}
  logEvent("maneuver_end", {i = S.i, move = plan.kind, r = plan.r, L = round(plan.L, 10), why = why,
    void = res.void == true, gate = res.gate, n = res.n, brakeA = round(res.brakeA, 1000),
    steer = steerFields(res.steer), surf = res.surf, hit = S.hit or nil})
  if plan.kind == "m1" and type(res.steer) == "table" then
    logEvent("steer_check", {g0_prior = S.priors and S.priors.g0, g0 = res.g0, ok = res.steer.g0Ok == true,
      ratio = res.steer.g0Ratio})
  end
  -- the car stays PARKED where the move ended (no return): the player takes over
  local function keep(reason)
    S.runId = nil
    M.stop(reason)
  end
  if why == "area" then return keep("area") end
  if why == "stuck" then return keep("stuck") end
  if S.hit or why == "damage" or why == "crash" then
    S.damaged = S.damaged + 1
    if S.damaged >= DAMAGE_STREAK then return keep("crash") end
  else
    S.damaged = 0
  end
  if plan.kind == "m1" then
    S.m1Res = res
    if type(res.steer) == "table" and res.steer.g0Ok and num(res.g0) then S.g0 = res.g0 end
    S.plans = ROOM.plansFor(S.sc, S.priors, S.m1Res, S.m2aRes)
  elseif plan.kind == "m2a" then
    S.m2aRes = res
    S.plans = ROOM.plansFor(S.sc, S.priors, S.m1Res or {}, S.m2aRes)
  end
  runner.finish(S.runId, "profile")
  S.runId, S.phase, S.wait = nil, "returning", RETURN_WAIT_FRAMES
end

local STOP_OF = {crash = true, damage = true}

function M.onRunMessage(kind, msg)
  if S.phase ~= "running" or type(msg) ~= "table" or msg.run_id ~= S.runId then return end
  if kind == "gear_start" then
    S.startGear = msg.gear
  elseif kind == "started" and not S.startLogged then
    S.startLogged = true
    local plan = S.plans and S.plans[1] or {}
    logEvent("maneuver_start", {i = S.i, move = plan.kind, r = plan.r, L = round(plan.L, 10), side = plan.side,
      v = round(plan.v, 100), gear = S.startGear})
  elseif kind == "maneuver" then
    S.moveRes = msg
  elseif kind == "profile_frozen" then
    S.hit = true
  elseif kind == "stopping" then
    if STOP_OF[msg.reason] then S.hit = true end
  elseif kind == "parked" then
    local ok, err = pcall(endMove)
    if not ok then
      logMsg("E", "profiler endMove failed: " .. errText(err))
      M.stop("error")
    end
  elseif kind == "override" then
    M.stop("player")
  elseif kind == "refused" then
    M.stop(msg.reason == "input_held" and "player" or tostring(msg.reason))
  elseif kind == "stopped" then
    M.stop(tostring(msg.reason))
  elseif kind == "released" then
    M.stop("player")
  end
end

local function tick(dt)
  S.t = S.t + dt
  local ph = S.phase
  if ph == "priors" then
    if S.t > PRIORS_TIMEOUT_S then M.stop("no_ack") end
  elseif ph == "checking" then
    if ROOM.step(S.sc, world.cast, RAYS_PER_FRAME) then
      local res = ROOM.result(S.sc)
      local plans = res.ok and ROOM.plansFor(S.sc, S.priors) or nil
      logEvent("profile_check", {ok = res.ok == true, why = res.why, plans = planFields(plans), L = round(res.L, 10),
        m1 = res.m1, rays = S.sc.rays, frames = res.t, dur = round(S.t - (S.checkT0 or 0), 100)})
      if not res.ok then
        M.stop(res.why or "error")
        return
      end
      notice(PN.plansText(plans))
      S.plans = plans
      startMove()
    end
  elseif ph == "running" then
    local info = runner.info() or {}
    if info.id ~= S.runId or info.state == "manual" then M.stop("lost") end
  elseif ph == "returning" then
    if S.wait > 0 then
      S.wait = S.wait - 1
      return
    end
    local p = world.player()
    if not p or p.id ~= S.vehId then M.stop("vehicle") return end
    local dx, dy = p.pos.x - S.pose.x, p.pos.y - S.pose.y
    logEvent("return_request", {i = S.i, dist = round(sqrt(dx * dx + dy * dy), 10)})
    notice(PN.RETURNING)
    if not world.teleport(p.veh, S.pose) then M.stop("return_failed") return end
    S.phase, S.t, S.still, S.arrived = "settling", 0, 0, false
  elseif ph == "settling" then
    local p = world.player()
    if not p or p.id ~= S.vehId then M.stop("vehicle") return end
    local dx, dy = p.pos.x - S.pose.x, p.pos.y - S.pose.y
    local d, v = sqrt(dx * dx + dy * dy), speed(p.vel)
    if d < SETTLE_DIST then S.arrived = true end
    if S.arrived and (d > MOVED_DIST or v > MOVED_V) then M.stop("player") return end
    if d < SETTLE_DIST and v < SETTLE_V then S.still = S.still + dt else S.still = 0 end
    if S.still >= SETTLE_S then
      logEvent("return_done", {i = S.i, dist = round(d, 100), t = round(S.t, 100)})
      startMove()
      return
    end
    if S.t > SETTLE_MAX_S then M.stop("return_failed") end
  end
end

function M.onUpdate(dtReal)
  if ENDED[S.phase] then return end
  local dt = num(dtReal) and max(0, min(dtReal, MAX_DT)) or 0
  local ok, err = pcall(tick, dt)
  if not ok then
    logMsg("E", "profiler failed: " .. errText(err))
    M.stop("error")
  end
end

function M.onVehicleSwitched() M.stop("vehicle") end
function M.onClientEndMission() M.stop("level") end

return M
