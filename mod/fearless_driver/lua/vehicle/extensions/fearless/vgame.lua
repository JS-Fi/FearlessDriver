-- fearless_vgame: the game AI as a Fearless Driver back-end (docs/v0.3-plan.md 4).
-- fearless_vdrive owns the run state machine and calls this module through
-- the back-end contract; the game AI itself (ai.lua) does the driving.
--
-- Back-end contract (also fearless_vown). `c` is fearless_vdrive's host API
-- with this frame's facts (c.mode, c.aiWrites, c.realDt, c.simDt, c.live)
-- and helpers (c.send, c.sendError, c.aiMode, c.aiDriving, c.inputState,
-- c.speed, c.vinput, c.watchdog(), c.crash(r), c.reverse(r)). Functions that
-- decide return an action and a reason for fearless_vdrive:
--   "started" | "fail" | "stop" | "park" | "handover" | "foreign" | "ai_disabled".
--   check(nodes, opts, c) -> refusal reason or nil, before the run exists
--   start(r, nodes, opts, c) -> true, or false after reporting the error
--   proof(r, c) -> action (STARTING; nil = keep waiting)
--   tick(r, c) -> action (DRIVING and STOPPING)
--   beginStop(r, reason, c)        the run has just entered STOPPING
--   stopped(r, c)                  the run ends: no more writes for it
--   reload(r, c) -> action         after Ctrl+R (the run was restored)
--   FAIL_REASON                    refusal reason when the proof times out
-- Game-only commands (fearless_vdrive forwards them): setStopPoint, routeDone,
-- reroute, setAggression; setPath (also fearless_vown's) carries GE's route
-- window for the obstacle scan (docs/v0.3-plan.md 5.6): the game AI cannot
-- be told about an obstacle, so a confirmed one closer than
-- 1.3 * braking distance + 10 m stops the run ("obstacle").
local P = require("fearless/path")
local WIN = require("fearless/window")
local O = require("fearless/obstacle")

local M = {}

local STARTING_PROOF_FRAMES = 2       -- consecutive frames with "ai" writes
local STOP_POINT_FRESH_S = 0.5
local ARRIVED_DIST = 10               -- m along the route
local ARRIVED_SPEED = 0.5             -- m/s
local ROUTE_END_QUIET_S = 0.5         -- no "ai" writes for this long ...
local ROUTE_END_SPEED = 0.15          -- ... and slower than this (ai.lua route end)
local ROUTE_END_HOLD_S = 2.0          -- the car's own route end waits this long for GE (reroute or routeDone)
local PARKINGBRAKE_ON = 0.5           -- the AI's parking brake counts as set above this
-- Safety guards while the game AI drives (0.3.0 hotfix). A map rebuild
-- (mapmgr.setMap) makes the AI drop its route; in "manual" mode it then
-- writes nothing and the inputs stay frozen at their last values.
local STALL_REROUTE_S = 0.4           -- no "ai" writes this long while driving: ask GE for a reroute
local STALL_STOP_S = 1.2              -- still none after this long: stop ("ai_stalled")
local STOP_STALL_S = 0.5              -- no "ai" writes this long while stopping: hand over
-- The game AI's stop mode brakes at mu * g (ai.lua, mu = 0.95 * static
-- friction); the obstacle check counts on this share of it.
local MU_GAME, BRAKE_SHARE, GRAVITY = 0.95, 0.8, 9.81
local PATH_HW = 3                     -- m, half-width when a window point has none

M.FAIL_REASON = "route_failed"

local function G(name) return rawget(_G, name) end
local function OB() return G("fearless_vobstacle") end
local function LRN() return G("fearless_vlearn") end

local function drivePath(nodes, aggression)
  G("ai").driveUsingPath({wpTargetList = nodes, noOfLaps = 1, aggression = aggression,
    avoidCars = "on", driveInLane = "off"})
end

function M.check(nodes)
  if type(nodes) ~= "table" or #nodes == 0 then return "no_nodes" end
  return nil
end

function M.start(r, nodes, opts, c)
  r.sinceAiWrite = 0
  local ok, err = pcall(drivePath, nodes, r.aggression)
  if not ok then c.sendError("driveUsingPath", err, r.id) end
  r.pathSeq = 0
  if ok and OB() then
    -- no evasion probes: the game AI stops for an obstacle (only the own AI evades)
    OB().begin(r.id, nil, {latMode = "car", enabled = not (type(opts) == "table" and opts.obstacles == false),
      probes = false})
  end
  return ok
end

function M.proof(r, c)
  if c.mode == "disabled" then return "fail", M.FAIL_REASON end
  if c.mode ~= "manual" then return "foreign" end
  if c.aiWrites > 0 then r.proofFrames = r.proofFrames + 1 else r.proofFrames = 0 end
  if r.proofFrames >= STARTING_PROOF_FRAMES then
    r.sinceAiWrite = 0
    return "started"
  end
  return nil
end

-- The AI's own route end (ai.lua: parking brake on, then no more writes).
local function routeEndLike(lastPb, speed)
  return type(lastPb) == "number" and lastPb >= PARKINGBRAKE_ON and speed < ROUTE_END_SPEED
end

-- No "ai" writes while driving (the AI lost its route): one reroute request
-- to GE, then a stop if the writes have not resumed. A route end is left
-- to the route-end check.
local function stallGuard(r, c, speed, lastPb)
  if r.sinceAiWrite == 0 then
    r.rerouteAsked = false
    return nil
  end
  if routeEndLike(lastPb, speed) then return nil end
  if r.sinceAiWrite > STALL_STOP_S then return "stop", "ai_stalled" end
  if r.sinceAiWrite > STALL_REROUTE_S and not r.rerouteAsked then
    r.rerouteAsked = true
    c.send("reroute_request", r.id, {quiet = r.sinceAiWrite})
  end
  return nil
end

-- The AI's own route end: GE decides (0.4.3 5i: a far goal gets the next
-- route, else routeDone parks), so the car asks once and holds still on the
-- AI's parking brake meanwhile (the AI writes nothing more). New AI writes
-- end the hold; without an answer the car parks by itself.
local function routeEndGuard(r, c)
  if not r.routeEndHold then
    r.routeEndHold = 0
    c.send("route_end_request", r.id, {quiet = r.sinceAiWrite})
    return nil
  end
  if c.live then r.routeEndHold = r.routeEndHold + c.realDt end
  if r.routeEndHold > ROUTE_END_HOLD_S then return "park", "route_end" end
  return nil
end

-- Braking the obstacle check counts on (m/s^2).
local function brakeEstimate()
  local ok, mu = pcall(function() return G("obj"):getStaticFrictionCoef() end)
  if not ok or type(mu) ~= "number" or mu ~= mu or mu <= 0 then mu = 1 end
  return BRAKE_SHARE * MU_GAME * mu * GRAVITY
end

-- The nearest confirmed obstacle on GE's window (the scan follows the car's
-- lateral place: the game AI's line is its own).
local function obstacleGuard(r, c, speed)
  local ob = OB()
  if not ob then return nil end
  local aBrake = brakeEstimate()
  local obs = ob.tick(r.id, c, aBrake)
  if obs and O.mustStop(math.max(obs.d, 0), speed, aBrake) then return "stop", "obstacle" end
  return nil
end

local function tickDriving(r, c)
  if c.mode == "disabled" then return "ai_disabled" end
  if c.mode ~= "manual" then return "foreign" end
  if c.watchdog() then return "stop", "watchdog" end
  local speed = c.speed()
  local sp = r.stopPoint
  if sp then
    if c.live then sp.age = sp.age + c.realDt end
    if sp.age < STOP_POINT_FRESH_S and sp.dist < ARRIVED_DIST and speed < ARRIVED_SPEED then
      return "stop", "arrived"
    end
  end
  r.sinceAiWrite = r.sinceAiWrite or 0
  if c.aiWrites > 0 then
    r.sinceAiWrite, r.routeEndHold = 0, nil
  elseif c.live then
    r.sinceAiWrite = r.sinceAiWrite + c.realDt
  end
  local vi = c.vinput()
  local lastPb = vi and vi.lastAiValue("parkingbrake")
  if r.sinceAiWrite > ROUTE_END_QUIET_S and routeEndLike(lastPb, speed) then return routeEndGuard(r, c) end
  local a, why = c.crash(r)
  if not a then a, why = c.reverse(r) end
  if not a then a, why = obstacleGuard(r, c, speed) end
  if a then return a, why end
  return stallGuard(r, c, speed, lastPb)
end

local function tickStopping(r, c)
  if c.mode == "stop" then
    local a, why = c.reverse(r) -- stop progress backstop
    if a then return a, why end
    if c.aiWrites > 0 then r.stopQuiet = 0 elseif c.live then r.stopQuiet = (r.stopQuiet or 0) + c.realDt end
    -- STOPPING while the AI writes nothing: its stop would keep the frozen
    -- inputs (and the arcade gearbox), so the player gets the car instead.
    if (r.stopQuiet or 0) > STOP_STALL_S then return "handover", "stop_stalled" end
    return nil
  end
  if c.mode == "disabled" and not c.aiDriving() then
    local st = c.inputState("parkingbrake")
    if st and type(st.val) == "number" and st.val >= PARKINGBRAKE_ON then return "park", "stopped" end
    return "ai_disabled"
  end
  return "foreign"
end

function M.tick(r, c)
  -- grip-learning observations (docs/v0.3.5-grip-plan.md 8 task 2): read only
  if LRN() then LRN().step(r.id, c, {src = "game_ai", profile = r.profile, frozen = r.profileFrozen}) end
  if r.state == "stopping" then return tickStopping(r, c) end
  return tickDriving(r, c)
end

function M.beginStop(r)
  G("ai").setMode("stop")
  r.stopPoint, r.stopQuiet = nil, 0
end

function M.stopped(r, c)
  r.stopPoint = nil
  if LRN() then LRN().finish(r.id, c, {profile = r.profile, frozen = r.profileFrozen}) end
  if OB() then OB().finish(r.id, c) end
end

function M.reload(_, c)
  local mode = c.aiMode()
  if mode == "manual" or mode == "stop" then return "stop", "reload" end
  if mode == "disabled" then return "ai_disabled" end
  return "foreign"
end

-- Game-only commands ------------------------------------------------------------

function M.setStopPoint(r, c, dist)
  if r.state ~= "driving" or type(dist) ~= "number" then return nil end
  local ok, err = pcall(function() G("ai").setStopPoint(nil, dist) end)
  if not ok then c.sendError("setStopPoint", err, r.id) end
  r.stopPoint = {dist = dist, age = 0}
  return nil
end

function M.routeDone(r)
  if r.state ~= "driving" and r.state ~= "stopping" then return nil end
  return "park", "route_end"
end

-- GE re-sends the route after a map rebuild or a stall request: the game AI
-- drops its route when mapmgr.mapData changes and in "manual" mode plans
-- again only from a new driveUsingPath. From "manual" that call saves no
-- gearbox mode (ai.lua setMode saves only coming from "disabled"), and the
-- run keeps its own gearboxSaved from the start.
function M.reroute(r, c, nodes, opts)
  if r.state ~= "driving" or type(nodes) ~= "table" or #nodes == 0 then return nil end
  if c.aiMode() ~= "manual" then return nil end -- the driving tick handles a foreign or disabled AI
  local aggression = type(opts) == "table" and type(opts.aggression) == "number" and opts.aggression or r.aggression
  local ok, err = pcall(drivePath, nodes, aggression)
  if not ok then c.sendError("reroute", err, r.id) return nil end
  c.send("rerouted", r.id, {nodes = #nodes, quiet = r.sinceAiWrite})
  return nil
end

-- GE's route window (the own driver's format, fearless/window): only a newer
-- seq counts, and only while starting or driving.
function M.setPath(r, c, seq, pts)
  if (r.state ~= "starting" and r.state ~= "driving") or type(seq) ~= "number" or seq <= (r.pathSeq or 0) then
    return nil
  end
  pts = WIN.unpack(pts) -- the car command's flat array (fearless/window)
  local path = type(pts) == "table" and P.build(pts, {hw = PATH_HW}) or nil
  if not path then
    c.sendError("game_path", "window has fewer than 2 points", r.id)
    return nil
  end
  r.pathSeq = seq
  if OB() then OB().setPath(r.id, path) end
  return nil
end

-- The sample's plan: only the learn fields (surf, share, lrn) for the game AI.
function M.plan()
  local l = LRN()
  return l and l.plan() or nil
end

function M.setAggression(r, c, value)
  if (r.state ~= "driving" and r.state ~= "starting") or type(value) ~= "number" then return nil end
  r.aggression = value
  local ok, err = pcall(function() G("ai").setAggression(value) end)
  if not ok then c.sendError("setAggression", err, r.id) end
  return nil
end

return M
