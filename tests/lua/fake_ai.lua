-- Fake vehicle `ai` module, modelled on the game's lua/vehicle/ai.lua (0.40).
-- What follows the game:
--   * driveCar writes all four inputs through input.event (looked up at call
--     time, so wrappers see them) with filter "FILTER_AI" and source "ai".
--   * setMode: onAiModeChange is queued to GE only on a real change; any
--     driving mode resets the route, turns updateGFX on and forces the arcade
--     gearbox (saving the player's mode when coming from "disabled");
--     "disabled" writes driveCar(0,0,0,0), turns updateGFX off, drops the
--     route and restores the saved gearbox mode.
--   * "stop": brakes (0.5 forward / throttle 1 otherwise when there is no
--     route); below 0.08 m/s driveCar(0,0,0,1) and M.mode = "disabled" set
--     directly (no onAiModeChange), gearbox restored.
--   * driveUsingPath validates its argument types (bad args: silent no-op),
--     calls setState{mode = "manual"} and keeps the waypoints; the route is
--     built in the next updateGFX. Unknown waypoints leave the AI "driving"
--     with no route (nothing written).
--   * Route end (below 0.15 m/s): driveCar(0,0,0,1), queues
--     onAiRouteDone(id) to GE, drops the route; mode stays "manual", the
--     gearbox is not restored, isDriving() stays true and the AI writes no
--     more inputs (input.state keeps its last values).
--   * reset (light reset): driveCar(0,0,0,0) and setMode() when not disabled.
--   * onDeserialized(v) = setState(v).
--   * Map rebuild (W.rebuildMap, mapmgr.setMap): the next updateGFX sees a
--     new mapmgr.mapData and drops the route. In "manual" mode nothing is
--     written until driveUsingPath is called again; "stop" without a route
--     brakes as above.
-- Test controls (fields on `game`):
--   aiCommand     {steering=, throttle=, brake=, parkingbrake=} or
--                 function(game, route) -> such a table; the per-frame
--                 command while a route is driven (default AI_DEFAULT_COMMAND).
--   aiRouteFrames route length in AI frames; the route end starts after it.
--   aiStopBrake   brake while "stop" follows a route (default 1).
--   aiStopKeepsDriving true: "stop" with a route keeps writing aiCommand
--                 (ai.lua runs the generic driving code in stop mode, so a
--                 three-point-turn reverse or crash manoeuvre goes on).
--   W.endAiRoute(game) starts the route end now.
--   aiNoMap       true: mapmgr.mapData is nil, updateGFX returns at once
--                 (ai.lua: no map, nothing written in any mode).
-- Approximations: path planning, speed control and traffic are not modelled;
-- modes other than "manual"/"stop" just drive aiCommand every frame.
local FA = {}

FA.DEFAULT_COMMAND = {steering = 0, throttle = 0.3, brake = 0, parkingbrake = 0}
FA.STOP_SPEED = 0.08        -- ai.lua stop branch
FA.ROUTE_DONE_SPEED = 0.15  -- ai.lua route end

local function nop() end

local function copyPlain(v)
  if type(v) ~= "table" then return v end
  local out = {}
  for k, x in pairs(v) do if type(x) ~= "function" then out[k] = copyPlain(x) end end
  return out
end
FA.copyPlain = copyPlain

-- ai.lua's M fields that exist before any call.
local function initialFields(M)
  M.mode = "disabled"
  M.debugMode = "off"
  M.extAggression = 0.3
  M.cutOffDrivability = 0
  M.driveInLaneFlag = "off"
  M.extAvoidCars = "auto"
end

-- deps: input (module table), electrics, controller, obj, wheels, speed(),
-- forwardSpeed(), mapNodes() (name -> node), log.
function FA.new(game, deps)
  local M = {}
  initialFields(M)
  M.updateGFX = nop
  local rec = game.aiLog
  local currentRoute, wpList, manualPath, validateInput, noOfLaps = nil, nil, nil, nil, nil
  local restoreGearboxMode = nil
  local lastCommand = {steering = 0, throttle = 0, brake = 0, parkingbrake = 0}
  local seenMap = game.mapSerial or 0 -- ai.lua's local mapData vs mapmgr.mapData

  local function objectId() return deps.obj:getID() end
  local function queueGE(code) deps.obj:queueGameEngineLua(code) end

  local function driveCar(steering, throttle, brake, parkingbrake)
    local input = deps.input
    input.event("steering", steering, "FILTER_AI", nil, nil, nil, "ai")
    input.event("throttle", throttle, "FILTER_AI", nil, nil, nil, "ai")
    input.event("brake", brake, "FILTER_AI", nil, nil, nil, "ai")
    input.event("parkingbrake", parkingbrake, "FILTER_AI", nil, nil, nil, "ai")
    lastCommand.steering, lastCommand.throttle = steering, throttle
    lastCommand.brake, lastCommand.parkingbrake = brake, parkingbrake
  end

  local function saveGearboxMode()
    if restoreGearboxMode then return end
    restoreGearboxMode = deps.electrics.values.gearboxMode
  end

  local function restoreSavedGearboxMode()
    if not restoreGearboxMode then return end
    if not deps.controller.mainController then return end
    deps.controller.mainController.setGearboxMode(restoreGearboxMode)
    restoreGearboxMode = nil
  end

  local function resetMapAndRoute()
    currentRoute = nil
    noOfLaps = nil
  end

  local function stateChanged() end

  local updateGFX -- forward

  -- ai.lua: setMode/setState do nothing on a vehicle without wheels.
  local function noWheels() return next(deps.wheels.wheels) == nil end

  local function setMode(mode)
    if noWheels() then return end
    local previousMode = M.mode
    if mode ~= nil then
      if M.mode ~= mode then
        queueGE('onAiModeChange(' .. objectId() .. ', "' .. mode .. '")')
        rec.modeChanges[#rec.modeChanges + 1] = {from = M.mode, to = mode, frame = game.frame}
      end
      M.mode = mode
    end
    rec.setMode[#rec.setMode + 1] = {mode = mode, previous = previousMode, frame = game.frame}
    if M.mode ~= "script" then
      if M.mode ~= "disabled" and M.mode ~= "stop" then
        resetMapAndRoute()
        M.updateGFX = updateGFX
        if deps.controller.mainController then
          if previousMode == "disabled" then saveGearboxMode() end
          deps.controller.mainController.setGearboxMode("arcade")
        end
      end
      if M.mode == "disabled" then
        driveCar(0, 0, 0, 0)
        M.updateGFX = nop
        currentRoute = nil
        restoreSavedGearboxMode()
      end
      stateChanged()
    end
  end

  local function setState(newState)
    if noWheels() then return end
    if newState.mode and newState.mode ~= M.mode then
      queueGE('onAiModeChange(' .. objectId() .. ', "' .. newState.mode .. '")')
      rec.modeChanges[#rec.modeChanges + 1] = {from = M.mode, to = newState.mode, frame = game.frame}
    end
    local mode = M.mode
    for k, v in pairs(newState) do M[k] = v end
    -- After a reload a vehicle left "disabled" keeps its initial controls.
    if not (mode == "disabled" and M.mode == "disabled") then setMode() end
    stateChanged()
  end

  -- validateUserInput + newManualPath: a waypoint the map does not know
  -- leaves the AI without a route (and validateInput is cleared, no retry).
  local function buildRoute()
    validateInput = nil
    local list = wpList or manualPath
    if not list then return end
    local nodes = deps.mapNodes()
    for _, wp in ipairs(list) do
      if not nodes[wp] then
        deps.log("D", "AI", "Path to waypoint '" .. tostring(wp) .. "' Not Found")
        rec.routeErrors[#rec.routeErrors + 1] = {wp = wp, frame = game.frame}
        return
      end
    end
    currentRoute = {path = copyPlain(list), plan = {stopSeg = math.huge}, frames = 0, atEnd = false,
      noOfLaps = noOfLaps}
    wpList, manualPath = nil, nil
    rec.routes[#rec.routes + 1] = currentRoute
  end

  local function command(route)
    local c = game.aiCommand
    if type(c) == "function" then c = c(game, route) end
    return c or FA.DEFAULT_COMMAND
  end

  local function driveRoute(stopping)
    local r = currentRoute
    r.frames = r.frames + 1
    if game.aiRouteFrames and r.frames >= game.aiRouteFrames then r.atEnd = true end
    if r.atEnd then
      if deps.speed() < FA.ROUTE_DONE_SPEED then
        driveCar(0, 0, 0, 1)
        queueGE("onAiRouteDone(" .. objectId() .. ")")
        rec.routeDone[#rec.routeDone + 1] = {frame = game.frame}
        currentRoute = nil
      else
        driveCar(0, 0, math.max(0.3, lastCommand.brake), 0)
      end
      return
    end
    local c = command(r)
    if stopping and not game.aiStopKeepsDriving then
      driveCar(c.steering or 0, 0, game.aiStopBrake or 1, 0)
    else
      driveCar(c.steering or 0, c.throttle or 0, c.brake or 0, c.parkingbrake or 0)
    end
  end

  updateGFX = function(dt)
    local serial = game.mapSerial or 0
    if serial ~= seenMap then
      currentRoute = nil
      seenMap = serial
    end
    if game.aiNoMap then return end
    if M.mode == "manual" then
      if validateInput then validateInput() end
    elseif M.mode == "stop" then
      if not currentRoute then
        if deps.forwardSpeed() > 0 then driveCar(0, 0, 0.5, 0) else driveCar(0, 1, 0, 0) end
      end
      if deps.speed() < FA.STOP_SPEED then
        driveCar(0, 0, 0, 1)
        M.mode = "disabled"
        M.manualTargetName = nil
        M.updateGFX = nop
        resetMapAndRoute()
        stateChanged()
        restoreSavedGearboxMode()
        return
      end
    elseif not currentRoute then
      local c = command(nil)
      driveCar(c.steering or 0, c.throttle or 0, c.brake or 0, c.parkingbrake or 0)
      return
    end
    if currentRoute then driveRoute(M.mode == "stop") end
  end

  M.setMode = setMode
  M.setState = setState
  M.stateChanged = stateChanged
  M.saveGearboxMode = saveGearboxMode
  M.restoreSavedGearboxMode = restoreSavedGearboxMode
  -- ai.lua setAggressionExternal (exported as setAggression).
  function M.setAggression(v)
    M.extAggression = v or M.extAggression
    rec.setAggression = rec.setAggression or {}
    rec.setAggression[#rec.setAggression + 1] = {value = v, frame = game.frame}
    stateChanged()
  end
  function M.getState() return M end
  function M.isDriving() return M.updateGFX == updateGFX end

  function M.setStopPoint(plan, dist, args)
    local entry = {dist = dist, args = copyPlain(args), plan = plan ~= nil, frame = game.frame, applied = false}
    rec.setStopPoint[#rec.setStopPoint + 1] = entry
    if not (plan or (currentRoute and currentRoute.plan)) then return end
    plan = plan or currentRoute.plan
    entry.applied = true
    if not dist then
      plan.stopSeg, plan.stopDist = math.huge, nil
      return
    end
    plan.stopDist, plan.stopArgs = dist, copyPlain(args)
  end

  function M.driveUsingPath(arg)
    rec.driveUsingPath[#rec.driveUsingPath + 1] = {arg = copyPlain(arg), frame = game.frame}
    if (arg.wpTargetList == nil and arg.path == nil and arg.script == nil) or
      (type(arg.wpTargetList) ~= "table" and type(arg.path) ~= "table" and type(arg.script) ~= "table") or
      (arg.wpSpeeds ~= nil and type(arg.wpSpeeds) ~= "table") or
      (arg.noOfLaps ~= nil and type(arg.noOfLaps) ~= "number") or
      (arg.routeSpeed ~= nil and type(arg.routeSpeed) ~= "number") or
      (arg.routeSpeedMode ~= nil and type(arg.routeSpeedMode) ~= "string") or
      (arg.driveInLane ~= nil and type(arg.driveInLane) ~= "string") or
      (arg.aggression ~= nil and type(arg.aggression) ~= "number")
    then
      rec.driveUsingPath[#rec.driveUsingPath].rejected = true
      return
    end
    if arg.script then error("fake ai: driveUsingPath{script = ...} is not modelled", 2) end
    setState({mode = "manual"})
    noOfLaps = math.max(arg.noOfLaps or 1, 1)
    wpList = arg.wpTargetList
    manualPath = arg.path
    validateInput = buildRoute
    local speedModes = {set = true, limit = true, legal = true, off = true}
    M.routeSpeed = type(arg.routeSpeed) == "number" and arg.routeSpeed or nil
    M.speedMode = speedModes[arg.routeSpeedMode] and arg.routeSpeedMode or nil
    M.driveInLaneFlag = arg.driveInLane == "on" and "on" or "off"
    stateChanged()
  end

  function M.reset()
    M.manualTargetName = nil
    if M.mode ~= "disabled" then
      driveCar(0, 0, 0, 0)
      setMode()
    end
    stateChanged()
  end

  function M.onDeserialized(v)
    setState(v)
    stateChanged()
  end

  -- Test-side view of the module's locals (not part of the game's API).
  game.aiInternal = {
    route = function() return currentRoute end,
    savedGearboxMode = function() return restoreGearboxMode end,
    lastCommand = lastCommand,
  }
  return M
end

return FA
