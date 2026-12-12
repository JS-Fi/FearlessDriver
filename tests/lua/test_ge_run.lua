-- Black-box run tests for the GE extension `fearless_main` (v0.2), written from
-- docs/v0.2-plan.md §2, §5, §5.1, §5.2 (the contract), §6.4 and §8 -- not
-- from the implementation. The real vehicle side (fearless_vdrive +
-- fearless_vinput) runs in the fake game, so every GE command gets the car's
-- real answer. GE -> car commands are captured by wrapping the GE vehicle's
-- queueLuaCommand (game.sent); car -> GE messages by wrapping
-- fearless_main.onVehicleMessage (game.msgs).
-- Not covered here (another suite): log, vehicle switch, mission end,
-- Ctrl+L / Ctrl+R, modScript and the actions file.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local FI = require("fake_input")

local ROUTE = {"a", "b", "c"}
local OWNED = {starting = true, driving = true, stopping = true}

-- Helpers ------------------------------------------------------------------

local function main(game) return rawget(game.genv, "fearless_main") end
local function state(game) return main(game).getState().state end
local function runId(game) return main(game).getState().run_id end

-- Stub GE extensions (rawset keeps the leak tracker quiet).
local function stub(game, name, M) rawset(game.genv, name, M) return M end

-- A fresh game: car 20 m behind node a, facing it (so no route node is
-- behind the car), a GPS route a -> b -> c, fearless_main loaded (which loads
-- the vehicle side itself) and a few frames run. `setup(game)` runs before
-- the extension is loaded (stubs, route changes).
local function newGame(setup)
  local game = W.gameLikeGE()
  game.veh.pos = {0, -20, 0}
  game.sent, game.msgs = {}, {}
  local orig = game.gveh.queueLuaCommand
  game.gveh.queueLuaCommand = function(self, code)
    game.sent[#game.sent + 1] = {frame = game.frame, code = code}
    return orig(self, code)
  end
  W.setGpsRoute(game, ROUTE)
  -- Far from the goal by default (the arrival phase is tested on its own).
  game.genv.core_groundMarkers.routePlanner.path[1].distToTarget = 500
  if setup then setup(game) end
  local M = E.loadExtension(game.genv, E.GE_DIR, "fearless_main")
  rawget(game.genv, "fearless_main").setDriver("game", true) -- v0.2 tests: the game AI drives
  local onMsg = M.onVehicleMessage
  M.onVehicleMessage = function(m)
    if type(m) == "table" then
      local copy = {}
      for k, v in pairs(m) do copy[k] = v end
      copy._geFrame = game.frame
      game.msgs[#game.msgs + 1] = copy
    end
    return onMsg(m)
  end
  S.steps(game, 3)
  T.ok(rawget(game.venv, "fearless_vdrive"), "fearless_main loads the vehicle side on load")
  T.eq(state(game), "manual", "state after load")
  return game
end

-- Kinds of all non-sample car messages, for failure output.
local function trail(game)
  local out = {}
  for _, m in ipairs(game.msgs) do
    if m.kind ~= "sample" then
      out[#out + 1] = tostring(m.kind) .. "(" .. tostring(m.reason or m.run_id) .. ")->" .. tostring(m.state)
    end
  end
  return "car messages: " .. table.concat(out, " ") .. " | screen: " .. table.concat(game.screen, " / ")
end

local function cmdPattern(name) return "fearless_vdrive." .. name .. "(" end

-- Sent commands `name` (optionally only from index `from` of game.sent).
local function sentCmds(game, name, from)
  local out, pat = {}, cmdPattern(name)
  for i = from or 1, #game.sent do
    local s = game.sent[i]
    if s.code:find(pat, 1, true) then out[#out + 1] = s end
  end
  return out
end

-- First string argument of a command (the run id for most commands).
local function firstArg(code, name)
  local i = code:find(cmdPattern(name), 1, true)
  if not i then return nil end
  return code:sub(i):match('^[%w_%.]+%(%s*["\']([^"\']*)["\']')
end

-- Numeric second argument (heartbeat geFrame, setStopPoint dist, ...).
local function numArg(code, name)
  local i = code:find(cmdPattern(name), 1, true)
  if not i then return nil end
  return tonumber(code:sub(i):match('^[%w_%.]+%(%s*["\'][^"\']*["\']%s*,%s*([%-%d%.eE+]+)'))
end

local function sentFor(game, name, id, from)
  local out = {}
  for _, s in ipairs(sentCmds(game, name, from)) do
    if firstArg(s.code, name) == id then out[#out + 1] = s end
  end
  return out
end

local function screenHas(game, key, from)
  for i = from or 1, #game.screen do
    if tostring(game.screen[i]):find(key, 1, true) then return true end
  end
  return false
end

local function stepUntil(game, cond, maxFrames, phases)
  for i = 1, maxFrames do
    S.step(game, phases)
    if cond(game) then return i end
  end
  return nil
end

local function waitState(game, want, maxFrames, what)
  local i = stepUntil(game, function(g) return state(g) == want end, maxFrames)
  T.ok(i, (what or "") .. ": expected state '" .. want .. "' within " .. maxFrames
    .. " frames, got '" .. tostring(state(game)) .. "'; " .. trail(game))
  return i
end

-- Without game.physics the test owns the car speed (GE reads
-- veh:getVelocity(), the car side electrics/speed).
local function setSpeed(game, v)
  game.veh.vel = {0, v, 0}
  game.electrics.values.wheelspeed = v
  game.electrics.values.airspeed = v
end

-- The goal 20 m ahead along the GPS route (within the 30 m goal radius):
-- the AI's route end parks the run (0.4.3 5i; farther away it reroutes).
local function nearGoal(game)
  local p = game.genv.core_groundMarkers.routePlanner.path[1]
  p.pos, p.distToTarget = W.vec3(game.veh.pos), 20
end

-- toggle() from MANUAL/PARKED up to DRIVING; returns the run id.
local function startDriving(game, what)
  local n0 = #game.sent
  main(game).toggle()
  T.eq(#sentCmds(game, "start", n0 + 1), 1, (what or "start") .. ": one start command")
  local id = runId(game)
  T.ok(type(id) == "string" and id ~= "", (what or "start") .. ": run id is a non-empty string")
  waitState(game, "driving", 30, what or "start")
  T.eq(runId(game), id, (what or "start") .. ": run id unchanged by the ack")
  return id
end

local function ownedCommandsFor(game, id, from)
  return #sentFor(game, "release", id, from) + #sentFor(game, "stop", id, from)
    + #sentFor(game, "disable", id, from)
end

-- 1. Start -----------------------------------------------------------------

T.test("toggle with a GPS route -> load + start with route nodes, aggression 0.6, starting then driving", function()
  local game = newGame()
  local n0, s0 = #game.sent, #game.screen
  main(game).toggle()
  T.eq(state(game), "starting", "state right after toggle")
  local id = runId(game)
  T.ok(type(id) == "string" and id ~= "", "run id set at toggle")
  local loads, starts = {}, sentCmds(game, "start", n0 + 1)
  for i = n0 + 1, #game.sent do
    if game.sent[i].code:find('extensions.load("fearless_vdrive")', 1, true)
      or game.sent[i].code:find("extensions.load('fearless_vdrive')", 1, true) then loads[#loads + 1] = i end
  end
  T.eq(#starts, 1, "one start command")
  T.ok(#loads >= 1, "extensions.load(\"fearless_vdrive\") sent before start")
  local startIdx
  for i = n0 + 1, #game.sent do if game.sent[i] == starts[1] then startIdx = i end end
  T.ok(loads[1] < startIdx, "the vehicle part is loaded before start")
  T.ok(starts[1].code:find("if fearless_vdrive then", 1, true), "start is guarded with 'if fearless_vdrive then'")
  T.eq(firstArg(starts[1].code, "start"), id, "start carries the run id of getState()")
  waitState(game, "driving", 30, "after the ack")
  T.eq(runId(game), id, "run id after the ack")
  T.ok(screenHas(game, "AI driving (aggression 0.6)", s0), "notice 'AI driving (aggression 0.6)'; " .. trail(game))
  -- What the car really got.
  local dup = game.aiLog.driveUsingPath[#game.aiLog.driveUsingPath]
  T.ok(dup, "driveUsingPath called in the car; " .. trail(game))
  T.eq(dup.arg.aggression, 0.6, "driveUsingPath aggression")
  local nodes = dup.arg.wpTargetList
  T.ok(type(nodes) == "table" and #nodes >= 3, "node list has route nodes + approach + passing node")
  for i, n in ipairs(nodes) do T.eq(type(n), "string", "node " .. i .. " is a string") end
  -- Interpretation: the last two nodes are the destination's approach and
  -- passing nodes from map.findClosestRoad (fake: "a", "b", in either
  -- order); the nodes before them are route nodes in route order.
  local n = #nodes
  local last = {[nodes[n - 1]] = true, [nodes[n]] = true}
  T.ok(last.a and last.b, "last two nodes are the closest road's nodes a and b, got "
    .. tostring(nodes[n - 1]) .. ", " .. tostring(nodes[n]))
  local routeIdx = {}
  for i, wp in ipairs(ROUTE) do routeIdx[wp] = i end
  local prev = 0
  for i = 1, n - 2 do
    local ri = routeIdx[nodes[i]]
    T.ok(ri, "node " .. i .. " (" .. tostring(nodes[i]) .. ") is a route node")
    T.ok(ri > prev, "route nodes are in route order (node " .. i .. ")")
    prev = ri
  end
  T.ok(n - 2 >= 1, "at least one route node before the destination nodes")
  T.eq(game.venv.ai.getState().mode, "manual", "the car's AI drives the route")
end)

T.test("the destination's closest road on another level (a bridge 6 m up) -> not appended as its approach", function()
  local function nodeList(dz)
    local game = newGame()
    for _, k in ipairs({"a", "b"}) do -- map.findClosestRoad's road (fake: a, b)
      local p = game.mapNodes[k].pos
      game.mapNodes[k].pos = W.vec3(p.x, p.y, p.z + dz)
    end
    startDriving(game)
    local dup = game.aiLog.driveUsingPath[#game.aiLog.driveUsingPath]
    T.ok(dup, "driveUsingPath called in the car; " .. trail(game))
    return dup.arg.wpTargetList
  end
  local level, bridge = nodeList(0), nodeList(6)
  T.ok(type(bridge) == "table" and #bridge >= 1, "a node list")
  T.eq(#bridge, #level - 2, "the approach and passing nodes are left out")
  for i, n in ipairs(bridge) do T.eq(n, level[i], "route node " .. i) end
end)

T.test("every command to the car is guarded and quotes its run id", function()
  local game = newGame()
  local id = startDriving(game)
  S.steps(game, 5)
  main(game).toggle()
  S.steps(game, 3)
  for i, s in ipairs(game.sent) do
    if s.code:find("fearless_vdrive.", 1, true) and not s.code:find("extensions.load", 1, true) then
      T.ok(s.code:find("^%s*if fearless_vdrive then"), "command " .. i .. " guarded: " .. s.code)
    end
  end
  T.ok(#sentFor(game, "heartbeat", id) > 0, "heartbeats carry the quoted run id")
end)

-- 2. Refusals --------------------------------------------------------------

local function assertRefusedInGE(game, n0, s0, key, what)
  T.eq(state(game), "manual", what .. ": state stays manual")
  T.eq(#game.sent, n0, what .. ": nothing is sent to the car")
  T.ok(screenHas(game, key, s0), what .. ": notice contains '" .. key .. "'; " .. trail(game))
  S.steps(game, 10)
  T.eq(#sentCmds(game, "start", n0 + 1), 0, what .. ": no start later either")
  T.eq(#sentCmds(game, "heartbeat", n0 + 1), 0, what .. ": no heartbeats")
end

T.test("toggle without a GPS route -> refused 'GPS destination', no start", function()
  local game = newGame()
  W.clearGpsRoute(game)
  local n0, s0 = #game.sent, #game.screen
  main(game).toggle()
  assertRefusedInGE(game, n0, s0, "GPS destination", "no route")
end)

T.test("toggle during a mission, scenario or taxi ride -> refused 'another system'", function()
  local cases = {
    {"mission", "gameplay_missions_missionManager", {getForegroundMissionId = function() return "m1" end}},
    {"scenario", "scenario_scenarios", {getScenario = function() return {name = "s1"} end}},
    {"taxi", "gameplay_taxi", {isTaxiRideActive = function() return true end}},
  }
  for _, c in ipairs(cases) do
    local game = newGame(function(g) stub(g, c[2], c[3]) end)
    local n0, s0 = #game.sent, #game.screen
    main(game).toggle()
    assertRefusedInGE(game, n0, s0, "another system", c[1])
  end
end)

T.test("mission, scenario and taxi extensions present but inactive -> the start goes ahead", function()
  local game = newGame(function(g)
    stub(g, "gameplay_missions_missionManager", {getForegroundMissionId = function() return nil end})
    stub(g, "scenario_scenarios", {getScenario = function() return nil end})
    stub(g, "gameplay_taxi", {isTaxiRideActive = function() return false end})
  end)
  startDriving(game, "inactive systems")
end)

T.test("toggle without a player vehicle -> refused 'no player vehicle'", function()
  local game = newGame()
  game.playerVeh = nil
  local n0, s0 = #game.sent, #game.screen
  main(game).toggle()
  T.eq(state(game), "manual", "state stays manual")
  T.eq(#game.sent, n0, "nothing is sent")
  T.ok(screenHas(game, "no player vehicle", s0), "notice 'no player vehicle'; " .. trail(game))
end)

T.test("player holds the throttle -> the car refuses input_held, GE manual with 'controls'", function()
  local game = newGame()
  S.inject(game, "throttle", 1, FI.FILTER_PAD)
  S.step(game)
  local n0, s0 = #game.sent, #game.screen
  main(game).toggle()
  T.eq(#sentCmds(game, "start", n0 + 1), 1, "GE sends start (the car decides about inputs)")
  T.eq(state(game), "starting", "state right after toggle")
  waitState(game, "manual", 10, "after refused(input_held)")
  T.ok(screenHas(game, "controls", s0), "notice 'controls'; " .. trail(game))
  T.eq(#game.aiLog.driveUsingPath, 0, "the car's AI is not started")
  local h0 = #game.sent
  S.steps(game, 70)
  T.eq(state(game), "manual", "still manual after the ack window")
  T.eq(#sentCmds(game, "heartbeat", h0 + 1), 0, "no heartbeats after the refusal")
end)

T.test("another AI already drives the car -> the car refuses foreign_ai, GE manual with 'another system'", function()
  local game = newGame()
  game.venv.ai.setMode("traffic")
  S.step(game)
  local n0, s0 = #game.sent, #game.screen
  main(game).toggle()
  T.eq(#sentCmds(game, "start", n0 + 1), 1, "GE sends start")
  waitState(game, "manual", 10, "after refused(foreign_ai)")
  T.ok(screenHas(game, "another system", s0), "notice 'another system'; " .. trail(game))
  T.eq(game.venv.ai.mode, "traffic", "the foreign AI is left alone")
  S.steps(game, 70)
  T.eq(state(game), "manual", "still manual")
end)

T.test("no ack within 1.0 s (frozen car) -> stop(runId, no_ack), manual, 'not responding'", function()
  local game = newGame()
  game.vehicleFrozen = true
  local n0, s0 = #game.sent, #game.screen
  main(game).toggle()
  local id = runId(game)
  T.eq(state(game), "starting", "state right after toggle")
  S.steps(game, 55)
  T.eq(#sentFor(game, "stop", id, n0 + 1), 0, "no stop before ~1.0 s (55 frames)")
  T.eq(state(game), "starting", "still starting after 55 frames")
  local i = stepUntil(game, function(g) return #sentFor(g, "stop", id, n0 + 1) > 0 end, 11)
  T.ok(i, "stop sent by frame 66 (1.0 s of dtReal); " .. trail(game))
  local stop = sentFor(game, "stop", id, n0 + 1)[1]
  T.ok(stop.code:find("no_ack", 1, true), "stop reason no_ack: " .. stop.code)
  T.eq(state(game), "manual", "state manual after no_ack")
  T.ok(screenHas(game, "not responding", s0), "notice 'not responding'; " .. trail(game))
  local hb0 = #sentCmds(game, "heartbeat")
  S.steps(game, 5)
  T.eq(#sentCmds(game, "heartbeat"), hb0, "no heartbeats after no_ack")
  -- The car wakes up: it runs start then stop in order and ends up manual.
  game.vehicleFrozen = false
  S.steps(game, 20)
  T.eq(state(game), "manual", "GE stays manual after the late car messages")
  T.eq(game.venv.ai.getState().mode, "disabled", "the car's AI is off again")
  startDriving(game, "start after no_ack")
end)

-- 3. Race --------------------------------------------------------------------

T.test("throttle pressed after toggle but before the car runs start -> manual, no jam", function()
  local game = newGame()
  local s0 = #game.screen
  main(game).toggle()
  S.inject(game, "throttle", 1, FI.FILTER_PAD) -- before the car's next frame
  waitState(game, "manual", 20, "race")
  S.steps(game, 70)
  T.eq(state(game), "manual", "still manual after the ack window")
  T.ok(screenHas(game, "controls", s0) or screenHas(game, "control returned", s0),
    "notice 'controls' (refused) or 'control returned' (override); " .. trail(game))
  S.inject(game, "throttle", 0, FI.FILTER_PAD)
  S.step(game)
  startDriving(game, "start after the race")
end)

T.test("throttle pressed in the car frame that runs start -> override in starting, manual, no jam", function()
  local game = newGame()
  main(game).toggle()
  S.step(game, {afterInput = function(g) S.inject(g, "throttle", 1, FI.FILTER_PAD) end})
  waitState(game, "manual", 20, "race in starting")
  S.steps(game, 70)
  T.eq(state(game), "manual", "still manual")
  S.inject(game, "throttle", 0, FI.FILTER_PAD)
  S.step(game)
  startDriving(game, "start after the race")
end)

-- 4. GE delay: no reply to override ------------------------------------------

T.test("override from the car -> manual, 'control returned', GE sends no release/stop/disable", function()
  local game = newGame()
  local id = startDriving(game)
  S.steps(game, 5)
  local n0, s0 = #game.sent, #game.screen
  S.step(game, {beforeInput = function(g) S.inject(g, "throttle", 0.5, FI.FILTER_PAD) end})
  waitState(game, "manual", 5, "after override")
  local ov = false
  for _, m in ipairs(game.msgs) do if m.kind == "override" and m.run_id == id then ov = true end end
  T.ok(ov, "the car sent override; " .. trail(game))
  T.ok(screenHas(game, "control returned", s0), "notice 'control returned'; " .. trail(game))
  local h0 = #game.sent
  S.steps(game, 30)
  T.eq(ownedCommandsFor(game, id, n0 + 1), 0, "no release/stop/disable for the overridden run")
  T.eq(#sentCmds(game, "heartbeat", h0 + 1), 0, "no heartbeats after the override")
  T.eq(state(game), "manual", "still manual")
  T.eq(game.venv.input.state.throttle.val, 0.5, "the player's throttle stays in effect")
end)

-- 5. Heartbeat -----------------------------------------------------------------

T.test("heartbeat every frame in starting/driving with a strictly growing geFrame, none in manual/parked", function()
  local game = newGame()
  S.steps(game, 5)
  T.eq(#sentCmds(game, "heartbeat"), 0, "no heartbeats in manual")
  main(game).toggle()
  local id = runId(game)
  local frames = {}
  for _ = 1, 40 do
    S.step(game)
    frames[#frames + 1] = {frame = game.frame, state = state(game)}
  end
  T.eq(state(game), "driving", "driving after 40 frames; " .. trail(game))
  local seenStarting = false
  for _, f in ipairs(frames) do
    local n = 0
    for _, s in ipairs(sentFor(game, "heartbeat", id)) do if s.frame == f.frame then n = n + 1 end end
    if OWNED[f.state] then
      T.eq(n, 1, "heartbeats in frame " .. f.frame .. " (" .. f.state .. ")")
    end
    if f.state == "starting" then seenStarting = true end
  end
  T.ok(seenStarting, "the run was seen in starting for at least one frame")
  local prev = -math.huge
  for i, s in ipairs(sentFor(game, "heartbeat", id)) do
    local g = numArg(s.code, "heartbeat")
    T.ok(g, "heartbeat " .. i .. " has a numeric geFrame: " .. s.code)
    T.ok(g > prev, "geFrame grows strictly (heartbeat " .. i .. ": " .. tostring(g) .. " after " .. tostring(prev) .. ")")
    prev = g
  end
  -- Route end -> parked: no heartbeats there.
  nearGoal(game)
  W.endAiRoute(game)
  waitState(game, "parked", 10, "route end")
  S.step(game)
  local hb0 = #sentCmds(game, "heartbeat")
  S.steps(game, 20)
  T.eq(#sentCmds(game, "heartbeat"), hb0, "no heartbeats in parked")
  T.eq(state(game), "parked", "parked stays")
end)

-- 6. Arrival -----------------------------------------------------------------

T.test("arrival: setStopPoint only below v^2/6 + 50, then every frame; stop -> parked 'arrived'", function()
  local game = newGame()
  local path = game.genv.core_groundMarkers.routePlanner.path
  local id = startDriving(game)
  -- Car 20 m from path[1] (car (0,-20,0), path[1] = node a at the origin).
  local function setDist(d) path[1].distToTarget = d - 20 end
  setSpeed(game, 20) -- threshold 400/6 + 50 = 116.67 m
  setDist(300)
  local n0 = #game.sent
  S.steps(game, 5)
  T.eq(#sentFor(game, "setStopPoint", id, n0 + 1), 0, "no setStopPoint at 300 m")
  setDist(120)
  S.steps(game, 5)
  T.eq(#sentFor(game, "setStopPoint", id, n0 + 1), 0, "no setStopPoint at 120 m (> 116.67)")
  setDist(110)
  local n1 = #game.sent
  S.steps(game, 5)
  local sp = sentFor(game, "setStopPoint", id, n1 + 1)
  T.eq(#sp, 5, "setStopPoint every frame at 110 m (< 116.67)")
  T.near(numArg(sp[1].code, "setStopPoint"), 110, 1e-3, "setStopPoint dist = planner distance + car offset")
  -- Locked on: even when the distance grows again.
  setDist(300)
  local n2 = #game.sent
  S.steps(game, 5)
  sp = sentFor(game, "setStopPoint", id, n2 + 1)
  T.eq(#sp, 5, "arrival phase stays locked: setStopPoint every frame at 300 m")
  T.near(numArg(sp[#sp].code, "setStopPoint"), 300, 1e-3, "setStopPoint dist follows the distance")
  -- Arrive: car at path[1], 6 m to go, slow.
  game.veh.pos = {0, 0, 0}
  path[1].distToTarget = 6
  setSpeed(game, 0.3)
  local s0 = #game.screen
  waitState(game, "stopping", 10, "stop point reached")
  -- Heartbeats continue in stopping (speed kept at 0.3: the car stays there).
  local h0 = #game.sent
  S.steps(game, 3)
  T.eq(state(game), "stopping", "still stopping while rolling")
  T.eq(#sentFor(game, "heartbeat", id, h0 + 1), 3, "a heartbeat every frame in stopping")
  setSpeed(game, 0)
  waitState(game, "parked", 15, "car stopped")
  T.ok(screenHas(game, "arrived", s0), "notice 'arrived'; " .. trail(game))
  T.eq(runId(game), id, "run id kept in parked")
  local n3 = #game.sent
  S.steps(game, 10)
  T.eq(#sentFor(game, "setStopPoint", id, n3 + 1), 0, "no setStopPoint in parked")
end)

-- 6b. The run's own goal: a changed destination or a missing GPS path ---------------

-- fearless_main's logEvent records named `name` (captured from fearless_log.event).
local function captureEvents(game)
  game.events = {}
  local L = rawget(game.genv, "fearless_log")
  local ev = L.event
  L.event = function(name, rec)
    game.events[#game.events + 1] = {name = name, rec = rec}
    return ev(name, rec)
  end
end

local function eventsNamed(game, name)
  local out = {}
  for _, e in ipairs(game.events) do if e.name == name then out[#out + 1] = e end end
  return out
end

T.test("goal: destination changed mid-run -> no arrival, no setStopPoint, goal_changed logged once", function()
  local game = newGame()
  captureEvents(game)
  local id = startDriving(game)
  setSpeed(game, 0)
  -- New GPS destination b (~36 m from the run's goal c), 25 m away by road.
  W.setGpsRoute(game, {"a", "b"})
  game.genv.core_groundMarkers.routePlanner.path[1].distToTarget = 5
  local n0 = #game.sent
  S.steps(game, 20)
  T.eq(#sentFor(game, "setStopPoint", id, n0 + 1), 0, "no setStopPoint toward the new goal")
  T.eq(state(game), "driving", "still driving; " .. trail(game))
  T.eq(#eventsNamed(game, "arrival"), 0, "no arrival")
  T.eq(#eventsNamed(game, "goal_changed"), 1, "goal_changed logged once")
  -- Back to the run's own goal: the distance counts again.
  W.setGpsRoute(game, ROUTE)
  game.genv.core_groundMarkers.routePlanner.path[1].distToTarget = 5
  local n1 = #game.sent
  S.steps(game, 3)
  T.ok(#sentFor(game, "setStopPoint", id, n1 + 1) > 0, "setStopPoint again for the run's goal")
  T.eq(#eventsNamed(game, "goal_changed"), 1, "still one goal_changed")
end)

T.test("goal: GPS path missing before the arrival phase -> no arrival even 5 m from the goal in a straight line", function()
  local game = newGame()
  captureEvents(game)
  local id = startDriving(game)
  setSpeed(game, 0)
  game.veh.pos = {-20, 75, 0} -- 5 m from the goal c
  W.clearGpsRoute(game)
  local n0 = #game.sent
  S.steps(game, 20)
  T.eq(#sentFor(game, "setStopPoint", id, n0 + 1), 0, "no setStopPoint from the straight line")
  T.eq(#eventsNamed(game, "arrival"), 0, "no arrival")
  T.eq(state(game), "driving", "still driving; " .. trail(game))
end)

T.test("goal: GPS path missing during the arrival phase -> straight-line distance to the run's goal", function()
  local game = newGame()
  local path = game.genv.core_groundMarkers.routePlanner.path
  local id = startDriving(game)
  setSpeed(game, 5)
  path[1].distToTarget = 10 -- 30 m to go (< 25/6 + 50)
  local n0 = #game.sent
  S.steps(game, 3)
  T.ok(#sentFor(game, "setStopPoint", id, n0 + 1) > 0, "arrival phase on")
  game.veh.pos = {-20, 74, 0} -- 6 m from the goal c
  W.clearGpsRoute(game)
  local n1 = #game.sent
  S.steps(game, 2)
  local sp = sentFor(game, "setStopPoint", id, n1 + 1)
  T.ok(#sp > 0, "setStopPoint continues without a GPS path")
  T.near(numArg(sp[#sp].code, "setStopPoint"), 6, 1e-3, "straight line to the run's goal")
  setSpeed(game, 0.3)
  waitState(game, "stopping", 10, "stop point reached")
end)

-- 7. Route end -----------------------------------------------------------------

T.test("route end within the goal radius: onAiRouteDone -> routeDone(runId) to the car -> parked", function()
  local game = newGame()
  captureEvents(game)
  local id = startDriving(game)
  S.steps(game, 3)
  local n0 = #game.sent
  nearGoal(game)
  W.endAiRoute(game)
  waitState(game, "parked", 10, "route end")
  T.eq(#sentFor(game, "routeDone", id, n0 + 1), 1, "one routeDone with the run id; " .. trail(game))
  T.eq(#sentFor(game, "reroute", id, n0 + 1), 0, "no reroute near the goal")
  T.eq(runId(game), id, "run id kept")
  local rd = eventsNamed(game, "route_done")
  local rec = rd[#rd] and rd[#rd].rec or {}
  T.eq(rec.action, "park", "route_done: action")
  T.near(rec.dist_to_goal or -1, 20, 1e-6, "route_done: distance to the goal")
  T.eq(#eventsNamed(game, "route_continue"), 0, "no route_continue")
end)

T.test("onAiRouteDone for another vehicle or outside a run is ignored", function()
  local game = newGame()
  local n0 = #game.sent
  E.hook(game.genv, "onAiRouteDone", W.VEH_ID)
  S.step(game)
  T.eq(#sentCmds(game, "routeDone", n0 + 1), 0, "no routeDone in manual")
  local id = startDriving(game)
  local n1 = #game.sent
  E.hook(game.genv, "onAiRouteDone", W.OTHER_ID)
  S.steps(game, 3)
  T.eq(#sentCmds(game, "routeDone", n1 + 1), 0, "no routeDone for another vehicle")
  T.eq(state(game), "driving", "still driving")
  T.eq(runId(game), id, "same run")
end)

-- 8. Button ------------------------------------------------------------------

T.test("button while driving -> release(runId, button), manual at once, 'AI off'", function()
  local game = newGame()
  local id = startDriving(game)
  S.steps(game, 5)
  local n0, s0 = #game.sent, #game.screen
  main(game).toggle()
  T.eq(state(game), "manual", "state manual right after the button")
  local rel = sentFor(game, "release", id, n0 + 1)
  T.eq(#rel, 1, "one release with the run id")
  T.ok(rel[1].code:find("button", 1, true), "release reason button: " .. rel[1].code)
  S.steps(game, 5)
  T.ok(screenHas(game, "AI off", s0), "notice 'AI off'; " .. trail(game))
  T.eq(state(game), "manual", "still manual after the car's released message")
  T.eq(game.venv.ai.getState().mode, "disabled", "the car's AI is off")
  local hb = sentCmds(game, "heartbeat", n0 + 1)
  T.eq(#hb, 0, "no heartbeats after the button")
end)

T.test("button while parked -> a new start with a new run id", function()
  local game = newGame()
  local id1 = startDriving(game)
  nearGoal(game)
  W.endAiRoute(game)
  waitState(game, "parked", 10, "route end")
  S.steps(game, 5)
  local n0 = #game.sent
  main(game).toggle()
  T.eq(state(game), "starting", "parked + button -> starting")
  local starts = sentCmds(game, "start", n0 + 1)
  T.eq(#starts, 1, "one new start")
  T.eq(#sentCmds(game, "release", n0 + 1), 0, "no release from parked")
  local id2 = runId(game)
  T.ok(id2 ~= id1, "new run id (" .. tostring(id1) .. " -> " .. tostring(id2) .. ")")
  T.eq(firstArg(starts[1].code, "start"), id2, "start carries the new run id")
  waitState(game, "driving", 30, "second run")
end)

-- 9. Rapid button sequence ---------------------------------------------------

T.test("rapid on-off-on and two presses in one frame -> driving on the latest run, no jam", function()
  local game = newGame()
  local M = main(game)
  local ids = {}
  M.toggle() ids[#ids + 1] = runId(game)
  S.steps(game, 3)
  M.toggle()
  T.eq(state(game), "manual", "off")
  S.steps(game, 3)
  M.toggle() ids[#ids + 1] = runId(game)
  S.steps(game, 3)
  M.toggle() M.toggle() ids[#ids + 1] = runId(game) -- off and on in the same frame
  T.eq(state(game), "starting", "on again")
  local last = ids[#ids]
  T.ok(ids[1] ~= ids[2] and ids[2] ~= ids[3] and ids[1] ~= ids[3], "every start has its own run id")
  waitState(game, "driving", 40, "latest run")
  S.steps(game, 70)
  T.eq(state(game), "driving", "still driving after the ack window; " .. trail(game))
  T.eq(runId(game), last, "the latest run is the current one")
  local started = {}
  for _, m in ipairs(game.msgs) do if m.kind == "started" then started[#started + 1] = m.run_id end end
  T.eq(started[#started], last, "the car's latest started is the latest run")
  T.eq(#sentFor(game, "stop", last), 0, "no no_ack stop for the latest run")
end)

T.test("messages of an old run do not change the state", function()
  local game = newGame()
  local old = startDriving(game, "first run")
  main(game).toggle()
  S.steps(game, 3)
  local cur = startDriving(game, "second run")
  T.ok(old ~= cur, "two runs")
  local M = main(game)
  for _, kind in ipairs({"stopped", "released", "refused", "override", "parked", "stopping"}) do
    M.onVehicleMessage({kind = kind, run_id = old, veh_id = W.VEH_ID, vframe = 1, state = "manual",
      reason = "button"})
    T.eq(state(game), "driving", "old run's '" .. kind .. "' ignored")
  end
  M.onVehicleMessage({kind = "stopped", run_id = cur, veh_id = W.OTHER_ID, vframe = 1, state = "manual",
    reason = "reset"})
  T.eq(state(game), "driving", "another vehicle's message with our run id ignored")
  T.eq(runId(game), cur, "run id unchanged")
end)

-- 10. Aggression ---------------------------------------------------------------

T.test("level (q103): default 100 % = aggression 0.6, steps of 10 %, limits 30 % and 150 %; the aggression ids change it", function()
  local game = newGame()
  local M = main(game)
  local function lvl() return M.getSettings().level end
  local function agg() return M.getState().aggression end
  T.eq(lvl(), 100, "default")
  T.eq(agg(), 0.6, "aggression 0.6 at 100 %")
  for i, want in ipairs({110, 120, 130, 140, 150, 150}) do
    M.aggressionUp()
    T.eq(lvl(), want, "after up #" .. i)
  end
  T.eq(agg(), 1.0, "150 % = aggression 1.0")
  for i = 1, 12 do M.aggressionDown() end
  T.eq(lvl(), 30, "down to 30 %")
  T.eq(agg(), 0.3, "30 % = aggression 0.3")
  M.levelDown()
  T.eq(lvl(), 30, "held at 30 %")
  for _ = 1, 4 do M.levelUp() end
  T.eq(lvl(), 70, "30 + 4 x 10")
  T.eq(#sentCmds(game, "setAggression"), 0, "no setAggression in manual")
  T.eq(#sentCmds(game, "setLevel"), 0, "no setLevel in manual")
end)

T.test("level (q103): the game AI starts with the level's aggression and follows a change while driving", function()
  local game = newGame()
  local M = main(game)
  M.setLevel(30, true)
  startDriving(game)
  local dup = game.aiLog.driveUsingPath[#game.aiLog.driveUsingPath]
  T.eq(dup.arg.aggression, 0.3, "driveUsingPath gets the level's aggression")
  local id = runId(game)
  local n0, s0 = #game.sent, #game.screen
  M.levelUp() M.levelUp() M.levelUp() -- 60 %
  local sa = sentFor(game, "setAggression", id, n0 + 1)
  T.eq(#sa, 3, "setAggression sent for each change while driving")
  T.eq(numArg(sa[3].code, "setAggression"), 0.43, "setAggression value of 60 %")
  T.ok(screenHas(game, "level 60%", s0), "notice 'level 60%'; " .. trail(game))
  S.steps(game, 2)
  local log = game.aiLog.setAggression or {}
  T.eq(log[#log] and log[#log].value, 0.43, "the car's AI got exactly 0.43")
  T.eq(#sentCmds(game, "setLevel"), 0, "a game AI run gets no setLevel")
end)

-- 11. getState -------------------------------------------------------------------

T.test("getState returns a copy {state, run_id, veh_id, aggression}", function()
  local game = newGame()
  local M = main(game)
  local s = M.getState()
  T.eq(s.state, "manual", "state")
  T.eq(s.aggression, 0.6, "aggression")
  s.state, s.aggression, s.run_id = "driving", 5, "x"
  local again = M.getState()
  T.eq(again.state, "manual", "state not changed through the copy")
  T.eq(again.aggression, 0.6, "aggression not changed through the copy")
  T.eq(again.run_id, nil, "run id not changed through the copy")
  T.eq(M.isRunning(), false, "isRunning false in manual")
  local id = startDriving(game)
  local d = M.getState()
  T.eq(d.run_id, id, "run_id")
  T.eq(d.veh_id, W.VEH_ID, "veh_id of the run's car")
  T.eq(M.isRunning(), true, "isRunning true while driving")
end)
