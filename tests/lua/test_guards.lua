-- Safety guards of the 0.3.0 hotfix, GE and car side together: the route
-- re-sent after a map rebuild (onVehicleMapmgrUpdate), the stall guard
-- (no AI input -> reroute request -> stop "ai_stalled"), the hand-over of
-- a stop the AI does not drive, the reverse guard and the crash guard.
-- The real fearless_main and fearless_vdrive run in the fake game; the fake
-- AI drops its route on a map rebuild like ai.lua (W.rebuildMap) and writes
-- nothing without a map (game.aiNoMap).
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")

local ROUTE = {"a", "b", "c"}
local FRAME = W.FRAME_DT

-- Helpers ------------------------------------------------------------------

local function main(game) return rawget(game.genv, "fearless_main") end
local function vdrive(game) return rawget(game.venv, "fearless_vdrive") end
local function state(game) return main(game).getState().state end
local function carRun(game) return vdrive(game).onSerialize("save").run end

local function newGame(setup)
  local game = W.gameLikeGE()
  game.veh.pos = {0, -20, 0}
  game.sent, game.msgs, game.events = {}, {}, {}
  local orig = game.gveh.queueLuaCommand
  game.gveh.queueLuaCommand = function(self, code)
    game.sent[#game.sent + 1] = {frame = game.frame, code = code}
    return orig(self, code)
  end
  W.setGpsRoute(game, ROUTE)
  game.genv.core_groundMarkers.routePlanner.path[1].distToTarget = 500
  if setup then setup(game) end
  local M = E.loadExtension(game.genv, E.GE_DIR, "fearless_main")
  rawget(game.genv, "fearless_main").setDriver("game", true) -- v0.2 tests: the game AI drives
  local onMsg = M.onVehicleMessage
  M.onVehicleMessage = function(m)
    if type(m) == "table" and m.kind ~= "sample" then
      local copy = {}
      for k, v in pairs(m) do copy[k] = v end
      copy._frame = game.frame
      game.msgs[#game.msgs + 1] = copy
    end
    return onMsg(m)
  end
  local L = rawget(game.genv, "fearless_log")
  local ev = L.event
  L.event = function(name, rec)
    game.events[#game.events + 1] = {name = name, rec = rec}
    return ev(name, rec)
  end
  S.steps(game, 3)
  return game
end

local function trail(game)
  local out = {}
  for _, m in ipairs(game.msgs) do
    out[#out + 1] = tostring(m.kind) .. "(" .. tostring(m.reason) .. ")@" .. tostring(m._frame)
  end
  return "car messages: " .. table.concat(out, " ") .. " | screen: " .. table.concat(game.screen, " / ")
end

local function msgs(game, kind)
  local out = {}
  for _, m in ipairs(game.msgs) do if m.kind == kind then out[#out + 1] = m end end
  return out
end

local function sent(game, name, from)
  local out = {}
  for i = from or 1, #game.sent do
    if game.sent[i].code:find("fearless_vdrive." .. name .. "(", 1, true) then out[#out + 1] = game.sent[i] end
  end
  return out
end

local function events(game, name)
  local out = {}
  for _, e in ipairs(game.events) do if e.name == name then out[#out + 1] = e.rec end end
  return out
end

local function screenHas(game, key)
  for _, s in ipairs(game.screen) do if tostring(s):find(key, 1, true) then return true end end
  return false
end

local function setVel(game, v)
  game.veh.vel = {0, v, 0}
  game.electrics.values.wheelspeed = v
  game.electrics.values.airspeed = math.abs(v)
end

local function stepUntil(game, cond, maxFrames, onFrame)
  for i = 1, maxFrames do
    if onFrame then onFrame(game) end
    S.step(game)
    if cond(game) then return i end
  end
  return nil
end

local function startDriving(game)
  setVel(game, 10)
  main(game).toggle()
  local i = stepUntil(game, function(g) return state(g) == "driving" end, 30)
  T.ok(i, "run reaches driving; " .. trail(game))
  S.steps(game, 5)
end

local function stoppingReason(game)
  local l = msgs(game, "stopping")
  return l[#l] and l[#l].reason
end

-- The goal 20 m ahead along the GPS route (within the 30 m goal radius):
-- the AI's route end parks the run (0.4.3 5i).
local function nearGoal(game)
  local p = game.genv.core_groundMarkers.routePlanner.path[1]
  p.pos, p.distToTarget = W.vec3(game.veh.pos), 20
end

-- 1. Map rebuild -> reroute ---------------------------------------------------

T.test("map rebuild: GE re-sends the route, AI writes resume, gearbox saved stays realistic", function()
  local game = newGame()
  startDriving(game)
  T.eq(carRun(game).gearboxSaved, "realistic", "gearbox saved at the start")
  T.eq(game.controller.gearboxMode, "arcade", "the AI drives in arcade")
  local n0, d0 = #game.sent, #game.aiLog.driveUsingPath
  local saved0 = game.aiInternal.savedGearboxMode()
  W.rebuildMap(game)
  S.steps(game, 4)
  T.eq(#sent(game, "reroute", n0 + 1), 1, "one reroute command")
  T.eq(#game.aiLog.driveUsingPath, d0 + 1, "driveUsingPath called again")
  local arg = game.aiLog.driveUsingPath[#game.aiLog.driveUsingPath].arg
  T.eq(arg.aggression, 0.6, "reroute keeps the run's aggression")
  T.eq(arg.avoidCars, "on", "same options as the start")
  T.ok(game.aiInternal.route(), "the AI has a route again")
  local ev = events(game, "map_update")
  T.eq(#ev, 1, "one map_update event")
  T.eq(ev[1].rerouted, true, "map_update: rerouted")
  T.ok(ev[1].nodes > 0, "map_update: node count")
  T.eq(#msgs(game, "rerouted"), 1, "car confirms the reroute")
  local w0 = #game.inputLog
  S.steps(game, 120)
  T.eq(state(game), "driving", "still driving; " .. trail(game))
  T.ok(#game.inputLog > w0, "AI writes resumed")
  T.eq(#msgs(game, "stopping"), 0, "no stop")
  T.eq(#msgs(game, "reroute_request"), 0, "no stall request")
  T.eq(carRun(game).gearboxSaved, "realistic", "gearbox saved unchanged by the reroute")
  T.eq(game.aiInternal.savedGearboxMode(), saved0, "the AI's own saved mode unchanged")
  main(game).toggle()
  S.steps(game, 3)
  T.eq(state(game), "manual", "released")
  T.eq(game.controller.gearboxMode, "realistic", "player's gearbox restored after the reroute")
end)

T.test("map rebuild: updates within 0.5 s are coalesced into one more reroute", function()
  local game = newGame()
  startDriving(game)
  local n0 = #game.sent
  W.rebuildMap(game)
  S.steps(game, 2)
  W.rebuildMap(game)
  S.steps(game, 2)
  W.rebuildMap(game)
  S.steps(game, 2)
  T.eq(#sent(game, "reroute", n0 + 1), 1, "one reroute right away")
  S.steps(game, 30)
  T.eq(#sent(game, "reroute", n0 + 1), 2, "one coalesced reroute after 0.5 s")
  S.steps(game, 60)
  T.eq(#sent(game, "reroute", n0 + 1), 2, "no more reroutes")
  T.eq(state(game), "driving", "still driving; " .. trail(game))
end)

T.test("map rebuild without a GPS route: the rest of the nodes last sent, never the passed ones", function()
  local game = newGame()
  -- Facing node a from the side: the start list begins at a.
  game.veh.pos, game.veh.dir = {10, -20, 0}, {-10 / math.sqrt(500), 20 / math.sqrt(500), 0}
  startDriving(game)
  T.ok(sent(game, "start")[1].code:find(', {"a"', 1, true), "start list begins at a")
  game.veh.pos, game.veh.dir = {0, 30, 0}, {0, 1, 0} -- past node a, node b 20 m ahead
  W.clearGpsRoute(game)
  local n0 = #game.sent
  W.rebuildMap(game)
  S.steps(game, 4)
  local r = sent(game, "reroute", n0 + 1)
  T.eq(#r, 1, "one reroute")
  T.ok(r[1].code:find(', {"b"', 1, true), "starts at node b: " .. r[1].code)
  T.eq(events(game, "map_update")[1].source, "last", "source: last nodes")
  S.steps(game, 60)
  T.eq(state(game), "driving", "still driving; " .. trail(game))
end)

-- Extra map nodes (shared by the GE map and the fake AI) and no target
-- approach nodes, so the run's node list is exactly the GPS waypoints.
local function addNodes(game, list)
  for name, p in pairs(list) do game.mapNodes[name] = {pos = W.vec3(p[1], p[2], 0), radius = 3, links = {}} end
  game.genv.map.findClosestRoad = function() return nil end
end

local function fallbackReroute(game, pos, dir)
  game.veh.pos, game.veh.dir = pos, dir
  local n0, e0 = #game.sent, #events(game, "map_update")
  W.rebuildMap(game)
  S.steps(game, 31) -- past the coalescing window of any earlier reroute
  local ev = events(game, "map_update")
  return sent(game, "reroute", n0 + 1), ev[e0 + 1]
end

T.test("fallback reroute on a winding route: by progress, never a passed node next to the return leg", function()
  local game = newGame(function(g)
    addNodes(g, {w1 = {2, 0}, w2 = {0, 100}, w3 = {10, 100}, w4 = {10, -50}})
    W.setGpsRoute(g, {"w1", "w2", "w3", "w4"})
    g.genv.core_groundMarkers.routePlanner.path[1].distToTarget = 500
  end)
  game.veh.pos = {2, -20, 0}
  startDriving(game)
  -- taxi.lua's first-waypoint pick drops w2: the run's list is w1, w3, w4.
  T.ok(sent(game, "start")[1].code:find('{"w1", "w3", "w4"}', 1, true), "start list: " .. sent(game, "start")[1].code)
  W.clearGpsRoute(game)
  -- On the return leg, 13 m from the passed node w1 and 60 m from w4
  -- (nearest node + heading would pick w1).
  local r, ev = fallbackReroute(game, {10, 10, 0}, {0, -1, 0})
  T.eq(#r, 1, "one reroute")
  T.ok(r[1].code:find('{"w4"}', 1, true), "rest of the route is w4: " .. r[1].code)
  T.eq(ev.source, "last", "fallback source")
  -- Next to the first leg again: progress never goes back.
  r = fallbackReroute(game, {4, 5, 0}, {0, -1, 0})
  T.eq(#r, 1, "second reroute")
  T.ok(r[1].code:find('{"w4"}', 1, true), "still w4, not w2: " .. r[1].code)
end)

T.test("fallback reroute past the last node: no reroute (route end)", function()
  local game = newGame(function(g)
    addNodes(g, {p1 = {0, 0}, p2 = {5, 50}, p3 = {0, 100}})
    W.setGpsRoute(g, {"p1", "p2", "p3"})
    g.genv.core_groundMarkers.routePlanner.path[1].distToTarget = 500
  end)
  startDriving(game)
  W.clearGpsRoute(game)
  local r, ev = fallbackReroute(game, {0, 130, 0}, {0, 1, 0})
  T.eq(#r, 0, "no reroute past the end")
  T.eq(ev.rerouted, false, "map_update: not rerouted")
  -- Before the end, the last node is still sent.
  r = fallbackReroute(game, {0, 80, 0}, {0, 1, 0})
  T.eq(#r, 1, "reroute before the end")
  T.ok(r[1].code:find('{"p3"}', 1, true), "rest is p3: " .. r[1].code)
end)

T.test("map rebuild of another car or while not driving: no reroute", function()
  local game = newGame()
  local n0 = #game.sent
  W.rebuildMap(game)
  game.geQueue[#game.geQueue + 1] = "extensions.hook('onVehicleMapmgrUpdate', " .. W.OTHER_ID .. ")"
  S.steps(game, 4)
  T.eq(#sent(game, "reroute", n0 + 1), 0, "no reroute in manual")
  T.eq(#events(game, "map_update"), 0, "nothing logged outside a run")
end)

-- 2. Stall guard -----------------------------------------------------------------

T.test("stall: no AI input -> one reroute request, then stop ai_stalled after 1.2 s", function()
  local game = newGame()
  startDriving(game)
  local n0, f0 = #game.sent, game.frame
  game.aiNoMap = true
  local i = stepUntil(game, function(g) return #msgs(g, "reroute_request") > 0 end, 60)
  T.ok(i, "reroute request; " .. trail(game))
  local quiet = msgs(game, "reroute_request")[1].quiet
  T.ok(quiet > 0.4 and quiet < 0.45, "requested after 0.4 s of silence: " .. tostring(quiet))
  S.steps(game, 3)
  T.eq(#sent(game, "reroute", n0 + 1), 1, "GE sends the route again")
  T.eq(events(game, "reroute_request")[1].rerouted, true, "logged with rerouted")
  local j = stepUntil(game, function(g) return stoppingReason(g) ~= nil end, 120)
  T.ok(j, "stopping; " .. trail(game))
  T.eq(stoppingReason(game), "ai_stalled", "stop reason")
  local stopFrame = msgs(game, "stopping")[1]._frame
  T.ok((stopFrame - f0) * FRAME > 1.2 and (stopFrame - f0) * FRAME < 1.35, "stop after 1.2 s: "
    .. tostring((stopFrame - f0) * FRAME))
  T.eq(#msgs(game, "reroute_request"), 1, "only one request")
  T.ok(screenHas(game, "Fearless Driver: AI lost its route, stopping"), "notice; " .. trail(game))
  game.aiNoMap = false -- the stop itself is driven (brakes)
  S.steps(game, 60)
  T.eq(state(game), "stopping", "the AI's stop goes on; " .. trail(game))
  T.eq(#msgs(game, "stopped"), 0, "no hand-over while the AI writes")
end)

T.test("stall that persists while stopping -> control back to the player, realistic gearbox", function()
  local game = newGame()
  startDriving(game)
  game.aiNoMap = true
  T.ok(stepUntil(game, function(g) return stoppingReason(g) ~= nil end, 120), "stopping; " .. trail(game))
  local i = stepUntil(game, function(g) return #msgs(g, "stopped") > 0 end, 60)
  T.ok(i, "stopped; " .. trail(game))
  T.ok(i * FRAME > 0.5 and i * FRAME < 0.6, "hand-over after 0.5 s: " .. tostring(i * FRAME))
  T.eq(msgs(game, "stopped")[1].reason, "stop_stalled", "reason")
  S.steps(game, 2)
  T.eq(state(game), "manual", "GE mirror manual")
  T.eq(carRun(game), nil, "car run ended")
  T.eq(rawget(game.venv, "ai").mode, "disabled", "AI disabled")
  T.eq(game.controller.gearboxMode, "realistic", "player's gearbox")
  local st = rawget(game.venv, "input").state
  T.eq(st.throttle.val, 0, "throttle back to the player's value")
  T.eq(st.brake.val, 0, "brake back to the player's value")
  T.ok(screenHas(game, "Fearless Driver: AI not responding - control returned to you"), "notice")
end)

T.test("route end (parking brake on, slow) is not a stall", function()
  local game = newGame()
  startDriving(game)
  setVel(game, 0)
  nearGoal(game)
  -- Route end without onAiRouteDone reaching GE: the car's quiet check asks
  -- GE, which parks it near the goal.
  rawset(game.genv, "onAiRouteDone", function() end)
  W.endAiRoute(game)
  local i = stepUntil(game, function(g) return #msgs(g, "parked") > 0 end, 60)
  T.ok(i, "parked; " .. trail(game))
  T.eq(#msgs(game, "route_end_request"), 1, "one route-end request")
  T.eq(msgs(game, "parked")[1].reason, "route_end", "parked: route_end")
  T.eq(#msgs(game, "reroute_request"), 0, "no reroute request")
  T.eq(#msgs(game, "stopping"), 0, "no stop")
end)

-- 2b. Route end before the goal (0.4.3 5i) -----------------------------------------

local function lastEvent(game, name)
  local l = events(game, name)
  return l[#l] or {}
end

-- One AI route end (the car slow) and the frames after it; returns the
-- number of route_continue events.
local function routeEnd(game, frames)
  setVel(game, 0)
  W.endAiRoute(game)
  S.steps(game, frames or 100) -- beyond GE's 1.5 s window for the same route end
  return #events(game, "route_continue")
end

T.test("route end 2 km before the goal: the next GPS route, the run keeps driving", function()
  local game = newGame()
  game.genv.core_groundMarkers.routePlanner.path[1].distToTarget = 2000
  startDriving(game)
  local n0, d0 = #game.sent, #game.aiLog.driveUsingPath
  T.eq(routeEnd(game, 200), 1, "one route_continue; " .. trail(game))
  T.eq(state(game), "driving", "still driving")
  T.eq(carRun(game).state, "driving", "the car still drives")
  T.eq(#sent(game, "reroute", n0 + 1), 1, "one reroute command")
  T.eq(#sent(game, "routeDone", n0 + 1), 0, "no routeDone")
  T.eq(#game.aiLog.driveUsingPath, d0 + 1, "driveUsingPath called again")
  T.ok(game.aiInternal.route(), "the AI has a route again")
  T.eq(#msgs(game, "parked"), 0, "not parked")
  T.eq(#msgs(game, "route_end_request"), 0, "the AI drove on before the car's own check")
  local ev = lastEvent(game, "route_continue")
  T.ok(ev.dist_to_goal > 2000, "route_continue: distance to the goal " .. tostring(ev.dist_to_goal))
  T.eq(ev.source, "gps", "route_continue: GPS route")
  T.ok(ev.nodes > 0, "route_continue: nodes")
  T.eq(ev.tries, 1, "route_continue: tries")
  T.eq(ev.by, "hook", "route_continue: from onAiRouteDone")
  local rd = lastEvent(game, "route_done")
  T.eq(rd.action, "continue", "route_done: action")
  T.ok(rd.dist_to_goal > 2000, "route_done: distance to the goal")
end)

T.test("route ends without progress: three reroutes, then parked(route_end)", function()
  local game = newGame()
  game.genv.core_groundMarkers.routePlanner.path[1].distToTarget = 2000
  startDriving(game)
  for k = 1, 3 do T.eq(routeEnd(game), k, "route_continue " .. k .. "; " .. trail(game)) end
  T.eq(lastEvent(game, "route_continue").tries, 3, "third try")
  local n0 = #game.sent
  T.eq(routeEnd(game, 30), 3, "no fourth route_continue")
  T.eq(#sent(game, "routeDone", n0 + 1), 1, "routeDone after the tries")
  T.eq(#sent(game, "reroute", n0 + 1), 0, "no fourth reroute")
  local i = stepUntil(game, function(g) return #msgs(g, "parked") > 0 end, 30)
  T.ok(i, "parked; " .. trail(game))
  T.eq(msgs(game, "parked")[1].reason, "route_end", "parked: route_end")
  local rd = lastEvent(game, "route_done")
  T.eq(rd.action, "park", "route_done: park")
  T.eq(rd.why, "no_progress", "route_done: no progress")
end)

T.test("a new route that ends 0.17 s after the reroute is a new route end: rerouted again, the tries still park", function()
  local game = newGame()
  game.genv.core_groundMarkers.routePlanner.path[1].distToTarget = 2000
  startDriving(game)
  for k = 1, 3 do T.eq(routeEnd(game, 10), k, "route_continue " .. k .. " (10 frames apart); " .. trail(game)) end
  T.eq(lastEvent(game, "route_continue").tries, 3, "third try")
  local n0 = #game.sent
  T.eq(routeEnd(game, 30), 3, "no fourth route_continue")
  T.eq(#sent(game, "routeDone", n0 + 1), 1, "routeDone after the tries")
  T.eq(#sent(game, "reroute", n0 + 1), 0, "no fourth reroute")
  local i = stepUntil(game, function(g) return #msgs(g, "parked") > 0 end, 200)
  T.ok(i, "parked; " .. trail(game))
  T.eq(msgs(game, "parked")[1].reason, "route_end", "parked: route_end")
  T.eq(lastEvent(game, "route_done").why, "no_progress", "route_done: no progress")
  T.eq(#events(game, "route_continue"), 3, "the car's own request after the park adds no try")
end)

T.test("route ends with progress toward the goal: the tries start again", function()
  local game = newGame()
  local first = game.genv.core_groundMarkers.routePlanner.path[1]
  first.distToTarget = 2000
  startDriving(game)
  for k = 1, 3 do T.eq(routeEnd(game), k, "route_continue " .. k) end
  first.distToTarget = 1900 -- 100 m closer than at the first try
  T.eq(routeEnd(game), 4, "a fourth route_continue after progress; " .. trail(game))
  T.eq(lastEvent(game, "route_continue").tries, 1, "tries start again")
  T.eq(state(game), "driving", "still driving")
end)

T.test("the car's own route end waits for GE: far from the goal it gets the next route, no park", function()
  local game = newGame()
  game.genv.core_groundMarkers.routePlanner.path[1].distToTarget = 2000
  startDriving(game)
  rawset(game.genv, "onAiRouteDone", function() end) -- only the car's own check reaches GE
  local n0 = #game.sent
  routeEnd(game, 200)
  T.eq(#msgs(game, "route_end_request"), 1, "one route-end request; " .. trail(game))
  T.eq(#sent(game, "reroute", n0 + 1), 1, "GE rerouted")
  T.eq(#msgs(game, "parked"), 0, "not parked")
  T.eq(state(game), "driving", "still driving")
  T.ok(game.aiInternal.route(), "the AI has a route again")
  local ev = lastEvent(game, "route_continue")
  T.eq(ev.by, "car", "route_continue: from the car's request")
  T.eq(lastEvent(game, "route_end_request").action, "continue", "route_end_request: continue")
end)

-- 3. Reverse guard ---------------------------------------------------------------

local function stoppedReason(game)
  local l = msgs(game, "stopped")
  return l[#l] and l[#l].reason
end

local function assertHandedOver(game, what)
  S.steps(game, 2)
  T.eq(state(game), "manual", what .. ": GE mirror manual")
  T.eq(carRun(game), nil, what .. ": car run ended")
  T.eq(rawget(game.venv, "ai").mode, "disabled", what .. ": AI disabled")
  T.eq(game.controller.gearboxMode, "realistic", what .. ": player's gearbox")
  local st = rawget(game.venv, "input").state
  T.eq(st.throttle.val, 0, what .. ": throttle back to the player's value")
  T.eq(st.brake.val, 0, what .. ": brake back to the player's value")
end

T.test("reverse: faster than 4 m/s backwards for 1.5 s -> control back to the player", function()
  local game = newGame()
  startDriving(game)
  game.aiStopKeepsDriving = true -- a stop would not end the AI's reverse
  setVel(game, -5)
  local i = stepUntil(game, function(g) return stoppedReason(g) ~= nil end, 120)
  T.ok(i, "stopped; " .. trail(game))
  T.eq(stoppedReason(game), "reversing", "reason")
  T.eq(#msgs(game, "stopping"), 0, "handed over directly, no stop")
  T.ok(i * FRAME > 1.5 and i * FRAME < 1.6, "after 1.5 s: " .. tostring(i * FRAME))
  assertHandedOver(game, "reverse")
  T.ok(screenHas(game, "Fearless Driver: AI was reversing - control returned to you"), "notice")
end)

T.test("reverse while stopping: an AI stop that keeps reversing -> control back to the player", function()
  local game = newGame()
  startDriving(game)
  game.aiStopKeepsDriving = true
  local bs = rawget(game.venv, "beamstate")
  bs.damage = 0
  S.steps(game, 2)
  bs.damage = 20000
  T.ok(stepUntil(game, function(g) return stoppingReason(g) ~= nil end, 10), "stopping; " .. trail(game))
  T.eq(stoppingReason(game), "crash", "stop reason")
  local w0 = #game.inputLog
  setVel(game, -5) -- the AI's own manoeuvre keeps reversing in stop mode
  local i = stepUntil(game, function(g) return stoppedReason(g) ~= nil end, 120)
  T.ok(i, "stopped; " .. trail(game))
  T.ok(#game.inputLog > w0, "the AI kept writing during the stop")
  T.eq(stoppedReason(game), "reversing", "reason")
  T.ok(i * FRAME > 1.5 and i * FRAME < 1.6, "after 1.5 s: " .. tostring(i * FRAME))
  assertHandedOver(game, "stop backstop")
end)

T.test("reverse: slow or short reversing does not stop", function()
  local game = newGame()
  startDriving(game)
  setVel(game, -3)
  S.steps(game, 240)
  setVel(game, -6)
  S.steps(game, 60)
  setVel(game, 8)
  S.steps(game, 30)
  setVel(game, -6)
  S.steps(game, 60)
  setVel(game, 8)
  S.steps(game, 30)
  T.eq(state(game), "driving", "still driving; " .. trail(game))
  T.eq(#msgs(game, "stopping"), 0, "no stop")
end)

-- 4. Crash guard -----------------------------------------------------------------

T.test("crash: damage up by 15000 within 1 s -> stop crash", function()
  local game = newGame()
  startDriving(game)
  local bs = rawget(game.venv, "beamstate")
  bs.damage = 50
  S.steps(game, 10)
  local step = 0
  local i = stepUntil(game, function(g) return stoppingReason(g) ~= nil end, 60, function()
    step = step + 1
    bs.damage = 50 + step * 400 -- 24000 per second, the speed holds
  end)
  T.ok(i, "stopping; " .. trail(game))
  T.eq(stoppingReason(game), "crash", "reason")
  T.ok(bs.damage - 50 >= 15000 and bs.damage - 50 < 16000, "stops as the window reaches 15000: " .. bs.damage)
  T.ok(screenHas(game, "Fearless Driver: crash detected, stopping"), "notice")
end)

T.test("crash: a light knock (5000 at once, the speed holds) does not stop", function()
  local game = newGame()
  startDriving(game)
  local bs = rawget(game.venv, "beamstate")
  bs.damage = 100
  S.steps(game, 10)
  bs.damage = 5100 -- the customer's glancing knock on a tree (log 22.11.: +4856 in 1 s)
  setVel(game, 7) -- -3 m/s: less than a hard impact
  S.steps(game, 90)
  T.eq(state(game), "driving", "still driving; " .. trail(game))
  T.eq(#msgs(game, "stopping"), 0, "no stop")
end)

T.test("crash: a hard impact (1000+ damage, -9 m/s within 0.3 s) stops", function()
  local game = newGame()
  startDriving(game)
  setVel(game, 15)
  S.steps(game, 10)
  local bs = rawget(game.venv, "beamstate")
  bs.damage = 100
  S.steps(game, 5)
  bs.damage = 1500
  setVel(game, 10)
  S.steps(game, 5)
  T.eq(#msgs(game, "stopping"), 0, "-5 m/s: no stop yet")
  setVel(game, 6)
  T.ok(stepUntil(game, function(g) return stoppingReason(g) ~= nil end, 5), "stopping; " .. trail(game))
  T.eq(stoppingReason(game), "crash", "reason")
end)

T.test("crash: a slow crash to a stop (+8000, 7 -> 0 m/s) stops", function()
  local game = newGame()
  startDriving(game)
  setVel(game, 7)
  S.steps(game, 10)
  local bs = rawget(game.venv, "beamstate")
  bs.damage = 100
  S.steps(game, 5)
  bs.damage = 8100
  setVel(game, 0.3) -- ran into something: the speed loop would keep pushing
  T.ok(stepUntil(game, function(g) return stoppingReason(g) ~= nil end, 5), "stopping; " .. trail(game))
  T.eq(stoppingReason(game), "crash", "reason")
end)

T.test("crash: an old knock and a later hard braking are not an impact", function()
  local game = newGame()
  startDriving(game)
  setVel(game, 15)
  S.steps(game, 10)
  local bs = rawget(game.venv, "beamstate")
  bs.damage = 100
  S.steps(game, 5)
  bs.damage = 1300 -- a knock, the speed holds
  S.steps(game, 40) -- 0.67 s: the knock is older than the impact span
  for i = 1, 20 do -- then 20 m/s^2 of braking without new damage, down to 1 m/s ... and a stop
    setVel(game, math.max(15 - i * 0.7, 0.2))
    S.step(game)
  end
  S.steps(game, 10)
  T.eq(#msgs(game, "stopping"), 0, "no stop; " .. trail(game))
end)

T.test("crash: small damage over time does not stop", function()
  local game = newGame()
  startDriving(game)
  local bs = rawget(game.venv, "beamstate")
  bs.damage = 0
  for _ = 1, 300 do
    bs.damage = bs.damage + 15 -- 900 per second
    S.step(game)
  end
  S.steps(game, 70)
  bs.damage = bs.damage + 900 -- one hard bump below 1000
  S.steps(game, 60)
  T.eq(state(game), "driving", "still driving; " .. trail(game))
  T.eq(#msgs(game, "stopping"), 0, "no stop")
end)

-- 5. Normal driving ---------------------------------------------------------------

T.test("normal driving for 10 s: no guard fires", function()
  local game = newGame()
  startDriving(game)
  rawget(game.venv, "beamstate").damage = 0
  S.steps(game, 600)
  T.eq(state(game), "driving", "still driving; " .. trail(game))
  T.eq(#msgs(game, "stopping"), 0, "no stop")
  T.eq(#msgs(game, "reroute_request"), 0, "no stall request")
  T.eq(#sent(game, "reroute"), 0, "no reroute")
end)
