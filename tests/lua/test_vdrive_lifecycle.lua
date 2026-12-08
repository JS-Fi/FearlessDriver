-- Black-box run lifecycle tests for the vehicle side of v0.2
-- (fearless_vdrive + fearless_vinput), written from docs/v0.2-plan.md
-- §3, §3.1, §5, §5.1 (contract), §6.2, §6.4, §6.5, §7 and §8 -- not from the
-- implementation. Start, refusal and takeover paths are tested elsewhere;
-- here a helper only gets a run into DRIVING.
-- Commands go through the real vehicle queue (game.vehQueue), so they run at
-- the start of the next vehicle frame, and car messages reach the stub GE
-- extension `fearless_main` one frame after they were queued, as in the game.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local FI = require("fake_input")
local json = require("json")

local NODES = '{"a", "b", "c"}'
local OPTS = "{aggression = 0.5}"
local CHANNELS = {"steering", "throttle", "brake", "parkingbrake"}

-- Helpers ------------------------------------------------------------------

-- Registers a stub extension the way E.loadExtension would (rawset keeps
-- the leak tracker quiet; the loaded list drives E.hook).
local function register(env, name, M)
  rawset(env, name, M)
  local loaded = E.loadedNames(env)
  loaded[#loaded + 1] = name
  return M
end

-- A fresh game with the car side loaded and car -> GE messages captured in
-- game.msgs (each tagged with the GE frame it arrived in).
local function newGame(beforeLoad)
  local game = W.gameLikeGE()
  game.msgs = {}
  register(game.genv, "fearless_main", {onVehicleMessage = function(m)
    if type(m) == "string" then m = json.decode(m) end
    assert(type(m) == "table", "vehicle message is not a table: " .. tostring(m))
    m._geFrame = game.frame
    game.msgs[#game.msgs + 1] = m
  end})
  if beforeLoad then beforeLoad(game) end
  E.loadExtension(game.venv, E.VEHICLE_DIR, "fearless_vdrive")
  return game
end

local function cmd(game, fmt, ...)
  game.vehQueue[#game.vehQueue + 1] = string.format(fmt, ...)
end

local function hb(game, runId)
  cmd(game, "fearless_vdrive.heartbeat(%q, %d)", runId, game.frame + 1)
end

local function stopPoint(game, runId, dist)
  cmd(game, "fearless_vdrive.setStopPoint(%q, %s)", runId, tostring(dist))
end

-- Messages of `kind` (optionally of one run), in arrival order.
local function msgs(game, kind, runId)
  local out = {}
  for _, m in ipairs(game.msgs) do
    if m.kind == kind and (runId == nil or m.run_id == runId) then out[#out + 1] = m end
  end
  return out
end

local function lastMsg(game, kind, runId)
  local l = msgs(game, kind, runId)
  return l[#l]
end

-- Kinds of all non-sample messages, for failure output.
local function trail(game)
  local out = {}
  for _, m in ipairs(game.msgs) do
    if m.kind ~= "sample" then
      out[#out + 1] = tostring(m.kind) .. "(" .. tostring(m.reason or m.run_id) .. ")->" .. tostring(m.state)
    end
  end
  return table.concat(out, " ")
end

-- State from the latest message (samples carry it too).
local function lastState(game)
  local m = game.msgs[#game.msgs]
  return m and m.state
end

-- onFrame(game) runs before each frame; returns the 1-based frame index at
-- which cond became true, or nil.
local function stepUntil(game, cond, maxFrames, onFrame)
  for i = 1, maxFrames do
    if onFrame then onFrame(game) end
    S.step(game)
    if cond(game) then return i end
  end
  return nil
end

-- Steps until a new `kind` message (of `runId` if given) arrives.
local function waitMsg(game, kind, maxFrames, onFrame, runId)
  local n0 = #msgs(game, kind, runId)
  local i = stepUntil(game, function(g) return #msgs(g, kind, runId) > n0 end, maxFrames, onFrame)
  T.ok(i, "no '" .. kind .. "' message within " .. maxFrames .. " frames; messages: " .. trail(game))
  return lastMsg(game, kind, runId), i
end

local function beats(runId, extra)
  return function(g)
    hb(g, runId)
    if extra then extra(g) end
  end
end

-- n frames with a heartbeat (and `extra`) before each.
local function drive(game, n, runId, extra)
  for _ = 1, n do
    hb(game, runId)
    if extra then extra(game) end
    S.step(game)
  end
end

-- Without game.physics the test owns the car speed; every speed source the
-- car side might read is set.
local function setSpeed(game, v)
  game.veh.vel = {0, v, 0}
  game.electrics.values.wheelspeed = v
  game.electrics.values.airspeed = v
end

local function startDriving(game, runId)
  runId = runId or "r1"
  cmd(game, "fearless_vdrive.start(%q, %s, %s)", runId, NODES, OPTS)
  local started = waitMsg(game, "started", 30, beats(runId), runId)
  T.eq(started.state, "driving", "started: state")
  drive(game, 2, runId)
  return started
end

-- DRIVING -> STOPPING("arrived") -> PARKED("stopped").
local function arrive(game, runId)
  setSpeed(game, 0.3)
  local stopping = waitMsg(game, "stopping", 10, beats(runId, function(g) stopPoint(g, runId, 6) end), runId)
  setSpeed(game, 0)
  local parked = waitMsg(game, "parked", 10, beats(runId), runId)
  return stopping, parked
end

-- A game whose run r1 is PARKED after arriving (and settled for 10 frames,
-- no heartbeats: GE sends none in PARKED).
local function parkedGame()
  local game = newGame()
  startDriving(game, "r1")
  drive(game, 5, "r1")
  arrive(game, "r1")
  S.steps(game, 10)
  return game
end

local function countWhere(list, pred)
  local n = 0
  for _, e in ipairs(list) do if pred(e) then n = n + 1 end end
  return n
end

-- Inputs written by the mod itself (not the AI, not the injected player).
local function ownWritesAfter(game, frame)
  return countWhere(game.inputLog, function(e) return e.frame > frame and e.source ~= "ai" and not e.foreign end)
end

local function aiWritesAfter(game, frame)
  return countWhere(game.inputLog, function(e) return e.frame > frame and e.source == "ai" end)
end

local function setModeCalls(game, mode, fromIndex)
  local n = 0
  for i = fromIndex or 1, #game.aiLog.setMode do
    if game.aiLog.setMode[i].mode == mode then n = n + 1 end
  end
  return n
end

local function lastGearbox(game)
  local c = game.gearboxCalls[#game.gearboxCalls]
  return c and c.mode
end

-- A channel is in the player's hands: not the AI's source or filter, and
-- (when given) the expected filter and value.
local function assertPlayerChannel(game, ch, filter, val, what)
  local st = game.venv.input.state[ch]
  T.ok(st.source ~= "ai", what .. ": " .. ch .. " source still 'ai'")
  T.ok(st.filter ~= "FILTER_AI", what .. ": " .. ch .. " filter still FILTER_AI")
  if filter ~= nil then T.eq(st.filter, filter, what .. ": " .. ch .. " filter") end
  if val ~= nil then T.near(st.val, val, 1e-9, what .. ": " .. ch .. " value") end
end

local function setGearboxMode(game, mode)
  game.controller.gearboxMode = mode
  game.electrics.values.gearboxMode = mode
end

-- 1. Arrival ---------------------------------------------------------------

T.test("arrival: setStopPoint each frame, stop only when near and slow, PARKED with brake, gearbox and player channels", function()
  local game = newGame()
  setGearboxMode(game, "sequential")
  -- The player used the keyboard throttle before the run: its metadata
  -- (filter KBD) must survive into PARKED (§6.2 item 3).
  S.inject(game, "throttle", 0.5, FI.FILTER_KBD)
  S.step(game)
  S.inject(game, "throttle", 0, FI.FILTER_KBD)
  S.steps(game, 30)
  local started = startDriving(game, "r1")
  T.eq(started.gearbox_saved, "sequential", "started.gearbox_saved")

  setSpeed(game, 5)
  local sp0 = #game.aiLog.setStopPoint
  drive(game, 10, "r1", function(g) stopPoint(g, "r1", 30) end)
  local calls = 0
  for i = sp0 + 1, #game.aiLog.setStopPoint do
    local e = game.aiLog.setStopPoint[i]
    calls = calls + 1
    T.eq(e.plan, false, "ai.setStopPoint plan argument is nil")
    T.eq(e.dist, 30, "ai.setStopPoint distance")
  end
  T.eq(calls, 10, "ai.setStopPoint once per setStopPoint command")
  T.eq(#msgs(game, "stopping"), 0, "far away: no stop")

  drive(game, 10, "r1", function(g) stopPoint(g, "r1", 6) end)
  T.eq(#msgs(game, "stopping"), 0, "near but 5 m/s: no stop")
  T.eq(game.venv.ai.mode, "manual", "AI still driving the route")

  setSpeed(game, 0.3)
  local stopping = waitMsg(game, "stopping", 10, beats("r1", function(g) stopPoint(g, "r1", 6) end), "r1")
  T.eq(stopping.reason, "arrived", "stopping.reason")
  T.eq(stopping.state, "stopping", "stopping.state")
  T.eq(stopping.veh_id, W.VEH_ID, "stopping.veh_id")
  T.eq(type(stopping.vframe), "number", "stopping.vframe")
  T.eq(game.venv.ai.mode, "stop", "AI in stop mode")
  local stopIndex = #game.aiLog.setMode
  T.eq(game.aiLog.setMode[stopIndex].mode, "stop", "last setMode call is stop")

  drive(game, 5, "r1")
  T.eq(#msgs(game, "parked"), 0, "still rolling at 0.3 m/s: not parked yet")
  T.eq(lastState(game), "stopping", "state while braking")

  setSpeed(game, 0)
  local parked = waitMsg(game, "parked", 10, beats("r1"), "r1")
  local parkedFrame = game.frame
  T.eq(parked.reason, "stopped", "parked.reason")
  T.eq(parked.state, "parked", "parked.state")
  S.steps(game, 10)
  T.eq(game.venv.ai.mode, "disabled", "AI disabled itself")
  T.eq(setModeCalls(game, "disabled", stopIndex + 1), 0, "no disable after the AI stopped itself (§5)")
  local pb = game.venv.input.state.parkingbrake
  T.eq(pb.val, 1, "parking brake held")
  T.eq(pb.source, "fearless", "parking brake source")
  T.near(game.electrics.values.parkingbrake_input, 1, 1e-6, "parking brake in electrics")
  T.eq(lastGearbox(game), "sequential", "gearbox restored to the saved mode")
  T.eq(game.controller.gearboxMode, "sequential", "controller gearbox mode")
  assertPlayerChannel(game, "throttle", FI.FILTER_KBD, 0, "parked")
  assertPlayerChannel(game, "brake", FI.FILTER_PAD, 0, "parked (no record -> PAD)")
  assertPlayerChannel(game, "steering", FI.FILTER_PAD, 0, "parked (no record -> PAD)")
  T.eq(aiWritesAfter(game, parkedFrame), 0, "no AI writes in PARKED")
end)

T.test("arrival: a stale stop distance (> 0.5 s old) does not stop the car", function()
  local game = newGame()
  startDriving(game, "r1")
  setSpeed(game, 5)
  drive(game, 3, "r1", function(g) stopPoint(g, "r1", 6) end)
  drive(game, 36, "r1")     -- 0.6 s without a new distance
  setSpeed(game, 0.3)
  drive(game, 40, "r1")
  T.eq(#msgs(game, "stopping"), 0, "no stop from a stale distance: " .. trail(game))
  T.eq(game.venv.ai.mode, "manual", "AI still driving")
  -- Positive control: a fresh distance stops it.
  local stopping = waitMsg(game, "stopping", 10, beats("r1", function(g) stopPoint(g, "r1", 6) end), "r1")
  T.eq(stopping.reason, "arrived", "fresh distance stops")
end)

-- 2. PARKED rules ----------------------------------------------------------

T.test("parked: throttle releases the parking brake -> MANUAL", function()
  local game = parkedGame()
  S.inject(game, "throttle", 0.3, FI.FILTER_KBD)
  local rel = waitMsg(game, "released", 5, nil, "r1")
  T.eq(rel.reason, "throttle", "released.reason")
  T.eq(rel.state, "manual", "released.state")
  S.steps(game, 15)
  local st = game.venv.input.state
  T.eq(st.parkingbrake.val, 0, "parking brake released")
  T.near(game.electrics.values.parkingbrake_input, 0, 1e-6, "parking brake 0 in electrics")
  T.eq(st.throttle.val, 0.3, "player's throttle in effect")
end)

T.test("parked: parking-brake toggle releases and is not forwarded", function()
  local game = parkedGame()
  S.injectCall(game, "toggleEvent", "parkingbrake")
  local rel = waitMsg(game, "released", 5, nil, "r1")
  T.eq(rel.reason, "parkingbrake_toggle", "released.reason")
  T.eq(rel.state, "manual", "released.state")
  T.eq(game.venv.input.state.parkingbrake.val, 0, "brake 0 right after")
  S.steps(game, 20)
  T.eq(game.venv.input.state.parkingbrake.val, 0, "brake still 0 (toggle not forwarded)")
  T.near(game.electrics.values.parkingbrake_input, 0, 1e-6, "parking brake 0 in electrics")
end)

T.test("parked: analog handbrake above the threshold -> player's value, MANUAL", function()
  local game = parkedGame()
  S.inject(game, "parkingbrake", 0.7, FI.FILTER_PAD)
  local rel = waitMsg(game, "released", 5, nil, "r1")
  T.eq(rel.reason, "parkingbrake_analog", "released.reason")
  T.eq(rel.state, "manual", "released.state")
  S.steps(game, 5)
  T.eq(game.venv.input.state.parkingbrake.val, 0.7, "player's handbrake value")
end)

T.test("parked: the game's crash brake does not release the run (q99)", function()
  local game = parkedGame()
  game.electrics.values.postCrashBrakeTriggered = 1
  game.venv.input.event("parkingbrake", 1, FI.FILTER_KBD)
  S.steps(game, 5)
  T.eq(#msgs(game, "released"), 0, "no release: " .. trail(game))
  T.eq(lastState(game), "parked", "still parked")
end)

T.test("parked: steering or brake alone keep the brake, but take effect", function()
  local game = parkedGame()
  S.inject(game, "steering", 0.5, FI.FILTER_KBD)
  S.steps(game, 10)
  S.inject(game, "brake", 0.6, FI.FILTER_KBD)
  S.steps(game, 10)
  local st = game.venv.input.state
  T.eq(#msgs(game, "released"), 0, "no release: " .. trail(game))
  T.eq(lastState(game), "parked", "still parked")
  T.eq(st.parkingbrake.val, 1, "parking brake still 1")
  T.eq(st.steering.val, 0.5, "player's steering forwarded")
  T.eq(st.brake.val, 0.6, "player's brake forwarded")
  T.ok(game.electrics.values.steering_input > 0.1, "steering reaches electrics")
  T.ok(game.electrics.values.brake_input > 0.1, "brake reaches electrics")
end)

T.test("parked: a sub-threshold local parkingbrake event (0) is ignored", function()
  local game = parkedGame()
  S.inject(game, "parkingbrake", 0, FI.FILTER_KBD)
  T.eq(game.venv.input.state.parkingbrake.val, 1, "brake kept right after the event")
  S.steps(game, 10)
  T.eq(game.venv.input.state.parkingbrake.val, 1, "brake kept")
  T.near(game.electrics.values.parkingbrake_input, 1, 1e-6, "brake kept in electrics")
  T.eq(#msgs(game, "released"), 0, "no release")
  T.eq(lastState(game), "parked", "still parked")
end)

T.test("parked: start -> a new STARTING run", function()
  local game = parkedGame()
  local dup = #game.aiLog.driveUsingPath
  cmd(game, "fearless_vdrive.start(%q, %s, %s)", "r2", NODES, OPTS)
  local started = waitMsg(game, "started", 30, beats("r2"), "r2")
  T.eq(started.state, "driving", "r2 driving")
  T.eq(#game.aiLog.driveUsingPath, dup + 1, "driveUsingPath called again")
  T.eq(#msgs(game, "refused"), 0, "not refused: " .. trail(game))
end)

-- PARKED with lastInputs.local.parkingbrake stale at 1: the game's spawn
-- write (input.event with no source) and the player's toggle release
-- (input.toggleEvent: input.state only) before the run.
local function staleParkedGame()
  local game = newGame()
  local input = game.venv.input
  input.event("parkingbrake", 1, FI.FILTER_DIRECT)
  S.step(game)
  S.injectCall(game, "toggleEvent", "parkingbrake")
  S.step(game)
  T.eq(input.state.parkingbrake.val, 0, "parking brake released by the toggle")
  startDriving(game, "r1")
  drive(game, 5, "r1")
  arrive(game, "r1")
  T.eq(lastState(game), "parked", "parked: " .. trail(game))
  T.eq(input.lastInputs["local"].parkingbrake, 1, "lastInputs.local.parkingbrake stale at 1")
  return game
end

T.test("parked: a stale lastInputs parking brake (1) does not release the car", function()
  local game = staleParkedGame()
  S.steps(game, 20)
  T.eq(#msgs(game, "released"), 0, "no release: " .. trail(game))
  T.eq(#msgs(game, "stopped"), 0, "not stopped")
  T.eq(lastState(game), "parked", "still parked")
  T.eq(game.venv.input.state.parkingbrake.val, 1, "Fearless Driver's parking brake holds")
end)

T.test("parked: a real change seen only in lastInputs still releases (throttle, analog handbrake)", function()
  local game = staleParkedGame()
  S.steps(game, 5)
  S.step(game, {beforeInput = function(g) g.origInputEvent("throttle", 0.3, FI.FILTER_KBD) end})
  local rel = waitMsg(game, "released", 5, nil, "r1")
  T.eq(rel and rel.reason, "throttle", "throttle via lastInputs: released.reason")
  S.steps(game, 5)
  T.eq(game.venv.input.state.parkingbrake.val, 0, "parking brake released")

  local game2 = staleParkedGame()
  S.steps(game2, 5)
  S.step(game2, {beforeInput = function(g) g.origInputEvent("parkingbrake", 0.7, FI.FILTER_PAD) end})
  local rel2 = waitMsg(game2, "released", 5, nil, "r1")
  T.eq(rel2 and rel2.reason, "parkingbrake_analog", "handbrake via lastInputs: released.reason")
  S.steps(game2, 5)
  T.eq(game2.venv.input.state.parkingbrake.val, 0.7, "player's handbrake value")
end)

T.test("parked: a lastInputs change made just before the run enters PARKED releases on the next poll", function()
  local game = newGame()
  startDriving(game, "r1")
  drive(game, 5, "r1")
  -- After the last poll, before the frame whose routeDone command parks the car.
  game.origInputEvent("parkingbrake", 0.7, FI.FILTER_PAD)
  cmd(game, "fearless_vdrive.routeDone(%q)", "r1")
  local rel = waitMsg(game, "released", 5, nil, "r1")
  T.eq(#msgs(game, "parked", "r1"), 1, "parked first: " .. trail(game))
  T.eq(rel and rel.reason, "parkingbrake_analog", "released.reason")
  S.steps(game, 5)
  T.eq(game.venv.input.state.parkingbrake.val, 0.7, "player's handbrake value")
end)

-- 3. Route end ---------------------------------------------------------------

T.test("route end with routeDone -> parked(route_end): AI disabled, gearbox restored, brake 1", function()
  local game = newGame()
  startDriving(game, "r1")
  drive(game, 5, "r1")
  W.endAiRoute(game)
  local i = stepUntil(game, function(g) return #g.aiLog.routeDone > 0 end, 5, beats("r1"))
  T.ok(i, "the fake AI reached its route end")
  cmd(game, "fearless_vdrive.routeDone(%q)", "r1")
  local parked, n = waitMsg(game, "parked", 10, beats("r1"), "r1")
  T.ok(n <= 5, "parked by routeDone, not by the 0.5 s fallback (" .. n .. " frames)")
  T.eq(parked.reason, "route_end", "parked.reason")
  T.eq(parked.state, "parked", "parked.state")
  S.steps(game, 10)
  T.eq(game.venv.ai.mode, "disabled", "AI disabled")
  T.eq(game.venv.ai.isDriving(), false, "AI not driving")
  T.eq(lastGearbox(game), "realistic", "gearbox restored")
  T.eq(game.controller.gearboxMode, "realistic", "controller gearbox mode")
  local pb = game.venv.input.state.parkingbrake
  T.eq(pb.val, 1, "parking brake 1")
  T.eq(pb.source, "fearless", "parking brake source")
  T.near(game.electrics.values.parkingbrake_input, 1, 1e-6, "parking brake in electrics")
  for _, ch in ipairs({"steering", "throttle", "brake"}) do assertPlayerChannel(game, ch, nil, nil, "route end") end
end)

T.test("route end fallback: AI silent 0.5 s -> asks GE; no answer in 2 s, stopped -> parked(route_end)", function()
  local game = newGame()
  startDriving(game, "r1")
  drive(game, 5, "r1")
  W.endAiRoute(game)
  local req, k = waitMsg(game, "route_end_request", 60, beats("r1"), "r1")
  T.ok(k >= 25 and k <= 45, "asks after ~0.5 s of silence (" .. k .. " frames)")
  T.ok(req.quiet > 0.5, "request: quiet time")
  local parked, n = waitMsg(game, "parked", 200, beats("r1"), "r1")
  T.ok(n >= 115, "holds ~2 s for GE's answer (" .. n .. " frames)")
  T.ok(n <= 135, "parks within ~2 s of the request (" .. n .. " frames)")
  T.eq(#msgs(game, "route_end_request", "r1"), 1, "one request")
  T.eq(parked.reason, "route_end", "parked.reason")
  S.steps(game, 5)
  T.eq(game.venv.ai.mode, "disabled", "AI disabled")
  T.eq(lastGearbox(game), "realistic", "gearbox restored")
  T.eq(game.venv.input.state.parkingbrake.val, 1, "parking brake 1")
end)

T.test("route end: GE's reroute while the car holds -> AI writes again, no park", function()
  local game = newGame()
  startDriving(game, "r1")
  drive(game, 5, "r1")
  W.endAiRoute(game)
  waitMsg(game, "route_end_request", 60, beats("r1"), "r1")
  drive(game, 30, "r1")
  cmd(game, "fearless_vdrive.reroute(%q, {'a', 'b', 'c'})", "r1")
  waitMsg(game, "rerouted", 5, beats("r1"), "r1")
  drive(game, 200, "r1")
  T.eq(#msgs(game, "parked", "r1"), 0, "not parked: " .. trail(game))
  T.eq(lastState(game), "driving", "still driving")
  T.ok(game.venv.ai.isDriving(), "the AI drives")
end)

-- 4. Watchdog ------------------------------------------------------------------

T.test("watchdog: no heartbeat for 0.5 s in DRIVING -> stopping(watchdog)", function()
  local game = newGame()
  startDriving(game, "r1")
  drive(game, 5, "r1")
  local mark = #game.aiLog.setMode
  local stopping, n = waitMsg(game, "stopping", 60, nil, "r1")
  T.eq(stopping.reason, "watchdog", "stopping.reason")
  T.ok(n >= 25 and n <= 40, "after ~0.5 s (" .. n .. " frames)")
  T.eq(setModeCalls(game, "stop", mark + 1), 1, "ai.setMode('stop') once")
end)

T.test("watchdog: pause (dtSim 0) for 2 s does not trigger it", function()
  local game = newGame()
  startDriving(game, "r1")
  drive(game, 5, "r1")
  game.vehDtScale = 0
  S.steps(game, 120)
  game.vehDtScale = 1
  drive(game, 20, "r1")
  T.eq(#msgs(game, "stopping"), 0, "no stop: " .. trail(game))
  T.eq(lastState(game), "driving", "still driving")
  T.eq(game.venv.ai.mode, "manual", "AI still driving")
end)

T.test("watchdog: slow motion (0.25) triggers after ~0.5 s real time", function()
  local game = newGame()
  startDriving(game, "r1")
  drive(game, 5, "r1")
  game.vehDtScale = 0.25
  local stopping, n = waitMsg(game, "stopping", 150, nil, "r1")
  T.eq(stopping.reason, "watchdog", "stopping.reason")
  T.ok(n >= 25 and n <= 40, "after ~0.5 s real time, not 0.5 s sim time (" .. n .. " frames)")
end)

T.test("watchdog: late heartbeats after it fired do not restart driving", function()
  local game = newGame()
  startDriving(game, "r1")
  setSpeed(game, 3)
  drive(game, 5, "r1")
  local stopping = waitMsg(game, "stopping", 60, nil, "r1")
  T.eq(stopping.reason, "watchdog", "watchdog fired")
  local dup, nStarted = #game.aiLog.driveUsingPath, #msgs(game, "started")
  drive(game, 20, "r1")
  T.eq(lastState(game), "stopping", "STOPPING locked despite heartbeats")
  T.eq(game.venv.ai.mode, "stop", "AI still stopping")
  setSpeed(game, 0)
  local parked = waitMsg(game, "parked", 10, beats("r1"), "r1")
  T.eq(parked.reason, "stopped", "parked.reason")
  drive(game, 20, "r1")
  T.eq(#game.aiLog.driveUsingPath, dup, "no new driveUsingPath")
  T.eq(#msgs(game, "started"), nStarted, "no new started")
  T.eq(lastState(game), "parked", "ends PARKED")
  T.eq(game.venv.ai.mode, "disabled", "AI off")
end)

-- 5. Fast button sequence ---------------------------------------------------

T.test("fast sequence: start r1, release r1, start r2 -> r2 drives; r1 commands are ignored", function()
  local game = newGame()
  cmd(game, "fearless_vdrive.start(%q, %s, %s)", "r1", NODES, OPTS)
  hb(game, "r1")
  S.step(game)
  cmd(game, "fearless_vdrive.release(%q, %q)", "r1", "button")
  S.step(game)
  cmd(game, "fearless_vdrive.start(%q, %s, %s)", "r2", NODES, OPTS)
  local started = waitMsg(game, "started", 30, beats("r2"), "r2")
  T.eq(started.state, "driving", "r2 driving")
  drive(game, 3, "r2")
  local aggrBefore = #(game.aiLog.setAggression or {})
  local mark = #game.aiLog.setMode
  hb(game, "r1")
  cmd(game, "fearless_vdrive.stop(%q, %q)", "r1", "no_ack")
  cmd(game, "fearless_vdrive.setAggression(%q, %s)", "r1", "0.9")
  cmd(game, "fearless_vdrive.release(%q, %q)", "r1", "button")
  cmd(game, "fearless_vdrive.disable(%q, %q)", "r1", "vehicle_destroyed")
  drive(game, 10, "r2")
  T.eq(#msgs(game, "stopping", "r2") + #msgs(game, "stopped", "r2") + #msgs(game, "released", "r2"), 0,
    "r2 unaffected: " .. trail(game))
  T.eq(lastState(game), "driving", "r2 still driving")
  T.eq(game.venv.ai.mode, "manual", "AI still driving")
  T.eq(setModeCalls(game, "stop", mark + 1) + setModeCalls(game, "disabled", mark + 1), 0, "no stop/disable from r1")
  T.eq(#(game.aiLog.setAggression or {}), aggrBefore, "no setAggression from r1")
end)

-- 6. Reset -------------------------------------------------------------------

T.test("reset mid-drive -> stopped(reset): AI off, four channels to the player, no AI writes later", function()
  local game = newGame()
  startDriving(game, "r1")
  drive(game, 5, "r1")
  W.resetVehicle(game)
  local resetFrame = game.frame
  local stopped = waitMsg(game, "stopped", 3, nil, "r1")
  T.eq(stopped.reason, "reset", "stopped.reason")
  T.eq(stopped.state, "manual", "stopped.state")
  S.steps(game, 30)
  T.eq(game.venv.ai.isDriving(), false, "AI not driving")
  T.eq(game.venv.ai.mode, "disabled", "AI disabled")
  for _, ch in ipairs(CHANNELS) do assertPlayerChannel(game, ch, nil, nil, "after reset") end
  T.eq(game.venv.input.state.parkingbrake.val, 0, "parking brake at the player's value")
  T.eq(aiWritesAfter(game, resetFrame), 0, "no 'ai' writes after the reset")
  T.eq(lastGearbox(game), "realistic", "gearbox restored (§3.1: handover)")
end)

-- 7. Ctrl+R -------------------------------------------------------------------

T.test("Ctrl+R mid-drive: reloaded vdrive keeps its run -> stopping(reload) -> parked, gearbox restored", function()
  local game = newGame()
  setGearboxMode(game, "sequential")
  startDriving(game, "r1")
  drive(game, 5, "r1")
  W.reloadVehicle(game)
  local stopping = waitMsg(game, "stopping", 10, beats("r1"), "r1")
  T.eq(stopping.reason, "reload", "stopping.reason")
  local parked = waitMsg(game, "parked", 10, beats("r1"), "r1")
  T.eq(parked.reason, "stopped", "parked.reason")
  drive(game, 10, "r1")
  local f = game.frame
  S.steps(game, 10)
  T.eq(game.venv.ai.isDriving(), false, "AI not driving after the reload")
  T.eq(aiWritesAfter(game, f), 0, "the car does not keep driving")
  T.eq(lastGearbox(game), "sequential", "gearbox restored to the run's saved mode")
  T.eq(game.controller.gearboxMode, "sequential", "controller gearbox mode")
  T.eq(game.venv.input.state.parkingbrake.val, 1, "parking brake held")
  cmd(game, "fearless_vdrive.status(%q)", "q1")
  local st = waitMsg(game, "status", 3)
  T.eq(st.req_id, "q1", "status.req_id")
  T.ok(type(st.run) == "table", "status reports the run")
  T.eq(st.run.id, "r1", "status.run.id")
  T.eq(st.run.state, "parked", "status.run.state")
  T.eq(st.run.gearbox_saved, "sequential", "status.run.gearbox_saved")
  T.eq(st.ai_mode, "disabled", "status.ai_mode")
end)

T.test("Ctrl+R mid-drive: a bypass lastInputs brake present at the first poll -> override via poll", function()
  local game = newGame()
  startDriving(game, "r1")
  drive(game, 5, "r1")
  W.reloadVehicle(game)
  -- The fresh VM's lastInputs already holds the player's brake (a path past
  -- the wrappers) when the restored run polls for the first time.
  game.venv.input.lastInputs["local"] = {brake = 0.8}
  local ov = waitMsg(game, "override", 5, beats("r1"), "r1")
  T.eq(ov and ov.via, "poll", "override.via")
  T.eq(ov and ov.itype, "brake", "override.itype")
  T.eq(ov and ov.value, 0.8, "override.value")
  S.steps(game, 5)
  T.eq(game.venv.ai.mode, "disabled", "AI off")
  T.eq(game.venv.input.state.brake.val, 0.8, "player's brake in effect")
end)

-- 7b. Serialize reasons: only a reload skips the unload handover --------------

-- stopped(unloaded) queued to GE by the unload itself.
local function unloadedQueued(game)
  for _, code in ipairs(game.geQueue) do
    if code:find('"unloaded"', 1, true) and code:find('"stopped"', 1, true) then return true end
  end
  return false
end

local function serializeThenUnload(reason, framesBetween)
  local game = newGame()
  startDriving(game, "r1")
  drive(game, 5, "r1")
  rawget(game.venv, "fearless_vdrive").onSerialize(reason)
  drive(game, framesBetween or 0, "r1")
  E.unloadAll(game.venv)
  return game
end

T.test("unload after a save-serialize during DRIVING hands over: stopped(unloaded), AI off", function()
  local game = serializeThenUnload("save")
  T.ok(unloadedQueued(game), "stopped(unloaded) queued")
  T.eq(game.venv.ai.getState().mode, "disabled", "AI disabled")
  T.ok(not game.venv.ai.isDriving(), "AI not driving")
end)

T.test("unload right after a reload-serialize skips the handover (Ctrl+R keeps the run)", function()
  local game = serializeThenUnload("reload")
  T.ok(not unloadedQueued(game), "no stopped(unloaded)")
  T.eq(game.venv.ai.getState().mode, "manual", "AI left driving for the reloaded VM")
end)

T.test("a reload-serialize followed by an updateGFX: a later unload hands over", function()
  local game = serializeThenUnload("reload", 1)
  T.ok(unloadedQueued(game), "stopped(unloaded) queued")
  T.eq(game.venv.ai.getState().mode, "disabled", "AI disabled")
end)

-- 8. reclaimStop ---------------------------------------------------------------

-- The AI drives with no own run, as after a Ctrl+R whose vehicle part did
-- not come back through serialization (§6.5 fallback).
local function foreignManualAi(game)
  game.venv.ai.driveUsingPath({wpTargetList = {"a", "b", "c"}, noOfLaps = 1})
  S.steps(game, 3)
  T.eq(game.venv.ai.mode, "manual", "AI in manual")
end

T.test("reclaimStop: accepted with no own run, own id and AI manual -> stopping(reclaim) -> parked, gearbox", function()
  local game = newGame()
  foreignManualAi(game)
  setSpeed(game, 2)   -- still rolling, so STOPPING lasts until the speed drops
  cmd(game, "fearless_vdrive.reclaimStop(%d, %q, %q)", W.VEH_ID, "r1", "sequential")
  local stopping = waitMsg(game, "stopping", 5, beats("r1"))
  T.eq(stopping.reason, "reclaim", "stopping.reason")
  T.eq(game.venv.ai.mode, "stop", "AI stopping")
  setSpeed(game, 0)
  local parked = waitMsg(game, "parked", 10, beats("r1"))
  T.eq(parked.reason, "stopped", "parked.reason")
  S.steps(game, 5)
  T.eq(game.venv.ai.mode, "disabled", "AI off")
  T.eq(lastGearbox(game), "sequential", "gearbox restored to the given mode")
end)

T.test("reclaimStop: rejected for another vehicle id, a disabled AI, or with an own run", function()
  -- Wrong vehicle id.
  local game = newGame()
  foreignManualAi(game)
  local mark = #game.aiLog.setMode
  cmd(game, "fearless_vdrive.reclaimStop(%d, %q, %q)", 999, "r1", "sequential")
  S.steps(game, 10)
  T.eq(#msgs(game, "stopping"), 0, "wrong id: no stopping")
  T.eq(game.venv.ai.mode, "manual", "wrong id: AI untouched")
  T.eq(#game.aiLog.setMode, mark, "wrong id: no setMode")

  -- AI not in manual.
  game = newGame()
  S.steps(game, 2)
  cmd(game, "fearless_vdrive.reclaimStop(%d, %q, %q)", W.VEH_ID, "r1", "sequential")
  S.steps(game, 10)
  T.eq(#msgs(game, "stopping"), 0, "disabled AI: no stopping")
  T.eq(#game.aiLog.setMode, 0, "disabled AI: no setMode")
  T.eq(#game.gearboxCalls, 0, "disabled AI: no gearbox call")

  -- An own run exists.
  game = newGame()
  startDriving(game, "r1")
  mark = #game.aiLog.setMode
  local gb = #game.gearboxCalls
  cmd(game, "fearless_vdrive.reclaimStop(%d, %q, %q)", W.VEH_ID, "r1", "sequential")
  drive(game, 10, "r1")
  T.eq(#msgs(game, "stopping"), 0, "own run: no stopping")
  T.eq(lastState(game), "driving", "own run: still driving")
  T.eq(#game.aiLog.setMode, mark, "own run: no setMode")
  T.eq(#game.gearboxCalls, gb, "own run: no gearbox call")
end)

-- 9. stop / disable ---------------------------------------------------------------

T.test("stop in STARTING -> stopped(reason), AI disabled", function()
  local game = newGame()
  cmd(game, "fearless_vdrive.start(%q, %s, %s)", "r1", NODES, OPTS)
  hb(game, "r1")
  S.step(game)        -- start ran, one frame of AI writes: still STARTING
  cmd(game, "fearless_vdrive.stop(%q, %q)", "r1", "no_ack")
  local stopped = waitMsg(game, "stopped", 5, nil, "r1")
  T.eq(stopped.reason, "no_ack", "stopped.reason")
  T.eq(stopped.state, "manual", "stopped.state")
  S.steps(game, 10)
  T.eq(#msgs(game, "started"), 0, "never started: " .. trail(game))
  T.eq(game.venv.ai.mode, "disabled", "AI disabled")
  T.eq(game.venv.ai.isDriving(), false, "AI not driving")
end)

T.test("stop in DRIVING -> stopping(ge_stop) -> parked", function()
  local game = newGame()
  startDriving(game, "r1")
  setSpeed(game, 3)
  drive(game, 3, "r1")
  cmd(game, "fearless_vdrive.stop(%q, %q)", "r1", "vehicle_switched")
  local stopping = waitMsg(game, "stopping", 5, beats("r1"), "r1")
  T.eq(stopping.reason, "ge_stop", "stopping.reason")
  T.eq(game.venv.ai.mode, "stop", "AI stopping")
  setSpeed(game, 0)
  local parked = waitMsg(game, "parked", 10, beats("r1"), "r1")
  T.eq(parked.reason, "stopped", "parked.reason")
end)

T.test("disable in DRIVING -> stopped(reason) at once, with handover", function()
  local game = newGame()
  startDriving(game, "r1")
  drive(game, 3, "r1")
  cmd(game, "fearless_vdrive.disable(%q, %q)", "r1", "mission_end")
  S.step(game)
  T.eq(game.venv.ai.mode, "disabled", "AI disabled in the frame the command ran")
  local stopped = waitMsg(game, "stopped", 1, nil, "r1")
  T.eq(stopped.reason, "mission_end", "stopped.reason")
  T.eq(stopped.state, "manual", "stopped.state")
  S.steps(game, 5)
  for _, ch in ipairs(CHANNELS) do assertPlayerChannel(game, ch, nil, nil, "after disable") end
  T.eq(game.venv.input.state.parkingbrake.val, 0, "no parking brake on disable")
  T.eq(lastGearbox(game), "realistic", "gearbox restored (§3.1: handover)")
end)

-- 10. Foreign AI ------------------------------------------------------------------

T.test("foreign AI mode during DRIVING -> stopped(foreign_ai), no own writes, no gearbox call", function()
  local game = newGame()
  startDriving(game, "r1")
  drive(game, 3, "r1")
  game.venv.ai.setMode("traffic")
  local f, gb = game.frame, #game.gearboxCalls
  local stopped = waitMsg(game, "stopped", 5, beats("r1"), "r1")
  T.eq(stopped.reason, "foreign_ai", "stopped.reason")
  T.eq(stopped.state, "manual", "stopped.state")
  drive(game, 10, "r1")
  T.eq(ownWritesAfter(game, f), 0, "no own input writes")
  T.eq(#game.gearboxCalls, gb, "no gearbox call")
  T.eq(game.venv.ai.mode, "traffic", "the foreign AI is left alone")
end)

T.test("AI disabled by someone else during DRIVING -> stopped(ai_disabled), gearbox restored, no own writes", function()
  local game = newGame()
  setGearboxMode(game, "sequential")
  startDriving(game, "r1")
  drive(game, 3, "r1")
  game.venv.ai.setMode("disabled")
  local f = game.frame
  local stopped = waitMsg(game, "stopped", 5, beats("r1"), "r1")
  T.eq(stopped.reason, "ai_disabled", "stopped.reason")
  T.eq(stopped.state, "manual", "stopped.state")
  drive(game, 10, "r1")
  T.eq(ownWritesAfter(game, f), 0, "no own input writes")
  T.eq(lastGearbox(game), "sequential", "gearbox restored")
end)

-- 11. status / setAggression ---------------------------------------------------------

T.test("status in MANUAL and DRIVING", function()
  local game = newGame()
  S.steps(game, 2)
  cmd(game, "fearless_vdrive.status(%q)", "q1")
  local st = waitMsg(game, "status", 3)
  T.eq(st.req_id, "q1", "manual: req_id")
  T.eq(st.run, nil, "manual: no run")
  T.eq(st.ai_mode, "disabled", "manual: ai_mode")
  T.eq(st.state, "manual", "manual: state")
  T.eq(st.veh_id, W.VEH_ID, "manual: veh_id")
  T.eq(type(st.vframe), "number", "manual: vframe")

  startDriving(game, "r1")
  cmd(game, "fearless_vdrive.status(%q)", "q2")
  st = waitMsg(game, "status", 3, beats("r1"))
  T.eq(st.req_id, "q2", "driving: req_id")
  T.eq(st.state, "driving", "driving: state")
  T.eq(st.run_id, "r1", "driving: run_id")
  T.ok(type(st.run) == "table", "driving: run")
  T.eq(st.run.id, "r1", "driving: run.id")
  T.eq(st.run.state, "driving", "driving: run.state")
  T.eq(st.run.gearbox_saved, "realistic", "driving: run.gearbox_saved")
  T.eq(st.ai_mode, "manual", "driving: ai_mode")
end)

T.test("setAggression: forwarded to ai.setAggression; a stale run id is ignored", function()
  local game = newGame()
  startDriving(game, "r1")
  cmd(game, "fearless_vdrive.setAggression(%q, %s)", "r1", "0.7")
  drive(game, 2, "r1")
  local log = game.aiLog.setAggression or {}
  T.eq(#log, 1, "one setAggression call")
  T.eq(log[1] and log[1].value, 0.7, "value")
  cmd(game, "fearless_vdrive.setAggression(%q, %s)", "r0", "0.9")
  drive(game, 2, "r1")
  T.eq(#(game.aiLog.setAggression or {}), 1, "stale run id ignored")
  T.eq(game.venv.ai.extAggression, 0.7, "aggression kept")
end)

-- 12. Samples --------------------------------------------------------------------

T.test("samples: 20 Hz in DRIVING with the car fields of §5.1/§7", function()
  local game = newGame()
  startDriving(game, "r1")
  -- A sub-threshold local event: lastInputs.local exists (and is logged).
  S.inject(game, "steering", 0.02, FI.FILTER_KBD)
  drive(game, 3, "r1")
  local n0 = #msgs(game, "sample")
  drive(game, 60, "r1")
  local list = msgs(game, "sample")
  T.ok(#list - n0 >= 19 and #list - n0 <= 21, "about 20 samples in one second: " .. (#list - n0))
  for i = n0 + 2, #list do
    T.ok(list[i].vframe > list[i - 1].vframe, "vframe increases")
    T.ok(math.abs(list[i].dt - 0.05) < 0.02, "dt is the interval since the previous sample: " .. list[i].dt)
  end
  local s = list[#list]
  T.eq(s.run_id, "r1", "sample.run_id")
  T.eq(s.state, "driving", "sample.state")
  T.eq(s.veh_id, W.VEH_ID, "sample.veh_id")
  for _, k in ipairs({"driver", "input", "elec", "local", "gear", "rpm", "pos", "dir"}) do
    T.ok(s[k] ~= nil, "sample field " .. k)
  end
  T.eq(#msgs(game, "stopping") + #msgs(game, "override"), 0, "sub-threshold input did not end the run")
end)

T.test("samples: input is numbers only; input_meta full after a reset, then only changes", function()
  local game = newGame()
  startDriving(game, "r1")
  drive(game, 30, "r1")
  local list = msgs(game, "sample")
  local first, later = list[1], list[#list]
  for _, k in ipairs({"steering", "throttle", "brake", "parkingbrake", "clutch"}) do
    T.eq(type(first.input[k]), "number", "input." .. k .. " is a number")
    T.ok(first.input_meta and first.input_meta[k] and first.input_meta[k].source ~= nil
      or first.input_meta and first.input_meta[k] and first.input_meta[k].filter ~= nil,
      "first sample carries meta for " .. k)
  end
  local withMeta = 0
  for i = 2, #list do
    if list[i].input_meta then withMeta = withMeta + 1 end
  end
  T.ok(withMeta < #list - 1, "input_meta absent when nothing changed: " .. withMeta .. "/" .. (#list - 1))
  T.ok(later.input_meta == nil or next(later.input_meta) ~= nil, "no empty input_meta")
  -- A paused stretch resets the sampling: the next sample is self-describing again.
  game.vehDtScale = 0
  drive(game, 3, "r1")
  game.vehDtScale = 1
  local n0 = #msgs(game, "sample")
  drive(game, 10, "r1")
  local after = msgs(game, "sample")[n0 + 1]
  T.ok(after and after.input_meta and after.input_meta.steering, "meta again after the pause")
  -- GE opened a new log file (resetSampling): the next sample is self-describing too.
  drive(game, 10, "r1")
  cmd(game, "fearless_vdrive.resetSampling()")
  local n1 = #msgs(game, "sample")
  drive(game, 5, "r1")
  local reopened = msgs(game, "sample")[n1 + 1]
  for _, k in ipairs({"steering", "throttle", "brake", "parkingbrake", "clutch"}) do
    T.ok(reopened and reopened.input_meta and reopened.input_meta[k], "meta for " .. k .. " after resetSampling")
  end
end)

T.test("samples: none in MANUAL while stationary with no input", function()
  local game = newGame()
  S.steps(game, 30)
  T.eq(#msgs(game, "sample"), 0, "idle MANUAL is skipped")
end)

T.test("samples: none on paused frames (dtSim 0), resume afterwards", function()
  local game = newGame()
  startDriving(game, "r1")
  drive(game, 3, "r1")
  game.vehDtScale = 0
  drive(game, 1, "r1") -- the last unpaused sample reaches GE one frame later
  local n0 = #msgs(game, "sample")
  drive(game, 30, "r1")
  T.eq(#msgs(game, "sample"), n0, "no samples while paused")
  game.vehDtScale = 1
  drive(game, 12, "r1")
  game.vehDtScale = 0
  drive(game, 1, "r1") -- flush: the last sample arrives one frame later
  local after = #msgs(game, "sample") - n0
  T.ok(after >= 3 and after <= 4, "samples resume at 20 Hz after the pause (first at once): " .. after)
end)

-- 13. Hygiene ----------------------------------------------------------------------

T.test("hygiene: no leaked globals over a full run", function()
  local game = newGame()
  T.eq(#E.leaks(game.venv), 0, "after load")
  startDriving(game, "r1")
  arrive(game, "r1")
  S.inject(game, "throttle", 0.3, FI.FILTER_KBD)
  S.steps(game, 5)
  T.eq(#E.leaks(game.venv), 0, "vehicle VM")
  T.eq(#E.leaks(game.genv), 0, "GE VM")
end)

T.test("hygiene: module sources define no deprecated lifecycle names", function()
  for _, name in ipairs({"fearless_vdrive", "fearless_vinput"}) do
    local game = W.gameLikeGE()
    local path = E.pathFor(E.VEHICLE_DIR, name)
    local chunk, err = loadfile(path)
    T.ok(chunk, "load " .. path .. ": " .. tostring(err))
    setfenv(chunk, game.venv)
    local M = chunk()
    T.eq(type(M), "table", name .. " returns a table")
    for old in pairs(E.DEPRECATED_NAMES) do
      T.eq(M[old], nil, name .. " defines the deprecated name '" .. old .. "'")
    end
    T.eq(#E.leaks(game.venv), 0, name .. ": no globals at load")
  end
end)

T.test("hygiene: wrappers installed on load, unloading restores input.event and the entry hooks", function()
  local game = newGame()
  local input = game.venv.input
  T.ok(input.event ~= game.origInputEvent, "input.event wrapped while loaded (§6.1)")
  for name, orig in pairs(game.origEntry) do
    T.ok(input[name] ~= orig, name .. " wrapped while loaded")
  end
  startDriving(game, "r1")
  arrive(game, "r1")
  S.inject(game, "throttle", 0.3, FI.FILTER_KBD)
  S.steps(game, 3)
  E.unloadAll(game.venv)
  T.eq(input.event, game.origInputEvent, "input.event restored")
  for name, orig in pairs(game.origEntry) do
    T.eq(input[name], orig, name .. " restored")
  end
end)

return T
