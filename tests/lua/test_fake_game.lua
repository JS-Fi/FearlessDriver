-- Tests for the fake game itself (fake_input.lua, fake_ai.lua, sim.step
-- order, reset/reload helpers): the frame the mod's tests rely on has to
-- behave like the game, or those tests prove nothing.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")

local function newGame() return W.gameLikeGE() end

-- Registers a stub extension table in `env` the way E.loadExtension would
-- (rawset keeps the leak tracker quiet; the loaded list drives E.hook).
local function register(env, name, M)
  rawset(env, name, M)
  local loaded = E.loadedNames(env)
  loaded[#loaded + 1] = name
  return M
end

-- GE stub extension recording the AI hooks the vehicle queues to GE.
local function recorderGE(game)
  local rec = {modes = {}, routeDone = {}}
  register(game.genv, "testRecorder", {
    onAiModeChange = function(id, mode) rec.modes[#rec.modes + 1] = {id = id, mode = mode, frame = game.frame} end,
    onAiRouteDone = function(id) rec.routeDone[#rec.routeDone + 1] = {id = id, frame = game.frame} end,
  })
  return rec
end

-- Vehicle stub extension with serialization hooks.
local function installVehicleStub(env)
  local M = {counter = 0, deserialized = false}
  function M.onSerialize() return {counter = M.counter} end
  function M.onDeserialized(d) M.counter, M.deserialized = d.counter, true end
  return register(env, "stubExt", M)
end

-- Makes game.reloadVehicle find the stub extension by name.
local function withStubLoader(fn)
  local orig = E.loadExtension
  E.loadExtension = function(env, dir, name)
    if name == "stubExt" then return installVehicleStub(env) end
    return orig(env, dir, name)
  end
  local ok, err = pcall(fn)
  E.loadExtension = orig
  if not ok then error(err, 0) end
end

local function aiEntries(game, frame)
  local n = 0
  for _, e in ipairs(game.inputLog) do
    if e.source == "ai" and (frame == nil or e.frame == frame) then n = n + 1 end
  end
  return n
end

local function vehicleQueue(game, code) game.vehQueue[#game.vehQueue + 1] = code end

local function wrapField(tbl, key, fn)
  local orig = tbl[key]
  tbl[key] = function(...) fn(...) return orig(...) end
end

local function modeNames(list)
  local out = {}
  for i, m in ipairs(list) do out[i] = m.mode end
  return table.concat(out, ",")
end

T.test("frame order: queue, beforeAi, ai, beforeInput, input, afterInput, electrics, controller, extensions", function()
  local game = newGame()
  local venv, order = game.venv, {}
  local function mark(name) return function() order[#order + 1] = name end end
  wrapField(venv.ai, "updateGFX", mark("ai"))
  wrapField(venv.input, "updateGFX", mark("input"))
  wrapField(venv.electrics, "updateGFX", mark("electrics"))
  wrapField(venv.controller, "updateGFX", mark("controller"))
  register(venv, "orderStub", {updateGFX = mark("extension")})
  vehicleQueue(game, "ORDER_MARK()")
  rawset(venv, "ORDER_MARK", mark("queue"))
  S.step(game, {beforeAi = mark("beforeAi"), beforeInput = mark("beforeInput"), afterInput = mark("afterInput")})
  T.eq(table.concat(order, ","),
    "queue,beforeAi,ai,beforeInput,input,afterInput,electrics,controller,extension", "phase order")
end)

T.test("input.event leaves electrics untouched until the input phase", function()
  local game = newGame()
  local seen = {}
  S.inject(game, "throttle", 0.7, 2)
  T.eq(game.electrics.values.throttle_input, 0, "electrics before the frame")
  T.eq(game.venv.input.state.throttle.val, 0.7, "state written by the event")
  S.step(game, {
    beforeInput = function(g) seen.before = g.electrics.values.throttle_input end,
    afterInput = function(g) seen.after = g.electrics.values.throttle_input end,
  })
  T.eq(seen.before, 0, "still untouched before the input phase")
  T.eq(seen.after, 0.7, "mapped by the input phase")
end)

T.test("DIRECT filter: a value injected in beforeInput reaches electrics in afterInput", function()
  local game = newGame()
  local seen
  S.step(game, {
    beforeInput = function(g) S.inject(g, "steering", 0.4, 2) end,
    afterInput = function(g) seen = g.electrics.values.steering_input end,
  })
  T.eq(seen, 0.4, "steering_input same frame")
end)

T.test("KBD and PAD steering arrive gradually and do reach the target", function()
  for _, case in ipairs({{filter = 0, target = 0.5}, {filter = 1, target = 0.2}}) do
    local game = newGame()
    S.inject(game, "steering", case.target, case.filter)
    S.step(game)
    local first = game.electrics.values.steering_input
    T.ok(first > 0 and first < case.target, "filter " .. case.filter .. " first frame partial: " .. first)
    local frames = 1
    while frames < 300 and math.abs(game.electrics.values.steering_input - case.target) > 1e-6 do
      S.step(game)
      frames = frames + 1
    end
    T.ok(frames > 3, "filter " .. case.filter .. " takes several frames")
    T.near(game.electrics.values.steering_input, case.target, 1e-6, "filter " .. case.filter .. " reaches target")
  end
end)

T.test("FILTER_AI: steering through the PAD smoother, pedals raw", function()
  local game = newGame()
  S.inject(game, "steering", 0.5, "FILTER_AI")
  S.inject(game, "throttle", 0.6, "FILTER_AI")
  S.step(game)
  local v = game.electrics.values
  T.eq(v.throttle_input, 0.6, "pedal raw on the next input phase")
  T.ok(v.steering_input > 0 and v.steering_input < 0.5, "steering partial: " .. v.steering_input)
  S.steps(game, 60)
  T.near(v.steering_input, 0.5, 1e-6, "steering arrives")
end)

T.test("toggleEvent flips the value, writes no lastInputs and keeps the source", function()
  local game = newGame()
  local input = game.venv.input
  input.event("parkingbrake", 0, 0, nil, nil, nil, "ai")
  T.eq(input.state.parkingbrake.source, "ai", "source set")
  input.toggleEvent("parkingbrake")
  T.eq(input.state.parkingbrake.val, 1, "toggled on")
  T.eq(input.state.parkingbrake.source, "ai", "source unchanged")
  T.eq(input.lastInputs.ai.parkingbrake, 0, "lastInputs not rewritten")
  T.eq(input.lastInputs["local"], nil, "no local entry")
  input.toggleEvent("parkingbrake")
  T.eq(input.state.parkingbrake.val, 0, "toggled off")
  T.eq(input.state.parkingbrake.source, "ai", "source still unchanged")
end)

T.test("a blocked input source changes no state but lastInputs is still written", function()
  local game = newGame()
  local input = game.venv.input
  input.setAllowedInputSource("throttle", "ai", true)
  input.event("throttle", 0.8, 0)
  T.eq(input.state.throttle.val, 0, "blocked local event ignored")
  T.eq(input.lastInputs["local"].throttle, 0.8, "lastInputs written anyway")
  input.event("throttle", 0.3, "FILTER_AI", nil, nil, nil, "ai")
  T.eq(input.state.throttle.val, 0.3, "allowed source applies")
  input.setAllowedInputSource("throttle", nil)
  input.event("throttle", 0.9, 0)
  T.eq(input.state.throttle.val, 0.9, "restriction removed")
end)

T.test("driveUsingPath: four ai inputs per frame, onAiModeChange manual one frame later", function()
  local game = newGame()
  local rec = recorderGE(game)
  vehicleQueue(game, 'ai.driveUsingPath{wpTargetList = {"c"}}')
  S.step(game)
  T.eq(game.venv.ai.mode, "manual", "mode set")
  T.eq(aiEntries(game, 1), 4, "four ai inputs in frame 1")
  T.eq(#rec.modes, 0, "GE hook not yet fired in the frame the AI queued it")
  S.step(game)
  T.eq(aiEntries(game, 2), 4, "four ai inputs in frame 2")
  T.eq(#rec.modes, 1, "hook fired")
  T.eq(rec.modes[1].mode, "manual", "mode argument")
  T.eq(rec.modes[1].id, W.VEH_ID, "vehicle id")
  T.eq(rec.modes[1].frame, 2, "one frame later")
  for _, e in ipairs(game.inputLog) do T.eq(e.filter, "FILTER_AI", "ai filter") end
end)

T.test("setMode disabled while driving: zero inputs, spawn gearbox mode restored", function()
  local game = newGame()
  local ai = game.venv.ai
  ai.setMode("manual")
  vehicleQueue(game, 'ai.driveUsingPath{wpTargetList = {"c"}}')
  S.steps(game, 5)
  T.eq(game.controller.gearboxMode, "arcade", "arcade while driving")
  T.ok(game.venv.input.state.throttle.val > 0, "ai is throttling")
  ai.setMode("disabled")
  for _, itype in ipairs({"steering", "throttle", "brake", "parkingbrake"}) do
    T.eq(game.venv.input.state[itype].val, 0, itype .. " zeroed")
  end
  T.eq(game.controller.gearboxMode, "realistic", "restored to the spawn mode")
  local modes = {}
  for i, c in ipairs(game.gearboxCalls) do modes[i] = c.mode end
  T.eq(table.concat(modes, ","), "arcade,arcade,realistic", "arcade then the restore")
  T.eq(ai.isDriving(), false, "not driving")
  T.eq(ai.mode, "disabled", "mode")
end)

T.test("setMode stop with the car standing ends disabled with the parking brake on", function()
  local game = newGame()
  local rec = recorderGE(game)
  local ai = game.venv.ai
  ai.setMode("manual")
  S.step(game)
  ai.setMode("stop")
  S.steps(game, 5)
  T.eq(ai.mode, "disabled", "ended by itself")
  T.eq(game.venv.input.state.parkingbrake.val, 1, "parking brake state")
  T.eq(game.venv.input.state.parkingbrake.source, "ai", "set by the ai")
  T.eq(game.aiLog.modeChanges[#game.aiLog.modeChanges].to, "stop", "last recorded change is to stop")
  for _, c in ipairs(game.aiLog.modeChanges) do T.ok(c.to ~= "disabled", "no change to disabled") end
  T.eq(modeNames(rec.modes), "manual,stop", "GE saw no final disable")
  T.eq(ai.isDriving(), false, "not driving")
  T.eq(game.controller.gearboxMode, "realistic", "gearbox restored")
end)

T.test("route end: onAiRouteDone, manual mode and arcade gearbox stay, ai goes quiet", function()
  local game = newGame()
  local rec = recorderGE(game)
  local ai = game.venv.ai
  ai.setMode("manual")
  vehicleQueue(game, 'ai.driveUsingPath{wpTargetList = {"c"}}')
  S.steps(game, 3)
  W.endAiRoute(game)
  S.steps(game, 4)
  T.eq(#rec.routeDone, 1, "route done once")
  T.eq(rec.routeDone[1].id, W.VEH_ID, "vehicle id")
  T.eq(ai.mode, "manual", "mode stays manual")
  T.eq(ai.isDriving(), true, "still driving")
  T.eq(game.controller.gearboxMode, "arcade", "gearbox stays arcade")
  local before = aiEntries(game)
  S.steps(game, 10)
  T.eq(aiEntries(game), before, "no more ai inputs")
  T.eq(game.venv.input.state.parkingbrake.val, 1, "parking brake kept")
  T.eq(game.venv.input.state.parkingbrake.source, "ai", "source ai")
end)

T.test("driveUsingPath with bad arguments is a recorded no-op", function()
  local game = newGame()
  game.venv.ai.driveUsingPath({wpTargetList = "x"})
  T.eq(game.venv.ai.mode, "disabled", "mode unchanged")
  T.eq(#game.aiLog.driveUsingPath, 1, "call recorded")
  T.eq(game.aiLog.driveUsingPath[1].rejected, true, "rejected")
  T.eq(#game.aiLog.modeChanges, 0, "no mode change")
  S.steps(game, 3)
  T.eq(aiEntries(game), 0, "nothing written")
end)

T.test("setStopPoint right after driveUsingPath is not applied, after one step it is", function()
  local game = newGame()
  local ai = game.venv.ai
  ai.driveUsingPath({wpTargetList = {"c"}})
  ai.setStopPoint(nil, 10, {})
  T.eq(game.aiLog.setStopPoint[1].applied, false, "no route yet")
  S.step(game)
  ai.setStopPoint(nil, 10, {})
  T.eq(game.aiLog.setStopPoint[2].applied, true, "route exists now")
  T.eq(game.aiInternal.route().plan.stopDist, 10, "stop distance stored")
end)

T.test("resetVehicle: extension onReset before ai.reset, lastInputs cleared, state kept", function()
  local game = newGame()
  local order = {}
  register(game.venv, "resetStub", {onReset = function() order[#order + 1] = "onReset" end})
  wrapField(game.venv.ai, "reset", function() order[#order + 1] = "ai.reset" end)
  S.inject(game, "throttle", 0.5, 2)
  S.step(game)
  T.ok(next(game.venv.input.lastInputs) ~= nil, "lastInputs filled")
  W.resetVehicle(game)
  T.eq(table.concat(order, ","), "onReset,ai.reset", "hook order")
  T.eq(next(game.venv.input.lastInputs), nil, "lastInputs cleared")
  T.eq(game.venv.input.state.throttle.val, 0.5, "state value kept")
  T.eq(game.vehicleResets, 1, "reset counted")
end)

T.test("reloadVehicle: fresh env, extension data and AI mode restored, no saved gearbox mode", function()
  withStubLoader(function()
    local game = newGame()
    local rec = recorderGE(game)
    local oldEnv, oldInput = game.venv, game.venv.input
    installVehicleStub(oldEnv).counter = 5
    game.venv.ai.setMode("manual")
    S.steps(game, 3)
    T.eq(#rec.modes, 1, "one mode change before the reload")
    T.eq(game.aiInternal.savedGearboxMode(), "realistic", "gearbox saved before the reload")
    W.reloadVehicle(game)
    S.steps(game, 3)
    T.ok(game.venv ~= oldEnv, "new vehicle env")
    T.ok(game.venv.input ~= oldInput, "new input module")
    T.eq(game.vehicleReloads, 1, "reload counted")
    local stub = rawget(game.venv, "stubExt")
    T.ok(stub, "extension reloaded")
    T.eq(stub.counter, 5, "extension data restored")
    T.eq(stub.deserialized, true, "onDeserialized ran")
    T.eq(game.venv.ai.mode, "manual", "AI mode restored")
    T.eq(game.venv.ai.isDriving(), true, "AI driving again")
    T.eq(#rec.modes, 1, "no new onAiModeChange")
    T.eq(game.aiInternal.savedGearboxMode(), nil, "no saved gearbox mode after the reload")
    game.venv.ai.setMode("disabled")
    T.eq(game.controller.gearboxMode, "arcade", "gearbox stays arcade, as in the game")
  end)
end)

T.test("physics: throttle speeds the car up and the stop branch ends on its own", function()
  local game = newGame()
  game.physics = true
  S.inject(game, "throttle", 1, 2)
  S.steps(game, 60)
  local speed = game.veh.vel[2]
  T.ok(speed > 2, "car accelerates: " .. speed)
  S.inject(game, "throttle", 0, 2)
  local ai = game.venv.ai
  ai.setMode("manual")
  ai.setMode("stop")
  T.ok(S.runUntil(game, function(g) return g.venv.ai.mode == "disabled" end, 1200), "stop branch finished")
  T.ok(math.abs(game.veh.vel[2]) < 0.2, "car has stopped")
  T.eq(game.venv.input.state.parkingbrake.val, 1, "parking brake on")
end)

T.test("GPS route: path entries carry pos, wp and distToTarget; clearing empties it", function()
  local game = newGame()
  W.setGpsRoute(game, {"a", "b", "c"})
  local gm = game.genv.core_groundMarkers
  local path = gm.routePlanner.path
  T.eq(#path, 3, "three entries")
  local names = {"a", "b", "c"}
  for i, p in ipairs(path) do
    T.eq(p.wp, names[i], "wp " .. i)
    T.eq(type(p.distToTarget), "number", "distToTarget " .. i)
    T.near(p.pos.x, game.mapNodes[names[i]].pos.x, 1e-9, "pos.x " .. i)
    T.near(p.pos.y, game.mapNodes[names[i]].pos.y, 1e-9, "pos.y " .. i)
  end
  T.near(path[3].distToTarget, 0, 1e-9, "last entry at the target")
  T.near(path[1].distToTarget, 50 + math.sqrt(20 * 20 + 30 * 30), 1e-6, "total distance")
  T.eq(gm.currentlyHasTarget(), true, "has target")
  W.clearGpsRoute(game)
  T.eq(#gm.routePlanner.path, 0, "path empty")
  T.eq(gm.currentlyHasTarget(), false, "no target")
end)

return T
