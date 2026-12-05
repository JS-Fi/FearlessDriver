-- Smoke tests for the vehicle run owner (fearless_vdrive + fearless_vinput) on
-- the fake game: load without leaks, start -> started, one throttle
-- takeover, unload restores every hook. The full behaviour is covered by
-- the black-box tests against docs/v0.2-plan.md 5.1.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local FI = require("fake_input")

-- GE stub for fearless_main: records every vehicle message.
local function newGame()
  local game = W.gameLikeGE()
  local msgs = {}
  rawset(game.genv, "fearless_main", {onVehicleMessage = function(m) msgs[#msgs + 1] = m end})
  game.vmsgs = msgs
  E.loadExtension(game.venv, E.VEHICLE_DIR, "fearless_vdrive")
  return game
end

local function cmd(game, code) game.vehQueue[#game.vehQueue + 1] = code end

local function find(game, kind)
  for _, m in ipairs(game.vmsgs) do
    if m.kind == kind then return m end
  end
  return nil
end

local function count(game, kind)
  local n = 0
  for _, m in ipairs(game.vmsgs) do if m.kind == kind then n = n + 1 end end
  return n
end

local function heartbeat(runId)
  return function(game) cmd(game, string.format("fearless_vdrive.heartbeat(%q, %d)", runId, game.frame)) end
end

local function startDriving(game, runId)
  cmd(game, string.format('fearless_vdrive.start(%q, {"a", "b"}, {aggression = 0.4})', runId))
  T.ok(S.runUntil(game, function(g) return find(g, "started") ~= nil end, 10, heartbeat(runId)), "started in time")
end

T.test("vdrive: loads with vinput, no leaked globals, idle frames send nothing", function()
  local game = newGame()
  T.ok(rawget(game.venv, "fearless_vinput"), "dependency loaded")
  T.ok(game.venv.input.event ~= game.origInputEvent, "input.event wrapped")
  S.steps(game, 5)
  T.eq(#game.vmsgs, 0, "no messages while idle")
end)

T.test("vdrive: start -> driveUsingPath with the plan's args -> started", function()
  local game = newGame()
  startDriving(game, "r1")
  local call = game.aiLog.driveUsingPath[1]
  T.ok(call, "driveUsingPath called")
  T.deepEq(call.arg, {wpTargetList = {"a", "b"}, noOfLaps = 1, aggression = 0.4, avoidCars = "on",
    driveInLane = "off"}, "driveUsingPath args")
  local m = find(game, "started")
  T.eq(m.run_id, "r1", "run id")
  T.eq(m.veh_id, W.VEH_ID, "vehicle id")
  T.eq(m.state, "driving", "state")
  T.eq(m.gearbox_saved, W.SPAWN_GEARBOX, "gearbox saved")
  T.eq(game.controller.gearboxMode, "arcade", "AI forced arcade")
  T.ok(find(game, "sample"), "samples while driving")
end)

T.test("vdrive: throttle takeover disables the AI and hands the car back", function()
  local game = newGame()
  startDriving(game, "r1")
  S.step(game, {beforeInput = function(g) S.inject(g, "throttle", 0.6, FI.FILTER_PAD) end})
  S.steps(game, 2)
  T.eq(game.venv.ai.mode, "disabled", "AI disabled")
  local m = find(game, "override")
  T.ok(m, "override message")
  T.eq(m.via, "event", "via")
  T.eq(m.itype, "throttle", "itype")
  T.eq(m.value, 0.6, "value")
  T.eq(m.prev_state, "driving", "prev_state")
  T.eq(m.state, "manual", "state after")
  T.eq(count(game, "override"), 1, "one override")
  local st = game.venv.input.state
  T.eq(st.throttle.val, 0.6, "player's throttle in force")
  T.eq(st.throttle.source, "local", "player's source")
  T.eq(st.parkingbrake.val, 0, "parking brake player's (none recorded -> 0)")
  T.eq(st.steering.filter, FI.FILTER_PAD, "steering fallback filter PAD")
  T.eq(game.controller.gearboxMode, W.SPAWN_GEARBOX, "gearbox restored")
  local injected = 0
  for _, e in ipairs(game.inputLog) do if e.foreign then injected = injected + 1 end end
  T.eq(injected, 1, "player's call forwarded exactly once")
  local eff = find(game, "takeover_effective")
  T.ok(eff, "takeover_effective")
  T.eq(eff.itype, "throttle", "effective itype")
  T.eq(eff.override_vframe, m.vframe, "effective in the override frame (event before the input phase)")
  -- Late heartbeats for the ended run are stale and change nothing.
  heartbeat("r1")(game)
  S.steps(game, 2)
  T.eq(game.venv.ai.mode, "disabled", "still disabled")
end)

T.test("vdrive: unload restores input.event and the entry hooks", function()
  local game = newGame()
  startDriving(game, "r1")
  E.unloadAll(game.venv)
  local inp = game.venv.input
  T.ok(inp.event == game.origInputEvent, "input.event restored")
  for name, fn in pairs(game.origEntry) do T.ok(inp[name] == fn, name .. " restored") end
  T.eq(game.venv.ai.mode, "disabled", "a real unload hands the car back")
  local queued = table.concat(game.geQueue, "\n")
  T.ok(queued:find('"stopped"', 1, true) and queued:find('"unloaded"', 1, true), "stopped(unloaded) queued to GE")
end)
