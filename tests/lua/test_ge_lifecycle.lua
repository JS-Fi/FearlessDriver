-- Black-box lifecycle tests for the GE side of v0.2 (fearless_main), from
-- docs/v0.2-plan.md §4, §5.1, §5.2 (hooks), §6.4, §6.5 and §8 -- not from the
-- implementation. The real vehicle side (fearless_vdrive + fearless_vinput)
-- runs in the fake game; commands GE sends to the cars are captured.
-- Interpretations of the contract (also listed in the task report):
--   * After a vehicle switch GE mirrors no run: later messages of the old
--     car's run do not change GE's state, and the old car gets no more
--     heartbeats (it stops through its own STOPPING -> PARKED).
--   * "GE:n tieto ≤ 5 s vanha" is tested by silencing the car (frozen VM)
--     for 6 s, so it holds whether the age counts from the last message or
--     from the last state change.
--   * Ctrl+L reloads fearless_main and fearless_log only (util keeps
--     no run state); the new GE frame counter starts from scratch.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local json = require("json")

local ACTIONS_FILE = "mod/fearless_driver/lua/ge/extensions/core/input/actions/fearless.json"
local ROUTE = {"a", "b", "c"}
local CONTROL_FRAMES = 60 * 20

-- Helpers ------------------------------------------------------------------

local function main(game) return rawget(game.genv, "fearless_main") end
local function geState(game) return main(game).getState().state end

local function removeLoaded(env, name)
  local list = E.loadedNames(env)
  for i = #list, 1, -1 do if list[i] == name then table.remove(list, i) end end
end

-- Car messages reach fearless_main.onVehicleMessage by a global lookup at
-- every call, so a wrapper on the module table sees them all.
local function captureMessages(game)
  local M = main(game)
  local orig = M.onVehicleMessage
  M.onVehicleMessage = function(m, ...)
    if type(m) == "table" then game.msgs[#game.msgs + 1] = m end
    return orig(m, ...)
  end
end

local function newGame()
  local game = W.gameLikeGE()
  game.sent, game.msgs = {}, {}
  local veh = game.gveh
  local orig = veh.queueLuaCommand
  veh.queueLuaCommand = function(self, code)
    game.sent[#game.sent + 1] = {code = code, frame = game.frame}
    return orig(self, code)
  end
  E.loadExtension(game.genv, E.GE_DIR, "fearless_main")
  rawget(game.genv, "fearless_main").setDriver("game", true) -- v0.2 tests: the game AI drives
  captureMessages(game)
  S.steps(game, 3)
  return game
end

-- "if fearless_vdrive then fearless_vdrive.<name>(<args>) end" -> name, args.
local function parseCmd(code)
  local name, args = code:match("fearless_vdrive%.([%w_]+)%((.*)%)%s*end%s*$")
  if not name then return nil end
  local chunk = loadstring("return " .. args)
  if not chunk then return name, {n = 0, bad = args} end
  setfenv(chunk, {})
  local packed = {pcall(chunk)}
  if not packed[1] then return name, {n = 0, bad = args} end
  return name, {n = #packed - 1, unpack(packed, 2)}
end

local function isLoadCmd(code)
  return code:find("extensions%.load%(%s*[\"']fearless_vdrive[\"']%s*%)") ~= nil
end

-- Commands named `name` in `codes` (list of strings) from index `from`.
local function cmdsIn(codes, name, from)
  local out = {}
  for i = from or 1, #codes do
    local n, args = parseCmd(codes[i])
    if n == name then out[#out + 1] = args end
  end
  return out
end

local function sentCodes(game)
  local out = {}
  for i, s in ipairs(game.sent) do out[i] = s.code end
  return out
end

local function sentCmds(game, name, from) return cmdsIn(sentCodes(game), name, from) end

local function loadsIn(codes, from)
  local n = 0
  for i = from or 1, #codes do if isLoadCmd(codes[i]) then n = n + 1 end end
  return n
end

local function cmdTrail(game, from)
  local out = {}
  for i = from or 1, #game.sent do
    local n = parseCmd(game.sent[i].code)
    if n and n ~= "heartbeat" then out[#out + 1] = n end
  end
  return table.concat(out, " ")
end

local function msgsOf(game, kind, from)
  local out = {}
  for i = from or 1, #game.msgs do
    if game.msgs[i].kind == kind then out[#out + 1] = game.msgs[i] end
  end
  return out
end

local function screenSince(game, from, needle)
  for i = from + 1, #game.screen do
    if tostring(game.screen[i]):find(needle, 1, true) then return game.screen[i] end
  end
  return nil
end

local function screenTrail(game, from)
  local out = {}
  for i = from + 1, #game.screen do out[#out + 1] = tostring(game.screen[i]) end
  return table.concat(out, " | ")
end

local function stepUntil(game, cond, maxFrames)
  for i = 1, maxFrames do
    S.step(game)
    if cond(game) then return i end
  end
  return nil
end

-- Steps until GE's state is `target`, recording every state seen.
local function stepUntilState(game, target, maxFrames)
  local seen, last = {}, nil
  local n = stepUntil(game, function(g)
    local s = geState(g)
    if s ~= last then seen[#seen + 1] = s last = s end
    return s == target
  end, maxFrames)
  return n, seen
end

local function contains(list, v)
  for _, x in ipairs(list) do if x == v then return true end end
  return false
end

-- toggle() with the GPS route until GE mirrors DRIVING; then `extra` frames.
local function startRun(game, extra)
  W.setGpsRoute(game, ROUTE)
  main(game).toggle()
  local n = stepUntil(game, function(g) return geState(g) == "driving" end, 60)
  T.ok(n, "AI run reached driving; GE state " .. tostring(geState(game)) .. "; commands: " .. cmdTrail(game))
  S.steps(game, extra or 10)
  local st = main(game).getState()
  T.eq(st.state, "driving", "still driving after " .. tostring(extra or 10) .. " frames")
  return st.run_id
end

-- Ctrl+L: GE Lua reloads (our two GE extensions), the car stays.
local function reloadGE(game)
  for _, name in ipairs({"fearless_main", "fearless_log"}) do
    local M = rawget(game.genv, name)
    if M and M.onExtensionUnloaded then M.onExtensionUnloaded() end
  end
  for _, name in ipairs({"fearless_main", "fearless_log"}) do
    rawset(game.genv, name, nil)
    removeLoaded(game.genv, name)
  end
  E.loadExtension(game.genv, E.GE_DIR, "fearless_main")
  rawget(game.genv, "fearless_main").setDriver("game", true) -- v0.2 tests: the game AI drives
  captureMessages(game)
end

local function logFlush(game)
  local L = rawget(game.genv, "fearless_log")
  if L then L.flush() end
end

local function logFileCount(game)
  local n = 0
  for path in pairs(game.files) do
    if path:sub(1, 15) == "/fearless/logs/" then n = n + 1 end
  end
  return n
end

local function aiWritesAfter(game, frame)
  local n = 0
  for _, e in ipairs(game.inputLog) do
    if e.frame > frame and e.source == "ai" then n = n + 1 end
  end
  return n
end

-- Vehicle switch, mission end, vehicle destroyed, reset -------------------------

T.test("vehicle switch mid-run: stop(vehicle_switch) to the old car, manual, vehicle part to the new car, new log file", function()
  local game = newGame()
  local runId = startRun(game)
  logFlush(game)
  local files0 = logFileCount(game)
  local mark, msgMark = #game.sent, #game.msgs
  W.switchPlayer(game)
  E.hook(game.genv, "onVehicleSwitched", W.VEH_ID, W.OTHER_ID)
  local switchFrame = game.frame
  local stops = sentCmds(game, "stop", mark + 1)
  T.eq(#stops, 1, "one stop to the old car; commands: " .. cmdTrail(game, mark + 1))
  T.eq(stops[1][1], runId, "stop.runId")
  T.eq(stops[1][2], "vehicle_switch", "stop.reason")
  T.eq(#sentCmds(game, "disable", mark + 1), 0, "a switch stops, it does not disable (§6.4)")
  T.eq(geState(game), "manual", "GE state right after the switch")
  T.ok(loadsIn(game.otherVehQueue) >= 1, "vehicle part loaded into the new car")
  logFlush(game)
  T.eq(logFileCount(game), files0 + 1, "a new log file after the switch")
  local resetQueued = false
  for _, c in ipairs(game.otherVehQueue) do
    if c:find("fearless_vdrive.resetSampling()", 1, true) then resetQueued = true end
  end
  T.ok(resetQueued, "the new car restarts its input_meta baseline for the new log file")

  -- The old car stops by itself; GE stays manual and sends it no beats.
  local hbMark = #game.sent
  for _ = 1, 90 do
    S.step(game)
    T.eq(geState(game), "manual", "GE stays manual while the old car stops")
  end
  T.eq(#sentCmds(game, "heartbeat", hbMark + 1), 0, "no heartbeats to the old car after the switch")
  local stopping = msgsOf(game, "stopping", msgMark + 1)
  T.ok(#stopping >= 1, "old car reported stopping")
  T.eq(stopping[1].reason, "ge_stop", "old car stopped by GE's stop")
  T.ok(#msgsOf(game, "parked", msgMark + 1) >= 1, "old car parked")
  T.eq(game.venv.ai.isDriving(), false, "old car's AI no longer drives")
  local f = game.frame
  S.steps(game, 10)
  T.eq(aiWritesAfter(game, f), 0, "old car does not keep driving")
  T.ok(switchFrame > 0, "switch frame recorded")
end)

T.test("mission end mid-run: disable(mission_end), the car hands over, manual, log closed", function()
  local game = newGame()
  local runId = startRun(game)
  local mark, msgMark = #game.sent, #game.msgs
  E.hook(game.genv, "onClientEndMission")
  local dis = sentCmds(game, "disable", mark + 1)
  T.eq(#dis, 1, "one disable; commands: " .. cmdTrail(game, mark + 1))
  T.eq(dis[1][1], runId, "disable.runId")
  T.eq(dis[1][2], "mission_end", "disable.reason")
  T.eq(geState(game), "manual", "GE state after mission end")
  S.steps(game, 5)
  local stopped = msgsOf(game, "stopped", msgMark + 1)
  T.ok(#stopped >= 1, "car reported stopped")
  T.eq(stopped[1].reason, "mission_end", "stopped.reason")
  T.eq(game.venv.ai.mode, "disabled", "AI disabled")
  T.eq(geState(game), "manual", "GE still manual")
  -- Log closed: nothing written although the car keeps sending samples.
  local opens = #game.ioOpens
  S.inject(game, "throttle", 0.5, 1)
  S.steps(game, 60)
  logFlush(game)
  T.eq(#game.ioOpens, opens, "no log writes after the mission end")
end)

T.test("vehicle destroyed (the run's car) -> GE manual", function()
  local game = newGame()
  startRun(game)
  E.hook(game.genv, "onVehicleDestroyed", W.VEH_ID)
  T.eq(geState(game), "manual", "GE state after onVehicleDestroyed")
end)

T.test("vehicle destroyed (another car) does not end the run", function()
  local game = newGame()
  startRun(game)
  E.hook(game.genv, "onVehicleDestroyed", W.OTHER_ID)
  T.eq(geState(game), "driving", "GE still driving")
end)

T.test("reset mid-run: car stopped(reset) -> GE manual, 'AI off' shown", function()
  local game = newGame()
  startRun(game)
  local screen0, msgMark = #game.screen, #game.msgs
  W.resetVehicle(game)
  local n = stepUntil(game, function(g) return geState(g) == "manual" end, 5)
  T.ok(n, "GE manual within 5 frames of the reset")
  local stopped = msgsOf(game, "stopped", msgMark + 1)
  T.eq(stopped[1] and stopped[1].reason, "reset", "car stopped(reset)")
  T.ok(screenSince(game, screen0, "AI off"), "screen 'AI off': " .. screenTrail(game, screen0))
  S.steps(game, 10)
  T.eq(geState(game), "manual", "GE stays manual")
end)

-- Reloads ------------------------------------------------------------------------

T.test("Ctrl+L mid-run: new GE asks status and mirrors the run; the watchdog stops it -> stopping -> parked", function()
  local game = newGame()
  local runId = startRun(game, 120) -- old GE frame numbers are well ahead
  local mark = #game.sent
  reloadGE(game)
  local msgMark = #game.msgs
  local status = sentCmds(game, "status", mark + 1)
  T.eq(#status, 1, "new GE sends status on load; commands: " .. cmdTrail(game, mark + 1))
  T.ok(loadsIn(sentCodes(game), mark + 1) >= 1, "new GE loads the vehicle part")
  local n = stepUntil(game, function(g) return geState(g) ~= "manual" end, 10)
  T.ok(n, "GE mirrors the car's run")
  local st = main(game).getState()
  T.eq(st.state, "driving", "mirrored state")
  T.eq(st.run_id, runId, "mirrored run id")
  T.eq(st.veh_id, W.VEH_ID, "mirrored vehicle")
  local parkedIn, seen = stepUntilState(game, "parked", 150)
  T.ok(parkedIn, "GE reaches parked; states seen: " .. table.concat(seen, " "))
  T.ok(contains(seen, "stopping"), "GE passed through stopping: " .. table.concat(seen, " "))
  local stopping = msgsOf(game, "stopping", msgMark + 1)
  T.eq(stopping[1] and stopping[1].reason, "watchdog", "the watchdog stopped the old run")
  T.ok(#sentCmds(game, "heartbeat", mark + 1) > 0, "new GE sent (rejected) heartbeats")
  T.eq(game.venv.ai.isDriving(), false, "AI no longer drives")
end)

T.test("Ctrl+L status reply arriving after a vehicle switch and a new start does not replace the new run", function()
  local game = newGame()
  local oldRun = startRun(game)
  local mark = #game.sent
  reloadGE(game)
  T.eq(#sentCmds(game, "status", mark + 1), 1, "new GE asks the old car for its status")
  -- Before the old car answers: switch to car B and start a run there.
  W.switchPlayer(game)
  E.hook(game.genv, "onVehicleSwitched", W.VEH_ID, W.OTHER_ID)
  W.setGpsRoute(game, ROUTE)
  main(game).toggle()
  local st = main(game).getState()
  T.eq(st.state, "starting", "new run starting on car B")
  T.eq(st.veh_id, W.OTHER_ID, "new run on car B")
  local newRun = st.run_id
  T.ok(newRun ~= oldRun, "a new run id")
  local msgMark = #game.msgs
  local n = stepUntil(game, function(g) return #msgsOf(g, "status", msgMark + 1) > 0 end, 5)
  T.ok(n, "the old car's status reply arrived")
  T.eq(msgsOf(game, "status", msgMark + 1)[1].run.id, oldRun, "the reply names the old run")
  st = main(game).getState()
  T.eq(st.run_id, newRun, "GE keeps the new run")
  T.eq(st.veh_id, W.OTHER_ID, "GE keeps car B")
  T.eq(st.state, "starting", "GE state not replaced by the old car's run")
end)

T.test("busy: the car runs a run GE does not know -> refused busy -> status -> GE adopts the car's run", function()
  local game = newGame()
  W.setGpsRoute(game, ROUTE)
  game.vehQueue[#game.vehQueue + 1] = 'fearless_vdrive.start("rx", {"a", "b", "c"}, {aggression = 0.5})'
  local n0 = stepUntil(game, function(g) return #msgsOf(g, "started") > 0 end, 10)
  T.ok(n0, "the foreign-to-GE run started in the car")
  T.eq(geState(game), "manual", "GE does not mirror it yet")
  local mark = #game.sent
  main(game).toggle()
  local n = stepUntil(game, function(g) return main(g).getState().run_id == "rx" end, 10)
  T.ok(n, "GE adopted the car's run; commands: " .. cmdTrail(game, mark + 1))
  T.eq(#sentCmds(game, "status", mark + 1), 1, "status asked after the busy refusal")
  local st = main(game).getState()
  T.eq(st.state, "driving", "adopted state")
  T.eq(st.veh_id, W.VEH_ID, "adopted vehicle")
  local hb0 = #game.sent
  S.steps(game, 3)
  local beats = sentCmds(game, "heartbeat", hb0 + 1)
  T.ok(#beats >= 3 and beats[#beats][1] == "rx", "heartbeats for the adopted run")
end)

-- An adopted run's goal is unknown (GE never saw it start): no arrival phase,
-- the AI's own route end parks the car.

-- fearless_main's logEvent records named `name` (from the current fearless_log).
local function captureEvents(game)
  game.events = {}
  local L = rawget(game.genv, "fearless_log")
  local ev = L.event
  L.event = function(name, rec)
    game.events[#game.events + 1] = {name = name, rec = rec}
    return ev(name, rec)
  end
end

local function eventCount(game, name)
  local n = 0
  for _, e in ipairs(game.events) do if e.name == name then n = n + 1 end end
  return n
end

-- The GPS route's first point at the car, `d` m to go, so every frame looks
-- like "almost at the (new) GPS goal".
local function nearGpsGoal(game, d)
  local path = game.genv.core_groundMarkers.routePlanner.path
  local p = game.veh.pos
  path[1].pos = W.vec3(p[1], p[2], p[3])
  path[1].distToTarget = d
end

local function assertNoArrival(game, mark, what)
  for _ = 1, 20 do
    nearGpsGoal(game, 2)
    S.step(game)
  end
  T.eq(#sentCmds(game, "setStopPoint", mark + 1), 0, what .. ": no setStopPoint; commands: " .. cmdTrail(game, mark + 1))
  T.eq(eventCount(game, "arrival"), 0, what .. ": no arrival")
  T.eq(geState(game), "driving", what .. ": still driving")
  T.eq(eventCount(game, "goal_unknown"), 1, what .. ": goal_unknown logged once")
end

T.test("Ctrl+L adopting a driving run after the GPS goal moved -> no arrival toward the new goal; route end parks", function()
  local game = newGame()
  local runId = startRun(game, 1)
  W.setGpsRoute(game, {"a", "b"}) -- the destination moves before the reload
  local mark = #game.sent
  reloadGE(game)
  captureEvents(game)
  local n = stepUntil(game, function(g) return main(g).getState().run_id == runId end, 10)
  T.ok(n, "GE mirrors the car's run")
  T.eq(geState(game), "driving", "mirrored state")
  assertNoArrival(game, mark, "Ctrl+L adoption")
  local m2 = #game.sent
  W.endAiRoute(game)
  local parked = stepUntil(game, function(g) return geState(g) == "parked" end, 30)
  T.ok(parked, "the AI's route end parks the car; GE state " .. tostring(geState(game)))
  local done = sentCmds(game, "routeDone", m2 + 1)
  T.eq(#done, 1, "routeDone sent")
  T.eq(done[1] and done[1][1], runId, "routeDone for the adopted run")
  T.eq(eventCount(game, "goal_unknown"), 1, "still one goal_unknown")
end)

T.test("busy adoption -> the adopted run's goal is unknown: no arrival near the GPS goal", function()
  local game = newGame()
  captureEvents(game)
  W.setGpsRoute(game, ROUTE)
  game.vehQueue[#game.vehQueue + 1] = 'fearless_vdrive.start("rx", {"a", "b", "c"}, {aggression = 0.5})'
  T.ok(stepUntil(game, function(g) return #msgsOf(g, "started") > 0 end, 10), "the car's own run started")
  W.setGpsRoute(game, {"a", "b"})
  local mark = #game.sent
  main(game).toggle()
  T.ok(stepUntil(game, function(g) return main(g).getState().run_id == "rx" end, 10), "GE adopted the car's run")
  assertNoArrival(game, mark, "busy adoption")
end)

T.test("Ctrl+R fallback after 6 s of steady driving: samples keep GE's run info fresh -> reclaimStop", function()
  local game = newGame()
  local runId = startRun(game, 6 * 60)
  removeLoaded(game.venv, "fearless_vdrive")
  removeLoaded(game.venv, "fearless_vinput")
  local mark = #game.sent
  W.reloadVehicle(game)
  E.hook(game.genv, "onVehicleSpawned", W.VEH_ID)
  local rec = sentCmds(game, "reclaimStop", mark + 1)
  T.eq(#rec, 1, "reclaimStop sent; commands: " .. cmdTrail(game, mark + 1))
  T.eq(rec[1][2], runId, "reclaimStop.runId")
end)

T.test("Ctrl+R mid-run: car stopping(reload) -> parked, GE follows; reclaimStop on spawn is rejected", function()
  local game = newGame()
  local runId = startRun(game)
  local mark, msgMark = #game.sent, #game.msgs
  W.reloadVehicle(game)
  E.hook(game.genv, "onVehicleSpawned", W.VEH_ID)
  local rec = sentCmds(game, "reclaimStop", mark + 1)
  T.eq(#rec, 1, "reclaimStop sent on spawn; commands: " .. cmdTrail(game, mark + 1))
  T.eq(rec[1][1], W.VEH_ID, "reclaimStop.vehId")
  T.eq(rec[1][2], runId, "reclaimStop.runId")
  T.eq(rec[1][3], W.SPAWN_GEARBOX, "reclaimStop.gearboxMode = the run's saved gearbox")
  T.ok(loadsIn(sentCodes(game), mark + 1) >= 1, "vehicle part loaded on spawn")
  local n, seen = stepUntilState(game, "parked", 60)
  T.ok(n, "GE reaches parked; states: " .. table.concat(seen, " "))
  T.ok(contains(seen, "stopping"), "GE passed through stopping")
  local stopping = msgsOf(game, "stopping", msgMark + 1)
  T.eq(#stopping, 1, "one stopping message")
  T.eq(stopping[1].reason, "reload", "the restored run stopped itself (reload), not reclaim")
  T.eq(game.venv.ai.isDriving(), false, "AI no longer drives")
end)

T.test("Ctrl+R fallback: vehicle part not restored -> load + reclaimStop -> car stopping(reclaim), GE follows", function()
  local game = newGame()
  local runId = startRun(game)
  removeLoaded(game.venv, "fearless_vdrive")
  removeLoaded(game.venv, "fearless_vinput")
  local mark, msgMark = #game.sent, #game.msgs
  W.reloadVehicle(game)
  T.eq(rawget(game.venv, "fearless_vdrive"), nil, "vehicle part gone after the reload")
  E.hook(game.genv, "onVehicleSpawned", W.VEH_ID)
  local codes = sentCodes(game)
  T.ok(loadsIn(codes, mark + 1) >= 1, "vehicle part loaded")
  local rec = sentCmds(game, "reclaimStop", mark + 1)
  T.eq(#rec, 1, "reclaimStop sent; commands: " .. cmdTrail(game, mark + 1))
  T.eq(rec[1][1], W.VEH_ID, "reclaimStop.vehId")
  T.eq(rec[1][2], runId, "reclaimStop.runId")
  -- The load must run before reclaimStop in the car.
  local loadAt, recAt
  for i = mark + 1, #codes do
    if not loadAt and isLoadCmd(codes[i]) then loadAt = i end
    if not recAt and parseCmd(codes[i]) == "reclaimStop" then recAt = i end
  end
  T.ok(loadAt and recAt and loadAt < recAt, "load queued before reclaimStop")
  local n = stepUntil(game, function(g) return #msgsOf(g, "stopping", msgMark + 1) > 0 end, 10)
  T.ok(n, "car reported stopping")
  T.eq(msgsOf(game, "stopping", msgMark + 1)[1].reason, "reclaim", "stopping.reason")
  local m, seen = stepUntilState(game, "parked", 60)
  T.ok(m, "GE reaches parked; states: " .. table.concat(seen, " "))
  T.eq(game.venv.ai.isDriving(), false, "AI no longer drives")
end)

T.test("Ctrl+R fallback: GE knowledge older than 5 s -> no reclaimStop", function()
  local game = newGame()
  startRun(game)
  game.vehicleFrozen = true
  S.steps(game, 6 * 60)
  removeLoaded(game.venv, "fearless_vdrive")
  removeLoaded(game.venv, "fearless_vinput")
  W.reloadVehicle(game)
  game.vehicleFrozen = false
  local mark = #game.sent
  E.hook(game.genv, "onVehicleSpawned", W.VEH_ID)
  S.steps(game, 5)
  T.eq(#sentCmds(game, "reclaimStop", mark + 1), 0, "no reclaimStop with 6 s old knowledge; commands: "
    .. cmdTrail(game, mark + 1))
end)

-- modScript, actions file, hygiene -------------------------------------------------

T.test("modScript flags fearless_log and fearless_main manual", function()
  local game = W.gameLikeGE()
  W.runModScript(game)
  local modes = {}
  for _, m in ipairs(game.manual) do modes[m[1]] = m[2] end
  for _, name in ipairs({"fearless_log", "fearless_main"}) do
    T.eq(modes[name], "manual", name .. " flagged manual")
  end
end)

local function readActions()
  local f = io.open(ACTIONS_FILE, "r")
  T.ok(f, "actions file exists: " .. ACTIONS_FILE)
  local data = f:read("*a")
  f:close()
  local ok, decoded = pcall(json.decode, data)
  T.ok(ok, "actions file is valid JSON: " .. tostring(decoded))
  T.eq(type(decoded), "table", "actions file is a JSON object")
  local list = {}
  if decoded[1] ~= nil then
    for _, a in ipairs(decoded) do list[#list + 1] = {name = a.name or "?", def = a} end
  else
    for name, def in pairs(decoded) do list[#list + 1] = {name = name, def = def} end
  end
  table.sort(list, function(a, b) return tostring(a.name) < tostring(b.name) end)
  return list
end

T.test("actions file: valid JSON, eight tlua actions with title/desc and no default bindings", function()
  local list = readActions()
  T.eq(#list, 8, "eight actions (0.4.4: the shadow log's fearless_watch; 0.4.18: the two mark keys; data-collection mode key)")
  for _, a in ipairs(list) do
    local d = a.def
    T.eq(type(d), "table", a.name .. " is an object")
    T.eq(d.ctx, "tlua", a.name .. ".ctx")
    T.eq(type(d.title), "string", a.name .. ".title")
    T.ok(d.title ~= "", a.name .. ".title not empty")
    T.eq(type(d.desc), "string", a.name .. ".desc")
    T.eq(type(d.onDown), "string", a.name .. ".onDown")
    for k in pairs(d) do
      T.ok(not tostring(k):lower():find("bind"), a.name .. ": no default binding field (" .. tostring(k) .. ")")
    end
  end
end)

T.test("actions file: each onDown calls its fearless_main/fearless_menu function and is safe without them", function()
  local list = readActions()
  local game = newGame()
  local M = main(game)
  local calls = {}
  for _, fname in ipairs({"toggle", "aggressionUp", "aggressionDown", "toggleWatch"}) do
    M[fname] = function() calls[#calls + 1] = fname end
  end
  M.mark = function(kind) calls[#calls + 1] = "mark_" .. tostring(kind) end
  M.toggleDataMode = function() calls[#calls + 1] = "toggleDataMode" end
  rawset(game.genv, "fearless_menu", {open = function() calls[#calls + 1] = "open" end})
  local called = {}
  for _, a in ipairs(list) do
    local before = #calls
    local ok, err = E.exec(game.genv, a.def.onDown)
    T.ok(ok, a.name .. ".onDown runs in GE: " .. tostring(err))
    T.eq(#calls - before, 1, a.name .. ".onDown calls exactly one function")
    called[calls[#calls]] = (called[calls[#calls]] or 0) + 1
  end
  for _, fname in ipairs({"toggle", "aggressionUp", "aggressionDown", "open", "toggleWatch", "mark_good", "mark_bad", "toggleDataMode"}) do
    T.eq(called[fname], 1, fname .. " is bound to exactly one action")
  end

  local bare = W.gameLikeGE()
  for _, a in ipairs(list) do
    local ok, err = E.exec(bare.genv, a.def.onDown)
    T.ok(ok, a.name .. ".onDown does not fail without the extensions: " .. tostring(err))
  end
  T.eq(#E.leaks(bare.genv), 0, "onDown leaks no globals: " .. table.concat(E.leaks(bare.genv), ","))
end)

T.test("hygiene: fearless_main and fearless_log define no deprecated lifecycle names and no globals", function()
  for _, name in ipairs({"fearless_main", "fearless_log"}) do
    local game = W.gameLikeGE()
    local path = E.pathFor(E.GE_DIR, name)
    local chunk, err = loadfile(path)
    T.ok(chunk, "load " .. path .. ": " .. tostring(err))
    setfenv(chunk, game.genv)
    local ok, M = pcall(chunk)
    T.ok(ok, name .. " chunk runs: " .. tostring(M))
    T.eq(type(M), "table", name .. " returns a table")
    for old in pairs(E.DEPRECATED_NAMES) do
      T.eq(M[old], nil, name .. " defines the deprecated name '" .. old .. "'")
    end
    T.eq(#E.leaks(game.genv), 0, name .. ": no globals at load: " .. table.concat(E.leaks(game.genv), ","))
  end
  local deps = {fearless_main = {"fearless_util", "fearless_log"}, fearless_log = {"fearless_util"}}
  for name, want in pairs(deps) do
    local chunk = loadfile(E.pathFor(E.GE_DIR, name))
    local game = W.gameLikeGE()
    setfenv(chunk, game.genv)
    local M = chunk()
    local have = {}
    for _, d in ipairs(M.dependencies or {}) do have[d] = true end
    for _, d in ipairs(want) do T.ok(have[d], name .. " depends on " .. d) end
  end
end)

T.test("hygiene: no leaked globals over a full run, unload clean", function()
  local game = newGame()
  startRun(game)
  S.inject(game, "throttle", 0.5, 1)
  S.steps(game, 10)
  W.switchPlayer(game)
  E.hook(game.genv, "onVehicleSwitched", W.VEH_ID, W.OTHER_ID)
  S.steps(game, 5)
  E.hook(game.genv, "onClientEndMission")
  E.unloadAll(game.genv)
  T.eq(#E.leaks(game.genv), 0, "GE leaks: " .. table.concat(E.leaks(game.genv), ","))
  T.eq(#E.leaks(game.venv), 0, "vehicle leaks: " .. table.concat(E.leaks(game.venv), ","))
end)

return T
