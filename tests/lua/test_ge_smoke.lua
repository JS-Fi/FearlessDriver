-- Smoke tests for the GE side of v0.2 (fearless_main, fearless_log, the
-- actions file and modScript), docs/v0.2-plan.md 5.2. The detailed run,
-- lifecycle and log tests are in test_ge_run.lua, test_ge_lifecycle.lua
-- and test_log.lua; these only check the basic paths end to end against
-- the real car part (fearless_vdrive) in the fake world.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local json = require("json")

local LOG_PREFIX = "/fearless/logs/"
local ACTIONS_PATH = "mod/fearless_driver/lua/ge/extensions/core/input/actions/fearless.json"

-- A game with fearless_main loaded; every command GE queues for the player
-- car is also collected in game.cmds.
local function newGame()
  local game = W.gameLikeGE()
  game.cmds = {}
  local veh = game.gveh
  local orig = veh.queueLuaCommand
  veh.queueLuaCommand = function(self, code)
    game.cmds[#game.cmds + 1] = code
    return orig(self, code)
  end
  E.loadExtension(game.genv, E.GE_DIR, "fearless_main")
  rawget(game.genv, "fearless_main").setDriver("game", true) -- v0.2 tests: the game AI drives
  S.steps(game, 3)
  return game
end

local function main(game) return rawget(game.genv, "fearless_main") end

local function stateOf(game) return main(game).getState().state end

local function screenHas(game, text)
  for _, m in ipairs(game.screen) do
    if m:find(text, 1, true) then return true end
  end
  return false
end

local function commandsSince(game, n, pattern)
  local out = {}
  for i = n + 1, #game.cmds do
    if not pattern or game.cmds[i]:find(pattern) then out[#out + 1] = game.cmds[i] end
  end
  return out
end

local function startDriving(game)
  W.setGpsRoute(game, {"a", "b", "c"})
  main(game).toggle()
  T.eq(stateOf(game), "starting", "state right after toggle")
  T.ok(S.runUntil(game, function(g) return stateOf(g) == "driving" end, 30), "driving within 30 frames")
end

T.test("GE smoke: toggle -> start -> started -> driving", function()
  local game = newGame()
  local before = #game.cmds
  startDriving(game)
  local starts = commandsSince(game, before, "fearless_vdrive%.start%(")
  T.eq(#starts, 1, "one start command")
  T.ok(starts[1]:find("^if fearless_vdrive then fearless_vdrive%.start%("), "guarded command: " .. starts[1])
  T.ok(starts[1]:find("{aggression = 0.6, obstacles = true, profile = {", 1, true), "aggression option: " .. starts[1])
  T.ok(#commandsSince(game, before, 'extensions%.load%("fearless_vdrive"%)') >= 1, "car part loaded before start")
  T.ok(#commandsSince(game, before, "heartbeat%(") > 0, "heartbeats sent")
  T.ok(screenHas(game, "AI driving (aggression 0.6)"), "driving notice")
  T.eq(main(game).isRunning(), true, "isRunning")
  T.eq(#game.aiLog.driveUsingPath, 1, "the car started the AI")
end)

T.test("GE smoke: no GPS route -> refusal, nothing sent to the car", function()
  local game = newGame()
  W.clearGpsRoute(game)
  local before = #game.cmds
  main(game).toggle()
  T.eq(stateOf(game), "manual", "state")
  T.ok(screenHas(game, "GPS destination"), "no_route notice")
  T.eq(#commandsSince(game, before), 0, "no command for the car")
  S.steps(game, 5)
  T.eq(#game.aiLog.driveUsingPath, 0, "AI not started")
end)

T.test("GE smoke: override -> manual without any command to the car", function()
  local game = newGame()
  startDriving(game)
  S.step(game, {beforeInput = function(g) S.inject(g, "throttle", 0.8, 1) end})
  T.ok(S.runUntil(game, function(g) return stateOf(g) == "manual" end, 5), "manual after override")
  T.ok(screenHas(game, "control returned"), "override notice")
  local before = #game.cmds
  S.steps(game, 10)
  T.eq(#commandsSince(game, before), 0, "nothing sent after the override")
  for _, c in ipairs(game.cmds) do
    T.ok(not c:find("disable%(") and not c:find("release%(") and not c:find("%.stop%("), "no answer: " .. c)
  end
end)

T.test("GE smoke: the log is valid JSONL with a header, samples and events", function()
  local game = newGame()
  startDriving(game)
  S.steps(game, 120)
  main(game).onVehicleMessage({kind = "maneuver", maneuver_kind = "lane_entry", why = "oncoming",
    run_id = main(game).getState().run_id, veh_id = W.VEH_ID, lat_peak = 7.5})
  main(game).toggle()
  S.steps(game, 5)
  rawget(game.genv, "fearless_log").flush()
  local files = {}
  for path in pairs(game.files) do
    if path:sub(1, #LOG_PREFIX) == LOG_PREFIX then files[#files + 1] = path end
  end
  T.eq(#files, 1, "one log file")
  T.ok(files[1]:match("^/fearless/logs/west_coast_usa_%d+_%d+%.jsonl$"), "file name: " .. files[1])
  local lines, samples, events = {}, 0, {}
  local routeSamples, costs = 0, {}
  for line in game.files[files[1]]:gmatch("[^\n]+") do lines[#lines + 1] = json.decode(line) end
  T.eq(lines[1].type, "header", "header first")
  T.eq(lines[1].schema, 1, "schema")
  T.eq(lines[1].mod_version, "0.4.20", "mod version")
  T.eq(lines[1].veh_id, W.VEH_ID, "header vehicle")
  for i = 2, #lines do
    local r = lines[i]
    if r.event then
      events[r.event] = true
      if r.event == "cost" then
        local key = r.side .. ":" .. r.driver
        T.ok(r.frames > 0, key)
        costs[key] = r
      elseif r.event == "maneuver" then
        T.eq(r.kind, "lane_entry", "maneuver category survives the wire kind")
        T.eq(r.maneuver_kind, nil, "wire field is removed")
        T.eq(r.lat_peak, 7.5)
      end
      T.ok(r.ge_frame and r.ge_t, "event GE fields: " .. r.event)
    else
      samples = samples + 1
      T.eq(r.kind, nil, "sample without kind")
      T.ok(r.ge_frame and r.ge_t and r.ge_state, "sample GE fields")
      T.ok(type(r.dist_to_goal) == "number", "dist_to_goal")
      T.ok(r.route == nil or (type(r.route) == "table" and #r.route <= 10), "route points")
      routeSamples = routeSamples + (r.route and 1 or 0)
    end
  end
  T.ok(samples > 20, "samples written: " .. samples)
  T.ok(routeSamples >= 1 and routeSamples < samples, "route only on some samples: " .. routeSamples)
  for _, name in ipairs({"ai_start_sent", "ai_on", "released", "maneuver", "cost"}) do
    T.ok(events[name], "event " .. name)
  end
  T.ok(costs["ge:manual"].sections.update.calls > 0)
  T.ok(costs["veh:manual"].sections.frame.calls > 0)
  T.ok(costs["veh:game AI"].sections.run.calls > 0)
  local geCost = costs["ge:game AI"]
  T.ok(geCost.sections.vehicle_message.calls > 0)
  T.ok(geCost.sections.log_encode.calls > 0)
  T.ok(geCost.sections.log_write.calls > 0)
  T.ok(geCost.rows_per_s > 0 and geCost.bytes_per_s > geCost.rows_per_s)
end)

T.test("GE smoke: both sides log a periodic manual baseline with unclamped hitches", function()
  local game = newGame()
  game.frameDt = function() return 0.4 end
  S.steps(game, 26)
  rawget(game.genv, "fearless_log").flush()

  local costs = {}
  for _, data in pairs(game.files) do
    for line in data:gmatch("[^\n]+") do
      local row = json.decode(line)
      if row.event == "cost" then
        T.eq(row.driver, "manual")
        T.eq(row.run_id, false)
        T.eq(row.max_frame_ms, 400)
        T.ok(row.over_66_ms >= 25)
        T.ok(row.fps > 2.5 and row.fps < 3)
        T.eq(costs[row.side], nil, "one periodic row per side")
        costs[row.side] = true
      end
    end
  end
  T.ok(costs.ge and costs.veh, "both VMs logged")
end)

T.test("GE smoke: an own run logs the active driver and its sections on release", function()
  local H = require("ge_drive")
  local game = H.newGame()
  H.startOwn(game)
  for _ = 1, 40 do H.step(game) end
  local runId = main(game).getState().run_id
  main(game).toggle()
  for _ = 1, 3 do H.step(game) end

  local rows = {}
  for _, e in ipairs(H.events(game, "cost")) do
    if e.rec.run_id == runId then
      T.eq(e.rec.driver, "own")
      rows[e.rec.side] = e.rec
    end
  end
  T.ok(rows.ge and rows.veh, "both VMs ended the run's window")
  T.ok(rows.ge.sections.window.calls > 0)
  for _, name in ipairs({"frame", "own_tick", "traffic", "obstacle", "drive", "window_build"}) do
    T.ok(rows.veh.sections[name].calls > 0, name)
  end
end)

T.test("GE smoke: modScript flags fearless_log and fearless_main manual", function()
  local game = W.gameLikeGE()
  W.runModScript(game)
  local flagged = {}
  for _, m in ipairs(game.manual) do flagged[m[1]] = m[2] end
  T.eq(flagged.fearless_log, "manual", "fearless_log")
  T.eq(flagged.fearless_main, "manual", "fearless_main")
  T.eq(#E.leaks(game.genv), 0, "no leaks")
end)

T.test("GE smoke: the actions file parses and calls fearless_main guardedly", function()
  local fh = assert(io.open(ACTIONS_PATH, "r"))
  local actions = json.decode(fh:read("*a"))
  fh:close()
  local calls = {}
  local n = 0
  for name, a in pairs(actions) do
    n = n + 1
    T.eq(a.cat, "gameplay", name .. " cat")
    T.eq(a.ctx, "tlua", name .. " ctx")
    T.ok(type(a.order) == "number", name .. " order")
    T.ok(type(a.title) == "string" and a.title:find("^Fearless Driver"), name .. " title")
    T.ok(type(a.desc) == "string" and #a.desc > 0, name .. " desc")
    T.eq(a.binding, nil, name .. " has no default binding")
    local ext, fn = a.onDown:match("^if (fearless_%w+) then (fearless_%w+%.%w+)%(.-%) end$")
    T.ok(ext and fn and fn:find(ext .. ".", 1, true) == 1, name .. " onDown: " .. a.onDown)
    calls[fn or "?"] = true
  end
  T.eq(n, 8, "eight actions (0.4.4: fearless_watch; queue 64: fearless_mark_good / _bad; fearless_data_mode)")
  for _, fn in ipairs({"fearless_main.toggle", "fearless_main.aggressionUp", "fearless_main.aggressionDown",
    "fearless_menu.open", "fearless_main.toggleWatch", "fearless_main.mark", "fearless_main.toggleDataMode"}) do T.ok(calls[fn], fn) end
  -- Every onDown runs without fearless_main loaded (guard) and with it.
  local game = W.gameLikeGE()
  for _, a in pairs(actions) do T.ok(E.exec(game.genv, a.onDown), "runs unloaded: " .. a.onDown) end
  E.loadExtension(game.genv, E.GE_DIR, "fearless_menu")
  for _, a in pairs(actions) do T.ok(E.exec(game.genv, a.onDown), "runs loaded: " .. a.onDown) end
  T.eq(#E.leaks(game.genv), 0, "no leaks")
end)
