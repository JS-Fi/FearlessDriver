-- GE side of the own driver (docs/v0.3-plan.md 4, 5.1, 5.5, 8): the driver
-- choice, the route window from the GPS route (with the start, every 0.5 s or
-- 50 m, at once after the car's map rebuild, none while stopping), the
-- traffic and route refusals, the car's new messages and reasons, and the log
-- fields drv and plan. fearless_main runs with the real vehicle side
-- (fearless_vdrive + fearless_vown) on the fake car; core_groundMarkers'
-- route tracking is W.trackGpsRoute before every frame.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local FC = require("fake_car")

local H = require("ge_drive")
local track, main, vown, geState, copy, capture, newGame, step, stepUntil, sentCmds, seqOf, events, screenHas, trail, startOwn =
  H.track, H.main, H.vown, H.geState, H.copy, H.capture, H.newGame, H.step, H.stepUntil, H.sentCmds, H.seqOf, H.events, H.screenHas, H.trail, H.startOwn

-- Start and route window ---------------------------------------------------------

T.test("own driver: toggle sends start with the route window; started(drv own) -> driving", function()
  local game = newGame()
  local s0 = #game.screen
  main(game).toggle()
  local starts = sentCmds(game, "start")
  T.eq(#starts, 1, "one start")
  local code = starts[1].code
  T.ok(code:find('driver = "own"', 1, true), "driver own: " .. code:sub(1, 120))
  T.ok(code:find("goalDist = nil", 1, true), "600 m route: the goal is beyond the 300 m window")
  local pts = H.parsePts(code)
  local x1, y1 = pts[1] and pts[1].x, pts[1] and pts[1].y
  T.ok(math.abs(tonumber(x1)) < 0.01 and math.abs(tonumber(y1) + 10) < 0.01,
    "the window starts 10 m behind the car: " .. tostring(x1) .. ", " .. tostring(y1))
  local nPts = #pts
  T.ok(nPts >= 60 and nPts <= 70, "a point every 5 m over 310 m: " .. nPts)
  local sent = events(game, "ai_start_sent")[1]
  T.ok(sent and sent.rec.seq and sent.rec.pts == nPts and sent.rec.len == 310, "ai_start_sent logs the window")
  T.ok(stepUntil(game, function(g) return geState(g) == "driving" end, 60), "driving; " .. trail(game))
  T.ok(screenHas(game, "own AI driving", s0), "notice 'own AI driving'; " .. trail(game))
  T.eq(main(game).getState().run_driver, "own", "GE mirrors the run's driver")
  local on = events(game, "ai_on")[1]
  T.ok(on and on.rec.drv == "own", "ai_on carries drv own")
  T.eq(vown(game).debugState().seq, sent.rec.seq, "the car took the start window")
end)

T.test("own driver: a new window every 0.5 s while driving, seq growing, each taken by the car", function()
  local game = newGame()
  startOwn(game)
  local from = #game.sent + 1
  for _ = 1, 180 do step(game) end
  local sets = sentCmds(game, "setPath", from)
  T.ok(#sets >= 5 and #sets <= 7, "about 6 windows in 3 s: " .. #sets)
  local prev = nil
  for i, s in ipairs(sets) do
    local seq = seqOf(s.code)
    T.ok(seq and (not prev or seq > prev), "seq grows at window " .. i)
    if i > 1 then T.ok(s.t - sets[i - 1].t >= 0.5 - 1e-9, "at least 0.5 s apart") end
    prev = seq
  end
  T.eq(vown(game).debugState().seq, prev, "the car holds the newest window")
  for _, e in ipairs(events(game, "path")) do T.eq(e.rec.why, "timer", "periodic windows") end
  T.eq(#sentCmds(game, "setStopPoint"), 0, "no setStopPoint for the own driver")
end)

T.test("own driver: the car's map rebuild -> a window at once, no reroute", function()
  local game = newGame()
  startOwn(game)
  step(game)
  local from, e0 = #game.sent + 1, #game.events + 1
  W.rebuildMap(game)
  step(game)
  local sets = sentCmds(game, "setPath", from)
  T.eq(#sets, 1, "one window in the hook's frame")
  local path = events(game, "path", e0)[1]
  T.ok(path and path.rec.why == "map_update", "logged as map_update")
  local mu = events(game, "map_update", e0)[1]
  T.ok(mu and mu.rec.window == true and mu.rec.seq == seqOf(sets[1].code), "map_update event with the seq")
  T.eq(#sentCmds(game, "reroute", from), 0, "no game AI reroute")
  step(game)
  T.eq(vown(game).debugState().seq, seqOf(sets[1].code), "the car took it")
end)

T.test("own driver: an Earth rebase -> a window at once (why rebase) and a rebase event", function()
  local game = newGame()
  startOwn(game)
  step(game)
  local from, e0 = #game.sent + 1, #game.events + 1
  main(game).onBeamNGEarthRebased({distance = 15012.34})
  local sets = sentCmds(game, "setPath", from)
  T.eq(#sets, 1, "one window in the hook")
  local path = events(game, "path", e0)[1]
  T.ok(path and path.rec.why == "rebase", "logged as rebase")
  local rb = events(game, "rebase", e0)[1]
  T.ok(rb and rb.rec.window == true and rb.rec.seq == seqOf(sets[1].code) and rb.rec.distance == 15012.3,
    "rebase event with the seq and distance")
end)

T.test("own driver: an Earth rebase in manual driving logs it and sends no window", function()
  local game = newGame()
  local from, e0 = #game.sent + 1, #game.events + 1
  main(game).onBeamNGEarthRebased(nil)
  T.eq(#sentCmds(game, "setPath", from), 0, "no window")
  local rb = events(game, "rebase", e0)[1]
  T.ok(rb and rb.rec.window == false and rb.rec.distance == nil, "rebase event without a window")
end)

T.test("own driver: moving 50 m within 0.5 s -> a window at once (why moved)", function()
  local game = newGame()
  startOwn(game)
  local n0 = #sentCmds(game, "setPath")
  T.ok(stepUntil(game, function(g) return #sentCmds(g, "setPath") > n0 end, 40), "a periodic window")
  local e0 = #game.events + 1
  local car = game.car
  FC.place(car, car.x, car.y + 60, car.th, FC.speed(car))
  step(game)
  local path = events(game, "path", e0)[1]
  T.ok(path and path.rec.why == "moved", "a window right after the jump: " .. tostring(path and path.rec.why))
end)

T.test("own driver: no windows while stopping (the car keeps the window it stops on)", function()
  local game = newGame()
  local id = startOwn(game)
  main(game).onVehicleMessage({kind = "stopping", run_id = id, veh_id = W.VEH_ID, reason = "watchdog", vframe = 0})
  T.eq(geState(game), "stopping", "GE mirrors stopping")
  local from = #game.sent + 1
  for _ = 1, 60 do step(game) end
  T.eq(#sentCmds(game, "setPath", from), 0, "no setPath while stopping")
  T.ok(#sentCmds(game, "heartbeat", from) > 0, "heartbeats go on")
end)

-- Refusals -----------------------------------------------------------------------

local function trafficStubs(state, amount, parked)
  return function(game)
    rawset(game.genv, "gameplay_traffic", {getState = function() return state end,
      getTrafficAmount = function() return amount end})
    rawset(game.genv, "gameplay_parking", {getParkedCarsAmount = function() return parked end})
  end
end

for _, case in ipairs({{"traffic on", "on", 5, 0, "traffic"}, {"traffic spawning", "spawning", 0, 0, "traffic"},
  {"parked cars", "off", 0, 3, "parked"}}) do
  T.test("own driver: " .. case[1] .. " -> the own AI starts, traffic logged", function()
    local game = newGame({setup = trafficStubs(case[2], case[3], case[4])})
    local s0 = #game.screen
    main(game).toggle()
    for _ = 1, 5 do step(game) end
    local starts = sentCmds(game, "start")
    T.eq(#starts, 1, "started: " .. trail(game))
    T.ok(starts[1] and starts[1].code:find('driver = "own"', 1, true), "an own AI start")
    T.ok(geState(game) ~= "manual", "not refused: " .. tostring(geState(game)))
    T.ok(not screenHas(game, "traffic or parked cars", s0), "no refusal notice")
    T.eq(#events(game, "ai_refused"), 0, "nothing refused")
    local tr = events(game, "traffic")[1]
    T.ok(tr and tr.rec.source == "ge" and tr.rec.active == case[5], "the GE traffic record: " .. tostring(tr and tr.rec.active))
  end)
end

T.test("traffic off and no parked cars -> the own AI starts; the game AI starts with traffic on", function()
  local game = newGame({setup = trafficStubs("off", 0, 0)})
  main(game).toggle()
  T.eq(#sentCmds(game, "start"), 1, "own start with traffic off")
  local busy = newGame({setup = trafficStubs("on", 8, 4)})
  busy.genv.fearless_main.setDriver("game")
  busy.genv.fearless_main.toggle()
  local starts = sentCmds(busy, "start")
  T.eq(#starts, 1, "the game AI does not refuse traffic")
  T.ok(not starts[1].code:find('driver = "own"', 1, true), "a game AI start")
end)

T.test("own driver: no GPS route -> refused no_route, nothing sent", function()
  local game = newGame()
  W.clearGpsRoute(game)
  local s0 = #game.screen
  main(game).toggle()
  T.eq(#sentCmds(game, "start"), 0, "no start")
  T.ok(screenHas(game, "GPS destination", s0), "notice")
  local r = events(game, "ai_refused")[1]
  T.ok(r and r.rec.reason == "no_route" and r.rec.drv == "own", "logged")
end)

T.test("own driver: car far off the GPS route -> the car refuses off_route, GE manual with a notice", function()
  local game = newGame({car = {x = 12, y = 0}})
  local s0 = #game.screen
  main(game).toggle()
  T.ok(stepUntil(game, function(g) return geState(g) == "manual" end, 30), "manual")
  T.ok(screenHas(game, "drive onto the GPS route", s0), "notice; " .. trail(game))
end)

-- Drive, park, lost route -----------------------------------------------------------

T.test("own driver end to end: drives to the GPS goal and parks 'arrived'; log has drv, plan, calibrated", function()
  local game = newGame({segments = {{len = 60}, {r = 50, deg = 60, right = true}, {len = 60}}})
  local s0 = #game.screen
  startOwn(game)
  T.ok(events(game, "ai_start_sent")[1].rec.goal_dist, "goal in the first window")
  T.ok(stepUntil(game, function(g) return geState(g) == "parked" end, 60 * 60), "parked; " .. trail(game))
  local parked = nil
  for _, m in ipairs(game.msgs) do if m.kind == "parked" then parked = m end end
  T.ok(parked and parked.reason == "arrived", "parked arrived; " .. trail(game))
  T.ok(screenHas(game, "arrived", s0), "notice 'arrived'")
  local d = math.sqrt((game.car.x - game.goal.x) ^ 2 + (game.car.y - game.goal.y) ^ 2)
  T.ok(d < 8, "stopped at the goal: " .. string.format("%.1f m", d))
  local cal = events(game, "calibrated")[1]
  T.ok(cal and type(cal.rec.g0) == "number" and cal.rec.measured == true, "calibrated logged")
  T.eq(cal.rec.drv, "own", "events carry drv")
  local own, plan = 0, nil
  for _, s in ipairs(game.samples) do
    if s.drv == "own" then
      own = own + 1
      if s.plan and s.plan.mode == "drive" then plan = s.plan end
    end
  end
  T.ok(own > 20, "samples with drv own: " .. own)
  T.ok(plan and type(plan.v) == "number" and type(plan.k) == "number" and plan.f == 0.7
    and type(plan.lat_err) == "number", "samples carry the plan {v, k, f, lat_err, mode}")
  -- samples come at 20 Hz: wait for the first one after parking
  local n0 = #game.samples
  T.ok(stepUntil(game, function(g) return #g.samples > n0 end, 6), "a sample after parking")
  T.eq(game.samples[#game.samples] and game.samples[#game.samples].drv or "player", "player", "parked: drv player")
end)

T.test("own driver: GPS route gone mid-run -> path_missing once, no windows, stops at the window end", function()
  local game = newGame({segments = {{len = 1500}}})
  local s0 = #game.screen
  startOwn(game)
  T.ok(stepUntil(game, function(g) return FC.speed(g.car) > 10 end, 60 * 20), "up to speed")
  local lastPath = events(game, "path")
  lastPath = lastPath[#lastPath]
  T.ok(lastPath, "a window was sent")
  local lastSend = sentCmds(game, "setPath")
  lastSend = lastSend[#lastSend]
  local endPts = H.parsePts(lastSend.code)
  local windowEnd = endPts[#endPts].y
  W.clearGpsRoute(game)
  local from = #game.sent + 1
  T.ok(stepUntil(game, function(g) return geState(g) == "parked" end, 60 * 60), "parked; " .. trail(game))
  T.eq(#sentCmds(game, "setPath", from), 0, "no windows without a GPS route")
  T.eq(#events(game, "path_missing"), 1, "path_missing logged once")
  local parked = nil
  for _, m in ipairs(game.msgs) do if m.kind == "parked" then parked = m end end
  T.ok(parked and parked.reason == "path_end", "parked path_end; " .. trail(game))
  T.ok(screenHas(game, "no route ahead", s0), "notice 'no route ahead'")
  T.ok(game.car.y < windowEnd and game.car.y > windowEnd - 30,
    string.format("stopped before the window end: car %.1f, end %.1f", game.car.y, windowEnd))
end)

-- Driver choice, Ctrl+L, notices ------------------------------------------------------

T.test("driver choice: setDriver mid-run applies to the next run; unknown names are refused", function()
  local game = newGame()
  startOwn(game)
  local s0 = #game.screen
  T.ok(main(game).setDriver("game"), "setDriver game")
  T.ok(screenHas(game, "driver game AI (from the next run)", s0), "notice")
  local st = main(game).getState()
  T.ok(st.driver == "game" and st.run_driver == "own", "the run keeps its driver")
  local from = #game.sent + 1
  for _ = 1, 40 do step(game) end
  T.ok(#sentCmds(game, "setPath", from) > 0, "own windows go on")
  main(game).toggle()
  T.eq(geState(game), "manual", "released")
  for _ = 1, 3 do step(game) end
  local n0 = #sentCmds(game, "start")
  main(game).toggle()
  local starts = sentCmds(game, "start")
  T.eq(#starts, n0 + 1, "a new start")
  T.ok(not starts[#starts].code:find("driver = ", 1, true), "the next run is the game AI")
  T.ok(not main(game).setDriver("rally"), "unknown driver refused")
  T.eq(main(game).getDriver(), "game", "the choice stays")
end)

T.test("Ctrl+L mid-run: the adopted own run gets a window at once with a higher seq", function()
  local game = newGame()
  local id = startOwn(game)
  for _ = 1, 40 do step(game) end
  local before = vown(game).debugState().seq
  for _, name in ipairs({"fearless_main", "fearless_log"}) do
    local M = rawget(game.genv, name)
    if M.onExtensionUnloaded then M.onExtensionUnloaded() end
    rawset(game.genv, name, nil)
    local loaded = E.loadedNames(game.genv)
    for i = #loaded, 1, -1 do if loaded[i] == name then table.remove(loaded, i) end end
  end
  E.loadExtension(game.genv, E.GE_DIR, "fearless_main")
  local from = #game.sent + 1
  T.ok(stepUntil(game, function(g) return #sentCmds(g, "setPath", from) > 0 end, 10), "a window soon after adoption")
  local st = main(game).getState()
  T.ok(st.run_id == id and st.run_driver == "own", "own run adopted")
  local seq = seqOf(sentCmds(game, "setPath", from)[1].code)
  T.ok(seq > before, "seq above the previous GE's")
  step(game)
  T.eq(vown(game).debugState().seq, seq, "the car took it")
end)

T.test("own driver notices: refusals, stops, parks and hand-overs from the car", function()
  local cases = {
    {"refused", "input_blocked", "did not take the AI's inputs"},
    {"stopping", "lost_control", "AI lost control, stopping"},
    {"stopping", "off_road", "AI left the road, stopping"},
    {"parked", "path_end", "no route ahead"},
    {"parked", "stopped", "stopped - parking brake on"},
    {"parked", "turn_room", "sharp turn does not fit"},
    {"parked", "weird_reason", "stopped (weird_reason) - parking brake on"},
    {"parked", "arrived", "arrived - parking brake on"},
    {"stopped", "driver_error", "AI error - control returned to you"},
  }
  for _, c in ipairs(cases) do
    local game = newGame()
    local id = startOwn(game)
    local s0 = #game.screen
    main(game).onVehicleMessage({kind = c[1], run_id = id, veh_id = W.VEH_ID, reason = c[2], vframe = 0})
    T.ok(screenHas(game, c[3], s0), c[1] .. " " .. c[2] .. ": " .. table.concat(game.screen, " / ", s0 + 1))
  end
end)

local function removeLoaded(env, name)
  local loaded = E.loadedNames(env)
  for i = #loaded, 1, -1 do if loaded[i] == name then table.remove(loaded, i) end end
end

T.test("own driver Ctrl+R: the restored run stops (reload) and parks; GE follows, no reclaimStop", function()
  local game = newGame()
  startOwn(game)
  for _ = 1, 120 do step(game) end
  local from = #game.sent + 1
  W.reloadVehicle(game)
  E.hook(game.genv, "onVehicleSpawned", W.VEH_ID)
  T.ok(stepUntil(game, function(g) return geState(g) == "stopping" end, 20), "GE stopping; " .. trail(game))
  T.ok(stepUntil(game, function(g) return geState(g) == "parked" end, 60 * 20), "parked; " .. trail(game))
  T.eq(#sentCmds(game, "reclaimStop", from), 0, "no game AI reclaim for the own driver")
  T.eq(#sentCmds(game, "setPath", from), 0, "no windows to a stopping run")
end)

T.test("own driver Ctrl+R fallback: vehicle part not restored -> status, GE manual, nothing drives", function()
  local game = newGame()
  startOwn(game)
  for _ = 1, 120 do step(game) end
  for _, name in ipairs({"fearless_vdrive", "fearless_vinput", "fearless_vgame", "fearless_vown"}) do
    removeLoaded(game.venv, name)
  end
  local from = #game.sent + 1
  W.reloadVehicle(game)
  T.eq(rawget(game.venv, "fearless_vdrive"), nil, "vehicle part gone after the reload")
  E.hook(game.genv, "onVehicleSpawned", W.VEH_ID)
  T.ok(#sentCmds(game, "status", from) == 1 and #sentCmds(game, "reclaimStop", from) == 0, "status, not reclaimStop")
  T.ok(stepUntil(game, function(g) return geState(g) == "manual" end, 10), "GE manual; " .. trail(game))
  T.eq(#events(game, "reclaim_status"), 1, "logged")
end)

-- Self-tuning (c, docs/self-tune-plan.md 9): the start carries the applied values, the car stores them
-- for the run, the car's samples are classified and recorded, and the next start carries the change.
local function tuneLiteral(code)
  local lit = code:match("tune = (%b{})")
  T.ok(lit ~= nil, "the start carries tune = {...}: " .. code:sub(-200))
  local f = load("return " .. lit)
  return f and f() or {}
end

local function tuneSamples(M, game, id, n, rec, kind)
  for i = 1, n do
    local m = {kind = kind or "stand_sample", run_id = id, veh_id = W.VEH_ID, vframe = i}
    for k, v in pairs(rec) do m[k] = v end
    M.onVehicleMessage(m)
  end
end

T.test("self-tune (c): the start carries tune, the car stores it, samples are recorded, the next start has the change", function()
  local game = newGame()
  local id = startOwn(game)
  local code = sentCmds(game, "start")[1].code
  local t0 = tuneLiteral(code)
  T.eq(t0.stand_wait_s, 3.0, "the applied wait")
  T.eq(t0.standoff_s, 2.0, "the applied standoff")
  T.eq(t0.meet_free_gap, 0.6, "the applied (default: shadow) gap")
  T.eq(t0.tuned.meet_free_gap, 0.6, "the tuned values come too")
  local starts = {}
  for _, e in ipairs(events(game, "tune")) do if e.rec.what == "start" then starts[#starts + 1] = e.rec end end
  T.eq(#starts, 1, "one tune start event")
  T.eq(starts[1].applied.stand_wait_s, 3.0, "logged applied")
  T.eq(starts[1].tuned.standoff_s, 2.0, "logged tuned")
  T.eq(starts[1].run_id, id, "with the run's id")
  local car = vown(game).debugState().tune
  T.ok(type(car) == "table" and car.stand_wait_s == 3.0 and car.standoff_s == 2.0 and car.tuned.meet_free_gap == 0.6,
    "the car stores the validated values")

  local M = main(game)
  local clean = {outcome = "done", cens = true, cens_why = "passed", stood_s = 5}
  -- 2 of 3: no change yet; a stale run's sample counts for nothing
  tuneSamples(M, game, id, 2, clean)
  tuneSamples(M, game, "other-run", 5, clean)
  T.eq(#events(game, "tune"), 1, "no change yet (only the start event)")
  tuneSamples(M, game, id, 1, clean)
  local changes = {}
  for _, e in ipairs(events(game, "tune")) do if e.rec.what == "change" then changes[#changes + 1] = e.rec end end
  T.eq(#changes, 1, "the third bolder_ok moved the wait")
  T.eq(changes[1].name, "stand_wait_s", "which")
  T.eq(changes[1].new, 2.75, "one step shorter")
  T.eq(vown(game).debugState().tune.stand_wait_s, 3.0, "the running car keeps its value until the next start")
  -- the sample events are still logged as before
  local logged = 0
  for _, e in ipairs(events(game, "stand_sample")) do if e.rec.run_id == id then logged = logged + 1 end end
  T.eq(logged, 3, "the run's samples stay in the log")
  -- a meeting sample that the gap curve bound: tracked (no step before 5 samples); a veto on damage
  tuneSamples(M, game, id, 1, {decision = "drive", contact_dmg = true, bind = "meet_cap", bsrc = "gap", outcome = "passed",
    gap_min = 0.1}, "meet_sample")
  local gapCh = nil
  for _, e in ipairs(events(game, "tune")) do if e.rec.name == "meet_free_gap" then gapCh = e.rec end end
  T.ok(gapCh and gapCh.kind == "veto" and gapCh.new > gapCh.old, "the damage vetoes the gap curve: " .. tostring(gapCh))

  -- the next start carries the tuned value (the gap stays shadow: applied = default)
  M.toggle()
  T.ok(stepUntil(game, function(g) return geState(g) == "manual" end, 60), "released; " .. trail(game))
  startOwn(game)
  local starts2 = sentCmds(game, "start")
  local t1 = tuneLiteral(starts2[#starts2].code)
  T.eq(t1.stand_wait_s, 2.75, "the next start carries the new wait")
  T.eq(t1.meet_free_gap, 0.6, "a shadow param is applied at its default")
  T.ok(t1.tuned.meet_free_gap > 0.6, "its tuned value is sent for the logs")
  T.eq(vown(game).debugState().tune.stand_wait_s, 2.75, "the car stores it")
end)

-- (q137b) a car's knob_sample goes through the same route: the shadow knob moves, but the next start still applies
-- the default.
T.test("self-tune (q137b): knob_sample is classified, the shadow evade_margin moves but is applied at its default", function()
  local game = newGame()
  local id = startOwn(game)
  local M = main(game)
  local P = require("env").newEnv().require("fearless/tune").PARAMS.evade_margin
  tuneSamples(M, game, id, P.n_up - 1, {knob = "evade_margin", outcome = "clean"}, "knob_sample")
  tuneSamples(M, game, "other-run", 5, {knob = "evade_margin", outcome = "clean"}, "knob_sample")
  local function changes()
    local out = {}
    for _, e in ipairs(events(game, "tune")) do if e.rec.what == "change" then out[#out + 1] = e.rec end end
    return out
  end
  T.eq(#changes(), 0, "no change yet; a stale run's samples count for nothing")
  tuneSamples(M, game, id, 1, {knob = "evade_margin", outcome = "clean"}, "knob_sample")
  local ch = changes()
  T.eq(#ch, 1, "the n_up-th clean evade moved the margin")
  T.eq(ch[1].name, "evade_margin", "which")
  T.eq(ch[1].new, 0.55, "one step bolder (smaller)")
  local logged = 0
  for _, e in ipairs(events(game, "knob_sample")) do if e.rec.run_id == id then logged = logged + 1 end end
  T.eq(logged, P.n_up, "the run's knob samples are logged")
  M.toggle()
  T.ok(stepUntil(game, function(g) return geState(g) == "manual" end, 60), "released; " .. trail(game))
  startOwn(game)
  local starts = sentCmds(game, "start")
  local t1 = tuneLiteral(starts[#starts].code)
  T.eq(t1.evade_margin, P.default, "a shadow knob is applied at its default")
  T.eq(t1.tuned.evade_margin, 0.55, "its tuned value is sent for the logs")
end)

T.test("self-tune (c): a bad tune option is dropped by the car, never an error", function()
  local V = require("env").newEnv().require("fearless/tune")
  local out = V.sanitize({stand_wait_s = 0 / 0, standoff_s = 100, meet_free_gap = "x", tuned = 5})
  T.eq(out.stand_wait_s, nil, "NaN dropped")
  T.eq(out.standoff_s, V.PARAMS.standoff_s.max, "clamped")
  T.eq(out.meet_free_gap, nil, "string dropped")
  T.deepEq(out.tuned, {}, "a non-table tuned")
end)
