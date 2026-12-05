-- fearless_profiler: the GE profiling session (docs/v0.3.7-profiling-plan.md
-- 3.2, 3.7, 10.1; docs/briefs/task-9.3-design.md 4-6; task 9.3 chunk B1) on
-- the fake car with the real fearless_main, fearless_vdrive and
-- fearless_vprofile: the start's preconditions (other cars within 300 m,
-- traffic, a moving car), whole sessions on a flat field (all seven moves)
-- and in a reduced room (M1 and one M3): each move its own run, the return
-- by teleport after each, done, the drive stats untouched; and the first
-- frames after the return's reset (the spawn's parking brake is in the next
-- run's poll baseline: no override); the interruptions (task 9.3 chunk B2):
-- the player between runs, steering held at a start, damage, leaving the
-- area, a return that never arrives, Stop AI, a reset, a vehicle switch and
-- the level's end, each keeping the results so far.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local R = require("fake_rays")

local function main(game) return rawget(game.genv, "fearless_main") end
local function pf(game) return rawget(game.genv, "fearless_profiler") end

local function box(world, x0, y0, z0, x1, y1, z1)
  R.addBox(world, {min = {x = x0, y = y0, z = z0}, max = {x = x1, y = y1, z = z1}})
end

-- The car starts at the origin facing +y (world): local x forward = world y,
-- local y (left) = world -x. Walls ahead at 92 m (the straight stays under
-- maneuver.M2_MIN_L: no M2), 60 m left (M3 r 20 left fits, r 40 does not)
-- and 30 m right (no circle right; M1's right-hand lock stays clear): the
-- session is M1 and M3 r 20 left.
local function reducedRoom()
  local w = R.newWorld()
  box(w, -300, 92, 0, 300, 93, 3)
  box(w, -61, -300, 0, -60, 300, 3)
  box(w, 30, -300, 0, 31, 300, 3)
  return w
end

-- A fresh game: the fake car (in o.world), fearless_main loaded (it loads the
-- profiler and the car's side), the car's messages in game.msgs (with
-- _geFrame), the commands to the car in game.sent. o.setup(game) before
-- the load.
local function newGame(o)
  o = o or {}
  local game = W.gameLikeGE({car = {world = o.world}})
  game.msgs, game.sent = {}, {}
  local orig = game.gveh.queueLuaCommand
  game.gveh.queueLuaCommand = function(self, code)
    game.sent[#game.sent + 1] = {frame = game.frame, code = code}
    return orig(self, code)
  end
  if o.setup then o.setup(game) end
  local M = E.loadExtension(game.genv, E.GE_DIR, "fearless_main")
  local onMsg = M.onVehicleMessage
  M.onVehicleMessage = function(m)
    if type(m) == "table" and m.kind ~= "sample" then
      local c = {}
      for k, v in pairs(m) do c[k] = v end
      c._geFrame = game.frame
      game.msgs[#game.msgs + 1] = c
    end
    return onMsg(m)
  end
  S.steps(game, 3)
  T.ok(pf(game), "fearless_main loads fearless_profiler")
  return game
end

local function trail(game)
  local out = {}
  for _, m in ipairs(game.msgs) do
    if m.kind ~= "learn" and m.kind ~= "learn_obs" and m.kind ~= "profile" and m.kind ~= "learn_skip" then
      out[#out + 1] = tostring(m.kind) .. "(" .. tostring(m.reason or m.why or m.move) .. ")"
    end
  end
  local st = pf(game).state()
  return "phase " .. tostring(st.phase) .. " reason " .. tostring(st.reason) .. " | car: " .. table.concat(out, " ")
end

local function msgsOf(game, kind, runId)
  local out = {}
  for _, m in ipairs(game.msgs) do
    if m.kind == kind and (runId == nil or m.run_id == runId) then out[#out + 1] = m end
  end
  return out
end

-- Preconditions ----------------------------------------------------------------------

T.test("profiler: another car 250 m away -> cars; 350 m away -> the session starts", function()
  local game = newGame()
  W.addVehicle(game, 4242, {250, 0, 0})
  local ok, why = pf(game).start()
  T.eq(ok, false, "refused")
  T.eq(why, "cars", "reason")
  T.ok(not pf(game).active(), "not active")

  game = newGame()
  W.addVehicle(game, 4242, {0, 350, 0})
  ok, why = pf(game).start()
  T.ok(ok, "starts at 350 m: " .. tostring(why))
  T.eq(pf(game).state().phase, "priors", "asks the car for its priors")
  S.steps(game, 4)
  T.eq(pf(game).state().phase, "checking", "the car's priors arrive: the space check runs; " .. trail(game))
  T.ok(pf(game).state().rays > 0, "rays cast")
  T.ok(pf(game).stop("test"), "stop")
  T.eq(pf(game).state().reason, "test", "stopped")
  T.ok(not pf(game).stop("again"), "stop is idempotent")
end)

T.test("profiler: traffic on -> traffic", function()
  local game = newGame({setup = function(g)
    rawset(g.genv, "gameplay_traffic", {getState = function() return "on" end, getTrafficAmount = function() return 3 end})
  end})
  local ok, why = pf(game).start()
  T.eq(ok, false, "refused")
  T.eq(why, "traffic", "reason")
end)

T.test("profiler: a moving car -> moving", function()
  local game = newGame()
  local FC = require("fake_car")
  FC.place(game.car, 0, 0, math.pi / 2, 1)
  local ok, why = pf(game).start()
  T.eq(ok, false, "refused")
  T.eq(why, "moving", "reason")
end)

-- Session ------------------------------------------------------------------------------

-- One whole session in world (default a flat field), run once per world
-- for the tests below. Per frame it records the teleports and the local
-- parking brake right after each and right before the vehicle frame that
-- runs each start command (the run's poll baseline).
local sessions = {}
local function runSession(name, world)
  if sessions[name] then return sessions[name] end
  local game = newGame({world = world})
  local pr = rawget(game.genv, "fearless_profiles")
  local runs0 = pr.forVehicle(game.gveh).stats.runs
  local ok, why = pf(game).start()
  T.ok(ok, "session starts: " .. tostring(why))
  local obs = {starts = {}, teleports = {}, runs0 = runs0}
  local maxFrames = 60 * 400
  local nTele = 0
  for _ = 1, maxFrames do
    local startQueued = false
    for _, code in ipairs(game.vehQueue) do
      if code:find("fearless_vdrive.start(", 1, true) then startQueued = true end
    end
    if startQueued then
      local li = rawget(game.venv, "input").lastInputs["local"] or {}
      obs.starts[#obs.starts + 1] = {frame = game.frame + 1, pb = li.parkingbrake}
    end
    S.step(game)
    if #(game.teleports or {}) > nTele then
      nTele = #game.teleports
      local li = rawget(game.venv, "input").lastInputs["local"] or {}
      obs.teleports[#obs.teleports + 1] = {frame = game.frame, pb = li.parkingbrake,
        pbVal = rawget(game.venv, "input").state.parkingbrake.val}
    end
    if not pf(game).active() then break end
  end
  obs.state = pf(game).state()
  obs.runs1 = pr.forVehicle(game.gveh).stats.runs
  sessions[name] = {game = game, obs = obs}
  return sessions[name]
end

local function flatSession() return runSession("flat", R.newWorld()) end

-- The session's moves: each its own run (driver profile), parked and
-- reported, a teleport back to the start after each, nothing stopped.
local function checkSession(s, moves)
  local game, obs = s.game, s.obs
  local st = obs.state
  local n = #moves
  T.eq(st.phase, "done", "session done; " .. trail(game))
  T.eq(st.reason, "done", "reason")
  T.eq(table.concat(st.plans, " "), table.concat(moves, " "), "moves")
  T.eq(#st.results, n, "results")
  T.eq(st.results[1].move, "m1", "M1 first")
  T.eq(st.results[1].why, "done", "M1 done; " .. trail(game))
  local started = msgsOf(game, "started")
  T.eq(#started, n, "runs started; " .. trail(game))
  local ids = {}
  for i, m in ipairs(started) do
    T.eq(m.drv, "profile", "run " .. i .. " driver")
    T.ok(not ids[m.run_id], "each move its own run")
    ids[m.run_id] = true
  end
  T.eq(#msgsOf(game, "parked"), n, "every move parked")
  T.eq(#msgsOf(game, "maneuver"), n, "every move reported")
  T.eq(#obs.teleports, n, "a teleport after each move")
  T.eq(#obs.starts, n, "start commands")
  for i = 2, n do
    T.ok(obs.teleports[i - 1].frame < obs.starts[i].frame, "move " .. i .. " starts after the return")
  end
  T.eq(obs.runs1, obs.runs0, "stats.runs unchanged")
  T.eq(main(game).getState().state, "manual", "GE mirror back to manual")
  T.eq(#msgsOf(game, "stopped"), 0, "no run stopped; " .. trail(game))
  for _, t in ipairs(game.teleports) do
    T.ok(math.abs(t.x) < 1e-9 and math.abs(t.y) < 1e-9, "the return is to the start pose")
  end
end

T.test("profiler: flat field session: M1, M2a, M2b, M3 20/40/80/150, each its own run, a teleport after each, done", function()
  local s = flatSession()
  checkSession(s, {"m1", "m2a", "m2b", "m3/20/1", "m3/40/1", "m3/80/1", "m3/150/1"})
  local st = s.obs.state
  T.ok(st.results[2].brakeA and st.results[3].brakeA, "M2a and M2b measured their braking")
  T.ok(st.rays > 0 and st.rays <= 40000, "rays " .. st.rays)
end)

T.test("profiler: reduced room session: M1 then M3 r 20 left", function()
  checkSession(runSession("reduced", reducedRoom()), {"m1", "m3/20/1"})
end)

T.test("profiler: first frames after the reset: the spawn's parking brake in the next run's baseline, no override", function()
  local s = flatSession()
  local game, obs = s.game, s.obs
  T.ok(#obs.teleports >= 1 and #obs.starts >= 2, "teleport and next start seen; " .. trail(game))
  T.eq(obs.teleports[1].pb, 1, "the reset wrote lastInputs.local.parkingbrake = 1")
  T.eq(obs.teleports[1].pbVal, 1, "input.state.parkingbrake.val = 1")
  T.eq(obs.starts[2].pb, 1, "the next run's start sees parkingbrake 1 (its poll baseline)")
  local second = msgsOf(game, "started")[2]
  T.ok(second, "the next run started")
  if not second then return end
  local sFrame = second._geFrame
  for _, kind in ipairs({"override", "refused"}) do
    for _, m in ipairs(msgsOf(game, kind)) do
      T.ok(m._geFrame > sFrame + 10, kind .. " in the next run's first 10 frames (frame " .. m._geFrame .. ")")
    end
  end
  T.eq(#msgsOf(game, "override"), 0, "no override in the session")
  T.eq(#msgsOf(game, "refused"), 0, "no refusal in the session")
end)

-- Interruptions (docs/briefs/task-9.3-design.md 4, 6) ---------------------------------------

local FC = require("fake_car")
local FI = require("fake_input")

-- A reduced-room session (M1 then M3 r 20 left) with o.onFrame(game, ctx)
-- before every frame; ctx: phase, started (the runs' started messages),
-- tele (teleports), frame. Runs until the session ends, then 120 frames
-- more (ctx.after: started and teleports when it ended).
local function interrupted(o)
  local game = newGame({world = o.world or reducedRoom(), setup = o.setup})
  if o.adapt then o.adapt(game) end
  local ok, why = pf(game).start()
  T.ok(ok, "session starts: " .. tostring(why))
  local ctx = {}
  for _ = 1, 60 * 400 do
    ctx.phase = pf(game).state().phase
    ctx.started = #msgsOf(game, "started")
    ctx.tele = #(game.teleports or {})
    ctx.frame = game.frame
    if o.onFrame then o.onFrame(game, ctx) end
    S.step(game)
    if not pf(game).active() then break end
  end
  ctx.after = {started = #msgsOf(game, "started"), tele = #(game.teleports or {}), sent = #game.sent,
    t = game.t, frame = game.frame}
  S.steps(game, 120)
  return game, pf(game).state(), ctx
end

-- The session ended after its first move (M1, finished): M1's result kept,
-- the saved profile has M1's G0, no run started after the end.
local function m1Kept(game, st, ctx, label)
  T.eq(#st.results, 1, label .. ": one result")
  T.eq(st.results[1] and st.results[1].move, "m1", label .. ": M1's result kept")
  T.eq(st.results[1] and st.results[1].why, "done", label .. ": M1 done; " .. trail(game))
  local p = rawget(game.genv, "fearless_profiles").forVehicle(game.gveh)
  T.ok(type(p.steer) == "table" and type(p.steer.g0) == "number", label .. ": the saved profile has M1's G0")
  T.eq(#msgsOf(game, "started"), ctx.after.started, label .. ": no run started after the end")
  T.eq(#(game.teleports or {}), ctx.after.tele, label .. ": no teleport after the end")
  T.eq(main(game).getState().state, "manual", label .. ": GE mirror manual")
end

-- The first frame (once) where pred(game, ctx) holds.
local function once(pred, act)
  local done = false
  return function(game, ctx)
    if not done and pred(game, ctx) then
      done = true
      act(game, ctx)
    end
  end
end

local function settlingAfter(n) return function(_, ctx) return ctx.phase == "settling" and ctx.tele == n end end
-- Move n driving (its run started, k frames on).
local function driving(n, k)
  local seen
  return function(game, ctx)
    if ctx.phase ~= "running" or ctx.started ~= n then return false end
    seen = seen or game.frame
    return game.frame - seen >= k
  end
end

T.test("profiler: the player moves the car after the return -> stopped player, M1 kept, no new run", function()
  local game, st, ctx = interrupted({onFrame = once(settlingAfter(1), function(g)
    FC.place(g.car, g.car.x, g.car.y + 0.5, g.car.th, 3)
  end)})
  T.eq(st.phase, "stopped", "stopped; " .. trail(game))
  T.eq(st.reason, "player", "reason")
  T.eq(ctx.after.started, 1, "only M1 started")
  m1Kept(game, st, ctx, "player")
end)

T.test("profiler: steering held when the next run starts -> refused input_held -> stopped player", function()
  local game, st, ctx = interrupted({onFrame = once(settlingAfter(1), function(g)
    S.inject(g, "steering", 0.2, FI.FILTER_PAD)
  end)})
  T.eq(st.reason, "player", "reason; " .. trail(game))
  local refused = msgsOf(game, "refused")
  T.eq(#refused, 1, "the car refused the next run")
  T.eq(refused[1] and refused[1].reason, "input_held", "input_held")
  T.eq(st.i, 2, "the second move was asked for")
  m1Kept(game, st, ctx, "steering")
end)

-- Damage the car's way: beamstate.damage up by more than the profile's
-- freeze limit (vdrive: profile_frozen; vprofile aborts the move: damage).
local function knock(game)
  local bs = rawget(game.venv, "beamstate")
  bs.damage = (bs.damage or 0) + 1500
end

-- The run's damage baseline needs a number at its start.
local function undamaged(game) rawget(game.venv, "beamstate").damage = 0 end

T.test("profiler: damage twice in a row -> stopped crash; once then clean -> the session goes on", function()
  local k1, k2 = once(driving(1, 30), knock), once(driving(2, 30), knock)
  local game, st, ctx = interrupted({adapt = undamaged, onFrame = function(g, c) k1(g, c) k2(g, c) end})
  T.eq(st.phase, "stopped", "stopped; " .. trail(game))
  T.eq(st.reason, "crash", "reason")
  T.eq(#st.results, 2, "both moves' results kept")
  T.eq(st.results[1].why, "damage", "M1 aborted: damage")
  T.ok(st.results[1].hit and st.results[2].hit, "both hits counted")
  T.eq(#msgsOf(game, "profile_frozen"), 2, "two profile_frozen")
  T.eq(#(game.teleports or {}), 1, "no return after the second hit")
  T.eq(ctx.after.started, 2, "no third run")

  game, st = interrupted({adapt = undamaged, onFrame = once(driving(1, 30), knock)})
  T.eq(st.phase, "done", "one hit: the session goes on to its end; " .. trail(game))
  T.eq(#st.results >= 2 and st.results[1].why, "damage", "M1 damaged")
  T.ok(not st.results[#st.results].hit, "the last move clean")
end)

T.test("profiler: the car pushed sideways out of the move's area -> stopped area, no teleport", function()
  local game, st, ctx = interrupted({onFrame = once(driving(1, 60), function(g)
    FC.place(g.car, g.car.x + 25, g.car.y, g.car.th, FC.speed(g.car))
  end)})
  T.eq(st.phase, "stopped", "stopped; " .. trail(game))
  T.eq(st.reason, "area", "reason")
  T.eq(#st.results, 1, "M1's result kept")
  T.eq(st.results[1].why, "area", "M1 why area")
  T.eq(#(game.teleports or {}), 0, "no teleport")
  T.eq(ctx.after.started, 1, "no new run")
  T.eq(main(game).getState().state, "parked", "the car stays parked where the move ended (design 4)")
end)

T.test("profiler: a teleport that never arrives -> return_failed after 5 s", function()
  local tSettle
  local game, st, ctx = interrupted({
    adapt = function(g) pf(g).setWorld({teleport = function() return true end}) end,
    onFrame = function(g, c) if c.phase == "settling" and not tSettle then tSettle = g.t end end})
  T.eq(st.phase, "stopped", "stopped; " .. trail(game))
  T.eq(st.reason, "return_failed", "reason")
  T.ok(tSettle, "the session waited for the return")
  if tSettle then T.near(ctx.after.t - tSettle, 5, 0.3, "after 5 s") end
  T.eq(#st.results, 1, "M1's result kept")
  T.eq(ctx.after.started, 1, "no new run")
end)

local function sentSince(game, n0, pat)
  local out = {}
  for j = n0 + 1, #game.sent do
    if game.sent[j].code:find(pat, 1, true) then out[#out + 1] = game.sent[j].code end
  end
  return out
end

T.test("profiler: Stop AI mid-run and between runs -> stopped button, no new run, the car released", function()
  local n0
  local game, st, ctx = interrupted({onFrame = once(driving(1, 30), function(g)
    n0 = #g.sent
    main(g).toggle()
  end)})
  T.eq(st.reason, "button", "mid-run: reason; " .. trail(game))
  T.eq(#st.results, 0, "mid-run: the move had no result")
  T.eq(ctx.after.started, 1, "mid-run: no new run")
  T.ok(n0 and #sentSince(game, n0, "release(") == 1, "mid-run: the car released")
  T.ok(n0 and #sentSince(game, n0, "release(") == 1 and sentSince(game, n0, "release(")[1]:find("button", 1, true),
    "mid-run: released with button")
  T.eq(#sentSince(game, n0 or 0, ".start("), 0, "mid-run: no start command after the stop")
  T.eq(main(game).getState().state, "manual", "mid-run: GE mirror manual")
  T.eq(#msgsOf(game, "stopped"), 0, "mid-run: no run stopped on the car")

  game, st, ctx = interrupted({onFrame = once(settlingAfter(1), function(g)
    n0 = #g.sent
    main(g).toggle()
  end)})
  T.eq(st.reason, "button", "between runs: reason; " .. trail(game))
  m1Kept(game, st, ctx, "between runs")
  T.eq(#sentSince(game, n0, ".start("), 0, "between runs: Stop AI starts nothing")
end)

T.test("profiler: a reset mid-run -> stopped reset", function()
  local game, st, ctx = interrupted({onFrame = once(driving(1, 30), function(g) W.resetVehicle(g) end)})
  T.eq(st.phase, "stopped", "stopped; " .. trail(game))
  T.eq(st.reason, "reset", "reason")
  T.eq(ctx.after.started, 1, "no new run")
  T.eq(#(game.teleports or {}), 0, "no teleport")
  T.eq(main(game).getState().state, "manual", "GE mirror manual")
end)

-- Codex 0.3.7: a move starts only from the checked pose; the car moved
-- (a reset or a drive) during the space check, when no run is active.
T.test("profiler: the car moved during the space check -> stopped moved, no run started", function()
  local game, st, ctx = interrupted({onFrame = once(function(_, c) return c.phase == "checking" end, function(g)
    FC.place(g.car, g.car.x + 20, g.car.y + 20, g.car.th, 0)
  end)})
  T.eq(st.phase, "stopped", "stopped; " .. trail(game))
  T.eq(st.reason, "moved", "reason")
  T.eq(ctx.after.started, 0, "no run started")
  T.eq(#(game.teleports or {}), 0, "no teleport")
end)

T.test("profiler: the car turned during the space check -> stopped moved", function()
  local game, st = interrupted({onFrame = once(function(_, c) return c.phase == "checking" end, function(g)
    FC.place(g.car, g.car.x, g.car.y, g.car.th + math.rad(30), 0)
  end)})
  T.eq(st.reason, "moved", "reason; " .. trail(game))
end)

T.test("profiler: the car back 5 m lower (same x, y, heading) after a return -> stopped moved", function()
  local game, st = interrupted({onFrame = once(settlingAfter(1), function(g)
    -- the car alone 5 m lower (the road under a bridge); the scan's world stays
    local w = g.car.world
    g.car.world = setmetatable({ground = function(x, y) return w.ground(x, y) - 5 end}, {__index = w})
    FC.publish(g.car)
  end)})
  T.eq(st.reason, "moved", "reason; " .. trail(game))
end)

T.test("profiler: vehicle switch and level end -> stopped vehicle / level", function()
  local game, st, ctx = interrupted({onFrame = once(driving(1, 30), function(g)
    W.switchPlayer(g)
    E.hook(g.genv, "onVehicleSwitched", W.VEH_ID, W.OTHER_ID)
  end)})
  T.eq(st.reason, "vehicle", "switch: reason; " .. trail(game))
  T.eq(ctx.after.started, 1, "switch: no new run")
  T.eq(main(game).getState().state, "manual", "switch: GE mirror manual")

  game, st, ctx = interrupted({onFrame = once(settlingAfter(1), function(g)
    E.hook(g.genv, "onClientEndMission")
  end)})
  T.eq(st.reason, "level", "level end: reason; " .. trail(game))
  m1Kept(game, st, ctx, "level end")
end)
