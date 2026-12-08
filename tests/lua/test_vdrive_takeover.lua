-- Black-box tests for the vehicle side of v0.2 (fearless_vdrive + fearless_vinput):
-- start, car-side refusals and the takeover contract. Written from
-- docs/v0.2-plan.md (§3.1, §5, §5.1, §6.1-6.3, §8), not from the
-- implementation. Lifecycle cases (arrival, PARKED, watchdog, reset, reload,
-- foreign AI during a run, samples) live in another file.
--
-- Every test builds its own fake game. Commands go through the real vehicle
-- queue (game.vehQueue), so they run at the start of the next vehicle frame
-- like veh:queueLuaCommand in the game. Car -> GE messages are caught by a
-- stub GE extension `fearless_main`; a message queued in vehicle frame N runs
-- in GE in frame N + 1, so its vehicle frame is (receipt frame - 1).
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local FI = require("fake_input")

local KBD, PAD, DIRECT, KBD2 = FI.FILTER_KBD, FI.FILTER_PAD, FI.FILTER_DIRECT, FI.FILTER_KBD2
local NODES = {"a", "b", "c"}
local CHANNELS = {"steering", "throttle", "brake", "parkingbrake"}
local STATES = {manual = true, starting = true, driving = true, stopping = true, parked = true}
local EPS = 1e-6
local START_WINDOW = 30 -- 0.5 s at 60 Hz (§5: proof within 0.5 s)
local SETTLE = 70       -- frames run after an injection (KBD steering to 1 needs ~46)
-- Fake input smoother rates (fake_input.lua, steering lock W.STEERING_LOCK).
local RATE_MULT = 450 / W.STEERING_LOCK
local KBD_IN_RATE = math.min(2.2 * RATE_MULT, 3.68)
local PAD_MAX_RATE = 5 * RATE_MULT

-- Helpers -----------------------------------------------------------------------

-- Registers a stub extension the way E.loadExtension would (rawset keeps the
-- leak tracker quiet; the loaded list drives E.hook).
local function register(env, name, M)
  rawset(env, name, M)
  local loaded = E.loadedNames(env)
  loaded[#loaded + 1] = name
  return M
end

local function fileExists(path)
  local f = io.open(path, "r")
  if f then f:close() return true end
  return false
end

local function queue(game, code) game.vehQueue[#game.vehQueue + 1] = code end

local function near(a, b) return type(a) == "number" and math.abs(a - b) <= EPS end

-- §5.1: every message carries kind, run_id, veh_id, vframe and state.
local function checkCommon(msg)
  assert(type(msg) == "table", "vehicle message is not a table: " .. tostring(msg))
  local kind = tostring(msg.kind)
  assert(type(msg.kind) == "string", "message without kind")
  -- A manual cost window and some messages in the MANUAL state can be runless.
  local manualCost = kind == "cost" and msg.driver == "manual"
  local runless = manualCost or (msg.state == "manual" and (kind == "sample" or kind == "status" or kind == "error"))
  assert(type(msg.run_id) == "string" or (runless and msg.run_id == nil),
    kind .. ": run_id missing or not a string: " .. tostring(msg.run_id))
  assert(msg.veh_id == W.VEH_ID, kind .. ": veh_id " .. tostring(msg.veh_id) .. ", expected " .. W.VEH_ID)
  assert(type(msg.vframe) == "number" and msg.vframe >= 0 and msg.vframe % 1 == 0,
    kind .. ": vframe not a frame number: " .. tostring(msg.vframe))
  assert(STATES[msg.state], kind .. ": state " .. tostring(msg.state) .. " is not one of the §5.1 states")
end

-- Spies between fearless_vinput's wrappers and the game's functions: they are
-- installed before the mod loads, so the mod wraps them and every call that
-- reaches "the game" is recorded with all its arguments.
-- ctx.spyHooks[name](...) (optional) runs inside the spy, before the game.
local function installSpies(game, ctx)
  local input = game.venv.input
  local spy = {}
  for _, name in ipairs({"event", "kbdSteer", "padAccelerateBrake", "toggleEvent"}) do
    local list, orig = {}, input[name]
    spy[name] = list
    input[name] = function(...)
      list[#list + 1] = {frame = game.frame, n = select("#", ...), args = {...}}
      local hook = ctx.spyHooks[name]
      if hook then hook(...) end
      return orig(...)
    end
  end
  return spy
end

-- Calls that reached the game with exactly these leading arguments.
local function spyCount(list, ...)
  local want = {n = select("#", ...), ...}
  local n, last = 0, nil
  for _, c in ipairs(list) do
    local match = true
    for i = 1, want.n do
      if c.args[i] ~= want[i] then match = false break end
    end
    if match then n, last = n + 1, c end
  end
  return n, last
end

local function newCtx()
  local game = W.gameLikeGE()
  local ctx = {game = game, msgs = {}, msgFrame = {}, obs = {}, hbRun = nil, spyHooks = {}}
  register(game.genv, "fearless_main", {onVehicleMessage = function(msg)
    checkCommon(msg)
    ctx.msgs[#ctx.msgs + 1] = msg
    ctx.msgFrame[msg] = game.frame - 1
    -- Like GE: no more heartbeats once the run is back in MANUAL.
    if ctx.hbRun and msg.run_id == ctx.hbRun and msg.state == "manual" then ctx.hbRun = nil end
  end})
  ctx.spy = installSpies(game, ctx)
  local venv = game.venv
  E.loadExtension(venv, E.VEHICLE_DIR, "fearless_vdrive")
  if rawget(venv, "fearless_vinput") == nil and fileExists(E.pathFor(E.VEHICLE_DIR, "fearless_vinput")) then
    E.loadExtension(venv, E.VEHICLE_DIR, "fearless_vinput")
  end
  return ctx
end

local function record(ctx, game)
  local v = game.electrics.values
  ctx.obs[game.frame] = {st = v.steering_input, thr = v.throttle_input, brk = v.brake_input,
    pb = v.parkingbrake_input}
end

-- One frame. GE's heartbeat is queued for the run it believes active (§6.4).
-- Electrics are observed in afterInput, before an afterInput injection.
local function step(ctx, extra)
  local game = ctx.game
  extra = extra or {}
  if ctx.hbRun then queue(game, string.format("fearless_vdrive.heartbeat(%q, %d)", ctx.hbRun, game.frame)) end
  S.step(game, {
    beforeAi = extra.beforeAi,
    beforeInput = extra.beforeInput,
    afterInput = function(g)
      record(ctx, g)
      if extra.afterInput then extra.afterInput(g) end
    end,
  })
end

local function steps(ctx, n, extra) for _ = 1, n do step(ctx, extra) end end

local function msgsOf(ctx, kind, runId)
  local out = {}
  for _, m in ipairs(ctx.msgs) do
    if m.kind == kind and (runId == nil or m.run_id == runId) then out[#out + 1] = m end
  end
  return out
end

local function nodesLiteral(nodes)
  local parts = {}
  for i, n in ipairs(nodes) do parts[i] = string.format("%q", n) end
  return "{" .. table.concat(parts, ", ") .. "}"
end

-- Queues start; returns the vehicle frame the command will run in.
local function sendStart(ctx, runId, nodes, aggression, keepHeartbeat)
  queue(ctx.game, string.format("fearless_vdrive.start(%q, %s, {aggression = %s})", runId,
    nodesLiteral(nodes or NODES), tostring(aggression or 0.6)))
  if not keepHeartbeat then ctx.hbRun = runId end
  return ctx.game.frame + 1
end

-- Runs until a message of `kind` for `runId` arrives; returns it (or nil).
local function waitFor(ctx, kind, runId, maxFrames)
  for _ = 1, maxFrames do
    local got = msgsOf(ctx, kind, runId)
    if got[1] then return got[1] end
    step(ctx)
  end
  return msgsOf(ctx, kind, runId)[1]
end

-- Player metadata recorded in MANUAL (§6.1): value-0 local events with the
-- given per-channel filters, through the wrappers.
local STD_FILTERS = {steering = KBD, throttle = PAD, brake = KBD2} -- parkingbrake: none
local function recordPlayer(ctx, filters)
  for _, ch in ipairs(CHANNELS) do
    if filters[ch] ~= nil then S.inject(ctx.game, ch, 0, filters[ch]) end
  end
  steps(ctx, 2)
end

-- A fresh game with the car in DRIVING for run `runId` (default "r1").
local function driving(opts)
  opts = opts or {}
  local ctx = newCtx()
  local game = ctx.game
  if opts.aiCommand then game.aiCommand = opts.aiCommand end
  if opts.vel then game.veh.vel = opts.vel end
  recordPlayer(ctx, opts.filters or STD_FILTERS)
  if opts.before then opts.before(ctx) end
  local runId = opts.runId or "r1"
  sendStart(ctx, runId)
  local started = waitFor(ctx, "started", runId, START_WINDOW + 5)
  T.ok(started, "started for " .. runId .. " within 0.5 s")
  steps(ctx, opts.warm or 10)
  T.ok(game.venv.ai.isDriving(), "AI drives before the takeover")
  T.eq(#msgsOf(ctx, "override"), 0, "no override before the takeover")
  return ctx
end

local function aiWritesAfter(game, frame)
  local n = 0
  for _, e in ipairs(game.inputLog) do
    if e.source == "ai" and e.frame > frame then n = n + 1 end
  end
  return n
end

local function kindsAfter(ctx, msg)
  local out, seen = {}, false
  for _, m in ipairs(ctx.msgs) do
    if seen and m.kind ~= "sample" then out[#out + 1] = m.kind end
    if m == msg then seen = true end
  end
  return out
end

-- Injection paths (§6.1) ----------------------------------------------------------

-- moved: channel -> {filter, value} set by the player's own call.
-- exactEffective: the first visible frame is unambiguous for takeover_effective.
local PATHS = {
  {name = "input.event throttle", via = "event", itype = "throttle", value = 0.65,
    inject = function(g) S.inject(g, "throttle", 0.65, PAD, 0.5, 2, 77.5, "local") end,
    visible = function(o) return near(o.thr, 0.65) end,
    moved = {throttle = {PAD, 0.65}},
    orig = function(ctx, game)
      local n, c = spyCount(ctx.spy.event, "throttle", 0.65, PAD)
      T.eq(n, 1, "original input.event reached the game once")
      T.eq(c.n, 7, "all seven arguments passed")
      T.eq(c.args[4], 0.5, "angle passed") T.eq(c.args[5], 2, "lockType passed")
      T.eq(c.args[6], 77.5, "osClockHP passed") T.eq(c.args[7], "local", "source passed")
      local st = game.venv.input.state.throttle
      T.eq(st.osClockHP, 77.5, "state keeps the player's osClockHP")
      T.eq(st.angle, 0.5, "state keeps the player's angle")
    end,
    exactEffective = true},
  {name = "input.event brake", via = "event", itype = "brake", value = 0.7,
    inject = function(g) S.inject(g, "brake", 0.7, PAD) end,
    visible = function(o) return near(o.brk, 0.7) end,
    moved = {brake = {PAD, 0.7}},
    orig = function(ctx)
      local n, c = spyCount(ctx.spy.event, "brake", 0.7, PAD)
      T.eq(n, 1, "original input.event reached the game once")
      T.eq(c.n, 3, "argument count kept (3)")
    end,
    exactEffective = true},
  {name = "input.event steering", via = "event", itype = "steering", value = 0.6,
    inject = function(g) S.inject(g, "steering", 0.6, PAD) end,
    visible = function(o) return o.st > 0.005 end,
    moved = {steering = {PAD, 0.6}},
    orig = function(ctx) T.eq((spyCount(ctx.spy.event, "steering", 0.6, PAD)), 1, "original input.event once") end},
  {name = "kbdSteer", via = "kbdSteer", itype = "steering", value = 1,
    inject = function(g) S.injectKbdSteer(g, true, 1) end,
    visible = function(o) return o.st > 0.005 end,
    moved = {steering = {KBD, 1}},
    orig = function(ctx)
      local n, c = spyCount(ctx.spy.kbdSteer, true, 1, KBD)
      T.eq(n, 1, "original kbdSteer reached the game once")
      T.eq(#ctx.spy.kbdSteer, 1, "no other kbdSteer calls")
      T.eq(c.n, 3, "kbdSteer argument count kept")
    end},
  {name = "padAccelerateBrake", via = "padAccelerateBrake", itype = "throttle", value = 0.7,
    inject = function(g) S.injectCall(g, "padAccelerateBrake", 0.7, PAD) end,
    visible = function(o) return near(o.thr, 0.7) end,
    moved = {throttle = {PAD, 0.7}, brake = {PAD, 0}},
    orig = function(ctx)
      local n, c = spyCount(ctx.spy.padAccelerateBrake, 0.7, PAD)
      T.eq(n, 1, "original padAccelerateBrake reached the game once")
      T.eq(#ctx.spy.padAccelerateBrake, 1, "no other padAccelerateBrake calls")
      T.eq(c.n, 2, "padAccelerateBrake argument count kept")
    end,
    exactEffective = true},
  {name = "toggleEvent", via = "toggleEvent", itype = "parkingbrake", value = 1, valueMayBeNil = true,
    inject = function(g) S.injectCall(g, "toggleEvent", "parkingbrake") end,
    visible = function(o) return o.pb > 0.05 end,
    moved = {parkingbrake = {KBD, 1}},
    orig = function(ctx)
      -- Not forwarded: the car writes the toggle's own result (a forwarded
      -- toggle after the AI's disable would always give 1).
      T.eq(#ctx.spy.toggleEvent, 0, "original toggleEvent not forwarded")
    end},
  {name = "poll (local input past the wrappers)", via = "poll", itype = "throttle", value = 0.65, poll = true,
    inject = function(g) g.origInputEvent("throttle", 0.65, PAD) end,
    visible = function(o) return near(o.thr, 0.65) end,
    moved = {throttle = {PAD, 0.65}}},
}

-- Takeover assertions shared by the path tests (§6.1-6.3, §5.1).
local function checkTakeover(ctx, path, phase, injFrame, expectFilters)
  local game = ctx.game
  local venv = game.venv
  local label = path.name .. " / " .. phase
  -- Exactly one override with the §5.1 fields.
  local ovs = msgsOf(ctx, "override")
  T.eq(#ovs, 1, label .. ": override messages")
  local ov = ovs[1]
  T.eq(ov.run_id, "r1", label .. ": override run_id")
  T.eq(ov.via, path.via, label .. ": via")
  T.eq(ov.itype, path.itype, label .. ": itype")
  if not (path.valueMayBeNil and ov.value == nil) then T.near(ov.value, path.value, EPS, label .. ": value") end
  T.eq(ov.prev_state, "driving", label .. ": prev_state")
  T.eq(ov.state, "manual", label .. ": state after override")
  T.eq(ctx.msgFrame[ov], injFrame, label .. ": override sent in the injection frame")
  -- AI off, no "ai" writes after the takeover frame, gearbox restored (§3.1).
  T.eq(venv.ai.getState().mode, "disabled", label .. ": ai mode")
  T.ok(not venv.ai.isDriving(), label .. ": ai no longer updating")
  T.eq(aiWritesAfter(game, injFrame), 0, label .. ": \"ai\"-source writes after the takeover frame")
  T.eq(game.controller.gearboxMode, W.SPAWN_GEARBOX, label .. ": player's gearbox mode restored")
  -- The player's value reaches electrics in the expected frame (§6.3).
  local visFrame = (phase == "beforeInput" and not path.poll) and injFrame or injFrame + 1
  T.ok(not path.visible(ctx.obs[injFrame - 1]), label .. ": not yet visible before the injection frame")
  if visFrame > injFrame then
    if not path.poll then
      T.ok(not path.visible(ctx.obs[injFrame]), label .. ": not visible in the injection frame (after the input phase)")
    end
  end
  T.ok(path.visible(ctx.obs[visFrame]), label .. ": visible in frame +" .. (visFrame - injFrame))
  T.ok(path.visible(ctx.obs[visFrame + 3]), label .. ": still visible 3 frames later")
  -- All four channels carry the player's own metadata (§6.2 item 3).
  local state = venv.input.state
  for _, ch in ipairs(CHANNELS) do
    local moved = path.moved[ch]
    local wantFilter = moved and moved[1] or expectFilters[ch] or PAD
    local wantValue = moved and moved[2] or 0
    T.eq(state[ch].filter, wantFilter, label .. ": " .. ch .. " filter")
    T.near(state[ch].val, wantValue, EPS, label .. ": " .. ch .. " value")
  end
  -- The original call reached the game exactly once with all its arguments.
  if path.orig then path.orig(ctx, game) end
  -- takeover_effective (§5.1, §6.3): once, tied to this override.
  local tes = msgsOf(ctx, "takeover_effective")
  T.eq(#tes, 1, label .. ": takeover_effective messages")
  local te = tes[1]
  T.eq(te.run_id, "r1", label .. ": takeover_effective run_id")
  T.eq(te.itype, ov.itype, label .. ": takeover_effective itype")
  T.eq(te.override_vframe, ov.vframe, label .. ": override_vframe = override's vframe")
  local exact = path.exactEffective and not (path.poll and phase == "beforeInput")
  if exact then
    T.eq(ctx.msgFrame[te], visFrame, label .. ": takeover_effective sent in the first visible frame")
    T.eq(te.vframe - ov.vframe, visFrame - injFrame, label .. ": takeover_effective vframe = first visible frame")
  end
  -- Only takeover diagnostics and the final cost window may follow.
  local after = kindsAfter(ctx, ov)
  for _, k in ipairs(after) do
    T.ok(k == "takeover_effective" or k == "error" or k == "cost", label .. ": unexpected message after override: " .. k)
  end
end

for _, path in ipairs(PATHS) do
  for _, phase in ipairs({"beforeInput", "afterInput"}) do
    T.test("takeover via " .. path.name .. " in " .. phase, function()
      local ctx = driving()
      local injFrame = ctx.game.frame + 1
      step(ctx, {[phase] = path.inject})
      steps(ctx, SETTLE)
      checkTakeover(ctx, path, phase, injFrame, STD_FILTERS)
    end)
  end
end

-- 1. Start ---------------------------------------------------------------------------

T.test("start: driveUsingPath args, started within 0.5 s with the spawn gearbox, state driving", function()
  local ctx = newCtx()
  local game = ctx.game
  local cmdFrame = sendStart(ctx, "r1", NODES, 0.6)
  local started = waitFor(ctx, "started", "r1", START_WINDOW + 5)
  T.ok(started, "started arrived")
  local calls = game.aiLog.driveUsingPath
  T.eq(#calls, 1, "driveUsingPath calls")
  local arg = calls[1].arg
  T.deepEq(arg.wpTargetList, NODES, "wpTargetList = nodes")
  T.eq(arg.noOfLaps, 1, "noOfLaps")
  T.eq(arg.aggression, 0.6, "aggression")
  T.eq(arg.avoidCars, "on", "avoidCars")
  T.eq(arg.driveInLane, "off", "driveInLane")
  T.ok(not calls[1].rejected, "fake AI accepted the arguments")
  T.eq(calls[1].frame, cmdFrame, "driveUsingPath in the frame the command ran")
  T.ok(ctx.msgFrame[started] - cmdFrame <= START_WINDOW, "started within 0.5 s of the start command")
  T.eq(started.run_id, "r1", "run_id")
  T.eq(started.gearbox_saved, W.SPAWN_GEARBOX, "gearbox_saved = spawn gearbox (saved before driveUsingPath)")
  T.eq(started.state, "driving", "state after started")
  T.eq(#msgsOf(ctx, "refused"), 0, "no refusal")
  steps(ctx, 30)
  T.ok(game.venv.ai.isDriving(), "AI keeps driving")
  T.eq(#msgsOf(ctx, "started"), 1, "started sent once")
end)

-- 2. Car-side refusals -----------------------------------------------------------------

local function checkRefusedClean(ctx, refused, reason, runId, label)
  T.ok(refused, label .. ": refused arrived")
  T.eq(refused.reason, reason, label .. ": reason")
  T.eq(refused.run_id, runId, label .. ": run_id")
  T.eq(#msgsOf(ctx, "started", runId), 0, label .. ": no started")
end

T.test("refused busy: start while a run is DRIVING (and while STARTING)", function()
  local ctx = driving()
  local game = ctx.game
  sendStart(ctx, "r2", NODES, 0.6, true)
  local refused = waitFor(ctx, "refused", "r2", 5)
  checkRefusedClean(ctx, refused, "busy", "r2", "busy/driving")
  T.eq(refused.state, "driving", "state after the refusal is the running run's")
  steps(ctx, 20)
  T.eq(#game.aiLog.driveUsingPath, 1, "no second driveUsingPath")
  T.ok(game.venv.ai.isDriving(), "r1 keeps driving")
  T.eq(#msgsOf(ctx, "override"), 0, "no override")
  T.eq(#msgsOf(ctx, "stopped"), 0, "r1 not stopped")

  local ctx2 = newCtx()
  sendStart(ctx2, "r1", NODES)
  step(ctx2) -- r1 now STARTING
  sendStart(ctx2, "r2", NODES, 0.6, true)
  local refused2 = waitFor(ctx2, "refused", "r2", 5)
  checkRefusedClean(ctx2, refused2, "busy", "r2", "busy/starting")
  T.ok(waitFor(ctx2, "started", "r1", START_WINDOW + 5), "r1 still starts")
  T.eq(#ctx2.game.aiLog.driveUsingPath, 1, "one driveUsingPath")
end)

T.test("refused no_nodes: empty node list", function()
  local ctx = newCtx()
  local game = ctx.game
  sendStart(ctx, "r1", {})
  local refused = waitFor(ctx, "refused", "r1", 5)
  checkRefusedClean(ctx, refused, "no_nodes", "r1", "no_nodes")
  T.eq(refused.state, "manual", "state manual")
  T.eq(#game.aiLog.driveUsingPath, 0, "driveUsingPath not called")
  T.eq(game.venv.ai.getState().mode, "disabled", "AI untouched")
  T.eq(#game.gearboxCalls, 0, "gearbox untouched")
end)

T.test("refused input_held: throttle, brake or steering above the limit before start", function()
  local cases = {
    {"throttle", 0.3, PAD}, {"brake", 0.3, PAD}, {"steering", 0.2, PAD}, {"steering", -0.2, KBD},
    {"throttle", 0.06, DIRECT}, {"steering", 0.11, PAD},
  }
  for _, c in ipairs(cases) do
    local label = string.format("%s %g", c[1], c[2])
    local ctx = newCtx()
    local game = ctx.game
    S.inject(game, c[1], c[2], c[3])
    step(ctx)
    sendStart(ctx, "r1", NODES)
    local refused = waitFor(ctx, "refused", "r1", 5)
    checkRefusedClean(ctx, refused, "input_held", "r1", label)
    T.eq(refused.state, "manual", label .. ": state manual")
    T.eq(#game.aiLog.driveUsingPath, 0, label .. ": driveUsingPath not called")
    T.eq(game.venv.ai.getState().mode, "disabled", label .. ": AI untouched")
    T.eq(#game.gearboxCalls, 0, label .. ": gearbox untouched")
    T.eq(game.venv.input.state[c[1]].val, c[2], label .. ": the player's value is left in place")
  end
  -- Below the limits (pedals 0.05, steering 0.10) the start goes ahead.
  for _, c in ipairs({{"throttle", 0.04, PAD}, {"brake", 0.05, PAD}, {"steering", 0.09, PAD}, {"steering", -0.1, PAD}}) do
    local ctx = newCtx()
    S.inject(ctx.game, c[1], c[2], c[3])
    step(ctx)
    sendStart(ctx, "r1", NODES)
    T.ok(waitFor(ctx, "started", "r1", START_WINDOW + 5), string.format("%s %g below the limit: started", c[1], c[2]))
    T.eq(#msgsOf(ctx, "refused"), 0, "no refusal below the limit")
  end
end)

T.test("refused foreign_ai: the AI is already in another mode", function()
  local ctx = newCtx()
  local game = ctx.game
  local ai = game.venv.ai
  ai.setMode("traffic")
  steps(ctx, 3)
  local setModes, gearboxCalls = #game.aiLog.setMode, #game.gearboxCalls
  sendStart(ctx, "r1", NODES)
  local refused = waitFor(ctx, "refused", "r1", 5)
  checkRefusedClean(ctx, refused, "foreign_ai", "r1", "foreign_ai")
  T.eq(refused.state, "manual", "state manual")
  steps(ctx, 5)
  T.eq(#game.aiLog.driveUsingPath, 0, "driveUsingPath not called")
  T.eq(#game.aiLog.setMode, setModes, "the foreign AI is not touched (no setMode)")
  T.eq(ai.getState().mode, "traffic", "foreign AI keeps its mode")
  T.ok(ai.isDriving(), "foreign AI keeps driving")
  T.eq(#game.gearboxCalls, gearboxCalls, "gearbox untouched")
  T.eq(#msgsOf(ctx, "override"), 0, "the foreign AI's writes are no takeover")
end)

T.test("refused foreign_ai: another system has locked one of the four channels (allowedInputSources)", function()
  for _, ch in ipairs(CHANNELS) do
    local ctx = newCtx()
    local game = ctx.game
    game.venv.input.allowedInputSources[ch] = {ffb = true}
    sendStart(ctx, "r1", NODES)
    local refused = waitFor(ctx, "refused", "r1", 5)
    checkRefusedClean(ctx, refused, "foreign_ai", "r1", "locked " .. ch)
    steps(ctx, 5)
    T.eq(#game.aiLog.driveUsingPath, 0, ch .. ": driveUsingPath not called")
  end
  -- A lock on another channel does not refuse.
  local ctx = newCtx()
  ctx.game.venv.input.allowedInputSources.clutch = {ffb = true}
  sendStart(ctx, "r1", NODES)
  T.ok(waitFor(ctx, "started", "r1", START_WINDOW + 5), "clutch lock: started")
end)

-- The game's smart parking brake applies the brake on spawn/reset with
-- input.event("parkingbrake", 1, FILTER_DIRECT) and no source ("local"); the
-- player's parking-brake button on a parked car then releases it through
-- input.toggleEvent, which writes input.state but not lastInputs. So
-- lastInputs["local"].parkingbrake stays 1 while the brake is off.
local function staleParkingBrake(ctx, release)
  local game = ctx.game
  game.venv.input.event("parkingbrake", 1, DIRECT)
  step(ctx)
  if release then
    S.injectCall(game, "toggleEvent", "parkingbrake")
    step(ctx)
    T.eq(game.venv.input.state.parkingbrake.val, 0, "parking brake released by the toggle")
  end
  T.eq(game.venv.input.lastInputs["local"].parkingbrake, 1, "lastInputs.local.parkingbrake stays 1")
end

T.test("stale lastInputs: parking brake released by its toggle -> start drives, no poll override", function()
  local ctx = newCtx()
  local game = ctx.game
  recordPlayer(ctx, STD_FILTERS)
  staleParkingBrake(ctx, true)
  sendStart(ctx, "r1", NODES)
  T.ok(waitFor(ctx, "started", "r1", START_WINDOW + 5), "started")
  T.eq(#msgsOf(ctx, "refused"), 0, "not refused")
  steps(ctx, 30)
  T.eq(#msgsOf(ctx, "override"), 0, "the stale parking brake is no takeover")
  T.eq(#msgsOf(ctx, "stopped"), 0, "run not stopped")
  T.ok(game.venv.ai.isDriving(), "AI drives")
  -- A real change that only lastInputs sees (past the wrappers) still takes over.
  step(ctx, {beforeInput = function(g) g.origInputEvent("throttle", 0.65, PAD) end})
  steps(ctx, 3)
  local ovs = msgsOf(ctx, "override")
  T.eq(#ovs, 1, "override after a real change")
  T.eq(ovs[1] and ovs[1].via, "poll", "via poll")
  T.eq(ovs[1] and ovs[1].itype, "throttle", "itype throttle")
  T.eq(game.venv.ai.getState().mode, "disabled", "AI off")
end)

T.test("stale lastInputs: start with the parking brake on is not refused; a changed handbrake takes over", function()
  local ctx = newCtx()
  local game = ctx.game
  recordPlayer(ctx, STD_FILTERS)
  staleParkingBrake(ctx, false)
  sendStart(ctx, "r1", NODES)
  T.ok(waitFor(ctx, "started", "r1", START_WINDOW + 5), "started with the parking brake on")
  T.eq(#msgsOf(ctx, "refused"), 0, "not refused")
  steps(ctx, 30)
  T.eq(#msgsOf(ctx, "override"), 0, "no override from the unchanged value")
  T.ok(game.venv.ai.isDriving(), "AI drives")
  step(ctx, {beforeInput = function(g) g.origInputEvent("parkingbrake", 0.8, PAD) end})
  steps(ctx, 3)
  local ovs = msgsOf(ctx, "override")
  T.eq(#ovs, 1, "override after the handbrake moved")
  T.eq(ovs[1] and ovs[1].via, "poll", "via poll")
  T.eq(ovs[1] and ovs[1].itype, "parkingbrake", "itype parkingbrake")
end)

-- The spawn write is recorded as the player's parking-brake value (1), the
-- toggle release is not: a handover from DRIVING must not apply that stale
-- 1 while the car moves.
T.test("stale parking brake: a takeover or handover from DRIVING leaves the parking brake off", function()
  local moving = {0, 15, 0}
  local before = function(c) staleParkingBrake(c, true) end
  local ctx = driving({vel = moving, before = before})
  local game = ctx.game
  step(ctx, {beforeInput = function(g) S.inject(g, "brake", 0.7, KBD2) end})
  steps(ctx, 10)
  T.eq(#msgsOf(ctx, "override"), 1, "brake takeover")
  T.eq(game.venv.input.state.parkingbrake.val, 0, "takeover: parking brake stays off")
  T.near(game.electrics.values.parkingbrake_input, 0, EPS, "takeover: parking brake 0 in electrics")

  local ctx2 = driving({vel = moving, before = before})
  local game2 = ctx2.game
  queue(game2, 'fearless_vdrive.release("r1", "button")')
  local rel = waitFor(ctx2, "released", "r1", 5)
  T.ok(rel, "released by the button")
  steps(ctx2, 10)
  T.eq(game2.venv.ai.getState().mode, "disabled", "handover: AI off")
  T.eq(game2.venv.input.state.parkingbrake.val, 0, "handover: parking brake stays off")
  T.near(game2.electrics.values.parkingbrake_input, 0, EPS, "handover: parking brake 0 in electrics")
end)

-- A start on a parked car whose AI never drives (route_failed in STARTING)
-- leaves the parking brake as it was at the start, however it was set.
T.test("parking brake on at start + route_failed in STARTING -> the parking brake is on again", function()
  local setups = {
    {"spawn write", function(ctx) staleParkingBrake(ctx, false) end},
    {"toggle on", function(ctx)
      S.injectCall(ctx.game, "toggleEvent", "parkingbrake")
      step(ctx)
      T.eq(ctx.game.venv.input.state.parkingbrake.val, 1, "toggle on: parking brake on")
    end},
  }
  for _, s in ipairs(setups) do
    local label = s[1]
    local ctx = newCtx()
    local game = ctx.game
    recordPlayer(ctx, STD_FILTERS)
    s[2](ctx)
    sendStart(ctx, "r1", {"nowhere1", "nowhere2"})
    local refused = waitFor(ctx, "refused", "r1", START_WINDOW + 10)
    T.eq(refused and refused.reason, "route_failed", label .. ": refused route_failed")
    steps(ctx, 10)
    T.eq(game.venv.input.state.parkingbrake.val, 1, label .. ": parking brake on again")
    T.near(game.electrics.values.parkingbrake_input, 1, EPS, label .. ": parking brake 1 in electrics")
  end
end)

-- The AI releases the parking brake in its first frame, still STARTING: a
-- player takeover there must not set it again (the start value is only for
-- handovers that are not the player's input).
T.test("parking brake on at start + player throttle takeover in STARTING -> the parking brake stays off", function()
  local ctx = newCtx()
  local game = ctx.game
  recordPlayer(ctx, STD_FILTERS)
  S.injectCall(game, "toggleEvent", "parkingbrake")
  step(ctx)
  T.eq(game.venv.input.state.parkingbrake.val, 1, "toggle on: parking brake on")
  local cmdFrame = sendStart(ctx, "r1", NODES)
  step(ctx, {afterInput = function(g)
    T.eq(g.frame, cmdFrame, "injecting in the frame the start ran")
    S.inject(g, "throttle", 0.6, PAD)
  end})
  steps(ctx, 20)
  local ovs = msgsOf(ctx, "override", "r1")
  T.eq(#ovs, 1, "override messages")
  T.eq(ovs[1] and ovs[1].prev_state, "starting", "prev_state")
  T.eq(game.venv.input.state.parkingbrake.val, 0, "parking brake stays off")
  T.near(game.electrics.values.parkingbrake_input, 0, EPS, "parking brake 0 in electrics")
  T.near(game.electrics.values.throttle_input, 0.6, EPS, "player's throttle in effect")
end)

T.test("refused route_failed: unknown nodes, AI never writes; AI off and gearbox restored", function()
  local ctx = newCtx()
  local game = ctx.game
  local cmdFrame = sendStart(ctx, "r1", {"nowhere1", "nowhere2"})
  local refused = waitFor(ctx, "refused", "r1", START_WINDOW + 10)
  checkRefusedClean(ctx, refused, "route_failed", "r1", "route_failed")
  T.eq(#game.aiLog.driveUsingPath, 1, "driveUsingPath was called")
  local delay = ctx.msgFrame[refused] - cmdFrame
  T.ok(delay <= START_WINDOW + 2, "refused within ~0.5 s (took " .. delay .. " frames)")
  T.eq(refused.state, "manual", "state manual")
  T.eq(game.venv.ai.getState().mode, "disabled", "AI disabled")
  T.ok(not game.venv.ai.isDriving(), "AI not updating")
  T.eq(game.controller.gearboxMode, W.SPAWN_GEARBOX, "player's gearbox mode restored")
  local last = game.gearboxCalls[#game.gearboxCalls]
  T.ok(last and last.mode == W.SPAWN_GEARBOX, "last setGearboxMode call restores the spawn mode")
  steps(ctx, 20)
  T.eq(#msgsOf(ctx, "refused"), 1, "refused once")
  T.eq(#msgsOf(ctx, "override"), 0, "the disable is no takeover")
end)

-- 3. Races -------------------------------------------------------------------------

T.test("race: throttle pressed after GE's check, before the start command runs -> refused input_held", function()
  local ctx = newCtx()
  local game = ctx.game
  sendStart(ctx, "r1", NODES)
  S.inject(game, "throttle", 0.5, PAD) -- between GE's queueLuaCommand and the vehicle frame
  local refused = waitFor(ctx, "refused", "r1", 5)
  checkRefusedClean(ctx, refused, "input_held", "r1", "race")
  T.eq(#game.aiLog.driveUsingPath, 0, "driveUsingPath not called")
  T.eq(game.venv.ai.getState().mode, "disabled", "AI untouched")
  T.eq(#msgsOf(ctx, "override"), 0, "a refusal, not an override")
  T.eq(game.venv.input.state.throttle.val, 0.5, "the player's throttle stays")
end)

T.test("race: player input during STARTING -> override with prev_state starting, AI off", function()
  local ctx = newCtx()
  local game = ctx.game
  recordPlayer(ctx, STD_FILTERS)
  local cmdFrame = sendStart(ctx, "r1", NODES)
  step(ctx, {afterInput = function(g)
    T.eq(g.frame, cmdFrame, "injecting in the frame the start ran")
    for _, code in ipairs(g.geQueue) do T.ok(not code:find("started", 1, true), "not yet started") end
    S.inject(g, "brake", 0.7, PAD)
  end})
  steps(ctx, 40)
  local ovs = msgsOf(ctx, "override", "r1")
  T.eq(#ovs, 1, "override messages")
  T.eq(ovs[1].prev_state, "starting", "prev_state")
  T.eq(ovs[1].state, "manual", "state")
  T.eq(ovs[1].via, "event", "via")
  T.eq(ovs[1].itype, "brake", "itype")
  T.near(ovs[1].value, 0.7, EPS, "value")
  T.eq(#msgsOf(ctx, "started"), 0, "no started after the cancelled start")
  T.eq(#msgsOf(ctx, "refused"), 0, "no refusal either")
  T.eq(game.venv.ai.getState().mode, "disabled", "AI disabled")
  T.eq(aiWritesAfter(game, cmdFrame), 0, "no \"ai\" writes after the takeover frame")
  T.eq(game.controller.gearboxMode, W.SPAWN_GEARBOX, "gearbox restored")
  T.near(game.electrics.values.brake_input, 0.7, EPS, "player's brake in effect")
end)

-- 4. Filters: the player's own device filter, never an artificial DIRECT ------------

T.test("takeover keeps a DIRECT steering filter when the player's wheel used DIRECT", function()
  local filters = {steering = DIRECT, throttle = PAD, brake = PAD}
  local ctx = driving({filters = filters})
  local injFrame = ctx.game.frame + 1
  step(ctx, {beforeInput = PATHS[1].inject})
  steps(ctx, SETTLE)
  checkTakeover(ctx, PATHS[1], "beforeInput", injFrame, filters)
  T.eq(ctx.game.venv.input.state.steering.filter, DIRECT, "steering stays DIRECT")
end)

T.test("takeover without recorded player events: untouched channels get FILTER_PAD, no DIRECT", function()
  local ctx = driving({filters = {}})
  local injFrame = ctx.game.frame + 1
  step(ctx, {beforeInput = PATHS[2].inject}) -- brake
  steps(ctx, SETTLE)
  checkTakeover(ctx, PATHS[2], "beforeInput", injFrame, {})
  for _, ch in ipairs(CHANNELS) do
    local f = ctx.game.venv.input.state[ch].filter
    T.ok(f ~= DIRECT and f ~= "FILTER_AI", ch .. ": no DIRECT or FILTER_AI left (" .. tostring(f) .. ")")
  end
end)

-- 4. Reentrancy guard and errors inside it (§6.2 items 1 and 7) ------------------------

T.test("reentrancy: a local event during the takeover's disable passes through without a second override", function()
  local ctx = driving()
  local game = ctx.game
  -- While the player's throttle call is being handled, the disable's first
  -- "ai" write re-enters the wrappers with a local brake event.
  local nested = 0
  ctx.spyHooks.event = function(itype, value, filter, angle, lockType, osClockHP, source)
    if source == "ai" and game.injecting and nested == 0 then
      nested = 1
      game.venv.input.event("brake", 0.9, PAD)
    end
  end
  step(ctx, {beforeInput = PATHS[1].inject})
  ctx.spyHooks.event = nil
  steps(ctx, 10)
  T.eq(nested, 1, "the disable wrote through the wrapped input.event while the player's call was handled")
  T.eq(#msgsOf(ctx, "override"), 1, "one override")
  T.eq(msgsOf(ctx, "override")[1].itype, "throttle", "the override is the outer call's")
  T.eq((spyCount(ctx.spy.event, "brake", 0.9, PAD)), 1, "the nested call reached the game once")
  T.eq((spyCount(ctx.spy.event, "throttle", 0.65, PAD)), 1, "the outer call reached the game once")
  -- The guard is released: a new run starts and can be taken over.
  sendStart(ctx, "r2", NODES)
  -- the nested brake 0.9 is still held: release it first
  S.inject(game, "brake", 0, PAD)
  S.inject(game, "throttle", 0, PAD)
  local started = waitFor(ctx, "started", "r2", START_WINDOW + 5)
  T.ok(started, "r2 started after the takeover")
  steps(ctx, 5)
  step(ctx, {beforeInput = function(g) S.inject(g, "brake", 0.4, PAD) end})
  steps(ctx, 3)
  T.eq(#msgsOf(ctx, "override", "r2"), 1, "r2 taken over")
  T.eq(game.venv.ai.getState().mode, "disabled", "AI off after r2's takeover")
end)

T.test("error inside the guard (message path throws): handover completes and the guard is released", function()
  local ctx = driving()
  local game = ctx.game
  local obj = game.venv.obj
  local origQueue, thrown = obj.queueGameEngineLua, 0
  obj.queueGameEngineLua = function(self, code)
    if code:find('"override"', 1, true) and not code:find('"error"', 1, true) then
      thrown = thrown + 1
      error("test: message path broken")
    end
    return origQueue(self, code)
  end
  local injFrame = game.frame + 1
  local raised
  step(ctx, {beforeInput = function(g)
    g.injecting = {"throttle", 0.65, PAD}
    raised = not pcall(g.venv.input.event, "throttle", 0.65, PAD)
    g.injecting = false
  end})
  obj.queueGameEngineLua = origQueue
  ctx.hbRun = nil -- GE never heard of the override
  steps(ctx, 10)
  T.ok(thrown >= 1, "the override message was attempted (and threw)")
  T.eq(game.venv.ai.getState().mode, "disabled", "AI disabled despite the error")
  T.eq(aiWritesAfter(game, injFrame), 0, "no \"ai\" writes after the takeover frame")
  T.near(ctx.obs[injFrame].thr, 0.65, EPS, "player's throttle visible in the same frame")
  T.eq((spyCount(ctx.spy.event, "throttle", 0.65, PAD)), 1, "original call reached the game once")
  local state = game.venv.input.state
  T.eq(state.steering.filter, KBD, "steering: player's filter")
  T.eq(state.brake.filter, KBD2, "brake: player's filter")
  T.eq(state.parkingbrake.filter, PAD, "parkingbrake: FILTER_PAD fallback")
  T.eq(game.controller.gearboxMode, W.SPAWN_GEARBOX, "gearbox restored")
  ctx.raised = raised -- whether the error reached the caller is not specified
  -- Guard released: a later run starts and is taken over normally.
  S.inject(game, "throttle", 0, PAD)
  step(ctx)
  sendStart(ctx, "r2", NODES)
  T.ok(waitFor(ctx, "started", "r2", START_WINDOW + 5), "r2 started")
  steps(ctx, 5)
  step(ctx, {afterInput = function(g) S.inject(g, "brake", 0.5, PAD) end})
  steps(ctx, 5)
  local ovs = msgsOf(ctx, "override", "r2")
  T.eq(#ovs, 1, "r2 override")
  T.eq(ovs[1].prev_state, "driving", "r2 prev_state")
  T.eq(game.venv.ai.getState().mode, "disabled", "AI off after r2")
end)

-- 4b. Parking-brake toggle as a takeover: the toggle's own result, not forwarded --------

local function checkToggleTakeover(ctx, want, prevState, label)
  local game = ctx.game
  step(ctx) -- the override reaches GE one frame later
  local ovs = msgsOf(ctx, "override")
  T.eq(#ovs, 1, label .. ": one override")
  T.eq(ovs[1].via, "toggleEvent", label .. ": via")
  T.eq(ovs[1].prev_state, prevState, label .. ": prev_state")
  T.near(ovs[1].value, want, EPS, label .. ": override value = the toggle's result")
  T.eq(game.venv.ai.getState().mode, "disabled", label .. ": AI disabled")
  local st = game.venv.input.state.parkingbrake
  T.eq(st.val, want, label .. ": parking brake = the toggle's result")
  T.eq(st.filter, KBD, label .. ": filter 0 like the game's toggleEvent")
  T.eq(#ctx.spy.toggleEvent, 0, label .. ": the original toggleEvent is not called")
  steps(ctx, 20)
  T.eq(game.venv.input.state.parkingbrake.val, want, label .. ": still the toggle's result later")
  T.eq(#msgsOf(ctx, "override"), 1, label .. ": still one override")
end

T.test("toggle takeover in DRIVING with the AI's handbrake 1 -> released (0), not set again", function()
  local cmdPb1 = {steering = 0, throttle = 0, brake = 0, parkingbrake = 1}
  local ctx = driving({aiCommand = cmdPb1, vel = {0, 5, 0}})
  T.eq(ctx.game.venv.input.state.parkingbrake.val, 1, "AI holds the handbrake")
  step(ctx, {beforeInput = function(g) S.injectCall(g, "toggleEvent", "parkingbrake") end})
  checkToggleTakeover(ctx, 0, "driving", "AI pb 1")
end)

T.test("toggle takeover in DRIVING with the AI's handbrake 0 -> set (1)", function()
  local ctx = driving({vel = {0, 5, 0}})
  T.eq(ctx.game.venv.input.state.parkingbrake.val, 0, "AI handbrake off")
  step(ctx, {afterInput = function(g) S.injectCall(g, "toggleEvent", "parkingbrake") end})
  checkToggleTakeover(ctx, 1, "driving", "AI pb 0")
end)

T.test("toggle takeover in STOPPING with the AI's handbrake 1 -> released (0)", function()
  local ctx = driving({vel = {0, 5, 0}})
  local game = ctx.game
  queue(game, 'fearless_vdrive.stop("r1", "ge_stop")')
  T.ok(waitFor(ctx, "stopping", "r1", 5), "stopping")
  step(ctx)
  T.eq(game.venv.ai.getState().mode, "stop", "AI in stop mode")
  step(ctx, {beforeInput = function(g)
    -- The AI's last write: handbrake on (as when the stop has just completed).
    g.origInputEvent("parkingbrake", 1, "FILTER_AI", nil, nil, nil, "ai")
    S.injectCall(g, "toggleEvent", "parkingbrake")
  end})
  checkToggleTakeover(ctx, 0, "stopping", "STOPPING pb 1")
end)

-- 5. Pedal override in a curve: steering leaves the AI angle without a jump -----------

local function curveCase(filters, maxRate, label)
  local ctx = driving({filters = filters, aiCommand = {steering = 0.5, throttle = 0.3, brake = 0, parkingbrake = 0},
    vel = {0, 10, 0}, warm = 30})
  local game = ctx.game
  local s0 = game.electrics.values.steering_input
  T.near(s0, 0.5, 1e-3, label .. ": AI steering settled off-centre")
  local injFrame = game.frame + 1
  step(ctx, {beforeInput = function(g) S.inject(g, "brake", 0.8, PAD) end})
  steps(ctx, 60)
  T.eq(#msgsOf(ctx, "override"), 1, label .. ": override")
  T.near(ctx.obs[injFrame].brk, 0.8, EPS, label .. ": brake in effect in the same frame")
  local bound = maxRate * W.FRAME_DT + 1e-6
  local prev = ctx.obs[injFrame - 1].st
  for f = injFrame, injFrame + 60 do
    local st = ctx.obs[f].st
    T.ok(math.abs(st - prev) <= bound, string.format("%s: frame +%d steering step %.4f > %.4f",
      label, f - injFrame, math.abs(st - prev), bound))
    T.ok(st <= prev + 1e-9, label .. ": steering moves monotonically toward the player's 0")
    prev = st
  end
  T.ok(ctx.obs[injFrame].st > 0.5 - bound - 1e-6, label .. ": no jump at the takeover frame")
  T.ok(ctx.obs[injFrame + 3].st < s0 - 1e-3, label .. ": steering is actually moving to the player's value")
  T.near(ctx.obs[injFrame + 60].st, 0, 1e-3, label .. ": reaches the player's value")
  T.eq(game.venv.input.state.steering.filter, filters.steering or PAD, label .. ": steering filter")
end

T.test("pedal override in a curve: KBD steering eases from the AI angle at the KBD rate", function()
  curveCase({steering = KBD, throttle = PAD, brake = PAD}, KBD_IN_RATE, "KBD")
end)

T.test("pedal override in a curve: no steering record -> PAD filter eases from the AI angle", function()
  curveCase({throttle = PAD, brake = PAD}, PAD_MAX_RATE, "PAD")
end)

-- 6. No takeover from the AI, from Fearless Driver's own writes or below the limits ------------

T.test("no takeover: AI writes, Fearless Driver's own writes and sub-threshold local values", function()
  local ctx = driving({aiCommand = {steering = 0.9, throttle = 1, brake = 0, parkingbrake = 0}})
  local game = ctx.game
  steps(ctx, 40) -- the AI's own large writes (source "ai")
  T.eq(#msgsOf(ctx, "override"), 0, "AI writes")
  local own = function(g)
    g.venv.input.event("throttle", 0.9, PAD, nil, nil, nil, "fearless")
    g.venv.input.event("steering", -0.8, PAD, nil, nil, nil, "fearless")
    g.venv.input.event("parkingbrake", 1, PAD, nil, nil, nil, "fearless")
  end
  steps(ctx, 3, {beforeInput = own})
  steps(ctx, 3, {afterInput = own})
  T.eq(#msgsOf(ctx, "override"), 0, "Fearless Driver's own writes (source \"fearless\")")
  local subs = {
    function(g) S.inject(g, "throttle", 0.03, PAD) end,
    function(g) S.inject(g, "steering", 0.08, PAD) end,
    function(g) S.inject(g, "steering", -0.08, KBD) end,
    function(g) S.inject(g, "brake", 0.04, PAD) end,
    function(g) S.injectKbdSteer(g, true, 0.08) end,
    function(g) S.injectCall(g, "padAccelerateBrake", 0.03, PAD) end,
    function(g) S.injectCall(g, "padAccelerateBrake", -0.04, PAD) end,
    function(g) g.origInputEvent("throttle", 0.03, PAD) end, -- poll sees it in lastInputs.local
  }
  for i, inj in ipairs(subs) do
    step(ctx, {[(i % 2 == 0) and "afterInput" or "beforeInput"] = inj})
    steps(ctx, 2)
  end
  steps(ctx, 10)
  T.eq(#msgsOf(ctx, "override"), 0, "sub-threshold local values")
  T.ok(game.venv.ai.isDriving(), "AI still drives")
  T.eq(game.venv.ai.getState().mode, "manual", "AI mode unchanged")
  T.eq(#msgsOf(ctx, "stopped"), 0, "run not stopped")
end)

-- q99: the game's postCrashBrake presses the parking brake after a crash

T.test("no takeover: the game's crash brake (q99); a pad handbrake still takes over", function()
  local ctx = driving()
  local game = ctx.game
  game.electrics.values.postCrashBrakeTriggered = 1
  step(ctx, {beforeInput = function(g) g.venv.input.event("parkingbrake", 1, KBD) end})
  steps(ctx, 3)
  T.eq(#msgsOf(ctx, "override"), 0, "crash brake is no override")
  T.ok(game.venv.ai.isDriving(), "the run goes on")
  step(ctx, {beforeInput = function(g) g.venv.input.event("parkingbrake", 1, PAD) end})
  steps(ctx, 3)
  T.eq(#msgsOf(ctx, "override"), 1, "a pad's handbrake takes over")
end)

T.test("takeover: a bare handbrake event without the crash brake's flag still takes over (q99)", function()
  local ctx = driving()
  step(ctx, {beforeInput = function(g) g.venv.input.event("parkingbrake", 1, KBD) end})
  steps(ctx, 3)
  T.eq(#msgsOf(ctx, "override"), 1, "override")
end)

-- 4/5.1. The ended run's commands are stale ---------------------------------------------

T.test("after the override the run is over: its commands are ignored", function()
  local ctx = driving()
  local game = ctx.game
  step(ctx, {beforeInput = PATHS[2].inject})
  steps(ctx, 3)
  T.eq(#msgsOf(ctx, "override"), 1, "override")
  local before = #(game.aiLog.setAggression or {})
  queue(game, 'fearless_vdrive.setAggression("r1", 0.9)')
  queue(game, 'fearless_vdrive.release("r1", "button")')
  queue(game, 'fearless_vdrive.stop("r1", "ge_stop")')
  steps(ctx, 5)
  T.eq(#(game.aiLog.setAggression or {}), before, "stale setAggression not applied")
  T.eq(#msgsOf(ctx, "released"), 0, "stale release ignored")
  T.eq(#msgsOf(ctx, "stopped"), 0, "stale stop ignored")
  T.eq(#msgsOf(ctx, "stopping"), 0, "stale stop does not stop")
  T.eq(game.venv.ai.getState().mode, "disabled", "AI stays off")
  T.near(game.electrics.values.brake_input, 0.7, EPS, "player's brake untouched")
end)
