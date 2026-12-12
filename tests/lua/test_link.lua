-- Tests for the optional GE brain link `fearless_link` and the fearless_net
-- client factory, from docs/v0.2-plan.md §5.3 and docs/protocol.md. The
-- real fearless_main and vehicle side run in the fake game; the scripted
-- brain answers hello/state one frame later on the sending socket and never
-- answers event/bye. Brain messages are read from game.brainMsgs (with the
-- send frame in game.brainFrames).
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local json = require("json")

local ROUTE = {"a", "b", "c"}
local CONFIG = "/fearless/config.json"
local HOST, PORT = "192.168.1.20", 47800
local FPS = 60

-- Helpers ------------------------------------------------------------------

local function main(game) return rawget(game.genv, "fearless_main") end
local function link(game) return rawget(game.genv, "fearless_link") end
local function geState(game) return main(game).getState().state end

local function writeConfig(game, host, port)
  game.files[CONFIG] = json.encode({host = host or HOST, port = port or PORT})
end

-- opts.config = false: no config file; opts.link = false: no fearless_link;
-- opts.setup(game) runs before the extensions load.
local function newGame(opts)
  opts = opts or {}
  local game = W.gameLikeGE()
  game.veh.pos = {0, -20, 0}
  game.sent, game.samples, game.linkStats = {}, {}, {}
  local orig = game.gveh.queueLuaCommand
  game.gveh.queueLuaCommand = function(self, code)
    game.sent[#game.sent + 1] = {frame = game.frame, code = code}
    return orig(self, code)
  end
  W.setGpsRoute(game, ROUTE)
  game.genv.core_groundMarkers.routePlanner.path[1].distToTarget = 500
  if opts.config ~= false then writeConfig(game) end
  if opts.setup then opts.setup(game) end
  E.loadExtension(game.genv, E.GE_DIR, "fearless_main")
  rawget(game.genv, "fearless_main").setDriver("game", true) -- v0.2 tests: the game AI drives
  if opts.link ~= false then
    local L = E.loadExtension(game.genv, E.GE_DIR, "fearless_link")
    -- Copies of the samples fearless_main hands to the link.
    local sample = L.sample
    L.sample = function(m)
      local c = {}
      for k, v in pairs(m) do c[k] = v end
      c._frame = game.frame
      game.samples[#game.samples + 1] = c
      return sample(m)
    end
    local log = rawget(game.genv, "fearless_log")
    local ev = log.event
    log.event = function(name, rec)
      if name == "link_stats" then game.linkStats[#game.linkStats + 1] = rec end
      return ev(name, rec)
    end
  end
  S.steps(game, 3)
  return game
end

-- Brain messages of `mtype` (all if nil) from index `from`; each gets
-- `_frame` from game.brainFrames (a copy, the brain log stays as it is).
local function msgs(game, mtype, from)
  local out = {}
  for i = from or 1, #game.brainMsgs do
    local m = game.brainMsgs[i]
    if mtype == nil or m.type == mtype then
      local c = {}
      for k, v in pairs(m) do c[k] = v end
      c._frame = game.brainFrames[i]
      out[#out + 1] = c
    end
  end
  return out
end

local function last(list) return list[#list] end

local function stepUntil(game, cond, maxFrames)
  for i = 1, maxFrames do
    S.step(game)
    if cond(game) then return i end
  end
  return nil
end

local function waitActive(game, maxFrames)
  T.ok(stepUntil(game, function(g) return link(g).stats().active end, maxFrames or 10),
    "link active within " .. tostring(maxFrames or 10) .. " frames")
end

local function lastSocket(game) return game.sockets[#game.sockets] end

-- Pushes a reply into the inbox of the link's socket (read this frame).
local function inject(game, fields)
  fields.v = fields.v or 0
  local s = lastSocket(game)
  s.inbox[#s.inbox + 1] = {frame = game.frame, data = json.encode(fields)}
end

local function logged(game, level, pattern)
  local n = 0
  for _, l in ipairs(game.logs) do
    if l.level == level and tostring(l.msg):find(pattern) then n = n + 1 end
  end
  return n
end

-- The reference drive: start -> driving -> route end near the goal -> parked -> idle.
-- Returns the GE state per frame and the screen notices.
local function drive(game)
  local trail = {}
  local function stepN(n)
    for _ = 1, n do
      S.step(game)
      trail[#trail + 1] = geState(game)
    end
  end
  stepN(10)
  main(game).toggle()
  stepN(40)
  -- the goal 20 m ahead (within the 30 m goal radius): the route end parks
  local p = game.genv.core_groundMarkers.routePlanner.path[1]
  p.pos, p.distToTarget = W.vec3(game.veh.pos), 20
  W.endAiRoute(game)
  stepN(40)
  return {states = trail, screen = game.screen}
end

-- 1. No config -------------------------------------------------------------

T.test("link: no config file -> no socket, no messages, one info line; the drive is unchanged", function()
  local game = newGame({config = false})
  local d = drive(game)
  T.eq(game.opened, 0, "no socket opened")
  T.eq(#game.brainMsgs, 0, "nothing sent")
  T.eq(logged(game, "I", "brain link off"), 1, "one info line for the one read")
  T.eq(link(game).stats().active, false, "inactive")
  T.eq(d.states[#d.states], "parked", "drive reaches parked")
  local ref = drive(newGame({config = false, link = false}))
  T.deepEq(d.states, ref.states, "same states as without the link")
  T.deepEq(d.screen, ref.screen, "same notices as without the link")
  -- reconnect() reads the file again (still missing: one more line).
  link(game).reconnect()
  S.steps(game, 2)
  T.eq(logged(game, "I", "brain link off"), 2, "one info line per read")
  T.eq(game.opened, 0, "still no socket")
end)

T.test("link: invalid config (public host) -> off, no socket", function()
  local game = newGame({setup = function(g) writeConfig(g, "8.8.8.8", PORT) end})
  S.steps(game, 5)
  T.eq(game.opened, 0, "no socket for a public host")
  T.eq(logged(game, "I", "brain link off"), 1, "logged once")
end)

-- 2. Session and state -----------------------------------------------------

T.test("link: hello with mod/game version, vehicle and t_game; nothing else before hello_ack", function()
  local game = newGame({setup = function(g) g.brain.mode = "silent" end})
  T.eq(game.opened, 1, "one socket")
  T.eq(lastSocket(game).peer[1], HOST, "peer host from the config")
  T.eq(lastSocket(game).peer[2], PORT, "peer port from the config")
  local h = msgs(game, "hello")[1]
  T.ok(h, "hello sent")
  T.eq(h.v, 0, "protocol v0")
  T.eq(h.seq, 1, "hello is seq 1")
  T.ok(type(h.session) == "string" and h.session:match("^link_%d+_%d+_%d+$"), "session id link_<ts>_<rnd>: " .. tostring(h.session))
  T.eq(h.mod_version, "0.4.27", "mod_version")
  T.eq(h.game_version, "0.40.0.0", "game_version")
  T.eq(h.vehicle.model, "etk800", "vehicle model")
  T.eq(h.vehicle.config, "vehicles/etk800/854t_A.pc", "vehicle config")
  T.ok(type(h.t_game) == "number", "t_game")
  -- A drive start while unacknowledged: events and samples are not sent.
  main(game).toggle()
  S.steps(game, 40)
  T.eq(geState(game), "driving", "driving")
  T.ok(#game.samples > 10, "samples reach the link: " .. #game.samples)
  for _, m in ipairs(game.brainMsgs) do T.eq(m.type, "hello", "only hello before the ack") end
  -- The brain comes up: the next (slow) hello is acknowledged.
  game.brain.mode = "ok"
  waitActive(game, 6 * FPS)
  local nState = #msgs(game, "state")
  S.steps(game, 30)
  T.ok(#msgs(game, "state") > nState, "states after the ack")
  -- Only the periodic route window events of the time after the ack (the
  -- start's window event and the others before it were not buffered).
  for _, m in ipairs(msgs(game, "event")) do
    T.eq(m.event, "path", "earlier events were not buffered")
    T.ok(m.data.why ~= "start", "the start window event was not buffered")
  end
end)

T.test("link: state <= 20 Hz from new samples, mode, veh and route mapped from the sample", function()
  local game = newGame()
  waitActive(game)
  main(game).toggle()
  stepUntil(game, function(g) return geState(g) == "driving" end, 30)
  local from = #game.brainMsgs + 1
  local s0 = #game.samples
  S.steps(game, FPS)
  local states = {}
  for _, m in ipairs(msgs(game, "state", from)) do if m.veh then states[#states + 1] = m end end
  T.ok(#states >= 18 and #states <= 21, "about 20 states per second: " .. #states)
  for i = 2, #states do
    T.ok(states[i]._frame - states[i - 1]._frame >= 3, "states at least 0.05 s apart")
  end
  T.ok(#game.samples - s0 >= 19, "about 20 samples per second: " .. (#game.samples - s0))
  local bySeen = {}
  for _, st in ipairs(states) do
    T.ok(not bySeen[st.vframe], "each state from a different sample")
    bySeen[st.vframe] = true
  end
  -- Mapping against the sample with the same vframe.
  local st = states[#states]
  local sm
  for _, c in ipairs(game.samples) do if c.vframe == st.vframe then sm = c end end
  T.ok(sm, "sample for vframe " .. tostring(st.vframe))
  T.eq(st.mode, "driving", "mode from fearless_main")
  T.eq(st.driver, "ai", "driver")
  T.eq(st.run_id, main(game).getState().run_id, "run_id")
  T.eq(st.ge_frame, sm.ge_frame, "ge_frame")
  T.near(st.t_game, sm.t, 1e-9, "t_game = sample t")
  T.ok(type(st.t_send) == "number" and st.t_send > W.WALL_T0, "t_send from socket.gettime")
  T.near(st.veh.steer, sm.elec.steering_input, 1e-9, "steer = elec.steering_input")
  T.near(st.veh.throttle, sm.elec.throttle_input, 1e-9, "throttle = elec.throttle_input")
  T.near(st.veh.brake, sm.elec.brake_input, 1e-9, "brake = elec.brake_input")
  T.near(st.veh.speed, sm.speed, 1e-9, "speed")
  T.eq(#st.veh.vel_local, 3, "vel_local 3-D")
  T.eq(st.veh.rpm, sm.rpm, "rpm")
  T.ok(st.route, "route present")
  T.eq(#st.route.points_local, #sm.route, "one point per route point")
  for i, p in ipairs(st.route.points_local) do
    T.eq(#p, 2, "point " .. i .. " is 2-D")
    T.near(p[1], sm.route[i][1], 1e-9, "forward")
    T.near(p[2], sm.route[i][2], 1e-9, "left")
  end
  T.near(st.route.dist_to_goal, sm.dist_to_goal, 1e-9, "dist_to_goal")
  T.eq(#msgs(game, "cmd"), 0, "the brain's cmd never reaches the car side")
end)

T.test("link: missing and non-finite sample fields are omitted; no route -> no route field", function()
  local game = newGame()
  waitActive(game)
  S.steps(game, 5)
  T.eq(geState(game), "manual", "manual (idle: the car sends no samples)")
  local from = #game.brainMsgs + 1
  local sm = {kind = "sample", t = 12.5, speed = 0 / 0, vel_local = {1, 0 / 0, 0}, acc_local = {0, 0, 0},
    yaw_rate = math.huge, elec = {steering_input = 0.25, throttle_input = -math.huge}, wheel_speeds = {},
    gear = "N", rpm = 900, driver = "player", vframe = 77, ge_frame = 5}
  local before = {}
  for k, v in pairs(sm) do before[k] = v end
  link(game).sample(sm)
  for k, v in pairs(before) do T.ok(sm[k] == v or (v ~= v and sm[k] ~= sm[k]), "sample field " .. k .. " untouched") end
  local st = msgs(game, "state", from)[1]
  T.ok(st, "state sent at once for the new sample")
  T.eq(st.veh.speed, nil, "NaN speed omitted")
  T.eq(st.veh.vel_local, nil, "vel_local with NaN omitted")
  T.eq(#st.veh.acc_local, 3, "acc_local kept")
  T.eq(st.veh.yaw_rate, nil, "inf yaw_rate omitted")
  T.eq(st.veh.steer, 0.25, "steer")
  T.eq(st.veh.throttle, nil, "-inf throttle omitted")
  T.eq(st.veh.brake, nil, "missing brake omitted")
  T.eq(st.veh.wheel_speeds, nil, "empty wheel_speeds omitted")
  T.eq(st.veh.gear, "N", "gear")
  T.eq(st.veh.damage, nil, "missing damage omitted")
  T.eq(st.route, nil, "no route field without route points")
  T.eq(st.mode, "manual", "mode")
  T.eq(st.driver, "player", "driver")
  -- No new sample -> no new veh state (only keepalives later).
  local n = #msgs(game, "state", from)
  S.steps(game, 30)
  local vehStates = 0
  for _, m in ipairs(msgs(game, "state", from)) do if m.veh then vehStates = vehStates + 1 end end
  T.eq(vehStates, 1, "one veh state per sample")
  T.eq(#msgs(game, "state", from), n, "nothing else within 0.5 s")
end)

-- 3. Hello schedule and rejection ------------------------------------------

T.test("link: hello 5 times 0.4 s apart, then once per 5 s, same session", function()
  local game = newGame({setup = function(g) g.brain.mode = "silent" end})
  S.steps(game, 12 * FPS)
  local hellos = msgs(game, "hello")
  T.eq(#hellos, 7, "hellos in 12 s (0, 0.4, 0.8, 1.2, 1.6, 6.6, 11.6)")
  for i = 2, #hellos do
    local want = i <= 5 and 24 or 300
    local gap = hellos[i]._frame - hellos[i - 1]._frame
    T.ok(math.abs(gap - want) <= 1, "hello " .. i .. " gap " .. gap .. " frames, want " .. want)
    T.eq(hellos[i].session, hellos[1].session, "same session")
    T.eq(hellos[i].seq, i, "seq grows")
  end
  T.eq(game.opened, 1, "one socket for the whole wait")
end)

T.test("link: hello_ack ok:false -> link off (E once) until reconnect()", function()
  local game = newGame({setup = function(g) g.brain.mode = "reject" end})
  S.steps(game, 3)
  T.eq(lastSocket(game).closed, true, "socket closed after the rejection")
  T.eq(logged(game, "E", "rejected"), 1, "E logged once")
  local n = #game.brainMsgs
  S.steps(game, 10 * FPS)
  T.eq(#game.brainMsgs, n, "no more hellos while rejected")
  T.eq(game.opened, 1, "no new socket")
  -- Also not reopened by a level start.
  E.hook(game.genv, "onClientStartMission")
  S.steps(game, 3)
  T.eq(game.opened, 1, "still off after a level start")
  local first = msgs(game, "hello")[1].session
  game.brain.mode = "ok"
  T.eq(link(game).reconnect(), true, "reconnect")
  waitActive(game)
  T.eq(game.opened, 2, "new socket")
  T.ok(last(msgs(game, "hello")).session ~= first, "new session id")
  T.eq(logged(game, "E", "rejected"), 1, "no new E line")
end)

-- 4. Events ------------------------------------------------------------------

T.test("link: fearless_main events are sent as event messages with the log record", function()
  local game = newGame()
  waitActive(game)
  local from = #game.brainMsgs + 1
  main(game).toggle()
  stepUntil(game, function(g) return geState(g) == "driving" end, 30)
  local evs = msgs(game, "event", from)
  local names = {}
  for _, e in ipairs(evs) do names[#names + 1] = e.event end
  T.eq(names[1], "ai_start_sent", "first event: " .. table.concat(names, ","))
  local on
  for _, e in ipairs(evs) do if e.event == "ai_on" then on = e end end
  T.ok(on, "ai_on sent: " .. table.concat(names, ","))
  T.ok(type(on.t_send) == "number", "t_send")
  T.eq(on.data.run_id, main(game).getState().run_id, "data.run_id")
  T.eq(on.data.ge_state, "driving", "data.ge_state")
  T.ok(type(on.data.ge_frame) == "number", "data.ge_frame")
  T.eq(on.data.event, nil, "data is the record (event name outside)")
  T.eq(evs[1].data.nodes ~= nil, true, "ai_start_sent carries its fields")
  -- link_stats is a log-only record.
  for _, e in ipairs(msgs(game, "event")) do T.ok(e.event ~= "link_stats", "link_stats not sent") end
end)

T.test("link: at most 32 events per frame, the rest dropped and counted", function()
  local game = newGame()
  waitActive(game)
  local from = #game.brainMsgs + 1
  for i = 1, 40 do link(game).event("test_" .. i, {i = i, bad = 0 / 0}) end
  T.eq(#msgs(game, "event", from), 32, "32 sent in one frame")
  T.eq(link(game).stats().events_dropped, 8, "8 dropped")
  T.eq(link(game).stats().events_sent, 32, "32 counted")
  T.eq(msgs(game, "event", from)[1].data.i, 1, "data copied")
  S.step(game)
  link(game).event("next_frame", {})
  T.eq(#msgs(game, "event", from), 33, "the cap resets every frame")
end)

-- 5. Keepalive ---------------------------------------------------------------

T.test("link: no new sample for 1 s -> one idle state per second with mode, without veh/route", function()
  local game = newGame()
  waitActive(game)
  S.steps(game, 2)
  local from = #game.brainMsgs + 1
  S.steps(game, 5 * FPS)
  local st = msgs(game, "state", from)
  T.ok(#st >= 4 and #st <= 6, "about 5 keepalives in 5 s: " .. #st)
  for i, m in ipairs(st) do
    T.eq(m.idle, true, "idle")
    T.eq(m.mode, "manual", "mode")
    T.eq(m.veh, nil, "no veh")
    T.eq(m.route, nil, "no route")
    T.ok(type(m.t_send) == "number", "t_send")
    if i > 1 then
      local gap = m._frame - st[i - 1]._frame
      T.ok(math.abs(gap - FPS) <= 1, "1 s apart: " .. gap)
    end
  end
  -- While samples flow there are no keepalives.
  main(game).toggle()
  stepUntil(game, function(g) return geState(g) == "driving" end, 30)
  local f2 = #game.brainMsgs + 1
  S.steps(game, 2 * FPS)
  for _, m in ipairs(msgs(game, "state", f2)) do T.eq(m.idle, nil, "no idle state while driving") end
end)

-- 6. Brain down or rejecting: the drive is unaffected -------------------------

for _, mode in ipairs({"refused", "reject"}) do
  T.test("link: brain " .. mode .. " -> the drive behaves as without the link", function()
    local game = newGame({setup = function(g) g.brain.mode = mode end})
    local d = drive(game)
    local ref = drive(newGame({config = false, link = false}))
    T.deepEq(d.states, ref.states, "same states")
    T.deepEq(d.screen, ref.screen, "same notices")
    T.eq(#msgs(game, "state"), 0, "no state")
    T.eq(#msgs(game, "event"), 0, "no event")
    if mode == "refused" then
      T.ok(logged(game, "W", "brain link failed") >= 1, "failure logged")
      local n = game.opened
      S.steps(game, 6 * FPS)
      T.ok(game.opened > n, "retried after 5 s")
      T.eq(logged(game, "W", "brain link failed"), 1, "identical failure logged once")
      T.ok(link(game).stats().failures >= 2, "failures counted")
    end
  end)
end

-- 7. Old config path ----------------------------------------------------------------

T.test("link: config missing at the new path -> the old /rajalla/config.json is read as a fallback", function()
  local game = newGame({config = false, setup = function(g)
    g.files["/rajalla/config.json"] = json.encode({host = "127.0.0.1", port = 47801})
  end})
  waitActive(game)
  T.eq(lastSocket(game).peer[1], "127.0.0.1", "old config: host")
  T.eq(lastSocket(game).peer[2], 47801, "old config: port")
  local hinted = false
  for _, l in ipairs(game.logs) do if l.msg:find("/rajalla/config.json", 1, true) then hinted = true end end
  T.ok(hinted, "a hint to move the file is logged")
end)

-- 8. Lifecycle -----------------------------------------------------------------------

T.test("link: level start and vehicle switch -> bye + new session; mission end closes until the next start; unload", function()
  local game = newGame()
  waitActive(game)
  local s1 = link(game).stats().session
  E.hook(game.genv, "onClientStartMission")
  T.eq(last(msgs(game, "bye")).reason, "level_start", "bye level_start")
  T.eq(last(msgs(game, "bye")).session, s1, "bye of the old session")
  waitActive(game)
  local s2 = link(game).stats().session
  T.ok(s2 ~= s1, "new session after level start")
  T.eq(last(msgs(game, "hello")).session, s2, "hello of the new session")
  W.switchPlayer(game)
  E.hook(game.genv, "onVehicleSwitched", W.VEH_ID, W.OTHER_ID)
  T.eq(last(msgs(game, "bye")).reason, "vehicle_switch", "bye vehicle_switch")
  waitActive(game)
  local s3 = link(game).stats().session
  T.ok(s3 ~= s2, "new session after the switch")
  T.eq(last(msgs(game, "hello")).vehicle.model, "pickup", "hello names the new vehicle")
  E.hook(game.genv, "onClientEndMission")
  T.eq(last(msgs(game, "bye")).reason, "mission_end", "bye mission_end")
  T.eq(lastSocket(game).closed, true, "socket closed at mission end")
  local opened, n = game.opened, #game.brainMsgs
  S.steps(game, 7 * FPS)
  T.eq(game.opened, opened, "not reopened before the next level")
  T.eq(#game.brainMsgs, n, "nothing sent between levels")
  E.hook(game.genv, "onClientStartMission")
  waitActive(game)
  T.eq(game.opened, opened + 1, "reopened at the next level start")
  local s4 = link(game).stats().session
  E.unloadAll(game.genv)
  local bye = last(msgs(game, "bye"))
  T.eq(bye.reason, "unload", "bye unload")
  T.eq(bye.session, s4, "bye of the open session")
  T.eq(lastSocket(game).closed, true, "socket closed at unload")
  T.eq(#E.leaks(game.genv), 0, "no leaks")
end)

T.test("link: connect(host, port) for this run only; reconnect() goes back to the file", function()
  local game = newGame()
  waitActive(game)
  local ok, err = link(game).connect("8.8.8.8", 47800)
  T.eq(ok, false, "public host refused")
  T.ok(err, "reason returned")
  T.eq(game.opened, 1, "no new socket for a refused address")
  T.eq(link(game).connect("localhost", "47900"), true, "connect")
  T.eq(last(msgs(game, "bye")).reason, "reconnect", "old session ended")
  waitActive(game)
  T.eq(lastSocket(game).peer[1], "127.0.0.1", "console host")
  T.eq(lastSocket(game).peer[2], 47900, "console port")
  T.eq(json.decode(game.files[CONFIG]).port, PORT, "config file not changed")
  link(game).reconnect()
  waitActive(game)
  T.eq(lastSocket(game).peer[1], HOST, "reconnect: host from the file")
end)

-- 9. Replies ---------------------------------------------------------------------------

T.test("link: echo cmd -> rtt_ms n/p50/p95/max; foreign session counted and ignored; cmd never applied", function()
  local game = newGame()
  waitActive(game)
  S.steps(game, 3 * FPS)
  local st = link(game).stats()
  T.ok(st.cmd_received >= 2, "cmds received: " .. st.cmd_received)
  T.eq(st.rtt_ms.n, st.cmd_received, "one latency per cmd")
  T.near(st.rtt_ms.p50, 1000 / FPS, 1e-3, "p50 = one frame")
  T.ok(type(st.rtt_ms.p95) == "number" and type(st.rtt_ms.max) == "number", "p95 and max")
  -- Foreign session.
  inject(game, {type = "cmd", session = "someone_else", state_seq = 1, mode = "echo"})
  S.step(game)
  local st2 = link(game).stats()
  T.eq(st2.foreign_session, 1, "foreign session counted")
  T.eq(st2.cmd_received, st.cmd_received, "foreign cmd not received")
  -- A drive cmd of our own session is not applied either.
  local elec = game.electrics.values
  local before = {elec.steering_input, elec.throttle_input, elec.brake_input}
  local sent0 = #game.sent
  for _ = 1, 10 do
    inject(game, {type = "cmd", session = st.session, state_seq = 999, mode = "drive", steer = 1, throttle = 1, brake = 0})
    S.step(game)
  end
  T.eq(#game.sent, sent0, "nothing sent to the car")
  T.deepEq({elec.steering_input, elec.throttle_input, elec.brake_input}, before, "car inputs unchanged")
  T.ok(link(game).stats().cmd_unmatched >= 10, "unmatched cmds counted")
end)

T.test("link: a hello_ack of another protocol version switches the link off", function()
  local game = newGame({setup = function(g) g.brain.v = 1 end})
  S.steps(game, 3)
  T.eq(link(game).stats().active, false, "inactive")
  T.eq(link(game).stats().rejected, true, "rejected")
  T.eq(lastSocket(game).closed, true, "socket closed")
end)

T.test("link: a foreign-session message of another protocol version is counted and ignored", function()
  local game = newGame()
  waitActive(game)
  inject(game, {type = "cmd", v = 7, session = "someone_else", state_seq = 1, mode = "echo"})
  S.step(game)
  local st = link(game).stats()
  T.eq(st.foreign_session, 1, "foreign session counted")
  T.eq(st.active, true, "link still active")
  T.eq(st.rejected, false, "not rejected")
  T.eq(lastSocket(game).closed, false, "socket open")
end)

-- 10. link_stats --------------------------------------------------------------------------

T.test("link: link_stats to fearless_log at every bye and every 60 s while a session is open", function()
  local game = newGame()
  waitActive(game)
  T.eq(#game.linkStats, 0, "none yet")
  S.steps(game, 61 * FPS)
  T.eq(#game.linkStats, 1, "one periodic link_stats after 60 s")
  local p = game.linkStats[1]
  T.eq(p.reason, "periodic", "reason")
  T.eq(p.active, true, "active")
  T.eq(p.session, link(game).stats().session, "session")
  T.ok(p.state_sent > 50, "state_sent")
  T.ok(type(p.rtt_ms) == "table" and p.rtt_ms.n > 0, "rtt_ms")
  T.ok(type(p.net) == "table", "net stats")
  W.switchPlayer(game)
  E.hook(game.genv, "onVehicleSwitched", W.VEH_ID, W.OTHER_ID)
  T.eq(#game.linkStats, 2, "link_stats at the bye")
  T.eq(game.linkStats[2].reason, "vehicle_switch", "bye reason")
  -- The record reaches the log file.
  rawget(game.genv, "fearless_log").flush()
  local found = false
  for path, data in pairs(game.files) do
    if path:find("^/fearless/logs/") and data:find('"link_stats"', 1, true) then found = true end
  end
  T.ok(found, "link_stats written to a log file")
end)

-- 11. net clients -------------------------------------------------------------------------

T.test("net: newClient() objects are independent; the module-level client is separate", function()
  local game = W.gameLikeGE()
  local net = E.loadExtension(game.genv, E.GE_DIR, "fearless_net")
  local a, b = net.newClient(), net.newClient()
  T.eq(a.open("192.168.1.20", 47800), true, "a opens")
  T.eq(b.open("127.0.0.1", 47801), true, "b opens")
  T.eq(game.opened, 2, "two sockets")
  a.startSession("A")
  b.startSession("B")
  T.eq(a.send("state", {x = 1}), true, "a sends")
  a.send("state", {x = 2})
  local okB, infoB = b.send("state", {x = 3})
  T.eq(okB, true, "b sends")
  T.eq(infoB.seq, 1, "b has its own seq")
  T.eq(a.session(), "A", "a session")
  T.eq(b.session(), "B", "b session")
  T.eq(game.sockets[1].msgs[2].seq, 2, "a seq 2")
  T.eq(game.sockets[1].msgs[2].session, "A", "a session on the wire")
  T.eq(game.sockets[2].msgs[1].session, "B", "b session on the wire")
  game.frame = game.frame + 1
  local ra, rb = a.poll(), b.poll()
  T.eq(#ra, 2, "a gets its two cmds")
  T.eq(#rb, 1, "b gets its one cmd")
  T.eq(ra[1].session, "A", "replies to a")
  T.eq(rb[1].state_seq, 1, "reply to b's state")
  T.eq(net.isOpen(), false, "default client untouched")
  T.eq(net.session(), nil, "default session untouched")
  a.close()
  T.eq(a.isOpen(), false, "a closed")
  T.eq(b.isOpen(), true, "b still open")
  T.eq(a.stats().closed, true, "a stats closed")
  T.eq(b.stats().datagrams_sent, 1, "b stats own count")
  T.eq(a.stats().datagrams_sent, 2, "a stats own count")
  -- Module-level API as before.
  local ok, info = net.open("10.0.0.5", 47800)
  T.eq(ok, true, "module open")
  T.eq(info.ip, "10.0.0.5", "open info")
  net.startSession("M")
  local okM, infoM = net.send("hello", {})
  T.eq(okM, true, "module send")
  T.eq(infoM.seq, 1, "module seq starts at 1")
  T.eq(net.stats().datagrams_sent, 1, "module stats")
  T.eq(b.stats().datagrams_sent, 1, "b unaffected")
  net.close()
  T.eq(net.isOpen(), false, "module closed")
  T.eq(b.isOpen(), true, "b unaffected by the module close")
  b.close()
  T.eq(#E.leaks(game.genv), 0, "no leaks")
end)

-- Hygiene ----------------------------------------------------------------------------------

T.test("hygiene: fearless_link has no deprecated names, no globals, depends on util and net; main does not depend on it", function()
  local game = W.gameLikeGE()
  local chunk = assert(loadfile(E.pathFor(E.GE_DIR, "fearless_link")))
  setfenv(chunk, game.genv)
  local M = chunk()
  for old in pairs(E.DEPRECATED_NAMES) do T.eq(M[old], nil, "deprecated name " .. old) end
  T.eq(#E.leaks(game.genv), 0, "no globals at load")
  T.deepEq(M.dependencies, {"fearless_util", "fearless_net"}, "dependencies")
  local mchunk = assert(loadfile(E.pathFor(E.GE_DIR, "fearless_main")))
  setfenv(mchunk, W.gameLikeGE().genv)
  for _, d in ipairs(mchunk().dependencies) do T.ok(d ~= "fearless_link", "main does not depend on the link") end
  for _, name in ipairs({"sample", "event", "connect", "reconnect", "stats", "onExtensionLoaded", "onUpdate",
    "onClientStartMission", "onClientEndMission", "onVehicleSwitched", "onExtensionUnloaded"}) do
    T.eq(type(M[name]), "function", "exports " .. name)
  end
end)

T.test("hygiene: link without fearless_main and without a level loads and runs quietly", function()
  local game = W.gameLikeGE()
  writeConfig(game)
  rawset(game.genv, "getCurrentLevelIdentifier", function() return nil end)
  E.loadExtension(game.genv, E.GE_DIR, "fearless_link")
  S.steps(game, 30)
  T.eq(game.opened, 0, "no session without a level")
  E.hook(game.genv, "onClientStartMission")
  S.steps(game, 30)
  T.eq(link(game).stats().active, true, "session after the level start")
  local st = last(msgs(game, "state"))
  T.eq(st.mode, nil, "no mode without fearless_main")
  T.eq(logged(game, "E", "."), 0, "no errors logged")
  E.unloadAll(game.genv)
  T.eq(#E.leaks(game.genv), 0, "no leaks")
end)

return T
