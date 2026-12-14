-- Own driver tests on the fake car (docs/v0.3-plan.md 5.5, 10): fearless_vdrive
-- with driver "own" (fearless_vown) drives fake_car.lua physics. GE is a stub
-- that records the vehicle messages; the tests send the route window, the
-- heartbeats and the stops themselves (GE's window is part 2 task 4).
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local FC = require("fake_car")
local FI = require("fake_input")
local O = require("fearless/obstacle")
local PR = require("fearless/profile")
local R = require("fake_rays")

local abs, max, rad, sqrt = math.abs, math.max, math.rad, math.sqrt
local HW = 3.5

-- Route points every 5 m from (0, 0) heading north. segments: {len = m} or
-- {r = m, deg = angle, right = bool}. Returns the points and the length.
local function track(segments)
  local pts = {{x = 0, y = 0, z = 0, hw = HW}}
  local x, y, th, total = 0, 0, math.pi / 2, 0
  for _, seg in ipairs(segments) do
    local len = seg.len or seg.r * rad(seg.deg)
    local n = math.max(1, math.ceil(len / 5))
    for _ = 1, n do
      local ds = len / n
      local turn = seg.r and (seg.right and -1 or 1) * ds / seg.r or 0
      local mid = th + turn / 2
      x, y, th = x + math.cos(mid) * ds, y + math.sin(mid) * ds, th + turn
      pts[#pts + 1] = {x = x, y = y, z = 0, hw = HW}
    end
    total = total + len
  end
  return pts, total
end

local TEST_TRACK = {{len = 80}, {r = 60, deg = 90, right = true}, {len = 60}, {r = 40, deg = 90}, {len = 80}}

-- Lua literal for a command string.
local function lit(v)
  local t = type(v)
  if t == "table" then
    local out = {}
    for k, x in pairs(v) do out[#out + 1] = "[" .. lit(k) .. "]=" .. lit(x) end
    return "{" .. table.concat(out, ",") .. "}"
  elseif t == "string" then return string.format("%q", v)
  elseif t == "number" then return string.format("%.17g", v) end
  return tostring(v)
end

local function newGame(car, mode)
  local game = W.gameLikeGE({car = car or {}})
  game.vmsgs = {}
  rawset(game.genv, "fearless_main", {onVehicleMessage = function(m)
    if m.kind ~= "sample" then
      m._t = game.t
      game.vmsgs[#game.vmsgs + 1] = m
    end
  end})
  E.loadExtension(game.venv, E.VEHICLE_DIR, "fearless_vdrive")
  if mode then
    game.controller.setGearboxMode(mode)
    S.step(game) -- electrics.gearboxMode follows in the controller phase
  end
  return game
end

local function cmd(game, code) game.vehQueue[#game.vehQueue + 1] = code end
local function vown(game) return rawget(game.venv, "fearless_vown") end
local function carState(game)
  local r = rawget(game.venv, "fearless_vdrive").onSerialize("save").run
  return r and r.state or "manual"
end

local function find(game, kind, reason)
  for _, m in ipairs(game.vmsgs) do
    if m.kind == kind and (reason == nil or m.reason == reason) then return m end
  end
  return nil
end

local function trail(game)
  local out = {}
  for _, m in ipairs(game.vmsgs) do out[#out + 1] = tostring(m.kind) .. "(" .. tostring(m.reason) .. ")" end
  return table.concat(out, " ")
end

-- extra: more start opts as a Lua literal (e.g. "evasion = false").
local function start(game, runId, pts, goalDist, extra)
  cmd(game, string.format("fearless_vdrive.start(%q, {}, {driver = %q, path = %s%s})", runId, "own",
    lit({seq = 1, pts = pts, goalDist = goalDist}), extra and ", " .. extra or ""))
end

-- Steps until done(game) or maxS of game time. Heartbeats every frame unless
-- game.silent. Records the extremes the tests check.
local function run(game, runId, maxS, done)
  local st = {maxLat = 0, maxBeta = 0, maxAy = 0, reverse = false, lockS = 0, maxLockS = 0}
  while not done(game) and game.t < maxS do
    if not game.silent then cmd(game, string.format("fearless_vdrive.heartbeat(%q, %d)", runId, game.frame)) end
    local t0 = game.t
    S.step(game)
    local car = game.car
    st.maxBeta = max(st.maxBeta, abs(FC.sideslip(car)))
    st.maxAy = max(st.maxAy, abs(car.ay))
    if car.gear < 0 then st.reverse = true end
    if car.front.locked or car.rear.locked then st.lockS = st.lockS + (game.t - t0) else st.lockS = 0 end
    st.maxLockS = max(st.lockS, st.maxLockS)
    local plan = vown(game).plan()
    if plan and plan.lat_err and plan.mode == "drive" then st.maxLat = max(st.maxLat, abs(plan.lat_err)) end
  end
  return done(game), st
end

local function parked(game) return find(game, "parked") ~= nil or find(game, "stopped") ~= nil end

local function dist(game, p) return sqrt((game.car.x - p.x) ^ 2 + (game.car.y - p.y) ^ 2) end

-- DoD: the test track to the goal within the limits ---------------------------------

for _, case in ipairs({{name = "60 fps"}, {name = "24-68 fps", seed = 7}, {name = "24 fps", fps = 24}}) do
  T.test("own driver: drives the test track to the goal within the limits and parks (" .. case.name .. ")", function()
    local game = newGame()
    if case.seed then game.frameDt = FC.frameDts(case.seed) end
    if case.fps then game.frameDt = function() return 1 / case.fps end end
    local pts, total = track(TEST_TRACK)
    start(game, "r1", pts, total)
    local ok, st = run(game, "r1", 120, parked)
    T.ok(ok, "parked in time: " .. trail(game))
    T.ok(find(game, "parked", "arrived"), "parked at the goal: " .. trail(game))
    local started = find(game, "started")
    T.ok(started and started.drv == "own", "started with the own driver")
    T.eq(find(game, "stopping"), nil, "no stop on the way: " .. trail(game))
    local cal = find(game, "calibrated")
    T.ok(cal and cal.measured, "steering calibrated at standstill")
    local g0 = math.tan(0.4 * rad(34)) / (0.4 * 2.8) -- the sweep's input 0.4, max wheel angle 34 deg
    T.near(cal.g0, g0, 0.03 * g0, "G0 from the wheel angle")
    T.ok(dist(game, pts[#pts]) < 3, "stopped at the goal: " .. dist(game, pts[#pts]))
    T.ok(st.maxLat < 0.8, "lateral error < 0.8 m: " .. st.maxLat)
    T.ok(st.maxBeta < rad(2), "no slide: " .. math.deg(st.maxBeta))
    -- the plan's limit: the style's gripShare 0.6 * mu * g under 30 m/s (0.4.3 M), + 10 %
    T.ok(st.maxAy < 0.66 * FC.G, "lateral accel within the limit: " .. st.maxAy)
    T.ok(not st.reverse, "never in reverse")
    T.eq(game.controller.gearboxMode, W.SPAWN_GEARBOX, "the player's gearbox restored")
    T.eq(game.venv.input.state.parkingbrake.val, 1, "parked on the parking brake")
    T.eq(vown(game).debugState(), nil, "the own driver stopped")
  end)
end

-- (q107) The real input is rate limited by the fake input's FILTER_AI.
T.test("q107: full-lock calibration keeps the small-angle fit and reuses the saved lock", E.withLockSweep(function()
  local function steerAngle(s)
    local extra = max(abs(s) - 0.4, 0) / 0.6
    return math.atan(2.8 * s * (0.18 + extra * (s < 0 and 0.09 or 0.10)))
  end
  local function sweep(profile, limitRight, angleAt)
    local game, pts = newGame({steerAngle = angleAt or steerAngle}), track({{len = 200}})
    local input = game.venv.input
    local event = input.event
    local left, right = false, false
    input.event = function(channel, value, ...)
      if channel == "steering" then
        left, right = left or value == -1, right or value == 1
        if limitRight then value = math.min(value, 0.95) end
      end
      return event(channel, value, ...)
    end
    start(game, "r1", pts, nil, "profile = " .. PR.literal(profile))
    T.ok(run(game, "r1", 5, function(g) return find(g, "calibrated") ~= nil end), "calibrated")
    local st = vown(game).debugState()
    return find(game, "calibrated"), st.profile, left, right, st.kLock
  end
  local defaults = PR.defaults("test|steer|0")
  local cal, profile, left, right, kLock = sweep(defaults)
  T.ok(left and right, "requested both locks")
  T.near(cal.g0, 0.18, 0.002, "G0 from the small angles")
  T.near(cal.lockL, 0.27, 0.008, "left lock")
  T.near(cal.lockR, 0.28, 0.008, "right lock")
  T.eq(cal.lock, cal.lockL, "the weaker side limits the turn")
  T.eq(kLock, cal.lock, "the run uses the measured lock")
  T.eq(profile.steer.lock, cal.lock, "stored in the profile")
  local again, _, leftAgain, rightAgain = sweep(assert(PR.validate(profile)))
  T.ok(not leftAgain and not rightAgain, "no full-lock phases with a saved value")
  T.eq(again.samples, cal.samples, "the same small-angle samples")
  T.eq(again.g0, cal.g0, "the same fit")
  T.near(again.lock, cal.lock, 1e-9, "the accepted lock is reported again")

  local incomplete, pending = sweep(defaults, true)
  T.eq(incomplete.lockR, nil, "the capped input never reached right lock")
  T.eq(incomplete.lock, nil, "one side alone is insufficient")
  T.eq(pending.steer.lock, nil, "incomplete measurement is not saved")
  local retried, _, retryLeft, retryRight = sweep(pending)
  T.ok(retryLeft and retryRight, "the next standstill start retries")
  T.eq(retried.lock, cal.lock, "a complete sweep recovers the value")

  local invalid, rejected = sweep(defaults, false, function(s)
    return math.atan(2.8 * s * (0.18 + 0.22 * max(abs(s) - 0.4, 0) / 0.6))
  end)
  T.ok(invalid.lockL > 1.6 * invalid.g0 and invalid.lockR > 1.6 * invalid.g0, "both readings exceed the sanity bound")
  T.eq(invalid.lock, nil, "the implausible measurement is ignored")
  T.eq(rejected.steer.lock, nil, "the implausible measurement is not saved")
end))

-- DoD: a silent GE stops the car on the route --------------------------------------

T.test("own driver: GE goes silent -> watchdog stop on the route before the window end", function()
  local game = newGame()
  local pts, total = track({{len = 200}})
  start(game, "r1", pts, nil)
  run(game, "r1", 60, function(g) return g.car.y > 60 end)
  T.ok(find(game, "started"), "driving: " .. trail(game))
  game.silent = true
  local ok, st = run(game, "r1", 60, parked)
  T.ok(ok, "parked: " .. trail(game))
  T.ok(find(game, "stopping", "watchdog"), "watchdog stop: " .. trail(game))
  T.ok(find(game, "parked", "stopped"), "then parked: " .. trail(game))
  T.ok(game.car.y < total, "stopped before the window end: " .. game.car.y)
  T.ok(abs(game.car.x) < 1, "on the route: " .. game.car.x)
  T.ok(not st.reverse, "never in reverse")
end)

T.test("own driver: no new window -> stops at the window end and parks (path_end)", function()
  local game = newGame()
  local pts, total = track({{len = 200}})
  start(game, "r1", pts, nil)
  local ok, st = run(game, "r1", 60, parked)
  T.ok(ok, "parked: " .. trail(game))
  T.ok(find(game, "parked", "path_end"), "parked at the window end: " .. trail(game))
  T.ok(game.car.y < total and game.car.y > total - 8, "at the window end: " .. game.car.y)
  T.ok(not st.reverse, "never in reverse")
end)

-- DoD: parks without reverse (arcade) ------------------------------------------------

for _, case in ipairs({{name = "ABS", abs = true}, {name = "no ABS", abs = false}}) do
  T.test("own driver: parks without reverse in the arcade gearbox (" .. case.name .. ")", function()
    local game = newGame({abs = case.abs}, "arcade")
    local pts, total = track({{len = 120}})
    start(game, "r1", pts, total)
    local ok, st = run(game, "r1", 60, parked)
    T.ok(ok and find(game, "parked", "arrived"), "parked at the goal: " .. trail(game))
    local x, y = game.car.x, game.car.y
    for _ = 1, 180 do
      S.step(game)
      if game.car.gear < 0 then st.reverse = true end
    end
    T.ok(not st.reverse, "never in reverse")
    T.ok(sqrt((game.car.x - x) ^ 2 + (game.car.y - y) ^ 2) < 0.05, "stays put")
    T.eq(game.controller.gearboxMode, "arcade", "the player's arcade restored")
  end)
end

-- DoD: braking without ABS -----------------------------------------------------------

T.test("own driver: without ABS the planned braking never locks a wheel", function()
  local game = newGame({abs = false, speed = 25})
  local pts, total = track({{len = 150}, {r = 40, deg = 90, right = true}, {len = 60}})
  start(game, "r1", pts, total)
  local ok, st = run(game, "r1", 60, parked)
  T.ok(ok and find(game, "parked", "arrived"), "parked at the goal: " .. trail(game))
  T.eq(st.maxLockS, 0, "no locked wheel")
  T.ok(st.maxLat < 1.2, "on the route: " .. st.maxLat)
end)

T.test("own driver: without ABS a full stop eases locked wheels (slip limiter)", function()
  local game = newGame({abs = false, speed = 25})
  local pts = track({{len = 400}})
  start(game, "r1", pts, nil)
  run(game, "r1", 60, function(g) return g.car.y > 40 end)
  game.venv.beamstate.damage = 0
  run(game, "r1", 60, function(g) return g.car.y > 45 end)
  game.venv.beamstate.damage = 20000 -- crash: straight stop at full brake
  local y0, v0 = game.car.y, FC.speed(game.car)
  local ok, st = run(game, "r1", 60, parked)
  T.ok(ok and find(game, "stopping", "crash"), "crash stop: " .. trail(game))
  T.ok(find(game, "parked", "stopped"), "parked: " .. trail(game))
  T.ok(st.maxLockS < 0.3, "locks are eased within 0.3 s: " .. st.maxLockS)
  T.ok(game.car.y - y0 < v0 * v0 / (2 * 0.55 * FC.G), "stops within a 0.55 g distance: " .. (game.car.y - y0))
end)

-- DoD: a takeover mid-run ------------------------------------------------------------

T.test("own driver: a player takeover mid-run hands the car back at once", function()
  local game = newGame()
  local pts, total = track(TEST_TRACK)
  start(game, "r1", pts, total)
  run(game, "r1", 60, function(g) return g.car.y > 50 end)
  T.ok(FC.speed(game.car) > 5, "driving")
  local frame = game.frame + 1
  S.step(game, {beforeInput = function(g) S.inject(g, "throttle", 0.6, FI.FILTER_PAD) end})
  S.steps(game, 3)
  T.ok(find(game, "override"), "override: " .. trail(game))
  T.eq(vown(game).debugState(), nil, "the own driver stopped")
  for _, e in ipairs(game.inputLog) do
    T.ok(not (e.source == "fearless" and e.frame >= frame), "no own write after the takeover")
  end
  local stt = game.venv.input.state
  T.eq(stt.throttle.val, 0.6, "the player's throttle")
  T.eq(stt.throttle.source, "local", "the player's source")
  T.eq(stt.parkingbrake.val, 0, "parking brake off")
  T.eq(game.controller.gearboxMode, W.SPAWN_GEARBOX, "realistic gearbox back")
  T.eq(game.venv.ai.mode, "disabled", "game AI still disabled")
end)

-- STARTING proof ---------------------------------------------------------------------

T.test("own driver: STARTING proof = two frames of fresh own writes on every channel", function()
  local game = newGame()
  local pts, total = track({{len = 100}})
  start(game, "r1", pts, total)
  S.step(game)
  T.eq(carState(game), "starting", "not after one frame")
  S.step(game)
  T.eq(carState(game), "driving", "driving on the second frame")
  for _, ch in ipairs({"steering", "throttle", "brake", "parkingbrake"}) do
    T.eq(game.venv.input.state[ch].source, "fearless", ch .. " source")
  end
end)

T.test("own driver: a channel the writes do not reach refuses the start (input_blocked)", function()
  local game = newGame()
  local pts, total = track({{len = 100}})
  start(game, "r1", pts, total)
  S.step(game, {beforeAi = function(g) g.venv.input.allowedInputSources.brake = {["local"] = true} end})
  S.runUntil(game, function(g) return find(g, "refused") ~= nil end, 60)
  T.ok(find(game, "refused", "input_blocked"), "refused: " .. trail(game))
  T.eq(game.controller.gearboxMode, W.SPAWN_GEARBOX, "gearbox restored")
end)

T.test("own driver: refuses without a route window and far off the route", function()
  local game = newGame()
  cmd(game, 'fearless_vdrive.start("r1", {}, {driver = "own"})')
  S.steps(game, 2) -- a vehicle message reaches GE one frame later
  T.ok(find(game, "refused", "no_route"), "no window: " .. trail(game))
  local far = newGame({x = 12})
  local pts, total = track({{len = 100}})
  start(far, "r2", pts, total)
  S.steps(far, 2)
  T.ok(find(far, "refused", "off_route"), "off the route: " .. trail(far))
  T.eq(far.controller.gearboxMode, W.SPAWN_GEARBOX, "gearbox untouched")
end)

-- Safety chain (plan 5.5) -----------------------------------------------------------

T.test("own driver: loss of control -> straight full stop -> parked", function()
  local game = newGame()
  local pts = track({{len = 400}})
  start(game, "r1", pts, nil)
  run(game, "r1", 60, function(g) return FC.speed(g.car) > 15 end)
  FC.kick(game.car, 2.5, 0.6)
  local straightLim = false
  local ok = run(game, "r1", 60, function(g)
    local plan = vown(g).plan()
    if plan and plan.mode == "stop_straight" and plan.lim ~= nil then straightLim = true end
    return parked(g)
  end)
  T.ok(ok and find(game, "stopping", "lost_control"), "lost control: " .. trail(game))
  T.ok(not straightLim, "the straight stop has no profile: plan.lim nil")
  T.ok(find(game, "parked", "stopped"), "parked: " .. trail(game))
end)

-- (PE3: the ground beside the road is loose; beside it on asphalt the
-- check holds OFFROAD_HOLD on a newer window, the tests below)
T.test("own driver: off the road -> stop off_road", function()
  local game = newGame({surfaceAt = function(x) return x > HW and FC.DIRT or FC.ASPHALT end})
  local pts = track({{len = 400}})
  start(game, "r1", pts, nil)
  run(game, "r1", 60, function(g) return FC.speed(g.car) > 10 end)
  FC.place(game.car, HW + 3, game.car.y, math.pi / 2, FC.speed(game.car))
  run(game, "r1", 60, parked)
  T.ok(find(game, "stopping", "off_road"), "off road: " .. trail(game))
end)

-- PE3 (28.11. 22:40): the plain off-road check. One GE window whose
-- half-width at the car came out too narrow (hw 4 -> 1.2) must not stop a car
-- on the asphalt; it stops when that holds OFFROAD_HOLD on a newer window,
-- sooner on a loose surface or at once far beyond.
local OFF_LAT = 3.4
local function hwPts(pts, hw)
  local out = {}
  for i, p in ipairs(pts) do out[i] = {x = p.x, y = p.y, z = p.z, hw = hw} end
  return out
end
local function setPath(game, seq, pts)
  cmd(game, string.format("fearless_vdrive.setPath(%q, %d, %s, nil)", "r1", seq, lit(pts)))
end
-- A run on a 600 m straight of hw 4 at 15 m/s, then the car put at lat.
local function offRoadRun(car, lat)
  local game = newGame(car)
  local pts = hwPts(track({{len = 600}}), 4)
  start(game, "r1", pts, nil)
  run(game, "r1", 60, function(g) return FC.speed(g.car) > 15 end)
  FC.place(game.car, lat, game.car.y, math.pi / 2, FC.speed(game.car))
  return game, pts
end
-- Steps the run for secs (not ending at a stop).
local function runFor(game, secs, each)
  local t1 = game.t + secs
  return run(game, "r1", t1, function(g) if each then each(g) end return g.t >= t1 end)
end

T.test("own driver: one narrow window at the car on asphalt: no off_road, drives on when hw 4 returns", function()
  local game, pts = offRoadRun(nil, OFF_LAT)
  runFor(game, 0.1)
  setPath(game, 2, hwPts(pts, 1.2))
  local beyond = false
  runFor(game, 0.3, function(g) if vown(g).debugState().offHold then beyond = true end end)
  T.ok(beyond, "the narrow window put the car beyond hw + margin")
  setPath(game, 3, hwPts(pts, 4))
  runFor(game, 2)
  T.eq(find(game, "stopping"), nil, "no stop: " .. trail(game))
  T.eq(carState(game), "driving", "drives on")
  T.eq(vown(game).debugState().offHold, nil, "back within the road")
end)

T.test("own driver: 0.3 m beyond the limit across two asphalt windows: off_road (held)", function()
  local lat = 1.2 + 2 + 0.3
  local game, pts = offRoadRun(nil, lat)
  local function pin(g) FC.place(g.car, lat, g.car.y, math.pi / 2, 15) end
  runFor(game, 0.1, pin)
  setPath(game, 2, hwPts(pts, 1.2))
  runFor(game, 0.3, pin)
  T.eq(find(game, "stopping"), nil, "not after one window: " .. trail(game))
  setPath(game, 3, hwPts(pts, 1.2))
  runFor(game, 0.3, pin)
  local m = find(game, "stopping", "off_road")
  T.ok(m, "off_road: " .. trail(game))
  T.ok(m and m.off_by == "held" and m.win == 3 and m.win0 == 2, "held on a newer window: "
    .. tostring(m and m.off_by) .. " " .. tostring(m and m.win) .. "/" .. tostring(m and m.win0))
  T.ok(m and m.held >= 0.5 and m.held <= 0.6 and m.hw == 1.2 and m.surf_class == "asphalt" and m.surf == "ASPHALT",
    "the event's details: held " .. tostring(m and m.held) .. " hw " .. tostring(m and m.hw))
  T.ok(m and type(m.lat) == "number" and type(m.dev) == "number" and abs(m.lat + m.dev) > 3.2, "lat + dev beyond hw + 2")
end)

-- PE fix 2 (Codex): the car 5 m off the centre at 15 m/s on an asphalt-class
-- verge while the windows flicker hw 1.2 / 4 every 0.5 s. A wide window
-- between two narrow ones does not restart the hold (it restarted on each
-- wide one: braking 1.5 s / 23 m late, or never): the hold counts the time
-- beyond and stops "held" on the next narrow window (0.5 s beyond, on a
-- newer window than the first).
T.test("own driver: windows flickering hw 1.2 / 4 every 0.5 s with the car 5 m off on asphalt: off_road (held) "
  .. "on the second narrow window", function()
  local game, pts = offRoadRun(nil, 5)
  local function pin(g) FC.place(g.car, 5, g.car.y, math.pi / 2, 15) end
  runFor(game, 0.1, pin)
  setPath(game, 2, hwPts(pts, 1.2))
  runFor(game, 0.5, pin)
  T.eq(find(game, "stopping"), nil, "not on the first narrow window: " .. trail(game))
  setPath(game, 3, hwPts(pts, 4))
  runFor(game, 0.5, pin)
  T.eq(find(game, "stopping"), nil, "not within on the wide window: " .. trail(game))
  T.ok(vown(game).debugState().offHold ~= nil, "the wide window between does not end the hold")
  setPath(game, 4, hwPts(pts, 1.2))
  local t4 = game.t
  run(game, "r1", game.t + 0.6, function(g)
    if find(g, "stopping") then return true end
    pin(g)
    return false
  end)
  local m = find(game, "stopping", "off_road")
  T.ok(m, "off_road: " .. trail(game))
  T.ok(m and m.off_by == "held" and m.win == 4 and m.win0 == 2, "held on a newer window: "
    .. tostring(m and m.off_by) .. " " .. tostring(m and m.win) .. "/" .. tostring(m and m.win0))
  T.ok(m and m.held >= 0.45 and m.held <= 0.65, "about 0.5 s beyond: " .. tostring(m and m.held))
  T.ok(game.t - t4 <= 0.1, string.format("at once on the second narrow window: %.2f s", game.t - t4))
end)

for _, case in ipairs({
  {over = 0.12, duration = 0.1},
  {over = 0.3, duration = 0.3, held = 0.25},
  {over = 1.0, duration = 0.05, held = 0},
  {over = 1.8, duration = 0.05, held = 0},
}) do
  T.test(string.format("own driver: loose shoulder %.2f m beyond the limit for %.2f s", case.over, case.duration), function()
    local lawn = {surfaceAt = function(x) return x > 3 and FC.DIRT or FC.ASPHALT end}
    local lat = 1.2 + 2 + case.over
    local game, pts = offRoadRun(lawn, lat)
    local function pin(g) FC.place(g.car, lat, g.car.y, math.pi / 2, 15) end
    runFor(game, 0.1, pin)
    T.eq(find(game, "stopping"), nil, "within hw 4 on the lawn: " .. trail(game))
    setPath(game, 2, hwPts(pts, 1.2))
    runFor(game, case.duration, pin)
    local m = find(game, "stopping", "off_road")
    if case.held then
      T.ok(m and m.off_by == "now" and m.surf_class == "loose" and m.surf == "DIRT", trail(game))
      T.ok(m.held >= case.held and m.held <= case.held + 0.02, "hold on the loose shoulder: " .. m.held)
    else
      T.eq(find(game, "stopping"), nil, "a brief loose shoulder excursion: " .. trail(game))
      T.ok(vown(game).debugState().offHold, "the excursion is counted")
    end
  end)
end

T.test("own driver: Earth origin shift on dirt holds for a window in the new frame", function()
  local game, pts = offRoadRun({surfaceAt = function() return FC.DIRT end}, 0)
  local xShift, yShift = 9503.57, -3375
  local car = game.car
  FC.place(car, car.x + xShift, car.y + yShift, car.th, FC.speed(car))
  setPath(game, 2, pts) -- GE may still have the previous frame's map
  runFor(game, 0.1)
  T.eq(carState(game), "driving", "the mismatched window holds the run: " .. trail(game))
  T.eq(vown(game).debugState().seq, 1, "the newer sequence was still in the old frame")
  T.eq(vown(game).debugState().offHold, nil, "the bad projection is not off-road evidence")
  T.ok(game.car.electrics.values.brake > 0, "brakes while waiting for matching geometry")

  local shifted = {}
  for i, p in ipairs(pts) do shifted[i] = {x = p.x + xShift, y = p.y + yShift, z = p.z, hw = p.hw} end
  setPath(game, 3, shifted)
  runFor(game, 0.2)
  local own = vown(game)
  T.eq(own.debugState().seq, 3, "the first window in the car's new frame is accepted")
  T.ok(own.plan().lat_err and abs(own.plan().lat_err) < 1, "the recovered line is under the car")
  T.eq(find(game, "stopping"), nil, "the run continues: " .. trail(game))
end)

T.test("own driver: a non-finite lateral projection on dirt is retried", function()
  local game = offRoadRun({surfaceAt = function() return FC.DIRT end}, 0)
  local own = vown(game)
  local P = game.venv.require("fearless/path")
  local project, drivePath = P.project, own.debugState().path
  for _, lat in ipairs({math.huge, 0 / 0}) do
    P.project = function(path, ...)
      local pr = project(path, ...)
      if path == drivePath then pr.lat = lat end
      return pr
    end
    runFor(game, 0.05)
    T.eq(carState(game), "driving", "the invalid projection holds the run: " .. trail(game))
    T.eq(own.debugState().hint, nil, "the invalid projection does not become the next hint")
  end
  P.project = project
  runFor(game, 0.1)
  T.ok(own.plan().lat_err and abs(own.plan().lat_err) < 1, "the next usable projection drives")
  T.eq(find(game, "stopping"), nil, "the run continues: " .. trail(game))
end)

T.test("own driver: a sane projection beyond the road margin on dirt still stops immediately", function()
  local game = offRoadRun({surfaceAt = function() return FC.DIRT end}, 6.8)
  runFor(game, 0.05)
  local m = find(game, "stopping", "off_road")
  T.ok(m and m.off_by == "now" and m.held == 0 and m.surf == "DIRT",
    "a loose-surface departure stops on its first check: " .. trail(game))
  T.ok(m and abs(m.lat + m.dev) > m.hw + 2 and abs(m.lat + m.dev) < m.hw + 6,
    "the loose-surface stop is inside the far-off-road threshold")
end)

T.test("own driver: 5 m beyond the off-road limit on asphalt: off_road at once", function()
  local game = offRoadRun(nil, 4 + 2 + 5)
  run(game, "r1", game.t + 0.5, function(g) return find(g, "stopping") ~= nil end)
  local m = find(game, "stopping", "off_road")
  T.ok(m and m.off_by == "far" and m.held < 0.05 and m.hw == 4, "far: " .. trail(game) .. " "
    .. tostring(m and m.off_by) .. " " .. tostring(m and m.held))
end)

T.test("own driver: a 30 deg sideslip beside the road is lost_control at once (regression)", function()
  local game = offRoadRun(nil, OFF_LAT)
  local car, v = game.car, FC.speed(game.car)
  car.th = math.pi / 2 + rad(30) -- the velocity stays north: beta 30 deg
  FC.publish(car)
  run(game, "r1", game.t + 0.2, function(g) return find(g, "stopping") ~= nil end)
  T.ok(find(game, "stopping", "lost_control"), "lost_control: " .. trail(game))
  T.ok(v > 10, "at speed")
end)

-- PE fix 4 (log _230625, two sharp gravel junctions, ~110 deg at 3.1-3.6 m/s
-- and full lock): the sideslip check measures the rear axle's slip angle, not
-- the reference node's (2.2 m ahead of the rear axle there: atan(2.2 k) alone
-- reached 25 deg at k ~0.23 1/m while the rear axle slipped 0.5-2 deg).
T.test("own driver: lost_control sideslip at the rear axle: a tight turn's kinematic slip at the ref node is not "
  .. "lost, a 30 deg rear-axle slip is", function()
  local game = newGame()
  local VEH = vown(game).debugVeh()
  T.ok(VEH and VEH.slipLost, "VEH.slipLost")
  local geo = {rear = -2.2, wheelbase = 2.5}
  local u, r = 3.2, 0.75 -- k = r / u ~0.23 1/m (the sbr's G0 0.232)
  local turn = {speed = u, u = u, r = r, w = r * 2.2}
  T.ok(abs(math.atan2(turn.w, u)) > rad(25), "the ref node's own slip is beyond 25 deg (the old check's stop)")
  T.ok(not VEH.slipLost(turn, geo), "the rear axle rolling (no slip): not lost")
  T.ok(not VEH.slipLost({speed = u, u = u, r = -r, w = -r * 2.2}, geo), "the same turn to the left: not lost")
  for _, sgn in ipairs({1, -1}) do
    local wr = sgn * math.tan(rad(30)) * u -- the rear axle slipping 30 deg
    T.ok(VEH.slipLost({speed = u, u = u, r = r, w = wr + r * 2.2}, geo), "the rear axle slipping 30 deg: lost "
      .. sgn)
  end
  T.ok(VEH.slipLost({speed = 15, u = 15, r = 0, w = math.tan(rad(30)) * 15}, geo), "a 30 deg sideslip without "
    .. "yaw: lost")
end)

T.test("own driver: the game AI switching on ends the run (foreign_ai)", function()
  local game = newGame()
  local pts = track({{len = 400}})
  start(game, "r1", pts, nil)
  run(game, "r1", 60, function(g) return FC.speed(g.car) > 5 end)
  rawget(game.venv, "ai").mode = "traffic"
  S.steps(game, 2)
  T.ok(find(game, "stopped", "foreign_ai"), "foreign: " .. trail(game))
  T.eq(vown(game).debugState(), nil, "the own driver stopped")
end)

-- At 15 fps the ray budget shortens the reach (docs/v0.3.4-topspeed-plan.md
-- 3.3) so that the scan, not the engine, caps this car on gravel.
T.test("own driver: with obstacle detection the speed stays where the scan can stop it", function()
  local game = newGame({surfaceAt = function() return FC.GRAVEL end})
  game.frameDt = function() return 1 / 15 end
  local pts, total = track({{len = 1500}})
  start(game, "r1", pts, total)
  local aHard = 0.8 * 0.95 * FC.MATERIALS[FC.GRAVEL].mu * 9.81 -- the emergency stop, not the driving limit
  -- (planned with control OBS_STOP_SHARE of it, 0.4.5 PF fix 1b)
  local aCap = require("fearless/control").OBS_STOP_SHARE * aHard
  local vTop, reachAtTop, vCap, over = 0, false, nil, -math.huge
  run(game, "r1", 120, function(g)
    local v = FC.speed(g.car)
    local lim = rawget(g.venv, "fearless_vobstacle").limits("r1")
    if lim then
      local cap = O.maxSpeed(aCap, lim.tConfirm, 5, lim.reach)
      if v > vTop then vTop, vCap = v, cap end
      over = max(over, v - cap)
    end
    local plan = vown(g).plan()
    -- docs/v0.3.4-topspeed-plan.md 4: at the scan's speed cap the reach binds
    if plan and plan.lim == "reach" and g.car.y < 600 then reachAtTop = true end
    return parked(g)
  end)
  T.ok(reachAtTop, "plan.lim reach at the scan's cap")
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.ok(vCap and vCap < 60, "the budget lowers the cap: " .. tostring(vCap))
  T.ok(over <= 0.5, "never over the scan's cap: " .. over)
  T.ok(vTop >= vCap - 3, "the cap is what limits: " .. vTop .. " / " .. vCap)
end)

-- The front bumper's centre (fake_car.lua getFrontPosition), along +y.
local function frontY(game)
  local car = game.car
  return car.y + math.sin(car.th) * (car.p.wheelbase * (1 - car.p.frontWeight) + FC.OVERHANG)
end

-- Drives at the speed and stops for a 2 m box across the road at boxY (it
-- appears when the front is `appear` m before it, else it is there from the
-- start). Records the speed and the front's distance when the obstacle stop
-- starts, whether it braked hard and how much the car sped up after the
-- obstacle was confirmed (from the lowest speed since then, not per frame)
-- and the scan's limits then; fps (optional) fixes the frame rate.
local function obstacleRun(speed, boxY, total, appear, fps)
  local world = R.newWorld()
  local function addBox() R.addBox(world, {min = {x = -1, y = boxY, z = 0}, max = {x = 1, y = boxY + 1, z = 1}}) end
  if not appear then addBox() end
  local game = newGame({world = world, speed = speed})
  if fps then game.frameDt = function() return 1 / fps end end
  -- the 0.3.2 stop: evasion off (it would pass the 2 m box on the 7 m road)
  start(game, "r1", track({{len = total}}), total, "evasion = false")
  local rec = {hard = false, rise = 0, minProfA = 0, lims = {}}
  run(game, "r1", 120, function(g)
    if appear and boxY - frontY(g) <= appear then addBox() appear = nil end
    local stt, v = vown(g).debugState(), FC.speed(g.car)
    if stt and stt.obsStopS then
      local plan = vown(g).plan()
      if plan and plan.mode == "drive" then rec.lims[plan.lim or "nil"] = true end
      if not rec.vStop then
        rec.vStop, rec.dStop = v, boxY - frontY(g)
        rec.lim = rawget(g.venv, "fearless_vobstacle").limits("r1")
      end
      rec.hard = rec.hard or stt.obsHard
      rec.vMin = math.min(rec.vMin or v, v)
      rec.rise = max(rec.rise, v - rec.vMin)
      for _, a in ipairs(stt.prof.a) do rec.minProfA = math.min(rec.minProfA, a) end
    end
    return parked(g)
  end)
  return game, rec
end

-- At the scan edge: at 12 fps the ray budget caps the reach (docs/v0.3.4-topspeed-plan.md
-- 3.3), the car drives at the radar's cap and an obstacle entering at the
-- capped edge needs the emergency braking. Appearing 250 m ahead at the
-- highest speed that still fits there (60 fps), it is confirmed late, so the
-- stop needs about the full emergency braking.
local T_CONFIRM_60 = O.confirmTime(0.25 + 1 / 60) -- the scan's tConfirm at 60 fps
for _, appear in ipairs({false, 250}) do
  T.test("own driver: an obstacle " .. (appear and "appearing 250 m ahead" or "at the scan edge")
    .. " at the top speed -> hard stop before it", function()
    local aHard = 0.8 * 0.95 * 9.81
    local vRun = appear and O.maxSpeed(aHard, T_CONFIRM_60, 5, appear) - 0.5 or 60
    local game, rec = obstacleRun(vRun, appear and 1000 or 1500, 2200, appear or nil, not appear and 12 or nil)
    local boxY = appear and 1000 or 1500
    T.ok(find(game, "parked", "obstacle"), "parked for the obstacle: " .. trail(game))
    local lim = rec.lim
    T.ok(lim, "the scan's limits when confirmed")
    -- (the radar vMax plans with control OBS_STOP_SHARE of the emergency
    -- braking, 0.4.5 PF fix 1b)
    local vTop = appear and vRun or O.maxSpeed(require("fearless/control").OBS_STOP_SHARE * aHard, lim.tConfirm, 5,
      lim.reach)
    if not appear then T.ok(lim.reach < 400, "the budget caps the reach: " .. lim.reach) end
    T.ok(rec.vStop and rec.vStop >= vTop - 2, "at the top speed when confirmed: " .. tostring(rec.vStop)
      .. " / " .. vTop)
    local dMax = appear or lim.reach
    T.ok(rec.dStop and rec.dStop > dMax - rec.vStop * lim.tConfirm and rec.dStop <= dMax + 1,
      "confirmed near the scan edge: " .. tostring(rec.dStop) .. " (edge " .. dMax .. ")")
    -- appearing: an emergency stop; at the capped edge the normal braking
    -- (gripShare 0.6 * mu * g, 0.4.3 M) may fit the stop: then no hard one
    T.ok(rec.hard or (not appear and rec.minProfA >= -0.6 * 9.81 - 1e-6),
      "an emergency stop, or the normal braking fits: " .. rec.minProfA)
    T.ok(rec.minProfA >= -aHard - 1e-6, "the plan brakes at most at the emergency share: " .. rec.minProfA)
    if appear then T.ok(rec.minProfA < -0.9 * aHard, "about the full emergency braking: " .. rec.minProfA) end
    -- (a normal-braking stop's ramp starts ahead of the car: its cruise ripple
    -- before the ramp, 0.07 m/s at the capped edge with gripShare, 0.4.3 M)
    T.ok(rec.rise < (rec.hard and 0.05 or 0.1), "no speeding up towards the obstacle: " .. rec.rise)
    local gap = boxY - frontY(game)
    -- (PF fix 1b: the obstacle stop's pedal scaled to the stopping capability
    -- leaves the appearing case ~7 m before the box: a controlled stop, no contact)
    T.ok(gap >= 4 and gap < 8, "the front stopped about 5-7 m before the box: " .. gap)
    print(string.format("own %s: %.1f m/s (top %.1f, start %.1f), confirmed %.0f m ahead (edge %.0f, tConfirm %.3f s),"
      .. " plan's hardest %.2f m/s^2 (emergency %.2f), front %.2f m before the box",
      appear and "obstacle appearing 250 m ahead" or "obstacle at the 12 fps capped edge", rec.vStop, vTop, vRun,
      rec.dStop, dMax, lim.tConfirm, rec.minProfA, aHard, gap))
  end)
end

T.test("own driver: an obstacle with room for a gentle stop brakes at the normal limit", function()
  local game, rec = obstacleRun(30, 400, 800)
  T.ok(find(game, "parked", "obstacle"), "parked for the obstacle: " .. trail(game))
  T.ok(rec.vStop and rec.vStop > 25, "confirmed at speed: " .. tostring(rec.vStop))
  T.ok(not rec.hard, "no emergency stop")
  T.ok(rec.lims.obstacle, "plan.lim obstacle while stopping for it (docs/v0.3.4-topspeed-plan.md 4)")
  T.ok(not rec.lims["end"] and not rec.lims.window, "no end or window while the obstacle binds")
  local aLim = 0.6 * 9.81 -- the style's gripShare braking prior (0.4.3 M; without it 0.7 * 0.57)
  T.ok(rec.minProfA >= -aLim - 1e-6, "the plan brakes at most at the limit: " .. rec.minProfA)
  local gap = 400 - frontY(game)
  T.ok(gap >= 4 and gap < 7, "the front stopped about 5 m before the box: " .. gap)
end)

T.test("own driver: a foreign ai.setMode('stop') hands the car back (no AI loop writes)", function()
  local game = newGame()
  local pts = track({{len = 400}})
  start(game, "r1", pts, nil)
  run(game, "r1", 60, function(g) return FC.speed(g.car) > 10 end)
  T.ok(game.venv.input.state.throttle.val > 0.1, "driving on the throttle")
  rawget(game.venv, "ai").setMode("stop")
  S.steps(game, 2)
  T.ok(find(game, "stopped", "foreign_ai"), "foreign: " .. trail(game))
  T.eq(vown(game).debugState(), nil, "the own driver stopped")
  local stt = game.venv.input.state
  T.eq(stt.throttle.val, 0, "throttle released")
  T.ok(stt.throttle.source ~= "fearless", "not the own write: " .. tostring(stt.throttle.source))
  T.eq(game.controller.gearboxMode, W.SPAWN_GEARBOX, "the player's gearbox restored")
  T.eq(game.venv.ai.mode, "disabled", "the AI is disabled")
end)

T.test("own driver: the player's gearbox comes back when a foreign AI is disabled", function()
  local game = newGame()
  local pts = track({{len = 400}})
  start(game, "r1", pts, nil)
  run(game, "r1", 60, function(g) return FC.speed(g.car) > 5 end)
  local ai = rawget(game.venv, "ai")
  ai.setMode("traffic") -- saves the run's arcade as its own restore mode
  S.steps(game, 3)
  T.ok(find(game, "stopped", "foreign_ai"), "foreign: " .. trail(game))
  T.eq(game.controller.gearboxMode, "arcade", "the foreign AI keeps arcade")
  ai.setMode("disabled")
  S.steps(game, 2)
  T.eq(game.controller.gearboxMode, W.SPAWN_GEARBOX, "the player's gearbox restored")
end)

T.test("own driver: a pending gearbox survives Ctrl+R and a same-frame new run", function()
  local game = newGame()
  local pts = track({{len = 400}})
  start(game, "r1", pts, nil)
  run(game, "r1", 60, function(g) return FC.speed(g.car) > 5 end)
  rawget(game.venv, "ai").setMode("traffic")
  S.steps(game, 3)
  T.ok(find(game, "stopped", "foreign_ai"), "foreign: " .. trail(game))
  W.reloadVehicle(game)
  S.step(game)
  rawget(game.venv, "ai").setMode("disabled")
  S.steps(game, 2)
  T.eq(game.controller.gearboxMode, W.SPAWN_GEARBOX, "restored after the reload")

  local g2 = newGame()
  start(g2, "r2", pts, nil)
  run(g2, "r2", 60, function(g) return FC.speed(g.car) > 5 end)
  rawget(g2.venv, "ai").setMode("traffic")
  S.steps(g2, 3)
  T.ok(find(g2, "stopped", "foreign_ai"), "foreign: " .. trail(g2))
  rawget(g2.venv, "ai").setMode("disabled")
  start(g2, "r3", pts, nil) -- same frame as the disable: electrics still say arcade
  S.step(g2)
  local stt = rawget(g2.venv, "fearless_vdrive").onSerialize("save").run
  T.eq(stt and stt.gearboxSaved, W.SPAWN_GEARBOX, "the new run saves the player's mode")
end)

T.test("own driver: a failing beginStop hands the car back (driver_error)", function()
  local game = newGame()
  local pts = track({{len = 400}})
  start(game, "r1", pts, nil)
  run(game, "r1", 60, function(g) return FC.speed(g.car) > 10 end)
  vown(game).beginStop = function() error("boom") end
  cmd(game, 'fearless_vdrive.stop("r1")')
  S.steps(game, 3)
  T.ok(find(game, "stopped", "driver_error"), "handover: " .. trail(game))
  T.eq(find(game, "stopping"), nil, "no STOPPING without a stop: " .. trail(game))
  T.eq(carState(game), "manual", "manual")
  T.eq(game.venv.input.state.throttle.val, 0, "throttle released")
  T.eq(game.controller.gearboxMode, W.SPAWN_GEARBOX, "the player's gearbox restored")
end)

T.test("own driver: GE stop -> follows the route while braking -> parked", function()
  local game = newGame()
  local pts = track({{len = 80}, {r = 60, deg = 90, right = true}, {len = 300}})
  start(game, "r1", pts, nil)
  run(game, "r1", 60, function(g) return g.car.y > 70 end)
  cmd(game, 'fearless_vdrive.stop("r1")')
  local ok, st = run(game, "r1", 60, parked)
  T.ok(ok and find(game, "stopping", "ge_stop"), "GE stop: " .. trail(game))
  T.ok(find(game, "parked", "stopped"), "parked: " .. trail(game))
  T.ok(st.maxBeta < rad(4), "a calm stop")
end)

T.test("own driver: Ctrl+R mid-run -> straight stop -> parked, gearbox restored", function()
  local game = newGame()
  local pts = track({{len = 400}})
  start(game, "r1", pts, nil)
  run(game, "r1", 60, function(g) return FC.speed(g.car) > 10 end)
  W.reloadVehicle(game)
  local ok = run(game, "r1", 60, parked)
  T.ok(ok and find(game, "stopping", "reload"), "reload stop: " .. trail(game))
  T.ok(find(game, "parked", "stopped"), "parked: " .. trail(game))
  T.eq(game.controller.gearboxMode, W.SPAWN_GEARBOX, "gearbox restored")
end)

T.test("own driver: setPath takes only a newer window", function()
  local game = newGame()
  local short = track({{len = 100}})
  local long = track({{len = 300}})
  start(game, "r1", short, nil)
  S.steps(game, 3)
  cmd(game, string.format("fearless_vdrive.setPath(%q, 1, %s, nil)", "r1", lit(long)))
  S.step(game)
  T.near(vown(game).debugState().path.length, 100, 1, "seq 1 again ignored")
  cmd(game, string.format("fearless_vdrive.setPath(%q, 2, %s, 250)", "r1", lit(long)))
  S.step(game)
  local stt = vown(game).debugState()
  T.near(stt.path.length, 300, 1, "seq 2 taken")
  T.eq(stt.goalS, 250, "goal distance")
  cmd(game, string.format("fearless_vdrive.reroute(%q, {%q})", "r1", "a"))
  S.step(game)
  T.eq(#game.aiLog.driveUsingPath, 0, "game-only commands are ignored by the own driver")
end)

-- docs/v0.3.4-topspeed-plan.md 4: plan.lim, what binds the plan ------------------------

-- Drives until done; returns the plan.lim values seen in mode drive (a set
-- and the order first seen).
local function limsSeen(game, runId, maxS, done)
  local seen, order = {}, {}
  local ok = run(game, runId, maxS, function(g)
    local plan = vown(g).plan()
    local l = plan and plan.mode == "drive" and plan.lim
    if l and not seen[l] then seen[l], order[#order + 1] = true, l end
    return done(g)
  end)
  return seen, table.concat(order, " "), ok
end

T.test("own driver: plan.lim none while accelerating, window when braking for the window end", function()
  local game = newGame()
  start(game, "r1", track({{len = 800}}), nil, "obstacles = false")
  local seen, order, ok = limsSeen(game, "r1", 60, parked)
  T.ok(ok and find(game, "parked", "path_end"), "parked at the window end: " .. trail(game))
  T.ok(order:find("^none"), "accelerating first: " .. order)
  T.ok(seen.window, "braking for the window end: " .. order)
  T.ok(not seen["end"] and not seen.vmax and not seen.reach and not seen.obstacle, "nothing else: " .. order)
end)

T.test("own driver: plan.lim end when braking for the goal (and a stop_follow stop)", function()
  local game = newGame()
  local pts, total = track({{len = 300}})
  start(game, "r1", pts, total, "obstacles = false")
  local seen, order, ok = limsSeen(game, "r1", 60, parked)
  T.ok(ok and find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.ok(seen["end"] and not seen.window, "the goal is an end: " .. order)
  -- GE's stop: the profile ends at the stop point (mode stop_follow)
  local g2 = newGame()
  start(g2, "r2", track({{len = 600}}), nil, "obstacles = false")
  run(g2, "r2", 60, function(g) return FC.speed(g.car) > 15 end)
  cmd(g2, 'fearless_vdrive.stop("r2")')
  local stopLim = {}
  run(g2, "r2", 60, function(g)
    local plan = vown(g).plan()
    if plan and plan.mode == "stop_follow" then stopLim[plan.lim or "nil"] = true end
    return parked(g)
  end)
  T.ok(stopLim["end"] and not stopLim.window, "stop_follow: end")
end)

-- 0.4.3 A1a: the line's own lateral demand into learning (pathLat) and plan.k_path ---------

T.test("own driver: pathLat is |k| v^2 of the path ahead (straight ~0, an R 100 m bend ~v^2 / 100)", function()
  local game = newGame()
  local pts, total = track({{len = 150}, {r = 100, deg = 90}, {len = 100}})
  local vl = rawget(game.venv, "fearless_vlearn")
  local seen = {}
  local step0 = vl.step
  vl.step = function(runId, c, info)
    seen.info = info
    return step0(runId, c, info)
  end
  start(game, "r1", pts, total)
  local straight, bend = {}, {}
  run(game, "r1", 120, function(g)
    local p, info = vown(g).plan(), seen.info
    if p and p.mode == "drive" and info and info.src == "own" then
      local car = g.car
      local v = sqrt(car.vx ^ 2 + car.vy ^ 2)
      -- the bend's centre is at (-100, 150): the car well inside the bend or on the first straight
      local ang = math.deg(math.atan2(car.y - 150, car.x + 100))
      if car.y > 20 and car.y < 100 and v > 5 then
        straight[#straight + 1] = {k = p.k_path, lat = info.pathLat, v = v, y = car.y}
      elseif car.y > 150 and ang > 25 and ang < 65 and v > 5 then
        bend[#bend + 1] = {k = p.k_path, lat = info.pathLat, v = v}
      end
    end
    return parked(g)
  end)
  vl.step = step0
  T.ok(#straight > 30 and #bend > 30, "samples " .. #straight .. " / " .. #bend)
  for _, x in ipairs(straight) do
    -- the driving line drifts across the lane before the bend (R > 500 m): far under any limit
    T.ok(x.k ~= nil and x.k < 2e-3, "straight: k_path ~0: " .. tostring(x.k) .. " at y " .. x.y)
    T.ok(x.lat < 0.2 * x.v * x.v / 100, "straight: pathLat ~0: " .. x.lat)
  end
  for _, x in ipairs(bend) do
    T.near(x.k, 0.01, 0.002, "bend: k_path ~1 / R")
    T.near(x.lat, x.v * x.v / 100, 0.2 * x.v * x.v / 100, "bend: pathLat ~v^2 / R")
  end
end)

-- (q159) A confirmed box at the scan corridor's edge (lat ~ -1 m) leaves the corridor (log 170757, ge_t 164.5:
-- the line moved 1.4 m sideways; here the same relative move, the box 1.4 m to the side of the car's line):
-- the tracker loses it after 1 s without a hit. The car must not drop the obstacle stop and speed up toward it
-- at once; the stop ends with the ghost's time (VEH.OBS_GHOST_S) and the car passes the box without contact.
local function ghostRun(shift)
  local boxY, speed = 300, 22
  local world = R.newWorld()
  local box = {min = {x = -1.15, y = boxY, z = 0}, max = {x = -0.85, y = boxY + 1, z = 1}}
  R.addBox(world, box)
  local game = newGame({world = world, speed = speed})
  local total = 800
  start(game, "r1", (track({{len = total}})), total, "evasion = false")
  local rec = {gapMin = math.huge, log = {}, checked = 0, dropped = 0}
  local tMoved
  run(game, "r1", 60, function(g)
    local stt, v = vown(g).debugState(), FC.speed(g.car)
    local d = boxY - frontY(g)
    if not tMoved and stt and stt.obsStopS and d <= 55 then
      tMoved, rec.vMoved, rec.dMoved = g.t, v, d
      box.min.x, box.max.x = box.min.x - shift, box.max.x - shift
    end
    if tMoved then
      local stopped = stt and stt.obsStopS ~= nil
      rec.log[#rec.log + 1] = string.format("%.2f v %.1f d %.1f x %.2f stop %s", g.t - tMoved, v, d, g.car.x,
        tostring(stopped))
      -- the loss comes ~1 s after the move; the ghost lives 2.5 s from it; checked while well short of the box
      if g.t - tMoved >= 1.3 and g.t - tMoved <= 3 and d > 12 then
        rec.checked = rec.checked + 1
        if not stopped then rec.dropped = rec.dropped + 1 end
      end
    end
    if d < 1 and d > -6 then rec.gapMin = math.min(rec.gapMin, abs(g.car.x - (box.min.x + box.max.x) / 2)) end
    return parked(g) or d < -10
  end)
  return game, rec
end

T.test("own driver: a confirmed box lost only because it left the scan corridor keeps its stop for a while (q159)", function()
  local game, rec = ghostRun(1.4)
  for i = 1, #rec.log, 15 do print(rec.log[i]) end
  print(string.format("q159: moved at d %.1f v %.1f, checked %d dropped %d, lateral gap at the box %.2f",
    rec.dMoved or -1, rec.vMoved or -1, rec.checked, rec.dropped, rec.gapMin))
  T.ok(rec.vMoved, "the stop was confirmed before the move")
  T.ok(rec.checked > 10, "frames checked: " .. rec.checked)
  T.eq(rec.dropped, 0, "the obstacle stop stays while the box is ahead")
  T.ok(rec.gapMin > 1.1, "no contact (car half width ~0.9 m): " .. rec.gapMin)
end)

-- (q159 review) A nearer confirmed box lost from the scan (it leaves the corridor) while a farther box in the car's
-- line is visible: the farther obstacle does not end the ghost, obstacleStep keeps the nearer stop (min of the
-- two) and the car does not speed up toward the nearer box while the ghost lasts.
T.test("own driver: a lost nearer box keeps its stop while a farther box is visible (q159 review)", function()
  local boxY, farY, speed = 300, 330, 22
  local world = R.newWorld()
  local near = {min = {x = -1.15, y = boxY, z = 0}, max = {x = -0.85, y = boxY + 1, z = 1}}
  R.addBox(world, near)
  R.addBox(world, {min = {x = -0.15, y = farY, z = 0}, max = {x = 0.15, y = farY + 1, z = 1}})
  local game = newGame({world = world, speed = speed})
  start(game, "r1", (track({{len = 800}})), 800, "evasion = false")
  local rec = {checked = 0, dropped = 0, farSeen = 0, maxStop = -math.huge, vMax = 0}
  local tMoved
  run(game, "r1", 60, function(g)
    local stt, v = vown(g).debugState(), FC.speed(g.car)
    local d = boxY - frontY(g)
    if not tMoved and stt and stt.obsStopS and d <= 55 then
      tMoved, rec.stop0, rec.vMoved = g.t, stt.obsStopS, v
      near.min.x, near.max.x = near.min.x - 1.4, near.max.x - 1.4
    end
    if tMoved and g.t - tMoved >= 1.3 and g.t - tMoved <= 3 and d > 12 then
      -- the ghost holds (the same window as the q159 test): the stop stays the nearer box's
      rec.checked = rec.checked + 1
      if not (stt and stt.obsStopS) then rec.dropped = rec.dropped + 1
      else rec.maxStop = max(rec.maxStop, stt.obsStopS) end
      if stt and stt.obsGhost then rec.farSeen = rec.farSeen + 1 end
      rec.vMax = max(rec.vMax, v)
    end
    return parked(g) or (tMoved and g.t - tMoved > 3.2)
  end)
  T.ok(tMoved, "the nearer box's stop was confirmed before the move")
  T.ok(rec.checked > 10, "frames checked: " .. rec.checked)
  T.ok(rec.farSeen > 5, "the ghost was active in the window: " .. rec.farSeen)
  T.eq(rec.dropped, 0, "an obstacle stop holds throughout")
  T.ok(rec.maxStop < boxY + 5, "the stop stays at the nearer box, not the one 30 m beyond: " .. rec.maxStop
    .. " vs near stop " .. tostring(rec.stop0))
  T.ok(rec.vMax <= rec.vMoved + 0.5, "the car does not speed up toward the nearer box: " .. rec.vMax
    .. " vs " .. tostring(rec.vMoved))
end)

-- (q159 review) A car held at a lost obstacle's ghost is not parked "obstacle" while the ghost lasts: the stop
-- point is reached (standstill) inside the ghost and the run keeps going. After the ghost ends the car drives on
-- (the second test).
local function ghostStandRun()
  local boxY, speed = 60, 10
  local world = R.newWorld()
  local box = {min = {x = -1.15, y = boxY, z = 0}, max = {x = -0.85, y = boxY + 1, z = 1}}
  R.addBox(world, box)
  local game = newGame({world = world, speed = speed})
  vown(game).debugVeh().OBS_GHOST_S = 14 -- long enough to brake to a standstill inside the ghost
  start(game, "r1", (track({{len = 400}})), 400, "evasion = false")
  local rec = {standGhost = 0, parkedInGhost = false, drove = false}
  local tMoved
  run(game, "r1", 60, function(g)
    local stt, v = vown(g).debugState(), FC.speed(g.car)
    local d = boxY - frontY(g)
    if not tMoved and stt and stt.obsStopS and d <= 40 then
      tMoved = g.t
      box.min.x, box.max.x = box.min.x - 1.4, box.max.x - 1.4
    end
    local ghost = stt and stt.obsGhost ~= nil
    if ghost and v < 0.3 then
      rec.standGhost = rec.standGhost + 1
      rec.parkedInGhost = rec.parkedInGhost or parked(g)
    end
    if tMoved and rec.standGhost > 0 and not ghost and v > 1 then rec.drove = true end
    return parked(g) or d < -10
  end)
  rec.tMoved = tMoved
  return game, rec
end

T.test("own driver: a car standing at a ghost's stop is not parked for the obstacle while the ghost lasts (q159 "
  .. "review)", function()
  local game, rec = ghostStandRun()
  T.ok(rec.tMoved, "the stop was confirmed before the move")
  T.ok(rec.standGhost > 20, "the car stood at the ghost's stop: " .. rec.standGhost .. " frames")
  T.ok(not rec.parkedInGhost, "not parked while the ghost holds: " .. trail(game))
  T.ok(not find(game, "parked", "obstacle"), "never parked for the obstacle: " .. trail(game))
end)

T.test("own driver: a car that stood at a ghost's stop drives on when the ghost ends, it does not park "
  .. "'arrived' (q159 review)", function()
  local game, rec = ghostStandRun()
  T.ok(rec.standGhost > 20, "the car stood at the ghost's stop: " .. rec.standGhost .. " frames")
  T.ok(not find(game, "parked", "arrived"), "not parked arrived 350 m short of the goal: " .. trail(game))
  T.ok(rec.drove, "drives on when the ghost ends: " .. trail(game))
end)
