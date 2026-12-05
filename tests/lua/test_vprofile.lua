-- fearless_vprofile (docs/v0.3.7-profiling-plan.md 3.1, 3.5, 10.1; task
-- 9.2): one profiling move per run through fearless_vdrive's driver
-- "profile" on the fake car. Smoke tests: an M3 and an M1 run reach PARKED
-- ("profiled") with their observations / steering records applied to the
-- run's profile. The task's DoD (docs/briefs/task-9.2-design.md e): M3 finds
-- the car's lateral grip on asphalt and gravel at the game's mu x 0.8 / 1.0 /
-- 1.2 (and at 24 / 68 fps); a weakened steering ends M3 on the line with a
-- floor; M1's G0; no gear change at M3's limit with a manual gearbox; M2a and
-- M2b stop inside their corridor (60 / 24 / 68 fps); every run leaves
-- stats.runs and km and sends its profile before PARKED.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")

local env = E.newEnv()
local FC = require("fake_car")
local PR = env.require("fearless/profile")
local G = env.require("fearless/grip")
local L = env.require("fearless/learn")
local MAN = env.require("fearless/maneuver")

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

local function newGame(car)
  local game = W.gameLikeGE({car = car or {}})
  game.vmsgs = {}
  rawset(game.genv, "fearless_main", {onVehicleMessage = function(m)
    if m.kind ~= "sample" then
      m._t = game.t
      game.vmsgs[#game.vmsgs + 1] = m
    end
  end})
  E.loadExtension(game.venv, E.VEHICLE_DIR, "fearless_vdrive")
  return game
end

local function cmd(game, code) game.vehQueue[#game.vehQueue + 1] = code end
local function vprofile(game) return rawget(game.venv, "fearless_vprofile") end

local function find(game, kind, reason)
  for _, m in ipairs(game.vmsgs) do
    if m.kind == kind and (reason == nil or m.reason == reason) then return m end
  end
  return nil
end

local function kinds(game, kind)
  local out = {}
  for _, m in ipairs(game.vmsgs) do if m.kind == kind then out[#out + 1] = m end end
  return out
end

local function trail(game)
  local out = {}
  for _, m in ipairs(game.vmsgs) do
    if m.kind ~= "learn" and m.kind ~= "learn_obs" and m.kind ~= "profile" and m.kind ~= "learn_skip" then
      out[#out + 1] = tostring(m.kind) .. "(" .. tostring(m.reason or m.why) .. ")"
    end
  end
  return table.concat(out, " ")
end

local function fresh() return PR.defaults("test|vprofile|0", {model = "test", config = "vprofile", hash = "0"}) end

-- A profile with drives behind it: a profiling run must leave its runs and km.
local RUNS0, KM0 = 3, 12.5
local function driven()
  local p = fresh()
  p.stats.runs, p.stats.km = RUNS0, KM0
  return p
end

-- The priors of the fake car (asphalt, frictionCoefScale 1).
local function priors(mu)
  return {g0 = 0.21, kappaMax = 0.24, aAccel = 4, aBrake = 0.8 * 0.95 * mu * 9.81, carLen = 4.6, carWidth = 1.8, mu = mu}
end

-- The fake car's steady lateral acceleration ceiling now (m/s^2): its
-- substep's aYmax, 0.98 * the gripping axles' friction circles left by their
-- longitudinal forces (the drive that holds M3's speed and ramp against the
-- rolling resistance and drag) per load share. On gravel this is ~6 % under
-- mu * g at M3's limit, on asphalt ~3 %: the grip M3 can find.
local function latCap(car)
  local p, G = car.p, FC.G
  local shareF = math.min(math.max(p.frontWeight - car.axPrev * p.cgHeight / (p.wheelbase * G), 0.15), 0.85)
  local function lat(ax, share)
    local cap = car.mu * G * share
    local l = math.sqrt(math.max(0, cap * cap - ax.fx * ax.fx))
    return (ax.spin and 0.5 * l or l) / share
  end
  return 0.98 * math.min(lat(car.front, shareF), lat(car.rear, 1 - shareF))
end

-- One profiling run of plan on a new game. o (optional): car (fake car
-- spec), fps (fixed frame rate), profile (the run's start profile, default
-- driven()), setup(game) before the start, maxS (default 150). Returns the
-- game, the final profile message's profile and the run's measurements: the
-- start pose (x0, y0, fx, fy from vprofile), the largest |lateral| from the
-- start line (latMax), the forward travel at the end (travel), the time the
-- move entered its stop phase (tStop, game time) and the car's lateral
-- ceiling in the ramp ({t, a} per frame: caps, latCap).
local function runMove(plan, o)
  o = o or {}
  local game = newGame(o.car)
  if o.fps then game.frameDt = function() return 1 / o.fps end end
  if o.setup then o.setup(game) end
  cmd(game, string.format("fearless_vdrive.start(%q, {}, {driver = %q, plan = %s, profile = %s})", "r1", "profile",
    lit(plan), PR.literal(o.profile or driven())))
  local m = {latMax = 0, travel = 0, caps = {}}
  local t0 = game.t
  while not (find(game, "parked") or find(game, "stopped")) and game.t - t0 < (o.maxS or 150) do
    cmd(game, string.format("fearless_vdrive.heartbeat(%q, %d)", "r1", game.frame))
    S.step(game)
    local st = vprofile(game) and vprofile(game).debugState()
    if st and st.x0 then
      m.x0, m.y0, m.fx, m.fy = st.x0, st.y0, st.fx, st.fy
      local dx, dy = game.car.x - st.x0, game.car.y - st.y0
      m.travel = dx * st.fx + dy * st.fy
      m.latMax = math.max(m.latMax, math.abs(-dx * st.fy + dy * st.fx))
      if st.phase == "stop" and not m.tStop then m.tStop = game.t end
      if st.phase == "ramp" then m.caps[#m.caps + 1] = {t = game.t, a = latCap(game.car)} end
    end
  end
  local prof
  for _, msg in ipairs(game.vmsgs) do
    if msg.kind == "profile" then prof = msg.profile end
  end
  return game, prof, m
end

local function run(game, plan, maxS)
  local profile = fresh()
  cmd(game, string.format("fearless_vdrive.start(%q, {}, {driver = %q, plan = %s, profile = %s})", "r1", "profile",
    lit(plan), PR.literal(profile)))
  local t0 = game.t
  while not (find(game, "parked") or find(game, "stopped")) and game.t - t0 < maxS do
    cmd(game, string.format("fearless_vdrive.heartbeat(%q, %d)", "r1", game.frame))
    S.step(game)
  end
  local prof
  for _, m in ipairs(game.vmsgs) do
    if m.kind == "profile" then prof = m.profile end
  end
  return prof
end

T.test("vprofile smoke: M3 r 40 on asphalt reaches parked (profiled) with lateral observations applied", function()
  local game = newGame()
  local plan = MAN.m3(40, 1, priors(1))
  local prof = run(game, plan, 150)
  local parked = find(game, "parked")
  T.ok(parked ~= nil and parked.reason == "profiled", "parked (profiled); " .. trail(game))
  local res = vprofile(game).result()
  T.ok(res and res.result and not res.result.void, "a result")
  T.ok(res and #res.observations > 0, "observations: " .. tostring(res and #res.observations))
  local man = find(game, "maneuver")
  T.ok(man and man.move == "m3" and man.void == false, "maneuver message")
  T.ok(#kinds(game, "learn") > 0, "learn changes sent")
  T.ok(prof and prof.stats.events.profile and prof.stats.events.profile > 0, "profile events counted")
  T.eq(prof and prof.stats.runs, 0, "no drive counted")
end)

T.test("vprofile smoke: M1 reaches parked (profiled) with its steering recorded", function()
  local game = newGame()
  local plan = MAN.m1(priors(1))
  local prof = run(game, plan, 120)
  local parked = find(game, "parked")
  T.ok(parked ~= nil and parked.reason == "profiled", "parked (profiled); " .. trail(game))
  local res = vprofile(game).result()
  local steer = res and res.result and res.result.steer
  T.ok(steer and steer.g0Ok, "G0 check passed: ratio " .. tostring(steer and steer.g0Ratio))
  T.ok(prof and prof.steer and type(prof.steer.g0) == "number", "G0 recorded")
  T.eq(prof and prof.stats.runs, 0, "no drive counted")
end)

-- Codex 0.3.7: GE checked M1's space with the scanned g0; vown's lower
-- standstill G0 would steer a wider path -> M1 is skipped, nothing applied.
T.test("vprofile: M1 with vown's G0 outside the checked [g0Min, g0Max] -> stopped g0_low, void, nothing recorded", function()
  local game = newGame()
  local plan = MAN.m1(priors(1))
  plan.g0Min, plan.g0Max = 0.30, 0.35
  local prof = run(game, plan, 60)
  local man = find(game, "maneuver")
  T.ok(man ~= nil and man.why == "g0_low" and man.void == true, "maneuver g0_low, void; " .. trail(game))
  T.ok(not (prof and prof.steer and type(prof.steer.g0) == "number"), "no G0 recorded")
  T.ok(require("fake_car").speed(game.car) < 1, "the car did not drive off")
end)

-- DoD (docs/briefs/task-9.2-design.md e) ----------------------------------------------------

local GRAV = 9.81
local CAR_LEN = 4.6
local TRUE_G0 = 0.593 / 2.8 -- the fake car's steering gain (lock / wheelbase)

local function car(surf, scale)
  local spec = {frictionCoefScale = scale}
  if surf ~= FC.ASPHALT then spec.surfaceAt = function() return surf end end
  return spec
end

-- The index of the first message of kind (nil: none).
local function indexOf(game, kind)
  for i, m in ipairs(game.vmsgs) do if m.kind == kind then return i end end
  return nil
end

-- Every profiling run: parked (profiled), the profile message before parked,
-- stats.runs and km as at the start (DoD 7).
local function checkEnd(game, prof, what)
  local parked = find(game, "parked")
  T.ok(parked ~= nil and parked.reason == "profiled", what .. ": parked (profiled); " .. trail(game))
  local ip, ik = indexOf(game, "profile"), indexOf(game, "parked")
  T.ok(ip and ik and ip < ik, what .. ": profile message before parked")
  T.eq(prof and prof.stats.runs, RUNS0, what .. ": stats.runs")
  T.eq(prof and prof.stats.km, KM0, what .. ": stats.km")
end

-- The lateral bin's est of the profile at the event.
local function latEst(prof, ev)
  local b = prof and prof.surfaces and prof.surfaces[ev.surf] and prof.surfaces[ev.surf].lat
    and prof.surfaces[ev.surf].lat[L.bin(ev.v)]
  return b and b[G.EST]
end

-- The car's mean lateral ceiling over M3's a_pre window: PRE_S before the
-- onset (the loss held LOSS_S before the stop phase began).
local function capAtLimit(m)
  local t1 = m.tStop - L.LOSS_S
  local sum, n = 0, 0
  for _, c in ipairs(m.caps) do
    if c.t >= t1 - MAN.PRE_S and c.t <= t1 then sum, n = sum + c.a, n + 1 end
  end
  return n > 0 and sum / n or nil
end

-- One M3 (left, r default 40) run to its grip limit; checks DoD 1 and 7,
-- returns the event, the game and the measurements. The bound: a_pre within
-- 5 % of the grip the fake car has at the event (latCap); against the
-- material's mu the fake car itself gives ~3 % less on asphalt, ~6 % on
-- gravel (its friction circle with the drive force, 0.98), so mu's bound is 7 %.
-- o (optional): fps, car (extra fake car fields), r, setup (runMove's).
local function m3Limit(name, surf, scale, o)
  o = o or {}
  local mu = FC.MATERIALS[surf].mu
  local spec = car(surf, scale)
  for k, v in pairs(o.car or {}) do spec[k] = v end
  local fps, r = o.fps, o.r
  local game, prof, m = runMove(MAN.m3(r or 40, 1, priors(mu * scale)), {car = spec, fps = fps, setup = o.setup})
  local what = string.format("M3 r %d %s x%.1f %d fps", r or 40, name, scale, fps or 60)
  checkEnd(game, prof, what)
  local res = vprofile(game).result()
  local ev = res and res.result and res.result.events and res.result.events[1]
  T.ok(res and res.result.why == "loss" and ev and ev.kind == "limit",
    what .. ": a limit (why " .. tostring(res and res.result.why) .. ", gate " .. tostring(res and res.result.gate) .. ")")
  local cap = capAtLimit(m)
  local est = latEst(prof, ev)
  io.write(string.format("vprofile %s: loss at %.1f m/s, a_pre %.2f vs the car's %.2f (%+.1f %%), a_pre/g %.3f vs mu"
    .. " %.2f (%+.1f %%), a_ok/g %.3f, est %.3f (est*mu_raw*g %.2f vs 0.97*a_pre %.2f), %d obs\n", what, ev.v, ev.a_pre,
    cap or -1, ((ev.a_pre / (cap or 1)) - 1) * 100, ev.a_pre / GRAV, mu, (ev.a_pre / GRAV / mu - 1) * 100,
    ev.a_ok / GRAV, est or -1, (est or 0) * ev.mu * GRAV, 0.97 * ev.a_pre, #res.observations))
  T.ok(cap and math.abs(ev.a_pre / cap - 1) <= 0.05, what .. ": a_pre within 5 % of the car's lateral grip")
  T.ok(math.abs(ev.a_pre / GRAV / mu - 1) <= 0.07, what .. ": a_pre/g within 7 % of mu")
  T.ok(est ~= nil, what .. ": the lateral bin learned")
  -- grip.apply: est = 0.97 * a_pre / g' rounded down, a_ok cut to it too
  -- (the car held a_pre for the whole steady window here, a_ok = a_pre)
  local want = 0.97 * ev.a_pre
  T.ok(est and est * ev.mu * GRAV <= want + 0.01 and want - est * ev.mu * GRAV <= 0.02,
    what .. ": est * mu_raw * g ~ 0.97 * a_pre, not over it")
  return ev, game, m
end

-- DoD 1 (and 7): asphalt and gravel, the game's mu at 0.8 / 1.0 / 1.2 of the real one.
for _, sc in ipairs({{"asphalt", FC.ASPHALT}, {"gravel", FC.GRAVEL}}) do
  for _, scale in ipairs({0.8, 1.0, 1.2}) do
    T.test(string.format("vprofile DoD1: M3 on %s, the game's mu x %.1f -> a_pre within 5 %% of the car's grip", sc[1],
      scale), function()
      m3Limit(sc[1], sc[2], scale)
    end)
  end
end

-- DoD 6: DoD 1 at scale 1.0 at 24 and 68 fps.
for _, fps in ipairs({24, 68}) do
  for _, sc in ipairs({{"asphalt", FC.ASPHALT}, {"gravel", FC.GRAVEL}}) do
    T.test(string.format("vprofile DoD6: M3 on %s at %d fps -> a_pre within 5 %% of the car's grip", sc[1], fps),
      function()
        m3Limit(sc[1], sc[2], 1.0, {fps = fps})
      end)
  end
end

-- DoD 2: a weakened controller (steering clamped to +-0.15) cannot hold the
-- circle -> the line ends M3, a floor, no limit.
T.test("vprofile DoD2: M3 with the steering clamped to 0.15 -> why line, only floor observations, no limit", function()
  local game, prof, m = runMove(MAN.m3(40, 1, priors(1)), {setup = function(g)
    local C = g.venv.package.loaded["fearless/control"]
    local steer = C.steer
    C.steer = function(...) return math.max(-0.15, math.min(0.15, steer(...))) end
  end})
  checkEnd(game, prof, "M3 weak steering")
  local res = vprofile(game).result()
  local nLimit, nFloor = 0, 0
  for _, ev in ipairs(res.result.events) do
    if ev.kind == "limit" then nLimit = nLimit + 1 elseif ev.kind == "floor" then nFloor = nFloor + 1 end
  end
  local limitLearn = 0
  for _, l in ipairs(kinds(game, "learn")) do if l.why == "profile_limit" then limitLearn = limitLearn + 1 end end
  local ev = res.result.events[1]
  io.write(string.format("vprofile M3 weak steering: why %s at %.1f m/s, %d floor / %d limit events, a_ok/g %.3f,"
    .. " latErr > %.0f m\n", res.result.why, ev and ev.v or -1, nFloor, nLimit, ev and ev.a_ok / GRAV or -1, MAN.TRACK_ERR))
  T.eq(res.result.why, "line", "why")
  T.eq(nLimit, 0, "no limit event")
  T.ok(nFloor > 0, "a floor event")
  T.eq(limitLearn, 0, "no profile_limit change")
  for _, o in ipairs(res.observations) do T.eq(o.kind, "floor", "observation kind") end
end)

-- DoD 3: M1's G0 (vown's standstill sweep, checked by M1) within 10 % of the car's.
T.test("vprofile DoD3: M1 -> G0 recorded within 10 % of the fake car's", function()
  local game, prof = runMove(MAN.m1(priors(1)), {maxS = 120})
  checkEnd(game, prof, "M1")
  local steer = vprofile(game).result().result.steer
  local g0 = prof and prof.steer and prof.steer.g0
  io.write(string.format("vprofile M1: G0 %.4f vs %.4f (%+.1f %%), ratio %.3f, K %s, delay %s, kappaMax %s\n",
    g0 or -1, TRUE_G0, ((g0 or 0) / TRUE_G0 - 1) * 100, steer.g0Ratio or -1, tostring(steer.K), tostring(steer.delay),
    tostring(steer.kappaMax)))
  T.ok(steer.g0Ok, "G0 check passed")
  T.ok(type(g0) == "number" and math.abs(g0 / TRUE_G0 - 1) <= 0.10, "G0 within 10 %")
end)

-- The shifts in the 2 s before the move's stop phase (its limit) and a trail.
local function shiftsAtLimit(game, m)
  local near, list = 0, {}
  for _, s in ipairs(kinds(game, "shift")) do
    local dt = s._t - (m.tStop or math.huge)
    list[#list + 1] = string.format("%s>%s (%s) %.1f s", tostring(s.from), tostring(s.to), tostring(s.reason), dt)
    if dt >= -2 and dt <= 0 then near = near + 1 end
  end
  return near, table.concat(list, ", ")
end

-- DoD 4: a manual gearbox does not shift at M3's limit: vgear's gate holds the
-- gear while the lateral demand is over gear.LAT_MAX of the learned limit
-- (the fresh profile's, far under M3's demand). At r 86 the limit (~29.3 m/s)
-- lies in 2nd just over its upshift point (~6490 rpm, ~29.1 m/s) and under its
-- 0.97 maxRPM over-rev guard (~30.5 m/s, which overrides the gate): without
-- the gate (the control run) the car shifts to 3rd at the limit and the
-- shift spoils the measurement. (At r 40 the asphalt limit, ~20.2 m/s, meets
-- 1st's over-rev guard, ~19.7 m/s: the guard shifts 1.3 s before the limit and
-- the move ends in a floor; the start gear by the expected top speed is task
-- 9.4, plan 3.8.)
T.test("vprofile DoD4: M3 r 86 with a manual gearbox -> no gear change in the 2 s before the limit", function()
  local _, game, m = m3Limit("asphalt manual", FC.ASPHALT, 1.0, {car = {gearbox = FC.MANUAL6}, r = 86})
  local near, list = shiftsAtLimit(game, m)
  T.ok(m.tStop ~= nil, "the stop phase began")
  -- the control: the gate off, the shift map held at full demand (the power
  -- points; the calm points would shift up long before the limit)
  local gameC, _, mC = runMove(MAN.m3(86, 1, priors(1)), {car = {gearbox = FC.MANUAL6}, setup = function(g)
    local GM = g.venv.package.loaded["fearless/gear"]
    GM.LAT_MAX = math.huge
    GM.THR_CALM, GM.THR_FULL = -2, -1
  end})
  local resC = vprofile(gameC).result().result
  local nearC, listC = shiftsAtLimit(gameC, mC)
  io.write(string.format("vprofile M3 r 86 manual: shifts %s; %d in the last 2 s | without the gate: %s; %d in the"
    .. " last 2 s, why %s gate %s\n", list, near, listC, nearC, tostring(resC.why), tostring(resC.gate)))
  T.eq(near, 0, "no shift at the limit")
  T.ok(nearC > 0, "the control shifts at the limit")
end)

-- DoD 5 (and 6): M2a on a 150 m straight, then M2b with M2a's brakeA on its
-- profile: both stop inside the corridor.
local M2_L = 150
for _, fps in ipairs({60, 24, 68}) do
  T.test(string.format("vprofile DoD5: M2a then M2b (L %d m) at %d fps -> both stop inside the corridor", M2_L, fps),
    function()
      local p = priors(1)
      local game, prof, m = runMove(MAN.m2a(M2_L, p), {fps = fps})
      checkEnd(game, prof, "M2a")
      local resA = vprofile(game).result().result
      T.ok(type(resA.brakeA) == "number" and resA.brakeA > 0, "M2a measured brakeA")
      local planB = MAN.m2b(M2_L, p, resA.brakeA)
      local gameB, profB, mB = runMove(planB, {fps = fps, profile = prof})
      checkEnd(gameB, profB, "M2b")
      local resB = vprofile(gameB).result().result
      io.write(string.format("vprofile M2 %d fps: M2a %.1f m/s stop at %.1f m (limit %d), lateral %.2f m, brakeA %.2f;"
        .. " M2b %.1f m/s stop at %.1f m, lateral %.2f m, brakeA %s\n", fps, MAN.m2a(M2_L, p).v,
        m.travel + CAR_LEN / 2, M2_L - 10, m.latMax, resA.brakeA, planB.v, mB.travel + CAR_LEN / 2, mB.latMax,
        tostring(resB.brakeA)))
      T.ok(m.travel + CAR_LEN / 2 <= M2_L - 10, "M2a stops 10 m before L")
      T.ok(m.latMax < 5, "M2a lateral < 5 m")
      T.ok(mB.travel + CAR_LEN / 2 <= M2_L - 10, "M2b stops 10 m before L")
      T.ok(mB.latMax < 5, "M2b lateral < 5 m")
    end)
end
