-- Own driver evasion on the fake car (docs/v0.3.3-evasion-plan.md 6): fearless_vdrive
-- with driver "own" drives fake_car.lua physics past solids in the fake world
-- (fake_rays.lua). The fake car has no collision model, so every case checks
-- the car's rectangle (all four corners, fearless/evade corners + quadGap)
-- against every obstacle on every step. The route runs north (+y) from (0, 0);
-- lat > 0 (right of the route) = +x.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local FC = require("fake_car")
local R = require("fake_rays")
local EV = require("fearless/evade")
local P = require("fearless/path")
local CN = require("fearless/cons")

local abs, min, max, cos, sin, huge = math.abs, math.min, math.max, math.cos, math.sin, math.huge
local HW = 3.5

-- Helpers (shared by the cases; later cases add windows, moves and removals) -----

-- Route points every 5 m from (0, 0) heading north, straight for len m.
local function straight(len, hw)
  local pts = {}
  for y = 0, len, 5 do pts[#pts + 1] = {x = 0, y = y, z = 0, hw = hw or HW} end
  return pts
end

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

-- seed: math.random's seed (the scan's ray phases and the probes' jitter use
-- it), so a case does not depend on the tests before it.
local function newGame(car, seed)
  math.randomseed(seed or tonumber(os.getenv("EVSEED") or "") or 1)
  local game = W.gameLikeGE({car = car or {}})
  game.vmsgs = {}
  rawset(game.genv, "fearless_main", {onVehicleMessage = function(m)
    if m.kind ~= "sample" then
      m._t, m._f = game.t, game.frame
      game.vmsgs[#game.vmsgs + 1] = m
    end
  end})
  E.loadExtension(game.venv, E.VEHICLE_DIR, "fearless_vdrive")
  return game
end

local function cmd(game, code) game.vehQueue[#game.vehQueue + 1] = code end
local function vown(game) return rawget(game.venv, "fearless_vown") end

-- extra: more start opts as a Lua literal (e.g. "evasion = false").
local function start(game, runId, pts, goalDist, extra)
  cmd(game, string.format("fearless_vdrive.start(%q, {}, {driver = %q, path = %s%s})", runId, "own",
    lit({seq = 1, pts = pts, goalDist = goalDist}), extra and ", " .. extra or ""))
end

-- A newer route window (GE's setPath).
local function sendWindow(game, runId, seq, pts, goalDist)
  cmd(game, string.format("fearless_vdrive.setPath(%q, %d, %s, %s)", runId, seq, lit(pts), lit(goalDist)))
end

local function find(game, kind, reason)
  for _, m in ipairs(game.vmsgs) do
    if m.kind == kind and (reason == nil or m.reason == reason) then return m end
  end
  return nil
end

local function trail(game)
  local out = {}
  for _, m in ipairs(game.vmsgs) do
    local why = m.phase and m.reason and m.phase .. ":" .. tostring(m.reason) or m.phase or m.reason
    out[#out + 1] = tostring(m.kind) .. "(" .. tostring(why) .. ")"
  end
  return table.concat(out, " ")
end

-- The "evade" messages in order, and their phases as one string.
local function evades(game)
  local out = {}
  for _, m in ipairs(game.vmsgs) do if m.kind == "evade" then out[#out + 1] = m end end
  return out
end

local function phases(game)
  local out = {}
  for _, m in ipairs(evades(game)) do out[#out + 1] = m.phase end
  return table.concat(out, " ")
end

local function parked(game) return find(game, "parked") ~= nil or find(game, "stopped") ~= nil end

-- The car's body rectangle (fake_car.lua: the position is the centre of
-- mass, FC.OVERHANG of body beyond each axle, the tyres' width beyond the track).
local function carQuad(car)
  local p = car.p
  local front = p.wheelbase * (1 - p.frontWeight) + FC.OVERHANG
  local rear = p.wheelbase * p.frontWeight + FC.OVERHANG
  return EV.corners(car.x, car.y, cos(car.th), sin(car.th), front, rear, (p.track + 0.25) / 2)
end

-- The smallest horizontal distance (m) from the car's rectangle to any solid
-- of the world (poles: to the axis less the radius; boxes: their xy rectangle).
local function obstacleGap(quad, world)
  local gap = huge
  for _, b in ipairs(world.boxes) do
    local q = {{x = b.min.x, y = b.min.y}, {x = b.max.x, y = b.min.y}, {x = b.max.x, y = b.max.y},
      {x = b.min.x, y = b.max.y}}
    gap = min(gap, EV.quadGap(quad, q))
  end
  for _, pl in ipairs(world.poles) do
    local c = {x = pl.x, y = pl.y}
    gap = min(gap, EV.quadGap(quad, {c, c, c, c}) - pl.r)
  end
  return gap
end

-- Steps until parked or maxS of game time with heartbeats every frame.
-- Records per step: the corner gap to every obstacle (minGap, minGapAt: the
-- car there), the lowest
-- speed while a manoeuvre is active, the extremes of x (sideways from the
-- route); opts.onStep(game, rec) runs before every step.
local function evadeRun(game, runId, world, maxS, opts)
  opts = opts or {}
  local rec = {minGap = huge, minSpeedEvading = huge, maxX = -huge, minX = huge, minSpeed = huge, cornerX = 0}
  while not parked(game) and game.t < maxS do
    if opts.onStep then opts.onStep(game, rec) end
    cmd(game, string.format("fearless_vdrive.heartbeat(%q, %d)", runId, game.frame))
    S.step(game)
    local car = game.car
    local quad = carQuad(car)
    local gapNow = obstacleGap(quad, world)
    -- the corners' largest |x|: off the route sideways (the road edge on a straight north route)
    for _, c in ipairs(quad) do rec.cornerX = max(rec.cornerX, abs(c.x)) end
    if gapNow < rec.minGap then rec.minGapAt = {x = car.x, y = car.y, t = game.t, th = car.th} end
    rec.minGap = min(rec.minGap, gapNow)
    rec.maxX, rec.minX = max(rec.maxX, car.x), min(rec.minX, car.x)
    local stt = vown(game).debugState()
    if stt and stt.ev and stt.ev.rec then rec.minSpeedEvading = min(rec.minSpeedEvading, FC.speed(car)) end
    if game.t > 1 then rec.minSpeed = min(rec.minSpeed, FC.speed(car)) end
  end
  rec.ended = parked(game)
  return rec
end

-- EVDEBUG=1: print a case's log and records (seed runs, debugging); EVOBS=1
-- also the radar's obstacle messages.
local function note(name, game, rec)
  if not os.getenv("EVDEBUG") then return end
  local ev = {}
  for _, m in ipairs(evades(game)) do
    ev[#ev + 1] = string.format("%s(id=%s win=%s side=%s off=%s reason=%s t=%.2f%s)", m.phase, tostring(m.id),
      tostring(m.win), tostring(m.side), m.off and string.format("%.2f", m.off) or "-", tostring(m.reason), m._t or -1,
      (m.frame_ms and string.format(" ms=%.1f/%.1f", m.path_ms or -1, m.frame_ms) or "")
      .. (m.commit_ms and string.format(" commit=%.1f", m.commit_ms) or "") .. (m.last_resort and " LR" or "")
      .. (m.decide_v and string.format(" v=%.1f", m.decide_v) or "") .. (m.cons and " cons=" .. m.cons or "")
      .. (m.d and string.format(" d=%.1f", m.d) or "") .. (m.shoulder and " sh" or "")
      .. (m.n and " n=" .. m.n or "") .. (m.reasons and " why=" .. m.reasons or ""))
  end
  if rec.minGapAt then
    print(string.format("  minGapAt x=%.2f y=%.2f t=%.2f th=%.3f", rec.minGapAt.x, rec.minGapAt.y, rec.minGapAt.t, rec.minGapAt.th))
  end
  print(string.format("[%s] seed=%s minGap=%.3f minSpEv=%.2f x=[%.2f, %.2f] t=%.1f y=%.1f", name,
    os.getenv("EVSEED") or "1", rec.minGap, rec.minSpeedEvading, rec.minX, rec.maxX, game.t, game.car.y))
  print("  " .. table.concat(ev, " "))
  print("  " .. trail(game))
  if os.getenv("EVOBS") then
    for _, m in ipairs(game.vmsgs) do
      if m.kind == "obstacle" then
        print(string.format("    obstacle %s d=%s lat=%s h=%s pos=%s t=%.2f", tostring(m.phase), tostring(m.d), tostring(m.lat),
          tostring(m.h), m.pos and string.format("(%.2f,%.2f,%.2f)", m.pos.x or m.pos[1] or 0, m.pos.y or m.pos[2] or 0,
          m.pos.z or m.pos[3] or 0) or "-", m._t))
      end
    end
  end
end

-- Cases (plan 6) -------------------------------------------------------------------

-- At the goal after a pass (0.3.6 8.4): the line after the obstacle is the
-- normal full-road line (the least curvature: on a straight it may stay
-- off-centre where the pass left it), so the car is on the road and on its
-- driving path, no longer "back on the 0.3.3 return ramp's centre".
local function onPathAtGoal(game, label)
  T.ok(abs(game.car.x) + 0.925 <= HW, (label or "") .. "on the road at the goal: " .. game.car.x)
  local stt = vown(game).debugState()
  if stt and stt.path then
    local lat = P.project(stt.path, game.car.x, game.car.y).lat
    T.ok(abs(lat) < 0.5, (label or "") .. "on the driving path at the goal: " .. lat)
  end
end

-- The evade log of a pass: "probe plan start done returned", or with one
-- "keep" for the ground probe after the start (the rebuilt full window,
-- fearless_vown consWindow, left the line mode's bounds off the
-- ground-probed line: evader probeCovers checks where it runs sideways too,
-- so the car keeps the committed, probed local solution - the conservative
-- answer, the pass the same).
local function passedLog(game, label)
  local ph = phases(game)
  T.ok(ph == "probe plan start done returned" or ph == "probe plan start keep done returned",
    (label or "") .. "the evade log: " .. trail(game))
  for _, m in ipairs(evades(game)) do
    if m.phase == "keep" then T.eq(m.reason, "probe", "kept for the ground probe's line: " .. trail(game)) end
  end
end

T.test("own evasion #1: a pole in the road's middle -> passes without stopping and returns to the line", function()
  local world = R.newWorld()
  R.addPole(world, {x = 0, y = 200, r = 0.15, z0 = 0, z1 = 1.5})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500)
  -- the car's x up to 20 m past the pole (the pass and its approach)
  local loX, hiX = huge, -huge
  local rec = evadeRun(game, "r1", world, 90, {onStep = function(g)
    if g.car.y <= 220 then loX, hiX = min(loX, g.car.x), max(hiX, g.car.x) end
  end})
  note("#1", game, rec)
  if os.getenv("EVMEASURE") then
    local ev, scan = evades(game), find(game, "scan") or {}
    print(string.format("#1 probe->plan %d frames, cell probe max %s s, plan frame_ms %.2f",
      (ev[2]._f or 0) - (ev[1]._f or 0), tostring(scan.probe_s_max), ev[2].frame_ms or -1))
  end
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.eq(find(game, "stopping"), nil, "no stop on the way")
  T.eq(phases(game), "probe plan start done returned", "the evade log: " .. trail(game))
  T.ok(rec.minGap >= 0.3, "the corners keep >= 0.3 m from the pole: " .. rec.minGap)
  -- 0.3.6 8.4 part C1 against 0.3.3's one bump on this case (lowest speed
  -- 27.9 m/s, the run 20.3 s): one swing to the passing side, no S through
  -- the road first (part B's window solve: x -2.15 then +2.07, 11.5 m/s,
  -- 27.7 s; path.lua warmSides), no braking beyond 10 % under 0.3.3's
  T.ok(rec.minSpeedEvading >= 27.9 * 0.9, "no braking while passing: " .. rec.minSpeedEvading)
  T.ok(game.t <= 20.3 * 1.05, "the run's time: " .. game.t)
  local passRight = ((evades(game)[3] or {}).off or 0) > 0
  local wrong = passRight and -loX or hiX
  T.ok(wrong <= 0.5, "never more than 0.5 m on the other side of the pass: " .. loX .. " .. " .. hiX)
  T.ok(abs(rec.maxX) > 1 or abs(rec.minX) > 1, "the car went round it")
  onPathAtGoal(game)
  local ev = evades(game)
  local startM, doneM = ev[3], ev[4]
  T.ok(startM.off and abs(startM.off) > 1.5 and startM.shoulder == false, "on the road: " .. tostring(startM.off))
  T.eq(startM.id, ev[1].id, "the same obstacle")
  T.ok(doneM.min_clear and doneM.min_clear >= 0.3, "logged clearance: " .. tostring(doneM.min_clear))
  -- pure pursuit lags the ramps by about 1 m at 30 m/s (on the far side of the pole)
  T.ok(doneM.max_track_err and doneM.max_track_err < 1.5, "tracked the stitched path: " .. tostring(doneM.max_track_err))
  local stt = vown(game).debugState()
  T.ok(stt == nil or stt.path == stt.win, "the driving path is the window again")
end)

-- (q137b) the shadow crash knob's sample: one knob_sample per evade, clean or contact by the damage rise between
-- the start and the done (the fake car has no damage model: the test sets beamstate.damage itself).
local function knobPole(bump)
  local world = R.newWorld()
  R.addPole(world, {x = 0, y = 200, r = 0.15, z0 = 0, z1 = 1.5})
  local game = newGame({world = world, speed = 20})
  local bs = game.venv.beamstate
  bs.damage = 0
  start(game, "r1", straight(500), 500)
  local bumped = false
  evadeRun(game, "r1", world, 90, {onStep = function(g)
    if bump and not bumped and phases(g):find("start", 1, true) then
      bumped, bs.damage = true, bump
    end
  end})
  local out = {}
  for _, m in ipairs(game.vmsgs) do if m.kind == "knob_sample" then out[#out + 1] = m end end
  return game, out
end

T.test("own evasion (q137b): a clean evade past a pole sends one knob_sample evade_margin clean", function()
  local game, out = knobPole(nil)
  T.eq(phases(game), "probe plan start done returned", "the evade log: " .. trail(game))
  T.eq(#out, 1, "one sample: " .. trail(game))
  local sm = out[1] or {}
  T.eq(sm.knob, "evade_margin", "the evade's knob")
  T.eq(sm.outcome, "clean", "no damage")
  T.eq(sm.id, evades(game)[3].id, "the obstacle's id")
  T.eq(sm.dmg, 0, "the rise")
  T.ok(sm.min_clear and sm.min_clear >= 0.3, "the clearance: " .. tostring(sm.min_clear))
  T.ok(sm.t and sm.t > 0, "the evade's duration")
end)

T.test("own evasion (q137b): a damage rise of HIT_DAMAGE during the evade makes it a contact sample", function()
  local game, out = knobPole(80)
  T.eq(#out, 1, "one sample: " .. trail(game))
  T.eq(out[1] and out[1].outcome, "contact", "the rise counts against the margin")
  T.eq(out[1] and out[1].dmg, 80, "the rise")
end)

T.test("own evasion #2: a box across the whole road + a flat shoulder -> passes over the shoulder", function()
  local world = R.newWorld()
  R.addBox(world, {min = {x = -HW, y = 200, z = 0}, max = {x = HW, y = 201, z = 1}})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500)
  local rec = evadeRun(game, "r1", world, 90)
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.eq(find(game, "stopping"), nil, "no stop (the off-road guard did not fire): " .. trail(game))
  passedLog(game)
  local startM = evades(game)[3]
  T.ok(startM.shoulder == true, "over the shoulder")
  T.ok(abs(startM.off) > HW + 0.925, "the car is off the road beside the box: " .. startM.off)
  T.ok(rec.minGap >= 0.3, "the corners keep >= 0.3 m from the box: " .. rec.minGap)
  T.ok(max(rec.maxX, -rec.minX) > HW + 0.5, "it drove on the shoulder")
  T.ok(rec.minSpeedEvading > 3, "no stop while passing: " .. rec.minSpeedEvading)
  onPathAtGoal(game)
end)

T.test("own evasion #10: evasion = false -> stops for the pole as in 0.3.2", function()
  local world = R.newWorld()
  R.addPole(world, {x = 0, y = 200, r = 0.15, z0 = 0, z1 = 1.5})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500, "evasion = false")
  local rec = evadeRun(game, "r1", world, 90)
  T.ok(find(game, "parked", "obstacle"), "parked for the pole: " .. trail(game))
  T.eq(#evades(game), 0, "no evade messages")
  T.ok(rec.minGap > 3, "stopped well before it: " .. rec.minGap)
  T.ok(abs(rec.maxX) < 0.5 and abs(rec.minX) < 0.5, "stayed on the line")
end)

-- A ditch 0.4 m deep and 0.4 m wide, 0.5 m off both road edges, the whole length.
local function ditchGround(x)
  local ax = abs(x)
  if ax >= HW + 0.5 and ax <= HW + 0.9 then return -0.4 end
  return 0
end

-- A kerb: the shoulders 0.15 m above the road from 0.3 m beyond its edges.
local function kerbGround(x)
  if abs(x) >= HW + 0.3 then return 0.15 end
  return 0
end

-- #3: the whole road blocked, the shoulder not drivable -> the ground probe
-- rejects every candidate and the stop plan stays.
local function blockedShoulderCase(name, ground, why)
  local world = R.newWorld({ground = ground})
  R.addBox(world, {min = {x = -HW, y = 200, z = 0}, max = {x = HW, y = 201, z = 1}})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500)
  local rec = evadeRun(game, "r1", world, 90)
  note(name, game, rec)
  T.ok(find(game, "parked", "obstacle"), "parked for the box: " .. trail(game))
  -- (0.4.3 L2: a retry's rejection is logged again when its reasons change)
  T.eq(phases(game):sub(1, #"probe plan reject"), "probe plan reject", "planned, the ground probe rejected: "
    .. trail(game))
  local ms = evades(game)
  for i = 4, #ms do
    T.ok(ms[i].phase == "reject" and (ms[i].attempt or 0) > 0, "then only the retries' rejections: " .. trail(game))
  end
  T.eq(evades(game)[3].reason, why, "the ground probe's reason")
  T.ok(rec.minGap > 0.3, "no contact: " .. rec.minGap)
  T.ok(abs(rec.maxX) < 0.5 and abs(rec.minX) < 0.5, "stayed on the line")
end

T.test("own evasion #3: a box across the whole road + a ditch on both shoulders -> stops without contact", function()
  -- (0.4.19: the outer line's height limit grows with the cross slope, PR.dzMax;
  -- the ditch's edge is caught as a step)
  blockedShoulderCase("#3", ditchGround, "step")
end)

T.test("own evasion #3b: a box across the whole road + kerbs -> stops without contact", function()
  blockedShoulderCase("#3b", kerbGround, "step")
end)

-- #4 (0.3.6 8.5): the 12 m box was long for the 0.3.3 cell probe (its back
-- beyond EXT_MAX) and stopped the car; the length probe measures it, so it
-- is passed like a short one (2.5 m of road beside it: over the shoulder).
-- The 0.3.3 stop for a long obstacle is case (m) (50 m, beyond LONG_MAX).
T.test("own evasion #4: a 12 m long obstacle -> measured and passed without contact", function()
  local world = R.newWorld()
  R.addBox(world, {min = {x = -1, y = 200, z = 0}, max = {x = 1, y = 212, z = 1}})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500)
  local rec = evadeRun(game, "r1", world, 90)
  note("#4", game, rec)
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.eq(find(game, "stopping"), nil, "no stop on the way: " .. trail(game))
  passedLog(game)
  local startM = evades(game)[3]
  T.ok(startM.len and abs(startM.len - 12) <= 1, "the measured length: " .. tostring(startM.len))
  T.ok(startM.steps and startM.steps >= 1, "measured in length steps: " .. tostring(startM.steps))
  T.ok(rec.minGap >= 0.3, "the corners keep >= 0.3 m from the box: " .. rec.minGap)
  onPathAtGoal(game)
end)

-- 0.3.6 8.5 (l)-(o): long obstacles (the length probe, fearless/probe).
-- The corners are checked against every solid and (cornerX) the road's
-- edge on every step.

-- (l): a 20 m parked lorry at the road's right edge, 4.5 m of road beside it.
T.test("own evasion (l): a 20 m obstacle at the road's edge, room beside it -> passed on the road", function()
  local world = R.newWorld()
  R.addBox(world, {min = {x = 1, y = 200, z = 0}, max = {x = HW, y = 220, z = 2}})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500)
  local rec = evadeRun(game, "r1", world, 90)
  note("(l)", game, rec)
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.eq(find(game, "stopping"), nil, "no stop on the way: " .. trail(game))
  T.eq(phases(game), "probe plan start done returned", "the evade log: " .. trail(game))
  local ev = evades(game)
  local probeM, planM, startM = ev[1], ev[2], ev[3]
  T.eq(startM.side, "L", "on the free side")
  T.ok(startM.shoulder == false, "on the road beside it")
  T.ok(startM.len and abs(startM.len - 20) <= 1, "the measured length: " .. tostring(startM.len))
  T.ok(planM.len and abs(planM.len - 20) <= 1 and planM.steps == startM.steps and startM.steps >= 2,
    "plan and start log the length and steps: " .. tostring(planM.len) .. " " .. tostring(startM.steps))
  T.ok(rec.minGap >= 0.3, "the corners keep >= 0.3 m from the lorry: " .. rec.minGap)
  T.ok(rec.cornerX <= HW + 1e-6, "the corners stay on the road: " .. rec.cornerX)
  T.ok(rec.minSpeedEvading > 3, "no stop while passing: " .. rec.minSpeedEvading)
  onPathAtGoal(game)
  if os.getenv("EVMEASURE") then
    local scan = find(game, "scan") or {}
    print(string.format("(l) probe->plan %d frames %.2f s, cell probe max %s s, plan frame_ms %.2f path_ms %.2f, "
      .. "start frame_ms %.2f commit_ms %.2f, steps %s", planM._f - probeM._f, planM._t - probeM._t,
      tostring(scan.probe_s_max), planM.frame_ms or -1, planM.path_ms or -1, startM.frame_ms or -1,
      startM.commit_ms or -1, tostring(startM.steps)))
  end
end)

-- A long obstacle case that must stop: parked for it in time, no
-- manoeuvre started, no contact, the car on its line.
local function longStopCase(name, world, reasons)
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500)
  local rec = evadeRun(game, "r1", world, 90)
  note(name, game, rec)
  T.ok(find(game, "parked", "obstacle"), "parked for it: " .. trail(game))
  local rj = nil
  for _, m in ipairs(evades(game)) do if m.phase == "reject" then rj = m end end
  T.ok(rj and reasons[rj.reason], "rejected: " .. trail(game))
  T.eq(phases(game):find("start", 1, true), nil, "never started: " .. trail(game))
  T.ok(rec.minGap > 0.3, "no contact: " .. rec.minGap)
  T.ok(abs(rec.maxX) < 0.5 and abs(rec.minX) < 0.5, "stayed on the line")
  return rj
end

-- (m): 50 m (beyond fearless/probe LONG_MAX 40 m) -> long, the stop plan
-- stays (0.3.3's #4 with a longer box).
T.test("own evasion (m): a 50 m obstacle -> long, stops in time without contact", function()
  local world = R.newWorld()
  R.addBox(world, {min = {x = -1, y = 200, z = 0}, max = {x = 1, y = 250, z = 1}})
  longStopCase("(m)", world, {long = true})
end)

-- (n): a 20 m obstacle in the road's middle that spans the whole road and
-- both shoulders over its second half: no gap on the union of the steps.
T.test("own evasion (n): a long obstacle across the whole road -> stops in time without contact", function()
  local world = R.newWorld()
  R.addBox(world, {min = {x = -1, y = 200, z = 0}, max = {x = 1, y = 210, z = 1}})
  R.addBox(world, {min = {x = -14, y = 210, z = 0}, max = {x = 14, y = 220, z = 1}})
  longStopCase("(n)", world, {no_gap = true, long = true, unbounded = true, long_side = true})
end)

-- (p) 0.4.10 E (finding 39d, live log ge_t 171-175): an obstacle confirmed
-- ~67 m ahead, the evade rejected (no room on either side), the profile's
-- forward pass labelling the car's sample "none" and its speed there rising
-- (emulated: fearless/speed limAt answers "none" for the stop's ramp, at a
-- speed above the car's) -> the full brake and the
-- obstacle pedal no longer hang on that label: no throttle above the
-- approach limit (VEH.obsApproach), the car stops before the obstacle, one
-- obstacle_sample line. dip: the brakes lose dipA of their torque for dipS
-- s once the car's front is within dipAt m of the obstacle (the live
-- wheel-load loss, not reported to the car: brakeMax, not the thermal
-- efficiency stopCap reads), and the pedals lag (dip.tau, fake_car pedalTau:
-- the live car ran ahead of its plan into the stop's ramp).
-- opts (E3): y0 (the obstacle's near face, default 70), maxSwitches (the
-- most throttle <-> brake switches while the stop is set), above (the car
-- must run above the approach limit and the full brake must fire).
local function blockedApproachCase(name, v0, dip, opts)
  opts = opts or {}
  local world = R.newWorld()
  local y0 = opts.y0 or 70
  R.addBox(world, {min = {x = -14, y = y0, z = 0}, max = {x = 14, y = y0 + 10, z = 1}})
  local game = newGame({world = world, speed = v0, pedalTau = dip and dip.tau or nil})
  local SPv = game.venv.package.loaded["fearless/speed"]
  local limAt0, at0 = SPv and SPv.limAt, SPv and SPv.at
  if SPv then
    -- the live profile at the car kept rising 10 -> 24 m/s towards the stop: here it asks for
    -- 2 m/s more than the car's speed (up to 25 m/s) while a confirmed obstacle's stop is set
    SPv.at = function(path, prof, s)
      local vp, ap = at0(path, prof, s)
      local st = vown(game) and vown(game).debugState()
      if st and st.obsStopS and not (st.ev and st.ev.rec) then
        return math.max(vp, math.min(25, FC.speed(game.car) + 2)), math.max(ap or 0, 2)
      end
      return vp, ap
    end
    SPv.limAt = function(path, prof, s)
      local l = limAt0(path, prof, s)
      local st = vown(game) and vown(game).debugState()
      local nm = st and st.limName and st.limName[l] or l
      return nm == "obstacle" and "none" or l
    end
  end
  start(game, "r1", straight(500), 500)
  local rec = {minGap = huge, over = 0, overThr = 0, vMax = 0, switches = 0, full = 0}
  local sign = 0
  local brakeMax = game.car.p.brakeMax
  local dipT0 = nil
  while not parked(game) and game.t < 60 do
    local car = game.car
    local stt = vown(game) and vown(game).debugState()
    local vBefore = FC.speed(car)
    local noseY = -huge
    for _, c in ipairs(carQuad(car)) do noseY = max(noseY, c.y) end
    if dip and not dipT0 and y0 - noseY < dip.at then dipT0 = game.t end
    car.p.brakeMax = (dipT0 and game.t < dipT0 + dip.s) and brakeMax * (1 - dip.a) or brakeMax
    cmd(game, string.format("fearless_vdrive.heartbeat(%q, %d)", "r1", game.frame))
    S.step(game)
    stt = vown(game).debugState()
    if stt and stt.obsV and vBefore > stt.obsV + 0.2 then
      rec.over = rec.over + 1
      if (stt.lastThr or 0) > 0 then rec.overThr = rec.overThr + 1 end
    end
    if stt and stt.obstacle then rec.vMax = max(rec.vMax, FC.speed(car)) end
    if stt and stt.obsStopS then
      local sg = (stt.lastThr or 0) > 0 and 1 or (stt.lastBrk or 0) > 0 and -1 or 0
      if sg ~= 0 and sign ~= 0 and sg ~= sign then rec.switches = rec.switches + 1 end
      if sg ~= 0 then sign = sg end
      if stt.obsFull then rec.full = rec.full + 1 end
    end
    rec.minGap = min(rec.minGap, obstacleGap(carQuad(car), world))
  end
  if SPv then SPv.limAt, SPv.at = limAt0, at0 end
  game.car.p.brakeMax = brakeMax
  if os.getenv("EVDEBUG") then
    local sm = find(game, "obstacle_sample") or {}
    print(string.format("%s switches %d full %d | ", name, rec.switches, rec.full)
      .. string.format("%s minGap %.2f vMax %.2f over %d overThr %d | sample %s d0 %s v0 %s v_max %s d_cap %s "
      .. "d_full %s d_min %s d_end %s why %s", name, rec.minGap, rec.vMax, rec.over, rec.overThr, tostring(sm.outcome),
      tostring(sm.d0), tostring(sm.v0), tostring(sm.v_max), tostring(sm.d_cap), tostring(sm.d_full),
      tostring(sm.d_min), tostring(sm.d_end), tostring(sm.why)))
  end
  T.ok(find(game, "parked", "obstacle"), name .. " parked for it: " .. trail(game))
  T.eq(phases(game):find("start", 1, true), nil, name .. " never started: " .. trail(game))
  T.ok(phases(game):find("reject", 1, true), name .. " rejected: " .. trail(game))
  T.eq(rec.overThr, 0, name .. " no throttle above the approach limit (" .. rec.over .. " frames above)")
  T.ok(rec.minGap > 0.3, name .. " no contact: " .. rec.minGap)
  if opts.maxSwitches then
    T.ok(rec.switches <= opts.maxSwitches, name .. " throttle <-> brake switches " .. rec.switches)
  end
  if opts.above then T.ok(rec.over > 0 and rec.full > 0, name .. " above the limit, full brake: " .. rec.over) end
  local smp = find(game, "obstacle_sample")
  T.ok(smp and smp.outcome == "stopped", name .. " one stopped sample: " .. trail(game))
  if smp then
    T.eq(smp.evade, "reject", name .. " the sample's decision")
    T.ok(smp.d0 and smp.v0 and smp.v_max and smp.d_min, name .. " the sample's fields")
    if opts.above then T.ok(smp.d_full and smp.d_cap, name .. " the sample's full brake and cap") end
  end
  local n = 0
  for _, m in ipairs(game.vmsgs) do if m.kind == "obstacle_sample" then n = n + 1 end end
  T.eq(n, 1, name .. " one line per situation")
  return rec, smp
end

T.test("own evasion (p): blocked obstacle ~67 m ahead at 10 m/s, label 'none' -> no throttle above the limit, stops", function()
  blockedApproachCase("(p10)", 10, nil, {maxSwitches = 2})
end)

T.test("own evasion (p2): the same at 20 m/s with a 0.3 s brake dip near the obstacle -> still stops", function()
  blockedApproachCase("(p20dip)", 20, {at = 20, s = 0.3, a = 0.6, tau = 0.3})
end)

T.test("own evasion (p3): the same confirmed close at speed -> above the limit, the full brake fires, stops", function()
  blockedApproachCase("(p3)", 24, nil, {y0 = 45, above = true})
end)

-- (q) E3 fix 2: an obstacle that appears ~90 m ahead of a car at 30 m/s
-- (confirmed late, the car above its approach limit) and is gone right
-- after its confirmation, the brakes weaker from then on (the stopping
-- capability learned on the way drops, the stale stop comes due): the scan
-- keeps it confirmed ~1 s, but past one scan revisit (~0.27 s) no full
-- brake for an obstacle it no longer sees; its sample ends "lost".
T.test("own evasion (q): obstacle removed right after a late confirmation at 30 m/s -> no full brake", function()
  local world = R.newWorld()
  local game = newGame({world = world, speed = 30})
  start(game, "r1", straight(800), 800)
  local box, removedT, full, fullBefore = nil, nil, 0, 0
  local brakeMax = game.car.p.brakeMax
  while not parked(game) and game.t < 12 do
    local car = game.car
    if not box and car.y > 50 then
      local ahead = 110
      box = {min = {x = -14, y = car.y + ahead, z = 0}, max = {x = 14, y = car.y + ahead + 10, z = 1}}
      R.addBox(world, box)
    end
    cmd(game, string.format("fearless_vdrive.heartbeat(%q, %d)", "r1", game.frame))
    S.step(game)
    if os.getenv("QNOGATE") then vown(game).debugVeh().OBS_SEEN_REV = 1e9 end -- (the check without the gate)
    local stt = vown(game).debugState()
    if box and not removedT and stt and stt.obstacle then
      for i, b in ipairs(world.boxes) do if b == box then table.remove(world.boxes, i) end end
      removedT = game.t
      -- (weak brakes from here, not reported to the car: the stale stop would come due within the ~1 s
      -- the scan keeps the obstacle confirmed)
      game.car.p.brakeMax = brakeMax * 0.3
      if stt.obsFull then fullBefore = fullBefore + 1 end
    elseif removedT and game.t > removedT + 0.3 and stt and stt.obsFull then
      full = full + 1
    end
    if removedT and game.t > removedT + 4 then break end
  end
  game.car.p.brakeMax = brakeMax
  T.ok(removedT, "(q) confirmed: " .. trail(game))
  T.eq(full, 0, "(q) no full brake past a revisit after the removal (" .. fullBefore .. " at it)")
  local smp = find(game, "obstacle_sample")
  T.ok(smp and smp.outcome == "lost", "(q) the sample ends lost: " .. tostring(smp and smp.outcome))
end)

-- (r) E3 fix 3: a stop point moved onto a new driving path (VEH.remapS,
-- setDrive): on a path 3.5 m to the side starting 20 m further on, the
-- same world point.
T.test("own evasion (r): the obstacle stop moves onto a rebuilt path through its world point", function()
  local game = newGame({})
  local VEHd = vown(game).debugVeh()
  local function line(x, y0, len)
    local pts = {}
    for y = y0, y0 + len, 5 do pts[#pts + 1] = {x = x, y = y, z = 0, hw = HW} end
    return P.build(pts, {hw = HW, smoothIter = 0, smoothZIter = 0})
  end
  local a, b = line(0, 0, 200), line(3.5, 20, 200)
  T.ok(abs(VEHd.remapS(a, b, 90) - 70) < 0.05, "(r) s 90 -> 70: " .. VEHd.remapS(a, b, 90))
end)

-- (o): a 20 m obstacle right of the car's line that widens by 1 m halfway
-- (its wider rear half a second box beside the first, not flush behind it:
-- a back ray starting inside one box would see the other's face; the
-- front part reaches into the car's corridor, so the radar's first face is
-- the obstacle's front): the gap is the narrowest place (fearless/probe:
-- the steps' union), each step's quad cuts the line where it lies.
T.test("own evasion (o): a 20 m obstacle that widens halfway -> passed, no contact", function()
  local world = R.newWorld()
  R.addBox(world, {min = {x = 0.5, y = 200, z = 0}, max = {x = HW, y = 220, z = 2}})
  R.addBox(world, {min = {x = -0.5, y = 210, z = 0}, max = {x = 0.5, y = 220, z = 2}})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500)
  local xFront, xRear
  local rec = evadeRun(game, "r1", world, 90, {onStep = function(g)
    if not xFront and g.car.y >= 201 then xFront = g.car.x end
    if not xRear and g.car.y >= 216 then xRear = g.car.x end
  end})
  note("(o)", game, rec)
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.eq(find(game, "stopping"), nil, "no stop on the way: " .. trail(game))
  T.eq(phases(game), "probe plan start done returned", "the evade log: " .. trail(game))
  local startM = evades(game)[3]
  T.eq(startM.side, "L", "on the free side")
  T.ok(startM.len and abs(startM.len - 20) <= 1 and startM.steps >= 2, "measured: " .. tostring(startM.len))
  if os.getenv("EVDEBUG") then print(string.format("(o) x at y 201 %.2f, at y 216 %.2f", xFront, xRear)) end
T.ok(rec.minGap >= 0.3, "the corners keep >= 0.3 m from both parts: " .. rec.minGap)
  T.ok(rec.cornerX <= HW + 1e-6, "the corners stay on the road: " .. rec.cornerX)
  onPathAtGoal(game)
end)

-- #5: at top speed (1 km straight) the pole enters at the scan's reach edge.
-- The manoeuvre either brakes and passes (corners >= 0.3 m) or, when the
-- thin pole is confirmed too late for a plan, the stop plan stays (accepted
-- fallback); never contact.
local function topSpeedCase(name, x, r)
  local world = R.newWorld()
  R.addPole(world, {x = x, y = 800, r = r, z0 = 0, z1 = 1.5})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(1000), 1000)
  local rec = evadeRun(game, "r1", world, 120, {onStep = function(g, rc)
    if not rc.vSeen and #evades(g) > 0 then rc.vSeen = FC.speed(g.car) end
  end})
  note(name, game, rec)
  T.ok(rec.vSeen and rec.vSeen > 30, "seen at top speed: " .. tostring(rec.vSeen))
  T.ok(rec.minGap > 0, "no contact: " .. rec.minGap)
  local ph = phases(game)
  if ph:find("start", 1, true) then
    T.ok(find(game, "parked", "arrived"), "passed and arrived: " .. trail(game))
    T.eq(ph, "probe plan start done returned", "the evade log: " .. trail(game))
    T.ok(rec.minGap >= 0.3, "the corners keep >= 0.3 m: " .. rec.minGap)
  else
    T.ok(find(game, "parked", "obstacle"), "the stop plan stayed: " .. trail(game))
  end
  return rec, ph
end

T.test("own evasion #5: top speed, a pole in the middle at the reach edge -> brakes and passes or stops", function()
  topSpeedCase("#5", 0, 0.15)
end)

T.test("own evasion #5b: top speed, a thin pole at the car's flank -> brakes and passes or stops", function()
  topSpeedCase("#5b", 0.8, 0.1)
end)

-- A window from 20 m behind the car to the goal at y = len, every 5 m from
-- y0 + dy, every point dx sideways (GE's rebuilt window: a new start, a little jitter).
local function windowFrom(car, len, dx, dy)
  local y0 = math.floor(car.y / 5) * 5 - 20 + (dy or 0)
  local pts = {}
  for y = y0, len, 5 do pts[#pts + 1] = {x = dx or 0, y = y, z = 0, hw = HW} end
  return pts, len - y0
end

-- The driving path's sideways move at the car when it changed since the last
-- step (the same place projected onto the old and the new path).
local function pathJump(game, rc)
  local stt = vown(game).debugState()
  local cur = stt and stt.path
  if rc.lastPath and cur and cur ~= rc.lastPath then
    local x, y = game.car.x, game.car.y
    local a, b = P.project(rc.lastPath, x, y), P.project(cur, x, y)
    local j = abs(a.lat - b.lat)
    rc.maxJump = max(rc.maxJump or 0, j)
    if stt.ev and stt.ev.rec then rc.maxJumpEvading = max(rc.maxJumpEvading or 0, j) end
    rc.changes = (rc.changes or 0) + 1
  end
  rc.lastPath = cur
end

T.test("own evasion #6: a new window every 0.5 s while evading (from behind the car, jittered) -> no jump", function()
  local world = R.newWorld()
  R.addPole(world, {x = 0, y = 200, r = 0.15, z0 = 0, z1 = 1.5})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500)
  local seq, nextT, n = 1, 0.5, 0
  local rec = evadeRun(game, "r1", world, 90, {onStep = function(g, rc)
    pathJump(g, rc)
    if g.t >= nextT then
      nextT, seq, n = g.t + 0.5, seq + 1, n + 1
      local stt = vown(g).debugState()
      if stt and stt.ev and stt.ev.rec then rc.evWindows = (rc.evWindows or 0) + 1 end
      local pts, goal = windowFrom(g.car, 500, (n % 3 - 1) * 0.1, (n % 2) * 2.5)
      sendWindow(g, "r1", seq, pts, goal)
    end
  end})
  note("#6", game, rec)
  if os.getenv("EVDEBUG") then print(string.format("  windows=%d evWindows=%s changes=%s maxJump=%s maxJumpEvading=%s", n,
    tostring(rec.evWindows), tostring(rec.changes), tostring(rec.maxJump), tostring(rec.maxJumpEvading))) end
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.eq(find(game, "stopping"), nil, "no stop on the way")
  local ph6 = phases(game)
  -- (a window of the way back that does not validate is kept: "keep" before "returned")
  T.ok(ph6 == "probe plan start done returned" or ph6 == "probe plan start done keep returned",
    "the evade log (no stitch_fail): " .. trail(game))
  -- 0.3.6 8.4: the manoeuvre ends at the pass (cons.passed), not at the end of a return ramp
  T.ok((rec.evWindows or 0) >= 5, "many windows while evading: " .. tostring(rec.evWindows))
  T.ok(rec.minGap >= 0.3, "the corners keep >= 0.3 m from the pole: " .. rec.minGap)
  T.ok(rec.minSpeedEvading > 5, "no stop while passing: " .. rec.minSpeedEvading)
  T.ok((rec.maxJumpEvading or 0) < 0.1, "no jump in the driving path: " .. tostring(rec.maxJumpEvading))
  onPathAtGoal(game)
end)

-- #6b: a re-planned window 2.5 m sideways (beyond the window anchor's
-- corridor) mid-manoeuvre -> keep (0.3.3: stitch_fail): the car keeps the
-- driving path and its window; the newest window takes over once done.
T.test("own evasion #6b: a window shifted 2.5 m mid-manoeuvre -> keep or a validated window, no jump", function()
  local world = R.newWorld()
  R.addPole(world, {x = 0, y = 200, r = 0.15, z0 = 0, z1 = 1.5})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500)
  local sentAt
  local rec = evadeRun(game, "r1", world, 90, {onStep = function(g, rc)
    pathJump(g, rc)
    local stt = vown(g).debugState()
    local evading = stt and stt.ev and stt.ev.rec
    if not sentAt and evading then
      sentAt, rc.drvAtSend, rc.winAtSend = g.t, stt.path, stt.win
      local pts, goal = windowFrom(g.car, 500, 2.5)
      sendWindow(g, "r1", 2, pts, goal)
    elseif sentAt and evading then
      rc.kept = (rc.kept ~= false) and stt.path == rc.drvAtSend and stt.win == rc.winAtSend and stt.pending ~= nil
    elseif sentAt and not evading and rc.afterDone == nil then
      rc.afterDone = stt and stt.path == stt.win and stt.win ~= rc.winAtSend and stt.pending == nil
    end
  end})
  note("#6b", game, rec)
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.eq(find(game, "stopping"), nil, "no stop on the way")
  -- 0.3.6 8.4: 0.3.3's stitch_fail is now "keep" (decision 2) when the shifted window's solution within
  -- the constraint does not validate from the car (its edge or braking envelope): the driving path stays
  -- and the window drives after done. Since part C1 the constraint's corridor reaches back to the car's
  -- place at the decision (cons c.from), so the shifted window's solution may validate from the car and
  -- drive at once instead (decision 2's own rule); either way no jump and no contact.
  local ph = phases(game)
  T.ok(ph == "probe plan start keep done returned" or ph == "probe plan start done returned", "the evade log: " .. trail(game))
  if ph == "probe plan start keep done returned" then
    local why = evades(game)[4].reason
    T.ok(type(why) == "string" and why ~= "", "the shifted window is not taken while evading: " .. tostring(why))
    T.eq(rec.kept, true, "the stitched path and its window kept while evading, the window pending")
    T.eq(rec.afterDone, true, "the pending window drives after done")
  else
    T.eq(evades(game)[4].win, 2, "the shifted window drove before done")
  end
  T.ok(rec.minGap >= 0.3, "the corners keep >= 0.3 m from the pole: " .. rec.minGap)
  -- the driving path never jumps under the car (kept: it moves only at done, to the new window, as a
  -- 2.5 m window shift does in 0.3.2; taken: the solution is anchored at the car)
  T.ok((rec.maxJumpEvading or 0) < 0.1, "no jump while evading: " .. tostring(rec.maxJumpEvading))
  -- the new window's full-road line (it may lie off the shifted route's centre, 0.3.6 8.4)
  T.ok(abs(game.car.x - 2.5) + 0.925 <= HW, "within the new window's road at the goal: " .. game.car.x)
  local stt = vown(game).debugState()
  if stt and stt.path then
    local lat = P.project(stt.path, game.car.x, game.car.y).lat
    T.ok(abs(lat) < 0.5, "on the new window's driving path at the goal: " .. lat)
  end
end)

-- 0.3.6 8.4 (a): the pole confirmed at the scan's reach (its guarantee) at
-- about 40 m/s -> the decision brakes into the pass and passes: no stop, no
-- contact (#5 also accepts the stop plan).
T.test("own evasion (a): top speed, a pole off-centre confirmed at the reach -> brakes and passes", function()
  local world = R.newWorld()
  R.addPole(world, {x = -0.5, y = 800, r = 0.15, z0 = 0, z1 = 1.5})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(1000), 1000)
  local rec = evadeRun(game, "r1", world, 120, {onStep = function(g, rc)
    if not rc.vSeen and #evades(g) > 0 then rc.vSeen = FC.speed(g.car) end
  end})
  note("(a)", game, rec)
  T.ok(rec.vSeen and rec.vSeen > 35, "seen at about 40 m/s: " .. tostring(rec.vSeen))
  T.eq(phases(game), "probe plan start done returned", "decided and passed: " .. trail(game))
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.eq(find(game, "stopping"), nil, "no stop on the way: " .. trail(game))
  T.ok(rec.minGap >= 0.3, "the corners keep >= 0.3 m from the pole: " .. rec.minGap)
  T.ok(rec.minSpeedEvading > 5, "no stop while passing: " .. rec.minSpeedEvading)
  local startM = evades(game)[3]
  T.ok(startM.t_pass and startM.t_pass > 0 and startM.decide_v and startM.decide_v > 35,
    "the pass time from the decision speed: " .. tostring(startM.t_pass) .. " " .. tostring(startM.decide_v))
  onPathAtGoal(game)
end)

-- 0.3.6 8.4 (e): the pass does not fit (the box leaves a 1 m gap on the
-- road, a ditch on both shoulders) -> no commitment, the stop in time.
-- 0.3.6 8.4 (b): the pole appears deliberately late, D m ahead of the car
-- at top speed (about 50 m/s here: inside the scan's guarantee distance,
-- shorter than the stopping distance) -> the best attempt: no claim of a
-- pass and none of no contact; the stop plan brakes from the decision on,
-- and a pass the car commits to has the obstacle as a constraint of its
-- line. (8.4 part C1: D 50-110 m are rejected, "empty" / "speed", and the
-- car brakes straight to about 30 m/s at the pole.)
T.test("own evasion (b): top speed, a pole appearing late -> the best attempt, a pass is a constraint", function()
  local D = 80
  local world = R.newWorld()
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(1000), 1000)
  local rec = evadeRun(game, "r1", world, 120, {onStep = function(g, rc)
    if not rc.added and g.car.y >= 500 then
      rc.added, rc.vAdd, rc.yPole = true, FC.speed(g.car), g.car.y + D
      R.addPole(world, {x = -0.5, y = rc.yPole, r = 0.15, z0 = 0, z1 = 1.5})
    end
    if rc.yPole and not rc.vPole and g.car.y >= rc.yPole then rc.vPole = FC.speed(g.car) end
    local stt = vown(g).debugState()
    local ev = stt and stt.ev
    if ev and ev.rec and not rc.list then rc.list = ev.rec.list end
  end})
  note("(b)", game, rec)
  T.ok(rec.vAdd and rec.vAdd > 35, "added at top speed: " .. tostring(rec.vAdd))
  T.ok(rec.ended, "the run ended: " .. trail(game))
  local ev = evades(game)
  T.ok(#ev >= 2 and ev[1].phase == "probe", "the late pole was decided on: " .. trail(game))
  local startM
  for _, m in ipairs(ev) do if m.phase == "start" then startM = startM or m end end
  -- 0.3.6 8.4 C2 (the last resort): the car cannot stop before the pole, so
  -- a pass that only fails the braking envelope is taken and braked through.
  -- The geometry fits (the gap right of the pole: the car plus EV.MARGIN on
  -- each side): a pass without contact; else a hit slower than braking
  -- straight from vAdd (stopCap, the reaction at vAdd).
  local gapR = HW - (-0.5 + 0.15)
  if gapR >= 2 * (0.925 + EV.MARGIN) then
    T.ok(startM, "passed: " .. trail(game))
    T.ok((startM.cons or 0) >= 1, "the pass drives the obstacle as a constraint: " .. tostring(startM.cons))
    T.ok(rec.list and #rec.list >= 1 and rec.list[#rec.list].id == startM.id,
      "the evader's constraint list holds it")
    T.ok(rec.minGap > 0, "no contact: " .. rec.minGap)
  else
    local aStop = 0.8 * 0.95 * 9.81
    local vStraight = math.sqrt(max(0, rec.vAdd ^ 2 - 2 * aStop * (D - 3.7 - rec.vAdd * 0.25)))
    T.ok(rec.vPole == nil or rec.vPole < vStraight, "slower than braking straight: " .. tostring(rec.vPole)
      .. " < " .. vStraight)
  end
end)

-- 0.3.6 8.4 (d): a pole at the inner edge of a left bend R 300 after 150 m
-- of straight -> passed on the outside, faster than 0.3.3 over the same
-- stretch (150 m before the pole to 100 m past it: 8.58 s with the 0.3.3
-- manoeuvre, measured before its removal; 8.4 part C1: about 7.4 s).
local BEND_R, BEND_LAT, BEND_REF = 300, -2.0, 8.58

local function bendRoute()
  local pts = {}
  for y = 0, 150, 5 do pts[#pts + 1] = {x = 0, y = y, z = 0, hw = HW} end
  local cx, cy = -BEND_R, 150
  for a = 5, 90, 5 do
    local t = math.rad(a)
    pts[#pts + 1] = {x = cx + BEND_R * cos(t), y = cy + BEND_R * sin(t), z = 0, hw = HW}
  end
  for d = 5, 400, 5 do pts[#pts + 1] = {x = cx - d, y = cy + BEND_R, z = 0, hw = HW} end
  return pts
end

-- (d) per seed (math.random: the scan's ray phases, the probe's jitter):
-- seed 2 is 0.3.6 8.5's mutual-chord case (the back ray off the front
-- ray's line in the bend measured the pole long; fearless/probe line()).
-- A "keep" between start and done is accepted: the rebuilt full window
-- (fearless_vown consWindow) left the line mode's bounds beyond the
-- ground-probed stretch (reason "probe"), so the car kept the committed,
-- validated local solution - the conservative answer, the pass the same.
local function bendCase(seed)
  local pts = bendRoute()
  local route = P.build(pts, {hw = HW, smoothIter = 0, smoothZIter = 0})
  local sPole = 150 + BEND_R * math.rad(45)
  local pp = P.pointAt(route, sPole)
  local world = R.newWorld()
  R.addPole(world, {x = pp.x + BEND_LAT * pp.ty, y = pp.y - BEND_LAT * pp.tx, r = 0.15, z0 = 0, z1 = 1.5})
  local game = newGame({world = world, speed = 20}, seed)
  start(game, "r1", pts, route.length)
  local tA, tB
  local rec = evadeRun(game, "r1", world, 120, {onStep = function(g)
    local s = P.project(route, g.car.x, g.car.y).s
    if not tA and s >= sPole - 150 then tA = g.t end
    if not tB and s >= sPole + 100 then tB = g.t end
  end})
  note("(d)", game, rec)
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.eq(find(game, "stopping"), nil, "no stop on the way: " .. trail(game))
  local ph = phases(game)
  T.ok(ph:find("start done returned$") ~= nil or ph:find("start keep done returned$") ~= nil,
    "decided and passed: " .. trail(game))
  local startM
  for _, m in ipairs(evades(game)) do
    if m.phase == "start" then startM = m end
    if m.phase == "keep" then T.eq(m.reason, "probe", "kept for the ground probe's reach: " .. trail(game)) end
  end
  T.eq(startM.side, "R", "on the bend's outside (right of the pole)")
  T.ok(rec.minGap >= 0.3, "the corners keep >= 0.3 m from the pole: " .. rec.minGap)
  T.ok(tA and tB, "the measured stretch driven")
  local tPass = tB - tA
  T.ok(tPass < BEND_REF, string.format("faster than 0.3.3 (%.2f s): %.2f s", BEND_REF, tPass))
end

T.test("own evasion (d): a pole at a bend's inner edge -> passed on the outside, faster than 0.3.3", function()
  bendCase()
end)

T.test("own evasion (d2): the bend's pole, seed 2 (measured long by 0.3.3's chords) -> passed", function()
  bendCase(2)
end)

-- 0.3.6 8.4 (j): the ground probe still runs when the car has come to a
-- stop before the pole (the stub holds its result at "probing" until the
-- car has stood 1 s) -> DECIDE_HOLD keeps the run from parking, the
-- decision then passes from standstill.
T.test("own evasion (j): stopped with the ground probe still running -> holds, then passes from standstill", function()
  local world = R.newWorld()
  -- 1 m left of the centre: the pass from the stop 5 m before it swerves
  -- about 0.8 m (at -0.6 m the swerve of about 1.2 m from standstill puts a
  -- corner over the road's edge: "edge", and the run parks after the hold)
  R.addPole(world, {x = -1.0, y = 200, r = 0.15, z0 = 0, z1 = 1.5})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500)
  local ob = rawget(game.venv, "fearless_vobstacle")
  local realResult = ob.groundResult
  local still = 0
  ob.groundResult = function(id, key)
    local r = realResult(id, key)
    if r and still < 1 then return {state = "probing"} end
    return r
  end
  local rec = evadeRun(game, "r1", world, 90, {onStep = function(g, rc)
    local v = FC.speed(g.car)
    if v < 0.3 and g.t > 1 then still = still + W.FRAME_DT end
    local stt = vown(g).debugState()
    if v < 0.3 and g.t > 1 and stt and stt.ev and stt.ev.open then rc.held = true end
    if rc.held and stt and stt.ev and stt.ev.rec and not rc.startY then rc.startY = g.car.y end
  end})
  ob.groundResult = realResult
  note("(j)", game, rec)
  T.ok(rec.held, "stood still with the decision open: " .. trail(game))
  T.ok(still >= 1, "the car stood >= 1 s: " .. still)
  T.eq(find(game, "parked", "obstacle"), nil, "not parked for the pole: " .. trail(game))
  T.ok(find(game, "parked", "arrived"), "passed from standstill and arrived: " .. trail(game))
  -- the solution planned while driving no longer lies at the stopped car ("moved"): planned again
  -- from standstill (a quiet retry); the whole window may then be kept (keep) until done
  local ph = phases(game)
  T.ok(ph:find("^probe plan reject plan start") ~= nil and ph:find("done returned$") ~= nil, "decided and passed: " .. trail(game))
  T.ok(rec.startY and rec.startY < 200, "committed while standing before the pole: " .. tostring(rec.startY))
  T.ok(rec.minGap >= 0.3, "the corners keep >= 0.3 m from the pole: " .. rec.minGap)
end)

T.test("own evasion (e): no room on the road, a ditch beside it -> stops in time without contact", function()
  local world = R.newWorld({ground = ditchGround})
  R.addBox(world, {min = {x = -HW, y = 200, z = 0}, max = {x = HW - 1, y = 201, z = 1}})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500)
  local rec = evadeRun(game, "r1", world, 90)
  note("(e)", game, rec)
  T.ok(find(game, "parked", "obstacle"), "parked for the box: " .. trail(game))
  T.eq(phases(game):find("start", 1, true), nil, "never committed: " .. trail(game))
  T.ok(rec.minGap > 0.3, "no contact: " .. rec.minGap)
  T.ok(rec.maxX + 0.925 <= HW and -rec.minX + 0.925 <= HW, "stayed on the road: " .. rec.minX .. " " .. rec.maxX)
end)

-- 0.3.6 8.4 (f): windows shifted +-0.3 m every 0.5 s while passing -> every
-- driving path keeps the constraint's cut at the pole (the cut comes from
-- the footprint's world coordinates, not from the window).
T.test("own evasion (f): window updates mid-pass never take the line over the constraint at the pole", function()
  local world = R.newWorld()
  R.addPole(world, {x = 0, y = 200, r = 0.15, z0 = 0, z1 = 1.5})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500)
  local seq, nextT, n = 1, 0.5, 0
  local need = 0.15 + 0.925 + EV.MARGIN - 0.05
  local rec = evadeRun(game, "r1", world, 90, {onStep = function(g, rc)
    local stt = vown(g).debugState()
    local evading = stt and stt.ev and stt.ev.rec
    if evading and g.car.y < 200 then
      if rc.lastPath and stt.path ~= rc.lastPath then rc.taken = (rc.taken or 0) + 1 end
      rc.lastPath = stt.path
      local lat = P.project(stt.path, 0, 200).lat
      rc.minLat = min(rc.minLat or huge, abs(lat))
    end
    if g.t >= nextT then
      nextT, seq, n = g.t + 0.5, seq + 1, n + 1
      local pts, goal = windowFrom(g.car, 500, (n % 2 == 0) and 0.3 or -0.3, (n % 2) * 2.5)
      sendWindow(g, "r1", seq, pts, goal)
    end
  end})
  note("(f)", game, rec)
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.ok((rec.taken or 0) >= 1, "windows taken while passing: " .. tostring(rec.taken))
  T.ok(rec.minLat and rec.minLat >= need, "the driving path clears the pole's cut: " .. tostring(rec.minLat))
  T.ok(rec.minGap >= 0.3, "the corners keep >= 0.3 m from the pole: " .. rec.minGap)
end)

-- 0.3.6 8.4 (i): a window whose constrained solve fails mid-pass (a 1.2 m
-- half-width at the pole: the cut leaves no room, cons "empty") -> keep: the validated
-- driving path stays, never the window's unconstrained line.
T.test("own evasion (i): the constrained solve fails mid-pass -> keep, no unconstrained line", function()
  local world = R.newWorld()
  R.addPole(world, {x = 0, y = 200, r = 0.15, z0 = 0, z1 = 1.5})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500)
  local sentAt
  local rec = evadeRun(game, "r1", world, 90, {onStep = function(g, rc)
    local stt = vown(g).debugState()
    local evading = stt and stt.ev and stt.ev.rec
    -- (after the commitment's full-window rebuild, one frame after the
    -- commit: evading.rebuild cleared)
    if not sentAt and evading and not evading.rebuild then
      sentAt, rc.drvAtSend = g.t, stt.path
      local pts, goal = windowFrom(g.car, 500)
      for _, p in ipairs(pts) do if p.y >= 180 and p.y <= 220 then p.hw = 1.2 end end
      sendWindow(g, "r1", 2, pts, goal)
    elseif sentAt and evading then
      rc.kept = (rc.kept ~= false) and stt.path == rc.drvAtSend
    end
  end})
  note("(i)", game, rec)
  T.ok(sentAt, "sent while evading")
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.eq(phases(game), "probe plan start keep done returned", "the evade log: " .. trail(game))
  T.eq(evades(game)[4].reason, "empty", "the constrained solve failed: " .. tostring(evades(game)[4].reason))
  T.eq(rec.kept, true, "the validated driving path kept while evading")
  T.ok(rec.minGap >= 0.3, "the corners keep >= 0.3 m from the pole: " .. rec.minGap)
end)

-- 0.3.6 8.4 (k): a window mid-pass with the same road and obstacle (the
-- same bounds) but ending 20 m beyond the pole: its line is within the
-- constraint, yet its profile must stop at its end, which the car cannot
-- from 30 m/s (cons.feasible "speed") -> keep: the validated driving path
-- stays.
T.test("own evasion (k): a window mid-pass that keeps the bounds but cannot be braked for -> keep", function()
  local world = R.newWorld()
  R.addPole(world, {x = 0, y = 200, r = 0.15, z0 = 0, z1 = 1.5})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500)
  local sentAt
  local rec = evadeRun(game, "r1", world, 90, {onStep = function(g, rc)
    local stt = vown(g).debugState()
    local evading = stt and stt.ev and stt.ev.rec
    if not sentAt and evading and not evading.rebuild and g.car.y >= 170 then
      sentAt, rc.drvAtSend, rc.vAtSend = g.t, stt.path, FC.speed(g.car)
      local pts, goal = windowFrom(g.car, 220)
      sendWindow(g, "r1", 2, pts, goal)
    elseif sentAt and evading and not rc.full then
      rc.kept = (rc.kept ~= false) and stt.path == rc.drvAtSend
    end
    -- the route goes on (the short window was the test's)
    if sentAt and not rc.full and g.t >= sentAt + 0.5 then
      rc.full = true
      local pts, goal = windowFrom(g.car, 500)
      sendWindow(g, "r1", 3, pts, goal)
    end
  end})
  note("(k)", game, rec)
  T.ok(sentAt, "sent while evading")
  T.ok(rec.vAtSend and rec.vAtSend > 20, "fast at the send: " .. tostring(rec.vAtSend))
  local keep
  for _, m in ipairs(evades(game)) do if m.phase == "keep" then keep = keep or m end end
  T.ok(keep, "kept: " .. trail(game))
  T.eq(keep and keep.reason, "speed", "the braking envelope failed: " .. tostring(keep and keep.reason))
  T.eq(rec.kept, true, "the validated driving path kept until the next window")
  T.eq(evades(game)[5].win, 3, "the next window taken while evading: " .. trail(game))
  T.eq(phases(game), "probe plan start keep done returned", "the evade log: " .. trail(game))
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.ok(rec.minGap >= 0.3, "the corners keep >= 0.3 m from the pole: " .. rec.minGap)
end)

-- #7: the pole disappears from the world right after the commit (its cluster
-- then expires): the manoeuvre does not depend on the cluster and runs to done.
T.test("own evasion #7: the obstacle removed from the world mid-manoeuvre -> the manoeuvre runs to done", function()
  local world = R.newWorld()
  R.addPole(world, {x = 0, y = 200, r = 0.15, z0 = 0, z1 = 1.5})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500)
  local removed
  -- the corner gaps are measured to the pole's place (it is gone from the world)
  local place = {boxes = {}, poles = {world.poles[1]}}
  local rec = evadeRun(game, "r1", place, 90, {onStep = function(g, rc)
    local stt = vown(g).debugState()
    if not removed and stt and stt.ev and stt.ev.rec then
      removed, rc.yRemoved = true, g.car.y
      world.poles = {}
    end
  end})
  note("#7", game, rec)
  T.ok(removed and rec.yRemoved < 190, "removed before the car reached it: " .. tostring(rec.yRemoved))
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.eq(find(game, "stopping"), nil, "no stop on the way")
  T.eq(phases(game), "probe plan start done returned", "the evade log (no reject): " .. trail(game))
  local lost = false
  for _, m in ipairs(game.vmsgs) do lost = lost or (m.kind == "obstacle" and m.phase == "lost") end
  T.ok(lost, "the cluster expired: " .. trail(game))
  T.ok(rec.minGap >= 0.3, "the corners keep >= 0.3 m from the pole's place: " .. rec.minGap)
  onPathAtGoal(game)
end)

-- #8: boxes on the return ramp (the line is back at about 0.9 m 45 m past
-- the pole, docs/v0.3.3-evasion-plan.md 2), beyond the probe's cells.
local function rampBox(world, side)
  R.addBox(world, {min = {x = side > 0 and 0.4 or -1.4, y = 244, z = 0},
    max = {x = side > 0 and 1.4 or -0.4, y = 246, z = 1}})
end

T.test("own evasion #8a: the return blocked on both sides from the start -> the ground probe rejects, stops", function()
  local world = R.newWorld()
  R.addPole(world, {x = 0, y = 200, r = 0.15, z0 = 0, z1 = 1.5})
  rampBox(world, 1)
  rampBox(world, -1)
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500)
  local rec = evadeRun(game, "r1", world, 90)
  note("#8a", game, rec)
  -- the first decision's lines reach over the boxes (the evasion corridor's
  -- reach at the decision speed) and the ground probe rejects them; the
  -- centre ray may land on a box top (height) before the scan along the
  -- line (blocked)
  local ph = phases(game)
  T.ok(ph:find("^probe plan reject") ~= nil, "the first decision rejected: " .. trail(game))
  local why = evades(game)[3].reason
  T.ok(why == "blocked" or why == "height", "the boxes block the lines: " .. tostring(why))
  -- 0.3.6 8.4 part C1: the rejection is retried at REPLAN_HZ while the stop
  -- plan brakes; a slower decision's corridor and probe end before the
  -- boxes, which are then the radar's (a stop, a decision of their own,
  -- held still and passed from standstill over the flat shoulder, or
  -- parked: seeds differ). 0.3.3 asserted the rejection for good and a
  -- park before the pole: its return ramp ran over the boxes. Never contact.
  T.ok(rec.ended, "the run ended (parked or arrived): " .. trail(game))
  T.ok(find(game, "parked", "obstacle") or find(game, "parked", "arrived"), "parked or arrived: " .. trail(game))
  T.ok(rec.minGap > 0.3, "no contact: " .. rec.minGap)
  if not ph:find("start", 1, true) then
    T.ok(abs(rec.maxX) < 0.5 and abs(rec.minX) < 0.5, "never passing: stayed on the line")
  end
end)

-- 0.3.6 8.4 decision 4: the box is a new obstacle while the pole's
-- constraint is active: decided with it (the probe log's cons = 1, the
-- pole's side kept), passed when it fits, else the stop plan stops before it
-- (0.3.3: always a stop log and a park). Never contact.
T.test("own evasion #8b: a box lands on the return ramp after the commit -> decided with the pole's constraint", function()
  local world = R.newWorld()
  R.addPole(world, {x = 0, y = 200, r = 0.15, z0 = 0, z1 = 1.5})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500)
  local added
  local rec = evadeRun(game, "r1", world, 90, {onStep = function(g, rc)
    local ev = evades(g)
    if not added and ev[3] and ev[3].phase == "start" then
      added, rc.side = true, ev[3].off > 0 and 1 or -1
      rampBox(world, rc.side)
    end
    -- the pole's constraint side, alone and beside the box's
    local stt = vown(g).debugState()
    local list = stt and stt.ev and stt.ev.rec and stt.ev.rec.list
    if list and #list == 1 and not rc.poleSide then rc.poleId, rc.poleSide = list[1].id, list[1].side end
    if list and #list == 2 then
      for _, cn in ipairs(list) do
        if cn.id == rc.poleId then rc.poleSideAfter = cn.side end
      end
    end
  end})
  note("#8b", game, rec)
  T.ok(added, "committed: " .. trail(game))
  local ev = evades(game)
  local pole, second, starts = ev[1].id, nil, {}
  for _, m in ipairs(ev) do
    if m.phase == "probe" and m.id ~= pole then second = second or m end
    if m.phase == "start" then starts[#starts + 1] = m end
  end
  T.ok(second, "the box decided: " .. trail(game))
  T.eq(second.cons, 1, "while the pole's constraint is active")
  T.ok(rec.minGap > 0.3, "no contact: " .. rec.minGap)
  if #starts >= 2 then
    T.eq(starts[2].cons, 2, "both constraints in the box's solution")
    T.eq(rec.poleSideAfter, rec.poleSide, "the pole's side kept beside the box's")
    T.ok(find(game, "parked", "arrived"), "both passed, arrived: " .. trail(game))
  else
    T.ok(find(game, "parked", "obstacle"), "parked for the box: " .. trail(game))
    T.ok(game.car.y < 244, "stopped before the box: " .. game.car.y)
  end
end)

-- Exercise the guard with a real active evasion. Pin the car beside the
-- obstacle so steering cannot bring it back before the hold expires.
local function offRoadCase(addObstacle, lateral, immediate)
  local world = R.newWorld()
  addObstacle(world)
  local game = newGame({world = world, speed = 20})
  local pts = straight(500)
  start(game, "r1", pts, 500)
  local function step()
    cmd(game, string.format("fearless_vdrive.heartbeat(%q, %d)", "r1", game.frame))
    S.step(game)
  end
  while game.car.y <= 190 and game.t < 30 and not find(game, "stopping") do step() end
  local stt = vown(game).debugState()
  T.ok(game.car.y > 190 and stt and stt.ev and stt.ev.rec, "active evasion beside the obstacle: " .. trail(game))
  T.eq(find(game, "stopping"), nil, "no stop before the move")
  local x, y = lateral(game.car.x), game.car.y
  for frame = 1, immediate and 2 or 36 do
    FC.place(game.car, x, y, math.pi / 2, 20)
    if frame == 19 then
      T.eq(find(game, "stopping"), nil, "no stop after 0.3 s: " .. trail(game))
      T.ok(vown(game).debugState().offHold, "the excursion is counted")
      sendWindow(game, "r1", 2, pts, 500)
    end
    step()
    if find(game, "stopping") then break end
  end
  local m = find(game, "stopping", "off_road")
  T.ok(m and m.man == true, "the manoeuvre guard fired: " .. trail(game))
  return m
end

local function offRoadPole(world)
  R.addPole(world, {x = 0, y = 200, r = 0.15, z0 = 0, z1 = 1.5})
end

T.test("own evasion #9: 4.5 m beyond the limit stops immediately", function()
  local m = offRoadCase(offRoadPole, function() return HW + 2 + 4.5 end, true)
  T.eq(m.off_by, "far")
  T.eq(m.held, 0)
end)

T.test("own evasion #9: 0.1 m beyond the limit stops only after a hold on a newer window", function()
  local m = offRoadCase(offRoadPole, function() return HW + 2 + 0.1 end)
  T.eq(m.off_by, "held")
  T.eq(m.win0, 1)
  T.eq(m.win, 2)
  T.ok(m.held >= 0.5 and m.held <= 0.6, "held for " .. m.held)
end)

T.test("own evasion #9b: held 3 m further out while on the shoulder -> the off-road guard fires", function()
  local m = offRoadCase(function(w)
    R.addBox(w, {min = {x = -HW, y = 200, z = 0}, max = {x = HW, y = 201, z = 1}})
  end, function(x) return x + (x >= 0 and 3 or -3) end)
  T.eq(m.off_by, "held")
end)

-- #11: a second pole y2 m up the road, seen by the radar while or after the
-- first manoeuvre runs. 0.3.6 8.4 decision 4: it is decided as soon as it is
-- confirmed, with the first's constraint while that is active (the probe
-- log's cons = 1) or alone after its done (0.3.3: only after done, a stop
-- plan meanwhile). Passed when it fits, else stopped for. Never contact.
local function twoPolesCase(name, y2)
  local world = R.newWorld()
  R.addPole(world, {x = 0, y = 200, r = 0.15, z0 = 0, z1 = 1.5})
  R.addPole(world, {x = 0, y = y2, r = 0.15, z0 = 0, z1 = 1.5})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(600), 600)
  -- the driving path under the car: its lateral jump where the car is when
  -- the path changes, and the car's tracking error on it (no kink after
  -- the first's pass: its corridor holds while the path comes back)
  local lastPath, jump, latMax = nil, 0, 0
  local rec = evadeRun(game, "r1", world, 120, {onStep = function(g)
    local stt = vown(g).debugState()
    local path = stt and stt.path
    if not path then return end
    local car = g.car
    if lastPath and path ~= lastPath then
      local a, b = P.project(lastPath, car.x, car.y), P.project(path, car.x, car.y)
      jump = max(jump, abs(a.lat - b.lat))
    end
    lastPath = path
    local e = stt.plan and stt.plan.lat_err
    if e and g.t > 1 then latMax = max(latMax, abs(e)) end
  end})
  note(name, game, rec)
  if os.getenv("EVDEBUG") then print(string.format("  %s path jump %.3f, |lat| max %.3f", name, jump, latMax)) end
  T.ok(rec.minGap >= 0.3, "the corners keep >= 0.3 m from both poles: " .. rec.minGap)
  T.ok(jump < 0.3, "the driving path at the car jumps < 0.3 m between windows: " .. jump)
  T.ok(latMax < 0.8, "the car stays < 0.8 m from the driving path: " .. latMax)
  local ev = evades(game)
  T.eq(table.concat({ev[1].phase, ev[2].phase, ev[3].phase}, " "), "probe plan start", "the first: " .. trail(game))
  local first = ev[1].id
  local doneFirst, second, doneSecond, why
  for _, m in ipairs(ev) do
    if m.phase == "done" and m.id == first then doneFirst = true end
    if m.phase == "probe" and m.id ~= first then second = second or m end
    if m.phase == "done" and m.id ~= first then doneSecond = true end
    if m.phase == "reject" and m.id ~= first then why = m.reason end
  end
  T.ok(doneFirst, "the first done: " .. trail(game))
  T.ok(second, "the second decided: " .. trail(game))
  T.ok(second.cons == nil or second.cons == 1, "beside the first's constraint at most: " .. tostring(second.cons))
  if os.getenv("EVDEBUG") then
    print(string.format("  %s second decided at d=%.1f with %s active", name, second.d or -1, tostring(second.cons or 0)))
  end
  local passed = doneSecond == true
  if passed then
    T.ok(find(game, "parked", "arrived"), "both passed, arrived: " .. trail(game))
  else
    T.ok(find(game, "parked", "obstacle"), "stopped before the second: " .. trail(game))
  end
  return passed, why
end

T.test("own evasion #11: two poles 100 m apart -> both passed (the second fits beside the first's return)", function()
  -- The second is confirmed 73 m ahead while the car is still on the
  -- first's line, ~2 m right, at 30 m/s: a pass with the last resort's
  -- braking fits. (0.3.6 8.4 C2b: the run's tracking p95 took the return
  -- after the first as tracking error, 2.3 m, and that allowance made both
  -- sides "empty".)
  local passed, why = twoPolesCase("#11", 300)
  T.eq(passed, true, "the second passed: " .. tostring(why))
end)

T.test("own evasion #11b: two poles 150 m apart -> both passed", function()
  T.eq(twoPolesCase("#11b", 350), true, "both passed")
end)

-- 0.3.6 8.4 (c): two poles 100 m apart, on different sides of the road
-- (passed left, then right) or on the same side (passed left twice), a
-- ditch beside the road -> both passed without a stop, no contact, the
-- corners on the road at every step. The second is decided while the first's constraint is active
-- (decision 4: both in one solve, the probe log's cons = 1) or after its
-- done, as the radar confirms it.
-- The radar's reach beside the driving path to a 0.15 m pole's centre:
-- the car's half-width + fearless_vobstacle MARGIN (0.3) + the radius.
local RADAR_REACH = 0.925 + 0.3 + 0.15

local function twoSidesCase(name, x1, x2, flat)
  -- (a ditch beside the road, or a flat shoulder: the passes stay on the
  -- road either way when a road pass fits, decision 3)
  local world = R.newWorld({ground = not flat and ditchGround or nil})
  R.addPole(world, {x = x1, y = 200, r = 0.15, z0 = 0, z1 = 1.5})
  R.addPole(world, {x = x2, y = 300, r = 0.15, z0 = 0, z1 = 1.5})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(600), 600)
  local rec = evadeRun(game, "r1", world, 120, {onStep = function(g, rc)
    for _, q in ipairs(carQuad(g.car)) do rc.edge = max(rc.edge or 0, abs(q.x)) end
    -- the second pole off the driving path that passes the first, until
    -- the second is decided (the radar's reach beside the path: RADAR_REACH)
    if rc.second then return end
    local ev = evades(g)
    for _, m in ipairs(ev) do
      if m.phase == "probe" and m.id ~= ev[1].id then rc.second = true end
    end
    local stt = vown(g).debugState()
    if not rc.second and ev[3] and ev[3].phase == "start" and stt and stt.path and g.car.y < 295 then
      rc.lat2 = min(rc.lat2 or huge, abs(P.project(stt.path, x2, 300).lat))
    end
  end})
  note(name, game, rec)
  T.ok(find(game, "parked", "arrived"), "both passed, arrived: " .. trail(game))
  T.eq(find(game, "stopping"), nil, "no stop on the way: " .. trail(game))
  T.ok(rec.minSpeedEvading > 5, "no stop while passing: " .. rec.minSpeedEvading)
  T.ok(rec.minGap >= 0.3, "the corners keep >= 0.3 m from both poles: " .. rec.minGap)
  T.ok(rec.edge <= HW + CN.EDGE_TOL, "the corners on the road: " .. rec.edge)
  local done, second = {}, nil
  for _, m in ipairs(evades(game)) do
    if m.phase == "done" then done[#done + 1] = m end
    if m.phase == "probe" and m.d and m.d > 0 and m.id ~= evades(game)[1].id then second = second or m end
  end
  if os.getenv("EVDEBUG") then
    print(string.format("  %s second pole %.2f m off the driving path; decided %s", name, rec.lat2 or -1,
      second and string.format("at d=%.1f with %s active", second.d, tostring(second.cons or 0)) or "never"))
  end
  local pass1 = done[1].off > 0 and 1 or -1
  T.eq(pass1, x1 > 0 and -1 or 1, "the first passed away from its side")
  if rec.lat2 and rec.lat2 > RADAR_REACH then
    -- the line that passes the first already clears the second: the radar
    -- never sees it in the car's swept path (no decision needed)
    T.eq(#done, 1, "only the first decided: " .. trail(game))
    T.eq(second, nil, "the second never confirmed")
    return rec, nil
  end
  T.eq(#done, 2, "both done: " .. trail(game))
  T.ok(done[1].id ~= done[2].id, "two obstacles")
  local pass2 = done[2].off > 0 and 1 or -1
  T.eq(pass2, x2 > 0 and -1 or 1, "the second passed away from its side")
  return rec, second
end

T.test("own evasion (c): two poles 100 m apart on different sides -> both passed without a stop", function()
  twoSidesCase("(c) sides", 1.0, -1.0)
end)

-- (c2): the line that passes the first on the left (the least curvature
-- keeps it off-centre on a straight) already clears the second by more than
-- the radar's reach beside the path: never confirmed, nothing to decide.
T.test("own evasion (c2): two poles 100 m apart on the same side -> passed without a stop, no contact", function()
  twoSidesCase("(c) same", 1.0, 1.2)
end)

-- (c3): as (c) over a flat shoulder: a shoulder candidate never wins on pass
-- time over a road one (0.3.3, decision 3: the road is left only when no
-- road pass is acceptable), so the corners stay on the road.
T.test("own evasion (c3): two poles on different sides, a flat shoulder -> both passed on the road", function()
  twoSidesCase("(c) flat", 1.0, -1.0, true)
end)

-- #12: a second pole beside the passed one at the same s (the field case: the
-- tracker clusters by s only, so its hits joined the passed cluster's id).
T.test("own evasion #12: a second pole beside the passed one at the same s after the commit -> stops without contact", function()
  local world = R.newWorld()
  R.addPole(world, {x = 0, y = 200, r = 0.15, z0 = 0, z1 = 1.5})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500)
  local added
  local rec = evadeRun(game, "r1", world, 90, {onStep = function(g, rc)
    local ev = evades(g)
    if not added and ev[3] and ev[3].phase == "start" then
      added, rc.side = true, ev[3].off > 0 and 1 or -1
      R.addPole(world, {x = rc.side * 1.825, y = 200, r = 0.15, z0 = 0, z1 = 1.5})
    end
  end})
  note("#12", game, rec)
  T.ok(added, "committed: " .. trail(game))
  T.ok(rec.minGap > 0, "no contact with either pole: " .. rec.minGap)
  local ph = phases(game)
  T.ok(ph:find("^probe plan start stop") ~= nil or find(game, "parked", "obstacle") ~= nil,
    "a stop while evading: " .. trail(game))
  T.eq(find(game, "parked", "arrived"), nil, "did not drive through: " .. trail(game))
  T.ok(game.car.y < 200, "stopped before the poles: " .. game.car.y)
end)

-- #10b: evasion off -> the radar confirms the pole but casts no probe rays.
local function probeRaysRun(extra)
  local world = R.newWorld()
  R.addPole(world, {x = 0, y = 200, r = 0.15, z0 = 0, z1 = 1.5})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500, extra)
  local seen = {probeRays = 0, confirmed = 0}
  local function look()
    local ob = rawget(game.venv, "fearless_vobstacle")
    local stt = ob and ob.debugState()
    if stt and stt.stats then
      seen.probeRays = max(seen.probeRays, stt.stats.probeRays)
      seen.confirmed = max(seen.confirmed, stt.stats.confirmed)
    end
  end
  local rec = evadeRun(game, "r1", world, 90, {onStep = look})
  look()
  for _, m in ipairs(game.vmsgs) do
    if m.kind == "scan" then
      seen.confirmed = max(seen.confirmed, m.confirmed or 0)
      seen.probeRays = max(seen.probeRays, m.probe_rays_s or 0)
    end
  end
  return game, rec, seen
end

T.test("own evasion #10b: evasion = false -> the pole is confirmed but no probe rays are cast", function()
  local game, rec, seen = probeRaysRun("evasion = false")
  T.ok(find(game, "parked", "obstacle"), "parked for the pole: " .. trail(game))
  T.ok(seen.confirmed > 0, "the pole was confirmed")
  T.eq(seen.probeRays, 0, "no cell probe rays")
  T.ok(rec.minGap > 3, "stopped well before it: " .. rec.minGap)
  local _, _, on = probeRaysRun(nil)
  T.ok(on.probeRays > 0, "with evasion on the same pole is probed: " .. on.probeRays)
end)

-- 0.3.6 review finding 3: a window accepted while evading (consWindow) takes
-- the braking headroom its own path needs (evader retarget), as the
-- commitment does. Committed 124 m before the pole with aNeed 1.37, a window
-- sent 90 m before it that ends 20 m past it (the plan stops there) needs
-- about 5.4 m/s^2 from 33 m/s: with the old aNeed the profile braked at the
-- normal limit and its speed at the car fell at once to 28.9 m/s.
T.test("own evasion (r3): a shortened window accepted mid-pass -> its own braking headroom, the plan holds the speed",
  function()
    local SP = require("fearless/speed")
    local world = R.newWorld()
    R.addPole(world, {x = 0, y = 200, r = 0.15, z0 = 0, z1 = 1.5})
    local game = newGame({world = world, speed = 20})
    start(game, "r1", straight(500), 500)
    local sent, m = nil, nil
    evadeRun(game, "r1", world, 30, {onStep = function(g)
      local stt = vown(g).debugState()
      local rec = stt and stt.ev and stt.ev.rec
      if not rec then return end
      if not sent and not rec.rebuild and g.car.y >= 110 then
        local y0, y1 = math.floor(g.car.y / 5) * 5 - 20, 220
        local pts = {}
        for y = y0, y1, 5 do pts[#pts + 1] = {x = 0, y = y, z = 0, hw = HW} end
        sent = {aNeed = rec.aNeed, win = stt.win}
        sendWindow(g, "r1", 2, pts, y1 - y0)
      elseif sent and not m and stt.win ~= sent.win and not stt.profDirty then
        -- the window drives: the profile rebuilt on it
        local s = P.project(stt.path, g.car.x, g.car.y).s
        m = {aNeed = rec.aNeed, v = FC.speed(g.car), vPlan = SP.at(stt.path, stt.prof, s)}
      end
    end})
    T.ok(sent, "a window sent while evading")
    T.ok(m, "the shortened window drove while evading: " .. trail(game))
    T.ok(m.aNeed > sent.aNeed + 1, string.format("aNeed raised for the new path: %.2f -> %.2f", sent.aNeed, m.aNeed))
    T.ok(m.aNeed <= 0.8 * 0.95 * 9.81 + 1e-6, "never above the stopping capability: " .. m.aNeed)
    T.ok(m.vPlan >= m.v - 0.5, string.format("the plan holds the car's speed at the car: %.2f vs %.2f", m.vPlan, m.v))
  end)

-- 0.3.6 review finding 2: over a shoulder the profile's entry braking
-- (aNeed, e.g. a last resort's full stopping capability or an earlier road
-- pass's) brakes at most with the shoulder's grip, the same cap as the
-- evasion's checks (evadePopts stopMax): 0.8 * 0.95 * 0.55 * 9.81 = 4.10
-- m/s^2, not the road's 7.46.
T.test("own evasion (r2): over a shoulder the profile's aNeed braking stays within the shoulder's grip", function()
  local world = R.newWorld()
  R.addBox(world, {min = {x = -HW, y = 200, z = 0}, max = {x = HW, y = 201, z = 1}})
  local game = newGame({world = world, speed = 20})
  start(game, "r1", straight(500), 500)
  local stopA, shoulder = 0.8 * 0.95 * 9.81, 0.8 * 0.95 * 0.55 * 9.81
  local forced, worst, checked = nil, 0, 0
  evadeRun(game, "r1", world, 30, {onStep = function(g)
    local stt = vown(g).debugState()
    local rec = stt and stt.ev and stt.ev.rec
    if not (rec and rec.shoulder and not rec.pastS1) then return end
    if forced and not stt.profDirty and stt.prof ~= forced then
      local lo = 0
      for _, a in ipairs(stt.prof.a) do lo = min(lo, a) end
      worst, checked = max(worst, -lo), checked + 1
    end
    if rec.aNeed < stopA then
      rec.aNeed, stt.profDirty, forced = stopA, true, stt.prof
    end
  end})
  T.ok(checked > 0, "profiles rebuilt with the forced aNeed over the shoulder: " .. trail(game))
  T.ok(worst > 1, "the profile brakes (its end): " .. worst)
  T.ok(worst <= shoulder + 1e-6, string.format("at most the shoulder's grip %.2f: %.2f", shoulder, worst))
end)
