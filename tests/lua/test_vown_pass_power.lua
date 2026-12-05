-- The car's power in the pass (docs/briefs/v0.4.3-traffic.md Part 3, 0.4.3
-- 5f): fearless_main with the real vehicle side on a strong and a weak fake
-- car (fake_car accelMax / powerAccel), a 6.6 m two-way road with known
-- lanes, a slow lead ahead. The car starts from a standstill, so its run
-- learns the full-throttle envelope (fearless/power) before it reaches the
-- lead; the pass's wish profile then plans with it. Reported: the envelope,
-- the wish profile's acceleration, the pass's start time, tPass, dPass and
-- sight need (the same file runs on the code before 5f for the comparison:
-- the power checks are skipped there).
local T = require("testlib")
local FT = require("fake_traffic")
local FC = require("fake_car")
local H = require("ge_drive")
local vown, newGame, step, events, startOwn = H.vown, H.newGame, H.step, H.events, H.startOwn

local cos, sin, sqrt = math.cos, math.sin, math.sqrt

local OWN_HL, OWN_HW, OWN_OFF = 2.3, 0.925, -0.14
local function ownBox(game)
  local c = game.car
  return {x = c.x + cos(c.th) * OWN_OFF, y = c.y + sin(c.th) * OWN_OFF, yaw = c.th, hl = OWN_HL, hw = OWN_HW}
end

local function laneTrack(g)
  local names = g.names
  for i = 1, #names - 1 do
    local a, b = names[i], names[i + 1]
    local edge = {drivability = 1, oneWay = false, lanes = "-+", inNode = a, outNode = b}
    g.mapNodes[a].links[b], g.mapNodes[b].links[a] = edge, edge
  end
end

local function routeLine(game, reversed)
  local out = {}
  for i = 1, #game.names do
    local p = game.mapNodes[game.names[reversed and #game.names + 1 - i or i]].pos
    out[#out + 1] = {p.x, p.y, p.z}
  end
  return out
end

local function length(line)
  local s = 0
  for i = 2, #line do s = s + sqrt((line[i][1] - line[i - 1][1]) ^ 2 + (line[i][2] - line[i - 1][2]) ^ 2) end
  return s
end

local function passes(game, from, phase)
  local out = {}
  for _, e in ipairs(events(game, "pass", from)) do
    if phase == nil or e.rec.phase == phase then out[#out + 1] = e.rec end
  end
  return out
end

-- The cars (fake_car options): the default car is 5 m/s^2 / 130 m^2/s^3.
local STRONG = {accelMax = 8, powerAccel = 300}
local WEAK = {accelMax = 2.5, powerAccel = 45}

-- One run: car (fake_car options), the lead at 15 m/s 200 m ahead in the own
-- lane (hw 3.3, its lane centre 1.65), oncoming = s of a car at 20 m/s from
-- the far end (nil: none). Returns r.
-- seed = {{v, a}, ...}: envelope samples given at the first frame (as if
-- learned: a strong car that follows the grip estimate's plan with a part
-- pedal never shows its full throttle, see the report).
-- opts: second = s0 of a second lead (15 m/s, the own lane; the pass after the
-- first one, on what the first one learned), none = no traffic at all (the
-- gentle cruise: 40 s), tMax (s, default 90), leadV / leadS (the lead's speed, 15, and s0, 200), surface (a fake
-- ground id for the whole road, default asphalt).
local function run(car, oncoming, seed, opts)
  opts = opts or {}
  local spec = {speed = 0}
  for k, v in pairs(car) do spec[k] = v end
  local game = newGame({segments = {{len = 4000}}, car = spec,
    surfaceAt = opts.surface and function() return opts.surface end, setup = function(g)
    laneTrack(g)
    for _, n in pairs(g.mapNodes) do n.radius = 3.3 end
  end})
  local line, back = routeLine(game), routeLine(game, true)
  local Lb = length(back)
  local cars = {{id = 601, path = line, s0 = opts.leadS or 200, speed = opts.leadV or 15, offset = 1.65, len = 4.5,
    wid = 1.9}}
  if opts.none then cars = {} end
  if opts.second then
    cars[#cars + 1] = {id = 603, path = line, s0 = opts.second, speed = 15, offset = 1.65, len = 4.5, wid = 1.9}
  end
  if oncoming then
    cars[#cars + 1] = {id = 602, path = back, s0 = Lb - oncoming, speed = 20, offset = 1.65, len = 4.5, wid = 1.9}
  end
  local F = FT.install(game, cars)
  local r = {game = game, ev0 = #game.events + 1}
  startOwn(game)
  r.t0 = game.t
  local vh
  local tOf = {}
  local nPass = opts.second and 2 or 1
  r.powOut, r.powIn, r.accelCalls, r.raceOut, r.raceIn = 0, 0, 0, 0, 0
  while game.t < r.t0 + (opts.tMax or (opts.none and 40 or 90)) do
    step(game)
    tOf[game.frame] = game.t
    if not vh then
      vh = vown(game).debugVeh()
      -- every call of the pass's acceleration (the run without a pass: none)
      local pa = vh.passAccel
      if pa then vh.passAccel = function(...) r.accelCalls = r.accelCalls + 1 return pa(...) end end
      -- (opts.noFull: the pedal as before 0.4.7 pass-047 5, the comparison)
      if opts.noFull and vh.passFull then vh.passFull = function() return false end end
    end
    local st = vown(game).debugState()
    -- the driving profile built with the pass's acceleration (g.power) only
    -- while an overtake is live (a frame's lag at its end: the rebuild)
    if st and st.profG and st.profG.power then
      if st.pass and not st.pass.done then r.powIn = r.powIn + 1 else r.powOut = r.powOut + 1 end
    end
    -- (0.4.8 N3) and with the racing share (g.race) the same
    if st and st.profG and st.profG.race then
      if st.pass and not st.pass.done then r.raceIn = r.raceIn + 1 else r.raceOut = r.raceOut + 1 end
    end
    if seed and st and vh.PW and not r.seeded then
      r.seeded = true
      st.power = st.power or vh.PW.new()
      for _, x in ipairs(seed) do for _ = 1, vh.PW.N_MIN do vh.PW.add(st.power, x[1], x[2]) end end
    end
    if #FT.touching(F, ownBox(game)) > 0 and not r.hit then r.hit = game.t end
    if st and st.pass and not r.p0 then
      r.p0 = game.t - r.t0
      -- the learned envelope and the wish profile's acceleration at the start
      if vh.PW and st.power then
        r.bins = vh.PW.bins(st.power)
        r.a20 = vh.passAccel(20, 4.2)
        r.a35 = vh.passAccel(35, 4.2)
      end
    end
    if st and st.pass and st.pass.done and not r.p1 then r.p1 = game.t - r.t0 end
    -- (0.4.7 pass-047 5, 1) the pedal request (before the TCS cut) while the pass is live
    if st and st.pass and not st.pass.done and st.lastReq then
      r.thrMax = math.max(r.thrMax or 0, st.lastReq)
      if st.lastReq >= 0.999 then r.fullN = (r.fullN or 0) + 1 end
      r.vPass = math.max(r.vPass or 0, sqrt(game.car.vx ^ 2 + game.car.vy ^ 2))
    end
    -- the time from the start until the own rear is passGap (5 m) past the first lead's front (the real tPass)
    if r.p0 and not r.tOut then
      local lb, ob = FT.boxes(F)[601], ownBox(game)
      if lb then
        local cx, sy = cos(lb.yaw), sin(lb.yaw)
        if (ob.x - lb.x) * cx + (ob.y - lb.y) * sy - ob.hl - lb.hl >= 5 then r.tOut = game.t - r.t0 - r.p0 end
      end
    end
    if #passes(game, r.ev0, "done") >= nPass and game.t > r.t0 + (r.p1 or 0) + 3 then break end
  end
  if vh and vh.PW then
    local st = vown(game).debugState()
    r.binsEnd = st and st.power and vh.PW.bins(st.power) or nil
  end
  r.starts, r.dones = passes(game, r.ev0, "start"), passes(game, r.ev0, "done")
  -- the first time the lead was worth passing (any pass record but "lead" / "gain")
  for _, e in ipairs(events(game, "pass", r.ev0)) do
    if e.rec.why ~= "lead" and e.rec.why ~= "gain" and e.rec.why ~= "busy" then
      r.want = (tOf[e.frame] or r.t0) - r.t0
      break
    end
  end
  r.start = passes(game, r.ev0, "start")[1]
  return r
end

local function binStr(bs)
  local out = {}
  for _, b in ipairs(bs or {}) do out[#out + 1] = string.format("%.1f:%.2f(%d)", b.v, b.a, b.n) end
  return #out > 0 and table.concat(out, " ") or "none"
end

local function report(r, label)
  local s = r.start or {}
  local d = r.dones and r.dones[1] or {}
  io.write(string.format("vown pass power %s: worth %.2f s, start %.2f s, done %.2f s, tPass %s driven %s dPass %s "
    .. "need %s; envelope %s; pass accel at 20 %s, 35 %s m/s; after the run %s\n", label, r.want or -1, r.p0 or -1,
    r.p1 or -1, tostring(s.tPass), tostring(d.t), tostring(s.dPass), tostring(s.need), binStr(r.bins),
    tostring(r.a20), tostring(r.a35), binStr(r.binsEnd)))
  for i = 2, #(r.starts or {}) do
    local si, di = r.starts[i], r.dones and r.dones[i] or {}
    io.write(string.format("vown pass power %s: pass %d tPass %s driven %s dPass %s need %s\n", label, i,
      tostring(si.tPass), tostring(di.t), tostring(si.dPass), tostring(si.need)))
  end
end

local function common(r, label)
  T.eq(r.hit, nil, label .. ": no contact")
  T.ok(r.powOut <= 2, label .. ": the pass's acceleration off the live pass: " .. r.powOut .. " frames")
  T.ok(r.p0 ~= nil, label .. ": the pass started")
  T.ok(r.p1 ~= nil, label .. ": the pass done")
end

T.test("vown pass power: a strong car from a standstill -> passed (its part pedal learns nothing)", function()
  local r = run(STRONG)
  report(r, "strong, empty road")
  common(r, "strong")
  -- (it follows the grip estimate's plan with a part pedal: no full-throttle
  -- span, nothing learned, the pass as before)
  if r.bins then T.ok(r.a20 >= 4.2, "never below the grip estimate at 20 m/s: " .. tostring(r.a20)) end
end)

T.test("vown pass power: a weak car's pass plans what the car really does", function()
  local r = run(WEAK)
  report(r, "weak, empty road")
  common(r, "weak")
  if r.bins then
    T.ok(#r.bins >= 2, "envelope bins learned: " .. #r.bins)
    T.ok(r.a20 < 2.6, "the pass plans the weak car's acceleration at 20 m/s: " .. tostring(r.a20))
  end
end)

-- The strong car's envelope as the 27.11. etkk showed it (7.6 m/s^2 at
-- 10-20 m/s, 5.2 at 25-30, 3.7 at 35-40), given: the pass plans on it.
local SEED = {{2.5, 6}, {7.5, 7}, {12.5, 7.6}, {17.5, 7.5}, {22.5, 5.5}, {27.5, 5.2}, {32.5, 4.0}, {37.5, 3.7}}
T.test("vown pass power: a strong car with its envelope given -> the pass plans on it (report)", function()
  for _, on in ipairs({false, 1000}) do
    local r = run(STRONG, on or nil, SEED)
    report(r, "strong seeded" .. (on and (", oncoming " .. on .. " m") or ", empty road"))
    T.eq(r.hit, nil, "no contact")
    T.ok(r.p0 ~= nil, "the pass started")
    if r.bins then T.ok(r.a20 > 4.2, "more than the grip estimate at 20 m/s: " .. tostring(r.a20)) end
  end
end)

for _, on in ipairs({1000, 1400}) do
  T.test("vown pass power: an oncoming car " .. on .. " m ahead, strong and weak -> no contact (report)", function()
    for _, cs in ipairs({{STRONG, "strong"}, {WEAK, "weak"}}) do
      local r = run(cs[1], on)
      report(r, cs[2] .. ", oncoming " .. on .. " m")
      T.eq(r.hit, nil, cs[2] .. ": no contact")
    end
  end)
end

-- (0.4.7 pass-047 5, 1) Full throttle out: a pass on a free road presses the
-- full pedal from the commitment until the return begins (round 4: the plan's
-- acceleration on the pedal scale ACCEL_FULL peaked the throttle at ~0.55),
-- the car is out (its rear passGap past the lead's front) sooner than with
-- the pedal as before (opts.noFull), no contact.
local SLICK = {accelMax = 8, powerAccel = 300, frictionCoefScale = 0.6}
local SLICK_D = {frictionCoefScale = 0.6}
-- (low grip, frictionCoefScale 0.6: the grip estimate's plan under the pedal
-- scale ACCEL_FULL, the part pedal of round 4; the seeded strong car's plan
-- already asked the full pedal: no change, no contact)
for _, cs in ipairs({{SLICK, "strong low-grip", nil, true}, {SLICK_D, "default low-grip", nil, true},
    {STRONG, "strong", SEED}}) do
  T.test("vown pass power: full throttle out, " .. cs[2] .. " car on a free road -> out sooner", function()
    local r, r0 = run(cs[1], nil, cs[3]), run(cs[1], nil, cs[3], {noFull = true})
    report(r, cs[2] .. ", full throttle out")
    common(r, cs[2])
    local s = r.start or {}
    io.write(string.format("vown pass power %s full: pedal max %s (before %s), full frames %s, planned tPass %s, "
      .. "out after %s s (before %s), done after %s (before %s)\n", cs[2], tostring(r.thrMax), tostring(r0.thrMax),
      tostring(r.fullN), tostring(s.tPass), tostring(r.tOut), tostring(r0.tOut),
      tostring(r.dones[1] and r.dones[1].t), tostring(r0.dones[1] and r0.dones[1].t)))
    T.ok((r.thrMax or 0) >= 0.999, cs[2] .. ": the full pedal out: " .. tostring(r.thrMax))
    T.ok((r.fullN or 0) >= 30, cs[2] .. ": full pedal frames: " .. tostring(r.fullN))
    io.write(string.format("vown pass power %s full: envelope after %s (before %s), top speed in the pass %.1f (before %.1f)\n", cs[2],
      binStr(r.binsEnd), binStr(r0.binsEnd), r.vPass or -1, r0.vPass or -1))
    if cs[4] then
      T.ok(r.tOut and r0.tOut and r.tOut < r0.tOut - 0.5,
        cs[2] .. ": out sooner: " .. tostring(r.tOut) .. " vs " .. tostring(r0.tOut))
      T.ok(r.tOut and s.tPass and r.tOut < s.tPass, cs[2] .. ": ahead of its plan: " .. tostring(r.tOut))
      T.ok(#(r.binsEnd or {}) > #(r0.binsEnd or {}), cs[2] .. ": the full pedal teaches the envelope")
    end
  end)
end

-- (0.4.8 fix B, F5) The 29.11. 23:14 follow: the envelope held only the launch's bin (2.5 m/s, 3.59 m/s^2),
-- a lead at 20 m/s on a free straight two-way road, nothing oncoming. The pass's wish profile read the launch's
-- constant power (0.45 m/s^2 at 20 m/s): "gain" (vWish ~ vL + 0.9) and "horizon:tpass" for ~30 s where the
-- customer passed at once. Now the pass starts soon after the catch-up, no "gain" / "tpass" skip once close.
T.test("vown pass power: only the launch's bin learned, a 20 m/s lead on a free road -> passed", function()
  local r = run({speed = 20}, nil, {{2.5, 3.59}}, {leadV = 20, leadS = 45, tMax = 60})
  report(r, "launch bin only, lead 20 m/s")
  local bad = 0
  for _, e in ipairs(events(r.game, "pass", r.ev0)) do
    local x = e.rec
    if x.phase == "skip" and (x.why == "gain" or (x.why == "horizon" and x.sub == "tpass"))
      and (x.gap or 1e9) < 60 then bad = bad + 1 end
  end
  T.eq(bad, 0, "no gain / tpass skip within 60 m of the lead")
  T.ok(r.p0 and r.p0 < 8, "the pass started soon: " .. tostring(r.p0))
  T.ok(r.a20 == nil or r.a20 >= 4, "the pass's acceleration at 20 m/s: " .. tostring(r.a20))
  common(r, "launch bin")
end)

-- (0.4.8 fix D, M3, Codex) A weak car whose envelope holds only a 5-10 m/s bin at 1.1 m/s^2 (under
-- POWER_TRACTION_A: the engine's power, not a launch's traction), behind the 15 m/s lead with a car oncoming from
-- 700 m (a tight pass): fix B read it unknown beyond its bin, the plan took today's 4.2 m/s^2 at 20 m/s, started,
-- backed out ("back") and started again. Its constant power now: one start, no back-out, no contact.
T.test("vown pass power: a weak car's low bin (1.1 at 7.5 m/s), a tight pass -> no back-out and retry", function()
  local r = run({accelMax = 2.5, powerAccel = 20, speed = 7.5}, 700, {{7.5, 1.1}})
  report(r, "weak low bin, oncoming 700")
  local backs = 0
  for _, e in ipairs(events(r.game, "pass", r.ev0)) do
    if e.rec.phase == "back" or e.rec.phase == "abort" then backs = backs + 1 end
  end
  T.eq(backs, 0, "no back-out / abort")
  T.eq(#r.starts, 1, "one start")
  T.ok(r.a20 and r.a20 < 1, "the pass's acceleration at 20 m/s from the low bin's power: " .. tostring(r.a20))
  common(r, "weak low bin")
end)

T.test("vown pass power: no traffic -> the driving profile never takes the pass's acceleration", function()
  local r = run(STRONG, nil, nil, {none = true})
  T.eq(r.hit, nil, "no contact")
  T.eq(r.p0, nil, "no pass")
  T.eq(r.accelCalls, 0, "VEH.passAccel never called")
  T.eq(r.powIn + r.powOut, 0, "no driving profile with g.power")
end)

-- Two leads with the etkk envelope given (the real car fills it from ordinary
-- driving, n 13-35 per bin at 5-30 m/s; the fake strong car's part pedal and
-- TCS-cut launch do not): both passes plan and drive on it, the drive's
-- pedal scaled to it (VEH.passPedal), the bins only move by samples.
T.test("vown pass power: a strong car with its envelope given passes two leads on it (report)", function()
  local r = run(STRONG, nil, SEED, {second = 520, tMax = 130})
  report(r, "strong seeded, two leads")
  common(r, "strong seeded, two leads")
  T.ok(r.powIn > 0, "the live pass drove with the pass's acceleration")
  T.eq(#r.dones, 2, "both passes done")
  T.ok(#(r.binsEnd or {}) >= #SEED, "the envelope kept: " .. binStr(r.binsEnd))
  T.ok(r.a20 > 4.2, "more than the grip estimate at 20 m/s: " .. tostring(r.a20))
end)

-- 0.4.7 pass-047 6 (Codex m2): one "none" round (ps.none, the log's flag) no longer blocks full throttle for the
-- rest of the pass: passFull reads the current choice (passStep's ps.choice, else the lock's).
T.test("vown pass power: full throttle follows the current choice, not an earlier none round", function()
  local game = newGame({segments = {{len = 4000}}, car = {speed = 0}, setup = function(g)
    laneTrack(g)
    for _, n in pairs(g.mapNodes) do n.radius = 3.3 end
  end})
  local line = routeLine(game)
  FT.install(game, {{id = 601, path = line, s0 = 200, speed = 15, offset = 1.65, len = 4.5, wid = 1.9}})
  startOwn(game)
  local t0, got = game.t, nil
  while game.t < t0 + 90 and got == nil do
    step(game)
    local st, vh = vown(game).debugState(), vown(game).debugVeh()
    local ps = st and st.pass
    if ps and not ps.done then
      local pr = {s = -1e6}
      local saved = {ps.none, ps.choice, ps.lock}
      ps.none, ps.choice, ps.lock = true, "a", nil
      local afterNone = vh.passFull(pr, 0, 0, "none", 1, 0)
      ps.choice = "none"
      local inNone = vh.passFull(pr, 0, 0, "none", 1, 0)
      ps.choice, ps.lock = nil, {choice = "b"}
      local inB = vh.passFull(pr, 0, 0, "none", 1, 0)
      ps.none, ps.choice, ps.lock = saved[1], saved[2], saved[3]
      got = {afterNone, inNone, inB}
    end
  end
  T.ok(got ~= nil, "a pass started")
  T.eq(got[1], true, "advance back after a none round: full throttle")
  T.eq(got[2], false, "the current choice none: no full throttle")
  T.eq(got[3], false, "the lock b: no full throttle")
end)

-- (0.4.8 N3) Gravel (the fake GRAVEL, mu 0.55, a loose class: no style prior): the pass's wish profile and the
-- driving profile while the pass is live take the learned estimate in full (dirLimit's g.race), never off it;
-- a 15 m/s lead on the free gravel road is passed without contact.
T.test("vown pass power N3: gravel, a 15 m/s lead -> passed, the racing share only while the pass is live", function()
  local r = run({}, nil, nil, {surface = FC.GRAVEL, tMax = 120})
  report(r, "gravel")
  common(r, "gravel")
  T.ok(r.raceIn > 0, "the racing share while live: " .. r.raceIn .. " frames")
  T.ok(r.raceOut <= 2, "never off the live pass: " .. r.raceOut .. " frames")
end)

-- (0.4.8 N3 fix) A profile built with the racing share (g.race) compares the live limits in the same mode: on
-- mixed dirt + asphalt at 35 m/s (no lateral prior there) the ordinary minimum is dirt's 0.399 mu g either way,
-- while the racing limit is asphalt's learned 0.7 * k; a small fall of the asphalt estimate (k 0.80 -> 0.78,
-- -2.5 %) moves the racing limit and rebuilds, the ordinary profile does not. (0.4.8 N5: asphalt's racing share
-- is the learned k in full over the RACE_PAVED 0.7 floor, so k 0.74 -> 0.72 / 0.78 keeps the asphalt under
-- dirt's racing 0.8 and limiting; at 0.80 -> 0.84 dirt's 0.8 now limits.)
T.test("vown pass power N3 fix: limitsMoved compares the racing limits of a racing profile", function()
  local game = newGame({segments = {{len = 400}}, car = {speed = 0}})
  startOwn(game)
  step(game)
  local function prof(est)
    local bins = {}
    for i = 1, 5 do bins[i] = {1, est, 0, 1, 0, 0} end
    return {surfaces = {ASPHALT = {lat = bins}}}
  end
  local function ctx(est, race)
    return {profile = prof(est), surfs = {"ASPHALT", "DIRT_DUSTY"}, main = "ASPHALT", mu = 1, cap = 1, stop = 8,
      prior = 0.6, race = race}
  end
  local M = vown(game)
  T.ok(M.debugLimitsMoved, "the debug hook")
  T.eq(M.debugLimitsMoved(ctx(0.74), ctx(0.74, true), 35), false, "racing profile, the same estimate: no rebuild")
  local moved, why = M.debugLimitsMoved(ctx(0.72), ctx(0.74, true), 35)
  T.eq(moved, true, "racing profile, asphalt 0.74 -> 0.72: rebuild")
  T.eq(why, "drop", "a drop")
  T.eq(M.debugLimitsMoved(ctx(0.72), ctx(0.74), 35), false, "ordinary profile: dirt limits, no rebuild")
  local up = M.debugLimitsMoved(ctx(0.78), ctx(0.74, true), 35)
  T.eq(up, true, "racing profile, asphalt 0.74 -> 0.78: rebuild")
  -- (N5) over dirt's racing 0.8 the asphalt no longer limits the racing minimum: no rebuild
  T.eq(M.debugLimitsMoved(ctx(0.84), ctx(0.82, true), 35), false, "racing profile, asphalt over dirt's 0.8: dirt limits")
end)
