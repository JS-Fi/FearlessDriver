-- The own AI's gears on the fake car (docs/v0.3.5-grip-plan.md 3.9, 5
-- "Vaihteet"; task 6b): fearless_vgear through fearless_vown on the fake
-- car's engine and gearbox (FC.MANUAL6): 0 -> 50 m/s up the power curve
-- (faster than a fixed 0.9 maxRPM shift point), down before a bend, no shift
-- at the limit in a bend nor in the obstacle stop, no hunting, the launch
-- gear on sand, the arcade modes and the faults, the player's gearbox mode
-- restored, the shift's samples rejected and the speed loop's I held.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local FC = require("fake_car")
local R = require("fake_rays")

local env = E.newEnv()
local PR = env.require("fearless/profile")
local G = env.require("fearless/gear")

local abs, max, min, rad = math.abs, math.max, math.min, math.rad
local HW = 3.5

-- Route points every 5 m from (0, 0) heading north (as test_grip_drive).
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

local function newGame(car, spawnMode)
  local game = W.gameLikeGE({car = car or {}})
  if spawnMode then
    game.controller.setGearboxMode(spawnMode)
    S.steps(game, 2) -- electrics.gearboxMode follows in the controller phase
  end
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
local function vown(game) return rawget(game.venv, "fearless_vown") end
local function vgear(game) return rawget(game.venv, "fearless_vgear") end
local function mainMode(game) return game.venv.controller.mainController.gearboxMode end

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
    if m.kind ~= "learn" and m.kind ~= "learn_obs" and m.kind ~= "profile" and m.kind ~= "shift" then
      out[#out + 1] = tostring(m.kind) .. "(" .. tostring(m.reason or m.why) .. ")"
    end
  end
  return table.concat(out, " ")
end

local function shiftLog(game)
  local out = {}
  for _, m in ipairs(kinds(game, "shift")) do
    out[#out + 1] = string.format("%s->%s %s %.1f m/s %d rpm t %.2f%s", tostring(m.from), tostring(m.to), m.reason,
      m.v or -1, m.rpm or -1, m._t, m._lat and string.format(" lat %.2f", m._lat) or "")
  end
  return table.concat(out, ", ")
end

local function fresh() return PR.defaults("test|gear|0", {model = "test", config = "gear", hash = "0"}) end

local function start(game, pts, goal, profile, extra)
  cmd(game, string.format("fearless_vdrive.start(%q, {}, {driver = %q, cap = 1, path = %s, profile = %s%s})", "r1",
    "own", lit({seq = 1, pts = pts, goalDist = goal}), PR.literal(profile or fresh()), extra and ", " .. extra or ""))
end

local function parked(game) return find(game, "parked") ~= nil or find(game, "stopped") ~= nil end

-- Frames until parked (or maxS, or until(game) is true); each(game, st, plan, newShifts) every frame.
local function drive(game, maxS, each, untilFn)
  local t0 = game.t
  while not parked(game) and game.t - t0 < maxS and not (untilFn and untilFn(game)) do
    local n0 = #kinds(game, "shift")
    cmd(game, string.format("fearless_vdrive.heartbeat(%q, %d)", "r1", game.frame))
    S.step(game)
    local st = vown(game) and vown(game).debugState()
    local plan = vown(game) and vown(game).plan()
    if each and st then each(game, st, plan, #kinds(game, "shift") - n0) end
  end
end

-- No two shift decisions within 1 s (the hunting guard).
local function minGap(game)
  local gap, prev = math.huge, nil
  for _, m in ipairs(kinds(game, "shift")) do
    if prev then gap = min(gap, m._t - prev) end
    prev = m._t
  end
  return gap
end

local function lastLearnSkipShift(game)
  local s = 0
  for _, m in ipairs(kinds(game, "learn_skip")) do
    if type(m.secs) == "table" and type(m.secs.shift) == "number" then s = s + m.secs.shift end
  end
  return s
end

-- 0 -> 50 m/s -----------------------------------------------------------------------------

-- A straight from a standstill: the time to 50 m/s, the max rpm, the speed
-- loop's I over the shifts. fixed: no torque curve (0.9 maxRPM shift points).
local function sprint(fixed)
  local game = newGame({gearbox = FC.MANUAL6})
  if fixed then game.car.gb.engine.getTorqueData = nil end
  local pts, total = track({{len = 3000}})
  start(game, pts, total, nil, "obstacles = false")
  local r = {t50 = nil, iRise = 0, shiftFrames = 0, modes = {}}
  local wasShifting, iPrev, t0 = false, nil, nil
  drive(game, 90, function(g, st, plan)
    if plan and plan.mode == "drive" then
      t0 = t0 or g.t
      r.modes[mainMode(g)] = true
      local sh = vgear(g).shifting("r1")
      if wasShifting and sh and iPrev then
        r.shiftFrames = r.shiftFrames + 1
        r.iRise = max(r.iRise, st.long.I - iPrev)
      end
      wasShifting, iPrev = sh, st.long.I
      r.gmode = plan.gmode
      r.rpmPlan = r.rpmPlan or plan.rpm
      if not r.t50 and FC.speed(g.car) >= 50 then r.t50 = g.t - t0 end
    end
  end, function(g) return r.t50 ~= nil and g.t > (t0 or 0) + r.t50 + 2 end)
  return game, r
end

T.test("gear drive: 0 -> 50 m/s up the power curve, no over-rev, faster than a fixed 0.9 maxRPM, I held", function()
  local game, own = sprint(false)
  local gm = find(game, "gear_mode")
  T.ok(gm and gm.mode == "own" and gm.reason == "manual" and gm.type == "manualGearbox", "gear_mode own manual")
  T.ok(gm and gm.curve == true, "with the power curve")
  T.ok(own.modes.realistic and not own.modes.arcade, "realistic while driving")
  T.eq(own.gmode, "own", "plan.gmode")
  T.ok(type(own.rpmPlan) == "number", "plan.rpm")
  T.ok(own.t50, "reached 50 m/s: " .. trail(game))
  local ups = kinds(game, "shift")
  T.ok(#ups >= 4, "shifts up: " .. shiftLog(game))
  local G6 = FC.MANUAL6
  for _, m in ipairs(ups) do
    T.ok(m.reason == "up" and m.to == m.from + 1, "up one gear: " .. m.from .. "->" .. m.to .. " " .. m.reason
      .. "; " .. shiftLog(game))
    T.ok(m.rpm > 0.9 * G6.maxRPM and m.rpm <= 0.97 * G6.maxRPM + 50, "shift point past 0.9 maxRPM: " .. m.rpm)
  end
  T.eq(game.car.overRev or 0, 0, "no over-rev frames")
  T.ok((game.car.rpmMax or 0) <= G6.maxRPM, "max rpm " .. tostring(game.car.rpmMax))
  T.ok(minGap(game) >= 1, "no hunting: " .. minGap(game))
  T.ok(own.shiftFrames > 10, "shift frames seen: " .. own.shiftFrames)
  T.ok(own.iRise <= 1e-12, "the speed loop's I does not grow while shifting: " .. own.iRise)
  T.eq(find(game, "gear_fallback"), nil, "no fallback")
  local fgame, fixed = sprint(true)
  local fm = find(fgame, "gear_mode")
  T.ok(fm and fm.mode == "own" and fm.curve == false, "fixed: own without the curve")
  for _, m in ipairs(kinds(fgame, "shift")) do T.near(m.rpm, 0.9 * G6.maxRPM, 120, "fixed shift point " .. m.rpm) end
  T.ok(fixed.t50 and own.t50 <= fixed.t50, string.format("own %.2f s <= fixed %.2f s", own.t50 or -1, fixed.t50 or -1))
  io.write(string.format("gear drive 0->50 m/s: own %.2f s, fixed 0.9 maxRPM %.2f s; max rpm %.0f (fixed %.0f); shifts %s\n",
    own.t50 or -1, fixed.t50 or -1, game.car.rpmMax or -1, fgame.car.rpmMax or -1, shiftLog(game)))
end)

-- The synchro (fake_car's model of manualGearbox.lua:99-147, 233-242) ---------------------------

-- The lever releases seen in a sprint: {to, t, av, why} each.
local function holdsOf(game, maxS)
  local pts, total = track({{len = 3000}})
  start(game, pts, total, nil, "obstacles = false")
  local holds, last = {}, nil
  drive(game, maxS or 40, function(g)
    local vs = vgear(g).debugState()
    if vs and vs.lastHold and vs.lastHold ~= last then
      last = vs.lastHold
      holds[#holds + 1] = last
    end
  end)
  return holds
end

T.test("gear drive: a manual box shifts with the held lever, the synchro gets its time, no wear", function()
  local game = newGame({gearbox = FC.MANUAL6})
  local holds = holdsOf(game)
  local ups = kinds(game, "shift")
  T.ok(#ups >= 3, "shifts up: " .. shiftLog(game))
  T.eq(#holds, #ups, "one lever release per shift")
  for _, h in ipairs(holds) do
    T.eq(h.why, "go", "released by the synchro's time")
    T.ok(h.av > 100, "an upshift's AV difference at the limiter: " .. h.av)
    T.ok(h.t * G.SYNC_RATE >= h.av, string.format("held %.3f s for %.0f rad/s", h.t, h.av))
    T.ok(h.t <= h.av * G.SYNC_MARGIN / G.SYNC_RATE + 0.05, "no longer than needed (+ 3 frames): " .. h.t)
  end
  for _, m in ipairs(ups) do T.eq(m.sw, 0, "shift sw: the target's wear before") end
  T.eq(game.car.gb.grinds, 0, "no grinding")
  T.eq(#kinds(game, "synchro_wear"), 0, "no synchro_wear")
  T.eq(find(game, "gear_fallback"), nil, "no fallback")
  io.write(string.format("gear drive lever: %s\n", (function()
    local out = {}
    for _, h in ipairs(holds) do out[#out + 1] = string.format("->%d %.3f s %.0f rad/s", h.to, h.t, h.av) end
    return table.concat(out, ", ")
  end)()))
end)

T.test("gear drive: synchro_wear reports a grind (a synchro too slow for SYNC_MAX_S) and a wear change", function()
  local game = newGame({gearbox = FC.gearbox({syncRate = 100})})
  holdsOf(game, 20)
  local ev = kinds(game, "synchro_wear")
  T.ok(#ev >= 1 and #ev == game.car.gb.grinds, "one event per grind: " .. #ev .. " / " .. game.car.gb.grinds)
  local e = ev[1]
  T.ok(e and e.gear == 2 and e.wear > 0 and math.abs(e.delta - e.wear) < 1e-5, "2nd worn from 0")
  T.ok(e and e.shift and e.shift.from == 1 and e.shift.to == 2 and e.shift.n == 1, "the shift that caused it")
  T.ok(e and e.hold and e.hold.to == 2 and e.hold.why == "go" and e.hold.t >= G.SYNC_MAX_S - 1e-9,
    "the lever released at SYNC_MAX_S")
  T.near(e and e.wear or -1, game.car.gb.wear[2], 1e-5, "the device's synchroWear")
  local before = game.car.gb.wear[4]
  game.car.gb.wear[4] = before + 0.02
  S.step(game)
  S.step(game)
  local ev2 = kinds(game, "synchro_wear")
  local last = ev2[#ev2]
  T.ok(#ev2 == #ev + 1 and last.gear == 4 and math.abs(last.delta - 0.02) < 1e-5, "a change of the device's wear")
  T.eq(find(game, "gear_fallback"), nil, "no fallback (the box still shifts)")
end)

T.test("gear drive: a manual box without synchro data shifts on the lever's fallback hold", function()
  local game = newGame({gearbox = FC.gearbox({synchro = false})})
  holdsOf(game, 20)
  T.ok(#kinds(game, "shift") >= 2, "shifted: " .. shiftLog(game))
  T.eq(#kinds(game, "synchro_wear"), 0, "no synchro_wear without synchroWear")
  for _, m in ipairs(kinds(game, "shift")) do T.eq(m.sw, nil, "no sw") end
  T.eq(find(game, "gear_fallback"), nil, "no fallback")
end)

T.test("gear drive: a lever shift cut off by the run's start leaves a stale target: the first own shift is direct", function()
  local game = newGame({gearbox = FC.MANUAL6})
  local car, main = game.car, game.venv.controller.mainController
  car.gear = 1
  main.shiftUpOnDown() -- the player's 1->2, the lever held: the game's newDesiredGearIndex = 2
  S.steps(game, 3)
  T.ok(car.gb.shifting and car.gb.target == 2, "the player's shift under way")
  local pts, total = track({{len = 3000}})
  start(game, pts, total, nil, "obstacles = false")
  local gears, firstTo = {}, nil
  drive(game, 20, function(g)
    local ev = kinds(g, "shift")
    if #ev >= 2 then return end
    firstTo = ev[1] and ev[1].to
    if car.gear ~= 0 and gears[#gears] ~= car.gear then gears[#gears + 1] = car.gear end
  end)
  T.eq(firstTo, 2, "the first own shift 1->2: " .. shiftLog(game))
  T.eq(table.concat(gears, ","), "1,2", "engaged 2, never 3 from the stale target")
  T.eq(find(game, "gear_fallback"), nil, "no fallback")
  T.ok(#kinds(game, "shift") >= 3, "the lever shifts after it: " .. shiftLog(game))
  T.ok(game.car.gb.grinds <= 1, "at most the direct first shift ground (two frames' sync)")
end)

T.test("gear drive: a rolling start marks the lever stale: a player's press isShifting did not show yet, the first own shift is direct", function()
  local game = newGame({gearbox = FC.MANUAL6, speed = 15, gear = 5})
  local car = game.car
  S.steps(game, 2) -- rolling: electrics wheelspeed from the physics
  -- the player's 5->4 pressed in the frame before the run: the game's newDesiredGearIndex = 4, isShifting still false
  car.gb.target = 4
  local GS = game.venv.package.loaded["fearless/gear"]
  local step0, injected = GS.step, false
  GS.step = function(s, obs)
    local c, why = step0(s, obs)
    if not injected and obs.gear == 5 and not obs.shifting then
      injected = true
      return {gear = 2, reason = "test"}, why
    end
    return c, why
  end
  local pts, total = track({{len = 3000}})
  start(game, pts, total, nil, "obstacles = false")
  local gears, direct = {}, nil
  drive(game, 6, function()
    if direct == nil and car.gb.shifting then direct = car.gb.direct end
    if car.gear ~= 0 and gears[#gears] ~= car.gear then gears[#gears + 1] = car.gear end
  end)
  GS.step = step0
  T.ok(injected, "the 5->2 decision")
  T.eq(gears[1] == 5 and gears[2], 2, "5 then 2, not 1 from the stale target: " .. table.concat(gears, ","))
  T.eq(direct, true, "the first own shift direct")
  T.eq(find(game, "gear_fallback"), nil, "no fallback")
end)

T.test("gear drive: a standing start keeps the lever for the run's first shift", function()
  local game = newGame({gearbox = FC.MANUAL6})
  local car = game.car
  car.gear = 1
  local pts, total = track({{len = 3000}})
  start(game, pts, total, nil, "obstacles = false")
  local direct = nil
  drive(game, 20, function()
    if direct == nil and car.gb.shifting then direct = car.gb.direct end
  end, function() return direct ~= nil end)
  T.eq(direct, false, "the first upshift on the lever: " .. shiftLog(game))
end)

T.test("gear drive: gearboxSafety stops a stacked lever downshift short: that gear ends the command, no fallback", function()
  local game = newGame({gearbox = FC.MANUAL6})
  -- one 4->2 decision at 40 m/s, where 2nd over-revs (its top ~31 m/s) and 3rd does not: the
  -- second press is refused, as the game's gearboxSafety does when the speed rose after GEAR's guard
  local GS = game.venv.package.loaded["fearless/gear"]
  local step0, injected = GS.step, false
  GS.step = function(s, obs)
    local c, why = step0(s, obs)
    if not injected and obs.gear == 4 and obs.v > 39.6 and obs.v < 41 and not obs.shifting then
      injected = true
      return {gear = 2, reason = "test"}, why
    end
    return c, why
  end
  local pts, total = track({{len = 3000}})
  start(game, pts, total, nil, "obstacles = false")
  local gb, stacked, got, freed = game.car.gb, nil, nil, false
  drive(game, 40, function(g)
    local ev = kinds(g, "shift")
    if not stacked then
      local e = ev[#ev]
      if e and math.abs(e.to - e.from) >= 2 then stacked = {e = e, n = #ev, at = e.from + (e.to > e.from and 1 or -1)} end
      return
    end
    if not got and not gb.shifting and game.car.gear ~= stacked.e.from then got = game.car.gear end
    local vs = vgear(g).debugState()
    if got and vs and vs.cmd == nil and vs.goal == nil then freed = true end
  end)
  GS.step = step0
  T.ok(stacked and stacked.e.from == 4 and stacked.e.to == 2, "the 4->2 decision: " .. shiftLog(game))
  T.ok(gb.refused >= 1, "gearboxSafety refused its stacked presses")
  T.eq(got, stacked and stacked.at, "the box engaged the first press's gear")
  T.ok(freed, "the command and its goal ended there")
  local nxt = stacked and kinds(game, "shift")[stacked.n + 1]
  T.ok(nxt and nxt.from == stacked.at, "the next decision from that gear: " .. shiftLog(game))
  T.eq(find(game, "gear_fallback"), nil, "no fallback (not stuck)")
end)

T.test("gear drive: the shift's samples are rejected by learn (skip reason shift)", function()
  local game = newGame({gearbox = FC.MANUAL6})
  local pts, total = track({{len = 800}})
  start(game, pts, total, nil, "obstacles = false")
  drive(game, 90)
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.ok(#kinds(game, "shift") >= 2, "shifted")
  local secs = lastLearnSkipShift(game)
  T.ok(secs > 0, "learn_skip shift seconds: " .. secs)
end)

-- A bend -------------------------------------------------------------------------------------

-- Shifts with lateral use over LAT_MAX (other than the over-rev guard), and
-- down-up pairs (opposite directions) within 2 s. m._lat is the lateral use
-- of the frame that decided the shift: the "shift" message reaches GE (and
-- game.vmsgs) in the next frame (sim.step runs the GE queue taken before the
-- vehicle frame).
local function latShiftsOf(shifts)
  local out = {}
  for _, m in ipairs(shifts) do
    if (m._lat or 0) > G.LAT_MAX and m.reason ~= "overrev" then out[#out + 1] = m end
  end
  return out
end

local function flipPairs(shifts)
  local n = 0
  for i = 2, #shifts do
    local a, b = shifts[i - 1], shifts[i]
    if (a.to - a.from) * (b.to - b.from) < 0 and b._t - a._t < 2 then n = n + 1 end
  end
  return n
end

-- The ideal gear at speed v: the most power, at most UP_CAP * maxRPM.
local function idealGear(s, v)
  local best, bestP = nil, -1
  for c = 1, #s.ratios do
    local rpm = v * s.ratios[c] * (s.k or 0)
    local p = G.power(s, rpm) or 0
    if rpm <= G.UP_CAP * s.maxRPM and p > bestP then best, bestP = c, p end
  end
  return best
end

T.test("gear drive: braking for a bend shifts down before it, none over LAT_MAX in the bend, no over-rev", function()
  local game = newGame({gearbox = FC.MANUAL6})
  local pts, total = track({{len = 800}, {r = 60, deg = 90, right = true}, {len = 500}})
  start(game, pts, total, nil, "obstacles = false")
  local atLimit, entryGear, entryBusy, corner, vMin, s = 0, nil, nil, 0, math.huge, nil
  local inBend, exitRpm, prevLat, overT = false, nil, nil, 0
  drive(game, 120, function(g, _, _, newShifts)
    local vs = vgear(g).debugState()
    local o = vs and vs.obs
    if not o then return end
    s = vs.s
    local lat = o.lat or 0
    if newShifts > 0 then
      local m = kinds(g, "shift")[#kinds(g, "shift")]
      m._lat = prevLat
      if m.reason == "corner" then corner = corner + 1 end
    end
    prevLat = o.lat
    if lat > 0.8 then atLimit = atLimit + 1 end
    -- the bend: LAT_MAX exceeded for 0.2 s on end (0.4.19: the turn-in's
    -- transient peaks at 0.47-0.50 at 34 m/s, where 3rd is the ideal; a run
    -- 0.03 m/s apart crossed 0.5 there for a frame or two)
    overT = lat > G.LAT_MAX and overT + (g.frameDt and g.frameDt(g) or W.FRAME_DT) or 0
    if overT >= 0.2 then
      inBend, vMin = true, min(vMin, o.v or vMin)
      if not entryGear then entryGear, entryBusy = vs.gear, vgear(g).shifting("r1") end
    elseif inBend and not exitRpm then
      exitRpm = vs.rpm
    end
  end)
  local shifts = kinds(game, "shift")
  local ideal = s and vMin < math.huge and idealGear(s, vMin)
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.ok(corner >= 1, "shifted down for the bend: " .. shiftLog(game))
  T.ok(atLimit > 10, "frames at the limit in the bend: " .. atLimit)
  T.eq(#latShiftsOf(shifts), 0, "no shift over LAT_MAX lateral use: " .. shiftLog(game))
  T.eq(flipPairs(shifts), 0, "no down-up pair within 2 s: " .. shiftLog(game))
  T.eq(entryBusy, false, "the shift is done before the bend (gear " .. tostring(entryGear) .. ")")
  T.ok(entryGear and ideal and entryGear <= ideal + 1,
    "into the bend at most one gear over the ideal: " .. tostring(entryGear) .. " (ideal " .. tostring(ideal) .. ")")
  T.ok((game.car.rpmMax or 0) <= FC.MANUAL6.maxRPM, "max rpm " .. tostring(game.car.rpmMax))
  T.eq(game.car.overRev or 0, 0, "no over-rev frames")
  T.ok(minGap(game) >= 1, "no hunting: " .. minGap(game))
  io.write(string.format("gear drive bend R 60: into it in %s (ideal %s at %.1f m/s), exit rpm %.0f, max rpm %.0f; shifts %s\n",
    tostring(entryGear), tostring(ideal), vMin, exitRpm or -1, game.car.rpmMax or -1, shiftLog(game)))
end)

T.test("gear drive: a winding route in the manual car: no off-road, no over-rev, no fallback", function()
  local game = newGame({gearbox = FC.MANUAL6})
  local pts, total = track({{len = 700}, {r = 60, deg = 90, right = true}, {len = 500}, {r = 60, deg = 90, right = true},
    {len = 900}, {r = 60, deg = 90}, {len = 300}, {r = 120, deg = 60}, {len = 200}, {r = 40, deg = 90, right = true},
    {len = 400}})
  start(game, pts, total, nil, "obstacles = false")
  local prevLat = nil
  drive(game, 240, function(g, _, _, newShifts)
    local vs = vgear(g).debugState()
    if newShifts > 0 and vs and vs.obs then kinds(g, "shift")[#kinds(g, "shift")]._lat = prevLat end
    prevLat = vs and vs.obs and vs.obs.lat
  end)
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  T.eq(find(game, "stopping"), nil, "no stop (lost control / off road)")
  T.eq(game.car.overRev or 0, 0, "no over-rev frames")
  T.ok((game.car.rpmMax or 0) <= FC.MANUAL6.maxRPM, "max rpm " .. tostring(game.car.rpmMax))
  T.eq(find(game, "gear_fallback"), nil, "no fallback")
  T.ok(minGap(game) >= 1, "no hunting: " .. minGap(game))
  T.eq(#latShiftsOf(kinds(game, "shift")), 0, "no shift over LAT_MAX lateral use: " .. shiftLog(game))
  T.eq(game.car.gb.grinds, 0, "no synchro grinding (the lever, downshifts of several gears too)")
  io.write(string.format("gear drive winding: %d shifts, max rpm %.0f; shifts %s\n", #kinds(game, "shift"),
    game.car.rpmMax or -1, shiftLog(game)))
end)

-- The obstacle stop ----------------------------------------------------------------------------

local function frontY(car) return car.y + car.p.wheelbase * (1 - car.p.frontWeight) + FC.OVERHANG end

T.test("gear drive: no shift while braking for the radar's obstacle", function()
  local world = R.newWorld()
  local BOX = 700
  R.addBox(world, {min = {x = -HW - 4, y = BOX, z = 0}, max = {x = HW + 4, y = BOX + 1, z = 1}})
  local game = newGame({gearbox = FC.MANUAL6, world = world})
  local pts = track({{len = 1200}})
  start(game, pts, 1200, nil, "evasion = false")
  local emergencyFrames, bad, gap = 0, 0, math.huge
  drive(game, 120, function(g, _, _, newShifts)
    gap = min(gap, BOX - frontY(g.car))
    local vs = vgear(g).debugState()
    local o = vs and vs.obs
    if o and o.emergency then
      emergencyFrames = emergencyFrames + 1
      bad = bad + newShifts
    end
  end)
  T.ok(find(game, "parked", "obstacle"), "parked for the obstacle: " .. trail(game))
  T.ok(emergencyFrames > 20, "frames of the obstacle stop: " .. emergencyFrames)
  T.eq(bad, 0, "no shift in the obstacle stop: " .. shiftLog(game))
  T.ok(gap > 0, "no contact: " .. gap)
  T.eq(game.car.overRev or 0, 0, "no over-rev frames")
end)

-- Launches on sand ---------------------------------------------------------------------------------

local function sandLaunch(profile)
  local game = newGame({gearbox = FC.MANUAL6, surfaceAt = function() return FC.DIRT end})
  local pts, total = track({{len = 300}})
  start(game, pts, total, profile, "obstacles = false")
  drive(game, 90)
  local sum = find(game, "gear_summary")
  return game, sum and sum.launches and sum.launches[1], sum
end

T.test("gear drive: on sand the launch is in 2nd and spins less than in 1st; the lesson goes to the profile", function()
  local game2, l2, sum2 = sandLaunch(nil)
  T.ok(find(game2, "parked", "arrived"), "arrived (2nd): " .. trail(game2))
  T.ok(find(game2, "shift", "launch"), "a launch shift: " .. shiftLog(game2))
  T.ok(l2 and l2.g == 2 and l2.surf == "DIRT", "launched in 2nd on DIRT: " .. lit(l2))
  T.ok(sum2 and type(sum2.launch) == "table" and sum2.launch.DIRT, "the lesson in profile.gear: " .. lit(sum2 and sum2.launch))
  local p1 = fresh()
  p1.gear = {launch = {DIRT = {g = 1, n = 1}}}
  local game1, l1, sum1 = sandLaunch(p1)
  T.ok(find(game1, "parked", "arrived"), "arrived (1st): " .. trail(game1))
  T.ok(l1 and l1.g == 1, "launched in 1st: " .. lit(l1))
  T.ok(l1 and l2 and l2.share < l1.share, string.format("TCS share 2nd %s < 1st %s", tostring(l2 and l2.share),
    tostring(l1 and l1.share)))
  if l1 and l1.share > 0.5 then
    T.ok(sum1.launch and sum1.launch.DIRT and sum1.launch.DIRT.g == 2, "a spinning 1st moves the launch up: "
      .. lit(sum1.launch))
  end
  io.write(string.format("gear drive sand launch: TCS share 1st %.2f (next %s), 2nd %.2f (next %s)\n",
    l1 and l1.share or -1, tostring(l1 and l1.next), l2 and l2.share or -1, tostring(l2 and l2.next)))
end)

T.test("gear drive: a frozen profile learns no launch gear", function()
  local game = newGame({gearbox = FC.MANUAL6, surfaceAt = function() return FC.DIRT end})
  local pts, total = track({{len = 300}})
  local bs = rawget(game.venv, "beamstate")
  bs.damage = 0
  start(game, pts, total, nil, "obstacles = false")
  drive(game, 90, function() bs.damage = 1500 end)
  T.ok(find(game, "profile_frozen"), "frozen: " .. trail(game))
  local sum = find(game, "gear_summary")
  T.ok(sum and sum.launches and #sum.launches >= 1, "a launch: " .. lit(sum))
  T.ok(sum and not (sum.launch and sum.launch.DIRT), "nothing learnt: " .. lit(sum and sum.launch))
end)

-- q125 A: a weak car cannot start up an 8 % dirt slope in the loose surface's 2nd gear.
local function hillLaunch(profile)
  local weak = FC.gearbox({torque = {{0, 140}, {7000, 140}}})
  local game = newGame({gearbox = weak, surfaceAt = function() return FC.DIRT end})
  local pts, total = track({{len = 300}})
  for _, p in ipairs(pts) do p.z = 0.08 * p.y end
  game.car.world.ground = function(_, y) return 0.08 * y end
  start(game, pts, total, profile, "obstacles = false")
  local movedAt
  local rolled = 0
  drive(game, 12, function(g)
    local u = FC.body(g.car)
    rolled = math.max(rolled, -u)
    if not movedAt and u > 0.3 then movedAt = g.t end
  end, function() return movedAt ~= nil end)
  game.rolled = rolled
  return game, movedAt
end

T.test("gear drive: a start up a dirt slope that does not move the car drops to 1st within 2 s and learns it", function()
  local game, movedAt = hillLaunch(nil)
  local sum = find(game, "gear_summary")
  local shifts = kinds(game, "shift")
  local back = nil
  for _, m in ipairs(shifts) do if m.to == 1 and m.reason == "launch" and m.from == 2 then back = m end end
  T.ok(back, "a launch shift 2 -> 1: " .. shiftLog(game))
  T.ok(back and back._t < 4, "within 2 s of the 2nd: " .. tostring(back and back._t))
  T.ok(movedAt and movedAt < 8, "the car moved off at " .. tostring(movedAt))
  local prof = fresh()
  prof.gear = {launch = {DIRT = {g = 1, n = 1}}}
  local game1, moved1 = hillLaunch(prof)
  T.ok(moved1 and moved1 < 5, "a learnt 1st starts at once: " .. tostring(moved1))
  io.write(string.format("hill: moved at %s s (learnt 1st %s); shifts %s; launch %s\n", tostring(movedAt), tostring(moved1),
    shiftLog(game), lit(sum and sum.launch)))
end)

-- Arcade modes and faults -------------------------------------------------------------------------

for _, case in ipairs({
  {name = "a car with neither a gearbox nor a motor", gb = {type = "electric", motor = false}, reason = "no_gearbox"},
  -- spawned in arcade: the fake stalls a realistic car in gear at a standstill without the clutch
  {name = "a manual without the auto clutch", gb = FC.gearbox({autoClutch = false}), reason = "no_autoclutch",
    spawn = "arcade"},
}) do
  T.test("gear drive: " .. case.name .. " -> arcade with gear_mode " .. case.reason, function()
    local game = newGame({gearbox = case.gb}, case.spawn or "realistic")
    local pts, total = track({{len = 300}})
    start(game, pts, total, nil, "obstacles = false")
    local modes = {}
    drive(game, 60, function(g, _, plan) if plan and plan.mode == "drive" then modes[mainMode(g)] = true end end)
    local gm = find(game, "gear_mode")
    T.ok(gm and gm.mode == "arcade" and gm.reason == case.reason, "gear_mode: " .. lit(gm))
    T.ok(modes.arcade and not modes.realistic, "arcade while driving")
    T.eq(#kinds(game, "shift"), 0, "no own shift")
    T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  end)
end

-- Auto mode: an automatic, DCT or CVT in the realistic mode, the game's automatic shifts -------------

for _, case in ipairs({
  {name = "a DCT in P", type = "dctGearbox", sel = "P", reason = "dct", spawn = "arcade"},
  {name = "a CVT in N", type = "cvtGearbox", sel = "N", reason = "cvt", spawn = "realistic"},
  {name = "an automatic in R", type = "automaticGearbox", sel = "R", reason = "automatic", spawn = "arcade"},
}) do
  T.test("gear drive: " .. case.name .. " -> auto: realistic in D, the game shifts, " .. case.sel
    .. " and the player's mode back", function()
    local game = newGame({gearbox = FC.gearbox({type = case.type, selector = case.sel})}, case.spawn)
    local gb = game.car.gb
    local pts, total = track({{len = 400}})
    start(game, pts, total, nil, "obstacles = false")
    local modes, sels, top = {}, {}, 0
    drive(game, 60, function(g, _, plan)
      if plan and plan.mode == "drive" then
        modes[mainMode(g)] = true
        sels[gb.sel] = true
        top = max(top, g.car.gear)
        T.ok(plan.gmode == "auto" or plan.gmode == nil, "plan gmode " .. tostring(plan.gmode))
      end
    end)
    local gm = find(game, "gear_mode")
    T.ok(gm and gm.mode == "auto" and gm.reason == case.reason and gm.type == case.type, "gear_mode: " .. lit(gm))
    T.ok(gm and gm.selector == case.sel and gm.selector_set == "D", "selector found and set: " .. lit(gm))
    T.deepEq(gb.selects, {2, case.sel == "P" and 1 or (case.sel == "N" and 0 or -1)}, "D at the start, "
      .. case.sel .. " at the end: " .. lit(gb.selects))
    T.ok(modes.realistic and not modes.arcade, "realistic while driving")
    T.ok(sels.D and not sels[case.sel], "D while driving: " .. lit(sels))
    T.eq(#kinds(game, "shift"), 0, "no own shift")
    T.ok(top >= 2, "the game shifted up: top gear " .. top)
    T.eq(find(game, "gear_fallback"), nil, "no fallback")
    T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
    local sum = find(game, "gear_summary")
    T.ok(sum and sum.mode == "auto" and sum.selector == case.sel and sum.selector_set == "D", "summary: " .. lit(sum))
    S.steps(game, 5)
    cmd(game, string.format("fearless_vdrive.release(%q, %q)", "r1", "test"))
    S.steps(game, 5)
    T.eq(gb.sel, case.sel, "the selector back")
    T.eq(mainMode(game), case.spawn, "the player's mode back")
    T.eq(vgear(game).debugSelector(), nil, "nothing left to restore")
  end)
end

-- An electric car (no gearbox device, an electricMotor device; the customer's
-- 28.11. EV run): auto, not arcade: the realistic mode in D, P back at the end.
for _, spawn in ipairs({"arcade", "realistic"}) do
  T.test("gear drive: an electric car in P (spawned " .. spawn .. ") -> auto: realistic in D, P and the player's mode "
    .. "back", function()
    local game = newGame({gearbox = {type = "electric", selector = "P"}}, spawn)
    local ev = game.car.ev
    T.eq(game.car.gear, 0, "P: no drive")
    local pts, total = track({{len = 400}})
    start(game, pts, total, nil, "obstacles = false")
    local modes, sels = {}, {}
    drive(game, 60, function(g, _, plan)
      if plan and plan.mode == "drive" then
        modes[mainMode(g)] = true
        sels[ev.sel] = true
        T.ok(plan.gmode == "auto" or plan.gmode == nil, "plan gmode " .. tostring(plan.gmode))
      end
    end)
    local gm = find(game, "gear_mode")
    T.ok(gm and gm.mode == "auto" and gm.reason == "electric" and gm.type == "none", "gear_mode: " .. lit(gm))
    -- (spawned arcade: BeamNG's arcade logic already dropped the P to N at the standstill, PE fix 3)
    local sel0 = spawn == "arcade" and "N" or "P"
    T.ok(gm and gm.selector == sel0 and gm.selector_set == "D", "selector found and set: " .. lit(gm))
    T.ok(modes.realistic and not modes.arcade, "realistic while driving: " .. lit(modes))
    T.ok(sels.D and not sels.P and not sels.N and not sels.R, "D while driving: " .. lit(sels))
    T.eq(#kinds(game, "shift"), 0, "no own shift")
    T.eq(find(game, "gear_fallback"), nil, "no fallback")
    T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
    S.steps(game, 5)
    cmd(game, string.format("fearless_vdrive.release(%q, %q)", "r1", "test"))
    S.steps(game, 5)
    if spawn == "arcade" then
      -- (PE fix 3: not restored in arcade, which picks the direction itself)
      T.deepEq(ev.selects, {2}, "D at the start, no restore in arcade: " .. lit(ev.selects))
    else
      T.deepEq(ev.selects, {2, 1}, "D at the start, P at the end: " .. lit(ev.selects))
      T.eq(ev.sel, "P", "the selector back")
    end
    T.eq(mainMode(game), spawn, "the player's mode back")
    T.eq(vgear(game).debugSelector(), nil, "nothing left to restore")
  end)
end

T.test("gear drive: an automatic in S -> auto, S kept, not changed, not restored", function()
  local game = newGame({gearbox = FC.gearbox({type = "automaticGearbox", selector = "S"})}, "realistic")
  local gb = game.car.gb
  local pts, total = track({{len = 400}})
  start(game, pts, total, nil, "obstacles = false")
  local sels = {}
  drive(game, 60, function(g, _, plan) if plan and plan.mode == "drive" then sels[gb.sel] = true end end)
  local gm = find(game, "gear_mode")
  T.ok(gm and gm.mode == "auto" and gm.selector == "S1" and gm.selector_set == nil, "gear_mode: " .. lit(gm))
  T.ok(sels.S and not sels.D, "S while driving: " .. lit(sels))
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  cmd(game, string.format("fearless_vdrive.release(%q, %q)", "r1", "test"))
  S.steps(game, 5)
  T.eq(#gb.selects, 0, "no selector call: " .. lit(gb.selects))
  T.eq(gb.sel, "S", "still S")
  T.eq(mainMode(game), "realistic", "the player's mode")
end)

T.test("gear drive: an auto selector that cannot be set -> gear_fallback no_select, arcade, arrives", function()
  local game = newGame({gearbox = FC.gearbox({type = "dctGearbox", selector = "P", selectFail = true})}, "realistic")
  local pts, total = track({{len = 300}})
  start(game, pts, total, nil, "obstacles = false")
  local modes = {}
  drive(game, 60, function(g, _, plan) if plan and plan.mode == "drive" then modes[mainMode(g)] = true end end)
  local fb = find(game, "gear_fallback")
  T.ok(fb and fb.reason == "no_select", "gear_fallback no_select: " .. trail(game))
  T.ok(modes.arcade and not modes.realistic, "arcade while driving")
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  local sum = find(game, "gear_summary")
  T.ok(sum and sum.mode == "arcade" and sum.fallback == "no_select" and sum.reason == "dct", "summary: " .. lit(sum))
  cmd(game, string.format("fearless_vdrive.release(%q, %q)", "r1", "test"))
  S.steps(game, 5)
  T.eq(mainMode(game), "realistic", "the player's mode back")
end)

T.test("gear drive: an auto box that engages no forward gear -> gear_fallback no_drive, arcade, arrives", function()
  local game = newGame({gearbox = FC.gearbox({type = "dctGearbox", selector = "P", stuck = true})}, "realistic")
  local pts, total = track({{len = 300}})
  start(game, pts, total, nil, "obstacles = false")
  local modeAfter = nil
  drive(game, 60, function(g) if find(g, "gear_fallback") then modeAfter = modeAfter or mainMode(g) end end)
  local fb = find(game, "gear_fallback")
  T.ok(fb and fb.reason == "no_drive", "gear_fallback no_drive: " .. trail(game))
  T.eq(modeAfter, "arcade", "arcade after the fallback")
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
end)

T.test("gear drive: the game AI's path keeps arcade with a DCT (no auto mode)", function()
  local game = newGame({gearbox = FC.gearbox({type = "dctGearbox", selector = "P"})}, "realistic")
  cmd(game, string.format('fearless_vdrive.start(%q, {"a", "b"}, {aggression = 0.4})', "r1"))
  S.steps(game, 10)
  T.ok(find(game, "started"), "started: " .. trail(game))
  T.eq(mainMode(game), "arcade", "arcade")
  T.eq(find(game, "gear_mode"), nil, "no gear_mode")
  T.eq(#game.car.gb.selects, 0, "no selector call")
end)

T.test("gear drive: a stuck gearbox -> gear_fallback stuck, arcade, the run arrives", function()
  local game = newGame({gearbox = FC.gearbox({stuck = true})})
  local pts, total = track({{len = 600}})
  start(game, pts, total, nil, "obstacles = false")
  local modeAfter = nil
  drive(game, 90, function(g) if find(g, "gear_fallback") then modeAfter = modeAfter or mainMode(g) end end)
  local fb = find(game, "gear_fallback")
  T.ok(fb and fb.reason == "stuck", "gear_fallback stuck: " .. trail(game))
  T.eq(modeAfter, "arcade", "arcade after the fallback")
  T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
  local sum = find(game, "gear_summary")
  T.ok(sum and sum.mode == "arcade" and sum.fallback == "stuck", "summary: " .. lit(sum))
end)

T.test("gear drive: a stalled engine -> gear_fallback stall, the run goes on", function()
  local game = newGame({gearbox = FC.gearbox({stall = 6})})
  local pts, total = track({{len = 2000}})
  start(game, pts, total, nil, "obstacles = false")
  drive(game, 12)
  local fb = find(game, "gear_fallback")
  T.ok(fb and fb.reason == "stall", "gear_fallback stall: " .. trail(game))
  T.eq(mainMode(game), "arcade", "arcade after the fallback")
  T.ok(not parked(game) and find(game, "stopping") == nil, "the run goes on: " .. trail(game))
  T.eq(#kinds(game, "error"), 0, "no error")
end)

-- The player's gearbox mode -----------------------------------------------------------------------

for _, spawn in ipairs({"arcade", "realistic"}) do
  T.test("gear drive: the player's " .. spawn .. " mode comes back after an own-gear run", function()
    local game = newGame({gearbox = FC.MANUAL6}, spawn)
    local pts, total = track({{len = 300}})
    start(game, pts, total, nil, "obstacles = false")
    local during = {}
    drive(game, 60, function(g, _, plan) if plan and plan.mode == "drive" then during[mainMode(g)] = true end end)
    T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
    T.ok(during.realistic and not during.arcade, "realistic while driving")
    S.steps(game, 5)
    cmd(game, string.format("fearless_vdrive.release(%q, %q)", "r1", "test"))
    S.steps(game, 5)
    T.eq(mainMode(game), spawn, "restored")
    T.eq(game.gearboxCalls[#game.gearboxCalls].mode, spawn, "the last gearbox call")
  end)
end

-- Following a car: a calm gear (the shift map, 0.4.3 task D) -------------------------------------

local FT = require("fake_traffic")
local H = require("ge_drive")

-- The own car at v0 behind a scripted car 45 m ahead whose speed is
-- speedFn(t) (t from the start of the run); maxS of following. Returns the
-- game, the shift messages with their time from the start, and the
-- per-frame samples {t, v, gear, rpm}.
local function followLead(v0, speedFn, maxS)
  -- 2nd at 25 m/s as in the play test (5570 rpm), 1st at 10 m/s
  local game = H.newGame({noPass = true, segments = {{len = 4000}}, car = {gearbox = FC.MANUAL6, speed = v0, gear = v0 > 15 and 2 or 1}})
  local t0 = nil
  local function lead(t) return speedFn(t - (t0 or t)) end
  FT.install(game, {{id = 310, path = {{1.75, 45 + 2.25, 0}, {1.75, 5000, 0}}, speed = lead, len = 4.5, wid = 1.9}})
  H.startOwn(game)
  t0 = game.t
  local frames = {}
  while game.t - t0 < maxS do
    H.step(game)
    local vals = game.venv.electrics.values
    frames[#frames + 1] = {t = game.t - t0, v = FC.speed(game.car), gear = vals.gearIndex, rpm = vals.rpm}
  end
  local shifts = {}
  for _, m in ipairs(game.msgs) do
    if m.kind == "shift" then shifts[#shifts + 1] = m end
  end
  return game, shifts, frames, t0
end

local function shiftText(shifts)
  local out = {}
  for _, m in ipairs(shifts) do
    out[#out + 1] = string.format("%s->%s %s %.1f m/s %d rpm", tostring(m.from), tostring(m.to), m.reason, m.v or -1,
      m.rpm or -1)
  end
  return table.concat(out, ", ")
end

T.test("gear drive: following a car at a steady 25 m/s settles in a calm gear (rpm <= 0.55 maxRPM), few shifts", function()
  local game, shifts, frames = followLead(25, function() return 25 end, 40)
  T.eq(H.geState(game), "driving", "the run goes on: " .. H.trail(game))
  local G6 = FC.MANUAL6
  local late, gearHi, rpmHi = 0, 0, 0
  for _, f in ipairs(frames) do
    if f.t >= 20 then
      gearHi, rpmHi = max(gearHi, f.gear or 0), max(rpmHi, f.rpm or 0)
    end
  end
  local last = frames[#frames]
  -- shifts over the last 20 s (steady following); their messages carry no time, count by the gear trace
  local prev = nil
  for _, f in ipairs(frames) do
    if f.t >= 20 and prev and f.gear ~= prev then late = late + 1 end
    prev = f.gear
  end
  T.ok(last.gear >= 4 or last.rpm <= 0.55 * G6.maxRPM, string.format("a calm gear: %d at %.0f rpm", last.gear, last.rpm))
  T.ok(rpmHi <= 0.55 * G6.maxRPM, string.format("rpm at most 0.55 maxRPM over the last 20 s: %.0f", rpmHi))
  T.ok(late <= 3, "at most 3 gear changes in 20 s of steady following: " .. late)
  T.ok(#shifts <= 6, "few shifts in all: " .. shiftText(shifts))
  T.eq(game.car.overRev or 0, 0, "no over-rev frames")
  io.write(string.format("gear drive following 25 m/s: gear %d at %.0f rpm (%.2f m/s), rpm max %.0f over 20..40 s, "
    .. "%d changes there; shifts %s\n", last.gear, last.rpm, last.v, rpmHi, late, shiftText(shifts)))
end)

T.test("gear drive: behind a car accelerating gently (1 m/s^2) from 10 to 25 m/s the upshifts come early", function()
  local function lead(t) return t < 5 and 10 or min(25, 10 + (t - 5)) end
  local game, shifts, frames = followLead(10, lead, 35)
  T.eq(H.geState(game), "driving", "the run goes on: " .. H.trail(game))
  local ups, rpms = 0, {}
  for _, m in ipairs(shifts) do
    if m.to > m.from then
      ups = ups + 1
      rpms[#rpms + 1] = string.format("%d", m.rpm)
      -- (q117: 0.85, not 0.8: the car closes up to its 0.5 s gap first, 1->2 at 5714 rpm)
      T.ok(m.rpm < 0.85 * FC.MANUAL6.maxRPM, string.format("%d->%d well under the power point: %d rpm (%s)", m.from, m.to,
        m.rpm, m.reason))
    end
  end
  local last = frames[#frames]
  T.ok(ups >= 1, "shifted up: " .. shiftText(shifts))
  T.ok(last.gear >= 4, string.format("a calm gear at 25 m/s: %d at %.0f rpm", last.gear, last.rpm))
  T.eq(game.car.overRev or 0, 0, "no over-rev frames")
  io.write(string.format("gear drive gentle 10 -> 25 m/s: upshift rpm %s; at the end gear %d %.0f rpm %.2f m/s; shifts %s\n",
    table.concat(rpms, " "), last.gear, last.rpm, last.v, shiftText(shifts)))
end)

-- PE fix 3 (Codex): an electric car's run ends standing on a 5 % slope. With
-- the player's mode arcade the selector is not restored to P (BeamNG's
-- arcade logic dropped it to N at once with no brake on that frame): the
-- arcade's auto brake holds the car from the first frame; realistic: P back
-- and it holds.
for _, spawn in ipairs({"arcade", "realistic"}) do
  T.test("gear drive: an electric car's run ends on a 5 % slope (the player's mode " .. spawn .. "): braked every "
    .. "frame after the release, no roll for 2 s, the player's mode back", function()
    local game = newGame({gearbox = {type = "electric", selector = "P"}}, spawn)
    local ev, car = game.car.ev, game.car
    local pts, total = track({{len = 400}})
    start(game, pts, total, nil, "obstacles = false")
    drive(game, 60)
    T.ok(find(game, "parked", "arrived"), "arrived: " .. trail(game))
    S.steps(game, 5)
    local y0 = car.y
    car.world.ground = function(_, y) return 0.05 * (y - y0) end
    S.steps(game, 2)
    cmd(game, string.format("fearless_vdrive.release(%q, %q)", "r1", "test"))
    local vals, t0, unbraked, maxV = car.electrics.values, game.t, 0, 0
    while game.t - t0 < 2 do
      S.step(game)
      if (vals.brake or 0) <= 0 and (vals.parkingbrake or 0) <= 0 then unbraked = unbraked + 1 end
      maxV = math.max(maxV, FC.speed(car))
    end
    T.eq(unbraked, 0, "braked on every frame after the release")
    T.ok(maxV < 0.05, string.format("no roll: v max %.3f m/s", maxV))
    T.eq(mainMode(game), spawn, "the player's mode back")
    T.eq(vgear(game).debugSelector(), nil, "nothing left to restore")
    if spawn == "realistic" then
      T.deepEq(ev.selects, {2, 1}, "D at the start, P at the end: " .. lit(ev.selects))
      T.eq(ev.sel, "P", "P stays")
    else
      T.deepEq(ev.selects, {2}, "D at the start, no P restore in arcade: " .. lit(ev.selects))
      T.ok(ev.sel ~= "P", "the arcade's own selector: " .. tostring(ev.sel))
    end
  end)
end
