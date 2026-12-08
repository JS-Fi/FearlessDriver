-- Tests for the fake car's engine and gearbox (fake_car.lua, opts.gearbox)
-- and the pure gear choice fearless/gear (docs/v0.3.5-grip-plan.md 3.9, 5
-- "Vaihteet"; task 6a).
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local FC = require("fake_car")

local env = E.newEnv()
local GEAR = env.require("fearless/gear")
local PR = env.require("fearless/profile")

local G6 = FC.MANUAL6

-- rpm per m/s per unit ratio of the fake car (wheelRadius 0.33, finalDrive 3.5).
local K = 3.5 / 0.33 * 30 / math.pi

local function newCar(opts, mode)
  local game = W.gameLikeGE({car = opts or {}})
  game.controller.setGearboxMode(mode or "realistic")
  return game
end

-- A stub extension writing `cmd` (table or function(game) -> table) in its
-- updateGFX with FILTER_AI, like the own driver.
local function drive(game, cmd, afterWrite)
  local M = {updateGFX = function()
    local c = type(cmd) == "function" and cmd(game) or cmd
    for k, v in pairs(c) do game.venv.input.event(k, v, "FILTER_AI", nil, nil, nil, "fearless") end
    if afterWrite then afterWrite(game, c) end
  end}
  rawset(game.venv, "testDriver", M)
  local loaded = E.loadedNames(game.venv)
  loaded[#loaded + 1] = "testDriver"
end

local FULL = {throttle = 1, brake = 0, steering = 0, parkingbrake = 0}
local COAST = {throttle = 0, brake = 0, steering = 0, parkingbrake = 0}

local function forward(game) return (FC.body(game.car)) end
local function vals(game) return game.venv.electrics.values end
local function main(game) return game.venv.controller.mainController end
local function seconds(game, s)
  local t1 = game.t + s
  S.runUntil(game, function(g) return g.t >= t1 - 1e-9 end, 100000)
end

-- A gearbox car moving at `speed` in gear `g`.
local function moving(gearbox, speed, g, mode)
  local game = newCar({gearbox = gearbox, speed = speed}, mode)
  game.car.gear = g
  return game
end

-- Fake car: default car and APIs ------------------------------------------------

T.test("fake gearbox: without the option the car has no engine, gearbox nor their APIs", function()
  local game = newCar({}, "arcade")
  T.ok(game.car.gb == nil, "no gearbox state")
  T.ok(rawget(game.venv, "powertrain") == nil and rawget(game.venv, "settings") == nil, "no powertrain, settings")
  T.ok(main(game).shiftToGearIndex == nil, "no shiftToGearIndex")
  drive(game, FULL)
  seconds(game, 3)
  T.eq(vals(game).rpm, 800, "rpm untouched")
  T.ok(vals(game).isShifting == nil and vals(game).maxrpm == nil, "no gearbox electrics")
  T.eq(game.car.gear, 1, "direction gear")
end)

T.test("fake gearbox: an electric car drives exactly as the default car, without a gearbox device", function()
  local a, b = newCar({}, "arcade"), newCar({gearbox = {type = "electric"}}, "arcade")
  for _, g in ipairs({a, b}) do
    drive(g, function(game) return game.t < 4 and FULL or {throttle = 0, brake = 0.5, steering = 0.2, parkingbrake = 0} end)
    seconds(g, 7)
  end
  T.eq(b.car.x, a.car.x, "x")
  T.eq(b.car.y, a.car.y, "y")
  T.eq(b.car.vx, a.car.vx, "vx")
  local pt = b.venv.powertrain
  T.ok(pt and pt.getDevice("gearbox") == nil and pt.getDevice("mainEngine") == nil, "no gearbox nor engine device")
  T.eq(#pt.getDevicesByType("electricMotor"), 1, "one electric motor")
  T.eq(b.venv.electrics.values.gear, "D", "the selector in D (arcade drove forward)")
  T.eq(b.venv.settings.getValue("autoClutch", true), true, "settings readable")
end)

T.test("fake gearbox: the preset's peak power over the mass matches the default car's powerAccel", function()
  local game = newCar({gearbox = G6})
  local eng = game.venv.powertrain.getDevice("mainEngine")
  local td = eng:getTorqueData()
  local kw = td.maxPower * 0.7457 -- hp, as the game's torqueToPower
  T.near(kw * 1000 / FC.DEFAULTS.mass, FC.DEFAULTS.powerAccel, 0.02 * FC.DEFAULTS.powerAccel, "power / mass")
  T.ok(td.maxPowerRPM < 0.9 * G6.maxRPM, "peak well under maxRPM: " .. td.maxPowerRPM)
  T.eq(#td.curves[td.finalCurveName].torque, G6.maxRPM, "1 rpm resolution under maxRPM")
  local gb = game.venv.powertrain.getDevice("gearbox")
  T.eq(gb.type, "manualGearbox", "type")
  T.eq(gb.gearRatios[1], 3.4, "ratio 1")
  T.ok(gb.gearRatios[-1] < 0 and gb.gearRatios[0] == 0, "reverse and neutral ratios")
  T.eq(gb.maxGearIndex, 6, "max gear index")
  T.eq(vals(game).maxrpm, 7000, "electrics maxrpm")
end)

-- Fake car: drive, clutch, limiter -------------------------------------------------

T.test("fake gearbox: the auto clutch launches in 1st without stalling and the limiter holds maxRPM", function()
  local game = newCar({gearbox = G6})
  drive(game, FULL)
  S.steps(game, 3)
  T.ok(vals(game).rpm >= G6.launchRPM - 1, "slipping clutch holds the launch rpm: " .. vals(game).rpm)
  T.eq(vals(game).engineRunning, 1, "running")
  seconds(game, 8)
  local vTop = G6.maxRPM / (K * G6.ratios[1])
  T.ok(forward(game) > 0.95 * vTop and forward(game) < vTop, "1st tops out under maxRPM: " .. forward(game))
  T.ok(vals(game).rpm <= G6.maxRPM, "rpm at most maxRPM")
  T.eq(game.car.overRev or 0, 0, "no over-rev")
  T.eq(game.car.gear, 1, "realistic stays in 1st")
end)

T.test("fake gearbox: a shift cuts the drive for shiftTime, then the new gear engages", function()
  local game = moving(G6, 15, 2)
  drive(game, FULL)
  seconds(game, 0.5)
  T.ok(game.car.ax > 0.5, "accelerates in 2nd")
  T.eq(main(game).shiftToGearIndex(3), true, "shift accepted")
  local t0, shifting, cutAx = game.t, 0, nil
  S.runUntil(game, function(g)
    if vals(g).isShifting then
      shifting = g.t - t0
      cutAx = math.max(cutAx or -math.huge, g.car.ax)
      return false
    end
    return g.t - t0 > 0.05
  end, 200)
  T.near(shifting, G6.shiftTime, 1 / 30, "isShifting lasts shiftTime")
  T.ok(cutAx < 0, "no drive while shifting: " .. cutAx)
  T.eq(vals(game).gearIndex, 3, "3rd engaged")
  seconds(game, 0.3)
  T.ok(game.car.ax > 0.3, "drives in 3rd")
end)

-- The synchro (powertrain manualGearbox.lua:99-147, 233-242): the direct
-- shiftToGearIndex syncs for two frames, the lever for as long as it is held.
T.test("fake gearbox: a direct upshift at the limiter grinds the synchro, the held lever does not", function()
  local direct = moving(G6, 19, 1)
  drive(direct, FULL)
  seconds(direct, 0.3)
  local rpm = vals(direct).rpm
  T.ok(rpm > 6500, "at the limiter in 1st: " .. rpm)
  T.eq(main(direct).shiftToGearIndex(2), true, "direct shift")
  seconds(direct, 0.5)
  local gb = direct.car.gb
  T.eq(vals(direct).gearIndex, 2, "2nd engaged")
  T.eq(gb.grinds, 1, "ground")
  T.ok(gb.wear[2] > 0 and gb.device.synchroWear[2] == gb.wear[2], "2nd's synchro worn: " .. gb.wear[2])
  local lever = moving(G6, 19, 1)
  drive(lever, FULL)
  seconds(lever, 0.3)
  main(lever).shiftUpOnDown()
  local sawNeutral = false
  S.runUntil(lever, function(g)
    sawNeutral = sawNeutral or (vals(g).gearIndex == 0 and g.car.gb.device.gearIndex == 0)
    return g.car.gb.nT >= 0.08
  end, 200)
  T.ok(sawNeutral, "neutral while held")
  T.ok(lever.car.gb.device.inputAV > 600, "the input shaft keeps its speed: " .. lever.car.gb.device.inputAV)
  seconds(lever, 0.5)
  T.eq(vals(lever).gearIndex, 0, "waits for the release")
  main(lever).shiftUpOnUp()
  seconds(lever, 0.1)
  T.eq(vals(lever).gearIndex, 2, "2nd engaged after the release")
  T.eq(lever.car.gb.grinds, 0, "no grinding")
  T.eq(lever.car.gb.wear[2], 0, "no wear")
end)

T.test("fake gearbox: stacked shiftDownOnDown presses move the held target down", function()
  local game = moving(G6, 25, 5)
  drive(game, COAST)
  S.steps(game, 2)
  main(game).shiftDownOnDown()
  main(game).shiftDownOnDown()
  main(game).shiftDownOnDown()
  seconds(game, 0.5)
  T.eq(vals(game).gearIndex, 0, "held in neutral")
  main(game).shiftDownOnUp()
  seconds(game, 0.1)
  T.eq(vals(game).gearIndex, 2, "5 -> 2")
  T.eq(game.car.gb.grinds, 0, "a long hold: no grinding")
end)

T.test("fake gearbox: the engine brakes at throttle 0 in gear", function()
  local inGear, neutral = moving(G6, 15, 2), moving(G6, 15, 0)
  drive(inGear, COAST)
  drive(neutral, COAST)
  seconds(inGear, 1)
  seconds(neutral, 1)
  local extra = G6.engineBrake * G6.ratios[2] * 3.5 / (0.33 * 1500)
  T.near(forward(neutral) - forward(inGear), extra, 0.1 * extra, "engine braking")
end)

T.test("fake gearbox: gearboxSafety refuses an over-rev downshift; without it the engine over-revs", function()
  local game = moving(G6, 25, 3)
  drive(game, COAST)
  S.steps(game, 2)
  T.eq(main(game).shiftToGearIndex(1), false, "refused")
  S.steps(game, 2)
  T.eq(vals(game).gearIndex, 3, "stays in 3rd")
  T.ok(not vals(game).isShifting, "no shift")
  local bad = moving(FC.gearbox({gearboxSafety = false}), 25, 3)
  drive(bad, COAST)
  S.steps(bad, 2)
  T.eq(bad.venv.settings.getValue("gearboxSafety", true), false, "setting off")
  T.eq(main(bad).shiftToGearIndex(1), true, "accepted")
  seconds(bad, 0.5)
  T.eq(vals(bad).gearIndex, 1, "in 1st")
  T.ok((bad.car.overRev or 0) > 0 and bad.car.rpmMax > G6.maxRPM, "over-rev counted: " .. tostring(bad.car.rpmMax))
end)

T.test("fake gearbox: a sequential box steps one gear at a time", function()
  local game = moving(FC.gearbox({type = "sequentialGearbox"}), 12, 3)
  drive(game, COAST)
  S.steps(game, 2)
  T.eq(main(game).shiftToGearIndex(1), true, "a step down")
  seconds(game, 0.5)
  T.eq(vals(game).gearIndex, 2, "only to 2nd")
  main(game).shiftUpOnDown()
  seconds(game, 0.5)
  T.eq(vals(game).gearIndex, 3, "shiftUpOnDown")
  T.eq(main(game).shiftToGearIndex(0), false, "no neutral from 3rd")
end)

T.test("fake gearbox: in arcade a shift request switches to realistic as the game does", function()
  local game = moving(G6, 12, 3, "arcade")
  drive(game, COAST)
  S.steps(game, 2)
  main(game).shiftToGearIndex(2)
  T.eq(main(game).gearboxMode, "realistic", "realistic")
  T.eq(game.gearboxCalls[#game.gearboxCalls].mode, "realistic", "recorded")
end)

T.test("fake gearbox: faults: a stuck gearbox ignores requests, a stall kills the engine", function()
  local stuck = moving(FC.gearbox({stuck = true}), 15, 2)
  drive(stuck, FULL)
  S.steps(stuck, 2)
  T.eq(main(stuck).shiftToGearIndex(3), false, "no shift")
  seconds(stuck, 1)
  T.eq(vals(stuck).gearIndex, 2, "still 2nd")
  T.ok(not vals(stuck).isShifting, "never shifting")

  local stall = moving(FC.gearbox({stall = 1}), 15, 2)
  drive(stall, FULL)
  seconds(stall, 0.9)
  T.eq(vals(stall).engineRunning, 1, "running before")
  seconds(stall, 0.5)
  T.eq(vals(stall).engineRunning, 0, "stalled")
  T.eq(vals(stall).rpm, 0, "rpm 0")
  T.ok(stall.venv.powertrain.getDevice("mainEngine").isStalled, "device isStalled")
  T.ok(stall.car.ax < 0, "no drive")
end)

T.test("fake gearbox: arcade shifts up near 0.9 maxRPM without over-rev, down to 1st and reverse at a stop", function()
  local game = newCar({gearbox = G6}, "arcade")
  local maxGear, rpmTop = 1, 0
  drive(game, function(g) return g.t < 20 and FULL or {throttle = 0, brake = 1, steering = 0, parkingbrake = 0} end)
  S.runUntil(game, function(g)
    maxGear = math.max(maxGear, g.car.gear)
    if g.car.gear >= 1 then rpmTop = math.max(rpmTop, vals(g).rpm) end
    return g.t > 20
  end, 100000)
  T.ok(maxGear >= 4, "shifted up to " .. maxGear)
  T.ok(rpmTop < 0.93 * G6.maxRPM, "up near 0.9 maxRPM: " .. rpmTop)
  print(string.format("fake gearbox arcade: up to gear %d, max rpm %d", maxGear, rpmTop))
  T.eq(game.car.overRev or 0, 0, "no over-rev")
  S.runUntil(game, function(g) return g.car.gear < 0 end, 60 * 30)
  T.eq(game.car.gear, -1, "reverse selected with the brake held")
  T.ok(math.abs(forward(game)) < 2, "at a stop")
end)

-- fearless/gear: mode --------------------------------------------------------------

T.test("gear: mode table for every gearbox type and the auto clutch", function()
  local r = {3.4, 2.2}
  local cases = {
    {{type = "manualGearbox", autoClutch = true, ratios = r, maxRPM = 7000}, "own", "manual"},
    {{type = "sequentialGearbox", ratios = r, maxRPM = 7000}, "own", "sequential"},
    {{type = "automaticGearbox", ratios = r, maxRPM = 7000}, "auto", "automatic"},
    {{type = "dctGearbox", ratios = r, maxRPM = 7000}, "auto", "dct"},
    {{type = "cvtGearbox", ratios = r, maxRPM = 7000}, "auto", "cvt"},
    {{type = "none", electric = true}, "auto", "electric"},
    {{type = "none"}, "arcade", "no_gearbox"},
    {{type = "none", electric = false}, "arcade", "no_gearbox"},
    {{type = "manualGearbox", autoClutch = false, ratios = r, maxRPM = 7000}, "arcade", "no_autoclutch"},
    {{type = "sequentialGearbox", autoClutch = false, ratios = r, maxRPM = 7000}, "arcade", "no_autoclutch"},
    {{type = "manualGearbox", maxRPM = 7000}, "arcade", "no_data"},
    {{type = "manualGearbox", ratios = r}, "arcade", "no_data"},
    {{}, "arcade", "no_data"},
    {{type = "rangeBox"}, "arcade", "other"},
  }
  for i, c in ipairs(cases) do
    local m, why = GEAR.mode(c[1])
    T.eq(m, c[2], "case " .. i .. " mode")
    T.eq(why, c[3], "case " .. i .. " reason")
  end
  T.eq(select(2, GEAR.mode(nil)), "no_data", "nil")
end)

T.test("gear: mode and config from the fake car's game APIs", function()
  local game = newCar({gearbox = FC.gearbox({type = "sequentialGearbox", autoClutch = false})})
  local venv = game.venv
  local gb, eng = venv.powertrain.getDevice("gearbox"), venv.powertrain.getDevice("mainEngine")
  local info = {type = gb.type, autoClutch = venv.settings.getValue("autoClutch", true), ratios = gb.gearRatios,
    maxRPM = eng.maxRPM}
  T.deepEq({GEAR.mode(info)}, {"arcade", "no_autoclutch"}, "auto clutch off")
  info.autoClutch = true
  T.deepEq({GEAR.mode(info)}, {"own", "sequential"}, "own")
  local curve = GEAR.curveFromTorqueData(eng:getTorqueData())
  T.ok(curve and #curve > 100, "curve sampled")
  T.near(curve[61][2], FC.torqueAt(game.car.gb, 3000), 1e-9, "3000 rpm sample")
  local s = GEAR.new({ratios = gb.gearRatios, maxRPM = eng.maxRPM, idleRPM = eng.idleRPM, curve = curve})
  T.eq(s.n, 6, "forward gears only")
  T.near(s.peakRpm, 6000, 60, "power peak")
  T.eq(select(2, GEAR.new({ratios = {}, maxRPM = 7000})), "no_data", "no ratios")
end)

-- fearless/gear: upshift ------------------------------------------------------------

-- The rpm where gear g+1 first gives at least gear g's power (1 rpm steps
-- from the power peak), from the fake engine's torque.
local function optimum(gb, g)
  local function P(rpm) return rpm < gb.maxRPM and FC.torqueAt(gb, rpm) * rpm or 0 end
  local q = gb.ratios[g + 1] / gb.ratios[g]
  for rpm = 6000, gb.maxRPM do
    if P(rpm * q) >= P(rpm) then return rpm end
  end
  return gb.maxRPM
end

-- Sweeps the rpm up in gear g under full demand; returns the first
-- command and its rpm.
local function sweepUp(s, g, from, opts)
  opts = opts or {}
  for rpm = from, 7200, 5 do
    local obs = {dt = 1 / 60, v = rpm / (K * s.ratios[g]), gear = g, rpm = rpm, aPlan = 3, thr = 1, lat = opts.lat or 0}
    local cmd = GEAR.step(s, obs)
    if cmd then return cmd, rpm end
  end
  return nil
end

T.test("gear: upshifts at the power curve's crossing (within 2 %), each gear", function()
  local gb = FC.newGearbox(G6)
  local lines = {}
  for g = 1, 5 do
    local s = GEAR.new({ratios = G6.ratios, maxRPM = G6.maxRPM, idleRPM = G6.idleRPM, curve = G6.torque})
    local cmd, rpm = sweepUp(s, g, 4000)
    local opt = optimum(gb, g)
    T.eq(cmd and cmd.gear, g + 1, "gear " .. g .. " up")
    T.eq(cmd.reason, "up", "reason")
    T.near(rpm, opt, 0.02 * opt, string.format("gear %d shift %d rpm vs optimum %d", g, rpm, opt))
    T.ok(rpm < GEAR.UP_CAP * G6.maxRPM, "under the cap")
    lines[#lines + 1] = string.format("%d->%d %d (opt %d, %+.1f %%)", g, g + 1, rpm, opt, (rpm / opt - 1) * 100)
  end
  print("gear upshift points: " .. table.concat(lines, ", "))
  local s = GEAR.new({ratios = G6.ratios, maxRPM = G6.maxRPM, idleRPM = G6.idleRPM, curve = G6.torque})
  T.eq(sweepUp(s, 6, 4000), nil, "no upshift from the top gear")
end)

T.test("gear: without a curve up at 0.9 maxRPM; a rising curve shifts at the 0.97 cap", function()
  local s = GEAR.new({ratios = G6.ratios, maxRPM = 7000, idleRPM = 800})
  local cmd, rpm = sweepUp(s, 2, 4000)
  T.eq(cmd.gear, 3, "up")
  T.near(rpm, 0.9 * 7000, 5, "0.9 maxRPM")
  local rising = GEAR.new({ratios = G6.ratios, maxRPM = 7000, idleRPM = 800, curve = {{0, 300}, {7000, 300}}})
  T.near(rising.upRpm[2], 0.97 * 7000, GEAR.SCAN_STEP, "cap as the shift point")
  cmd, rpm = sweepUp(rising, 2, 6000)
  T.near(rpm, 0.97 * 7000, 5, "at the cap")
  T.eq(cmd.reason, "up", "the cap as the normal point: up")
  -- The over-rev guard ignores the lateral use; the normal upshift does not.
  local s2 = GEAR.new({ratios = G6.ratios, maxRPM = 7000, idleRPM = 800})
  cmd, rpm = sweepUp(s2, 2, 6000, {lat = 0.9})
  T.eq(cmd.reason, "overrev", "only the guard at lateral 0.9")
  T.near(rpm, 0.97 * 7000, 5, "guard at 0.97")
end)

T.test("gear: the old gear's rpm in the frame a shift engages does not climb the box", function()
  local s = GEAR.new({ratios = G6.ratios, maxRPM = 7000, idleRPM = 800})
  local cmd = sweepUp(s, 2, 6000, {lat = 0.9})
  T.eq(cmd and cmd.reason, "overrev", "guard 2 -> 3")
  local v = 0.97 * 7000 / (K * s.ratios[2])
  -- gear 3 engaged, the electrics still at the 2nd gear's 6790 rpm
  local stale = {dt = 1 / 60, v = v, gear = 3, rpm = 0.97 * 7000, aPlan = 3, thr = 1, lat = 0.9}
  T.eq(GEAR.step(s, stale), nil, "stale rpm within HOLD_S: no 3 -> 4")
  local k = s.k
  local real = {dt = 1 / 60, v = v, gear = 3, rpm = K * v * s.ratios[3], aPlan = 3, thr = 1, lat = 0.9}
  T.eq(GEAR.step(s, real), nil, "the 3rd gear's rpm: nothing")
  T.near(s.k, K, K * 0.01, "the stale frame was not learned (k " .. tostring(k) .. ")")
  -- after HOLD_S the guard acts on the rpm as it is
  for _ = 1, 70 do GEAR.step(s, real) end
  local over = {dt = 1 / 60, v = v, gear = 3, rpm = 0.97 * 7000, aPlan = 3, thr = 1, lat = 0.9}
  cmd = GEAR.step(s, over)
  T.eq(cmd and cmd.reason, "overrev", "past HOLD_S an over-rev reading still shifts up")
end)

-- fearless/gear: downshift ----------------------------------------------------------

local function newS() return GEAR.new({ratios = G6.ratios, maxRPM = G6.maxRPM, idleRPM = G6.idleRPM, curve = G6.torque}) end

T.test("gear: braking for a bend shifts down to the bend's gear, never over 0.9 maxRPM", function()
  local s = newS()
  s.share = 1 -- a hard driver: braking holds the sporty map (the full-power points)
  local g, v, vBend, dt = 5, 30, 12, 1 / 60
  local cmds, lastT, t, rpmAfterMax = {}, -math.huge, 0, 0
  while v > vBend do
    local rpm = v * K * G6.ratios[g]
    local cmd = GEAR.step(s, {dt = dt, v = v, gear = g, rpm = rpm, aPlan = -4, thr = 0, brake = 0.5, vBend = vBend})
    if cmd then
      T.eq(cmd.reason, "corner", "reason")
      T.ok(cmd.gear < g, "down")
      T.ok(t - lastT >= GEAR.HOLD_S - 1e-9, "hold between shifts")
      local after = v * K * G6.ratios[cmd.gear]
      rpmAfterMax = math.max(rpmAfterMax, after)
      cmds[#cmds + 1] = string.format("%d->%d at %.1f m/s %d rpm", g, cmd.gear, v, after)
      g, lastT = cmd.gear, t
    end
    v, t = v - 4 * dt, t + dt
  end
  print("gear corner: " .. table.concat(cmds, ", "))
  T.ok(#cmds >= 1, "shifted down")
  T.ok(rpmAfterMax <= GEAR.DOWN_MAX * G6.maxRPM, "after <= 0.9 maxRPM: " .. rpmAfterMax)
  T.ok(g <= 2, "the bend's gear by the bend: " .. g)
  local rpmBend = vBend * K * G6.ratios[g]
  T.ok(g == 1 or vBend * K * G6.ratios[g - 1] >= GEAR.UP_HYST * s.upRpm[g - 1], "lowest gear that fits the bend")
  T.ok(rpmBend < s.upRpm[g], "no upshift needed at the bend")
  T.eq(s.share, 1, "the share held while braking")
end)

T.test("gear: no upshift while braking for a bend or braking", function()
  local s = newS()
  local rpm = 6700 -- over gear 2's upshift point, under the 0.97 cap
  T.ok(rpm > s.upRpm[2] and rpm < GEAR.UP_CAP * G6.maxRPM, "rpm between")
  T.eq(GEAR.step(s, {dt = 1, v = rpm / (K * 2.2), gear = 2, rpm = rpm, aPlan = -3, vBend = 5}), nil, "bend, no gear lower fits")
  T.eq(GEAR.step(s, {dt = 1, v = rpm / (K * 2.2), gear = 2, rpm = rpm, aPlan = -3}), nil, "braking")
end)

T.test("gear: an acceleration demand under the power band shifts down to the most power", function()
  local s = newS()
  local rpm, g = 2500, 4
  T.ok(rpm < s.bandLow, "under the band " .. s.bandLow)
  local base = {dt = 1, v = rpm / (K * G6.ratios[g]), gear = g, rpm = rpm}
  T.eq(GEAR.step(s, {dt = 1, v = base.v, gear = g, rpm = rpm, thr = 0.3, aPlan = 0.2}), nil, "no demand")
  local cmd = GEAR.step(s, {dt = 1, v = base.v, gear = g, rpm = rpm, thr = 1, aPlan = 2})
  T.eq(cmd and cmd.reason, "down", "down")
  local after = GEAR.rpmIn(s, rpm, g, cmd.gear)
  T.ok(after <= GEAR.DOWN_MAX * G6.maxRPM and after < GEAR.UP_HYST * s.upRpm[cmd.gear], "lands under the limits")
  for c = 1, g - 1 do
    local r = GEAR.rpmIn(s, rpm, g, c)
    if r <= GEAR.DOWN_MAX * G6.maxRPM and r < GEAR.UP_HYST * s.upRpm[c] then
      T.ok(GEAR.power(s, after) >= GEAR.power(s, r), "most power among the allowed")
    end
  end
  print(string.format("gear demand: 4->%d at %d rpm -> %d rpm", cmd.gear, rpm, after))
end)

-- fearless/gear: demand share (a shift map) -------------------------------------------

-- The cruise floor of the fake engine: max(0.4 maxRPM, 2 idle).
local FLOOR = math.max(GEAR.CRUISE_SHARE * G6.maxRPM, GEAR.CRUISE_IDLE * G6.idleRPM)

-- Sweeps the rpm up in gear g at a steady throttle thr and aPlan; returns
-- the first command and its rpm. The sweep is no real acceleration: the
-- realized acceleration restarts each frame, so the throttle alone counts.
local function sweepAt(s, g, from, thr, aPlan)
  for rpm = from, 7200, 5 do
    s.vPrev = nil
    local cmd = GEAR.step(s, {dt = 1 / 60, v = rpm / (K * s.ratios[g]), gear = g, rpm = rpm, aPlan = aPlan, thr = thr,
      lat = 0})
    if cmd then return cmd, rpm end
  end
  return nil
end

T.test("gear: the calm points land the next gear at the cruise floor", function()
  local s = newS()
  T.eq(FLOOR, 2800, "floor 0.4 maxRPM")
  for g = 1, 5 do
    T.near(s.calmUp[g], FLOOR * G6.ratios[g] / G6.ratios[g + 1], 1e-9, "calm point " .. g)
    T.ok(s.calmUp[g] < s.upRpm[g], "under the power point " .. g)
  end
  T.eq(s.calmUp[6], nil, "none from the top gear")
  T.eq(s.share, 0, "no demand held at the start")
end)

T.test("gear: no demand (thr 0.2) shifts up at the calm point; thr 0.6 in between; thr 1 at the power point", function()
  local lines = {}
  for g = 1, 5 do
    local s = newS()
    local cmd, rpm = sweepAt(s, g, 2000, 0.2, 0)
    T.eq(cmd and cmd.gear, g + 1, "calm: up " .. g)
    T.eq(cmd and cmd.reason, "calm", "reason calm")
    T.near(rpm, s.calmUp[g], 5, "at the calm point " .. g)
    T.near(GEAR.rpmIn(s, rpm, g, g + 1), FLOOR, 10, "the next gear at the floor " .. g)
    local mid = newS()
    local mcmd, mrpm = sweepAt(mid, g, 2000, 0.6, 0)
    local want = mid.calmUp[g] + 0.5 * (mid.upRpm[g] - mid.calmUp[g])
    T.eq(mcmd and mcmd.reason, "calm", "thr 0.6: calm " .. g)
    T.near(mrpm, want, 5, "thr 0.6: half way " .. g)
    local full = newS()
    local fcmd, frpm = sweepAt(full, g, 4000, 1, 0) -- over the band: a kick under it shifts down
    T.eq(fcmd and fcmd.reason, "up", "thr 1: up " .. g)
    T.near(frpm, full.upRpm[g], 5, "thr 1: the power point " .. g)
    lines[#lines + 1] = string.format("%d->%d calm %d (lands %d) mid %d full %d", g, g + 1, rpm,
      GEAR.rpmIn(s, rpm, g, g + 1), mrpm, frpm)
  end
  print("gear shift map: " .. table.concat(lines, ", "))
  -- The profile's aPlan is no demand (behind a lead it keeps its free ramp): the throttle alone.
  local s = newS()
  local _, rpm = sweepAt(s, 2, 2000, 0.2, 3)
  T.near(rpm, s.calmUp[2], 5, "aPlan 3 at thr 0.2: still the calm point")
end)

T.test("gear: the realized acceleration counts at a part throttle; at no throttle it is no demand", function()
  local function run(thr, a, from)
    local s, g, dt = newS(), 2, 1 / 60
    local v = from / (K * s.ratios[g])
    for _ = 1, 600 do
      local rpm = v * K * s.ratios[g]
      local cmd = GEAR.step(s, {dt = dt, v = v, gear = g, rpm = rpm, thr = thr, aPlan = 0, lat = 0})
      if cmd then return cmd, rpm, s end
      v = v + a * dt
    end
    return nil, nil, s
  end
  local cmd, rpm, s = run(0.5, 3.9, 4000)
  T.eq(cmd and cmd.reason, "up", "thr 0.5 at 3.9 m/s^2: up")
  T.near(rpm or 0, s.upRpm[2], 10, "at the power point")
  T.near(s.aFilt, 3.9, 1e-3, "aFilt follows the realized acceleration")
  local ccmd, crpm, cs = run(0, 2, 3000)
  T.eq(ccmd and ccmd.reason, "calm", "thr 0 at 2 m/s^2: calm")
  T.near(crpm or 0, cs.calmUp[2], 10, "at the calm point")
  T.eq(cs.share, 0, "no demand")
end)

T.test("gear: a kick in a calm gear shifts down; the held share keeps it >= 1.5 s, then a calm upshift", function()
  local s = newS()
  local g, rpm = 4, 2500
  local v = rpm / (K * G6.ratios[g])
  local function obs(thr, aPlan)
    return {dt = 1 / 60, v = v, gear = g, rpm = v * K * G6.ratios[g], thr = thr, aPlan = aPlan}
  end
  for _ = 1, 120 do T.eq(GEAR.step(s, obs(0.4, 0)), nil, "cruising in 4th: no shift") end
  local cmd = GEAR.step(s, obs(1, 0))
  T.eq(cmd and cmd.reason, "down", "the kick shifts down")
  local from = g
  g = cmd.gear
  local landed = v * K * G6.ratios[g]
  local t, up = 0, nil
  while t < 6 and not up do
    t = t + 1 / 60
    up = GEAR.step(s, obs(0.4, 0))
  end
  T.ok(up and up.gear == g + 1, "then up again: " .. tostring(up and up.gear))
  T.eq(up and up.reason, "calm", "a calm upshift")
  T.ok(t >= 1.5, string.format("no upshift for %.2f s after the kick", t))
  print(string.format("gear kick: %d->%d at %d rpm -> %d rpm, calm upshift %d->%d after %.2f s", from, g, rpm, landed,
    g, up and up.gear or -1, t))
end)

T.test("gear: a moderate demand (aPlan 1, thr 0.5) under the band stays in gear", function()
  local s = newS()
  local rpm, g = 2500, 4
  T.ok(rpm < s.bandLow, "under the band")
  local v = rpm / (K * G6.ratios[g])
  local n = 0
  for _ = 1, 300 do
    if GEAR.step(s, {dt = 1 / 60, v = v, gear = g, rpm = rpm, thr = 0.5, aPlan = 1}) then n = n + 1 end
  end
  T.eq(n, 0, "no shift over 5 s")
end)

-- A narrow power band (the band from 5250 rpm, the peak at 6200) and close
-- low ratios: the review's hunting case. At a constant thr 0.79 (share 0.82,
-- a kick) a 2->1 kick landing over the map's 1->2 point (~6245) but under the
-- full-power point's UP_HYST (~6450) shifted straight back up, about once a
-- second.
local NARROW_RATIOS = {3.0, 2.2, 1.6, 1.25, 1.0, 0.82}
local NARROW_CURVE = {{0, 60}, {3000, 90}, {4500, 150}, {5500, 260}, {6200, 280}, {6700, 220}, {7000, 120}}
local function newNarrow()
  return GEAR.new({ratios = NARROW_RATIOS, maxRPM = 7000, idleRPM = 800, curve = NARROW_CURVE})
end

-- 10 s in gear 2 from rpm `start` at thr 0.79, v rising 0.05 m/s^2; the
-- commands applied at once. Returns the commands, the state and the rpm each
-- kick landed at.
local function narrowRun(start)
  local s = newNarrow()
  local g, dt, t, cmds, landed = 2, 1 / 60, 0, {}, {}
  local v = start / (K * NARROW_RATIOS[g])
  while t < 10 do
    local rpm = v * K * NARROW_RATIOS[g]
    local cmd = GEAR.step(s, {dt = dt, v = v, gear = g, rpm = rpm, thr = 0.79, aPlan = 0.05, lat = 0})
    if cmd then
      cmds[#cmds + 1] = string.format("%d->%d %s %d rpm t %.2f", g, cmd.gear, cmd.reason, rpm, t)
      if cmd.reason == "down" then landed[#landed + 1] = {rpm = v * K * NARROW_RATIOS[cmd.gear], gear = cmd.gear} end
      g = cmd.gear
    end
    v, t = v + 0.05 * dt, t + dt
  end
  return cmds, s, landed
end

T.test("gear: a narrow band at a constant kick share does not hunt 1<->2 (the downshift lands under the map)", function()
  local lines = {}
  for start = 4300, 4600, 50 do
    local cmds = narrowRun(start)
    T.ok(#cmds <= 1, "at most one shift over 10 s from " .. start .. ": " .. table.concat(cmds, ", "))
    lines[#lines + 1] = string.format("%d: %d (%s)", start, #cmds, table.concat(cmds, ", "))
  end
  local _, s = narrowRun(4550)
  T.near(s.share, 0.49 / 0.6, 1e-9, "the share stays at the kick")
  T.ok(s.share >= GEAR.KICK_SHARE, "a kick share")
  print(string.format("gear narrow band: 1->2 map point %d (full %d), shifts per start %s", GEAR.upPoint(s, 1),
    s.upRpm[1], table.concat(lines, "; ")))
end)

T.test("gear: a kick still shifts down, landing under UP_HYST of the map's upshift point", function()
  local cmds, s, landed = narrowRun(4300)
  T.eq(#landed, 1, "kicked down once: " .. table.concat(cmds, ", "))
  T.eq(landed[1] and landed[1].gear, 1, "to 1st")
  local lim = GEAR.UP_HYST * GEAR.upPoint(s, 1)
  T.ok(landed[1] and landed[1].rpm < lim, string.format("landed %d < %d", landed[1] and landed[1].rpm or -1, lim))
  T.eq(#cmds, 1, "and stays in 1st")
  print(string.format("gear narrow kick: 2->1 at 4300 rpm lands %d rpm, under %d (map point %d)", landed[1].rpm, lim,
    GEAR.upPoint(s, 1)))
end)

T.test("gear: braking holds the demand share; it decays again once off the brakes", function()
  local s = newS()
  local v, dt = 20, 1 / 60
  local function obs(thr, aPlan) return {dt = dt, v = v, gear = 3, rpm = v * K * G6.ratios[3], thr = thr, aPlan = aPlan} end
  GEAR.step(s, obs(1, 0))
  T.eq(s.share, 1, "a full kick")
  for _ = 1, 300 do GEAR.step(s, obs(0, -3)) v = v - 3 * dt end
  T.eq(s.share, 1, "5 s braking (aPlan -3): held")
  for _ = 1, 300 do GEAR.step(s, obs(0, -0.4)) end
  T.ok(s.share < 1e-9, "light braking (aPlan -0.4, not under -DEMAND_A) decays: " .. s.share)
end)

-- fearless/gear: inhibitions -------------------------------------------------------

T.test("gear: no shift over 0.5 lateral use, in emergency, in traction control, while shifting or within 1 s", function()
  local rpm = 6700 -- over gear 2's upshift point, under the 0.97 cap
  local function obs(extra)
    local o = {dt = 1 / 60, v = rpm / (K * 2.2), gear = 2, rpm = rpm, aPlan = 2, thr = 1}
    for k, v in pairs(extra or {}) do o[k] = v end
    return o
  end
  T.eq(GEAR.step(newS(), obs({lat = 0.55})), nil, "lateral 0.55")
  T.eq(GEAR.step(newS(), obs({emergency = true})), nil, "emergency")
  T.eq(GEAR.step(newS(), obs({tcs = true})), nil, "tcs")
  T.eq(GEAR.step(newS(), obs({shifting = true})), nil, "shifting")
  T.eq(GEAR.step(newS(), obs({lat = 0.45})).gear, 3, "lateral 0.45 shifts")
  local s = newS()
  T.eq(GEAR.step(s, obs()).gear, 3, "first")
  local n, t = 0, 0
  while t < 0.98 do
    if GEAR.step(s, obs()) then n = n + 1 end
    t = t + 1 / 60
  end
  T.eq(n, 0, "hunting guard within 1 s")
  local extra = 0
  repeat extra = extra + 1 until GEAR.step(s, obs()) or extra > 10
  T.near((n + 59 + extra) / 60, 1, 1.5 / 60, "allowed again after 1 s")
  -- The emergency also blocks the over-rev guard (the car is braking).
  T.eq(GEAR.step(newS(), obs({rpm = 6950, emergency = true})), nil, "emergency blocks all")
end)

-- fearless/gear: launch -------------------------------------------------------------

T.test("gear: stopped: the launch gear (no hold), reverse when wanted", function()
  local s = newS()
  T.deepEq(GEAR.step(s, {dt = 1 / 60, v = 0, gear = 3, rpm = 800, stopped = true, launch = 2}), {gear = 2, reason = "launch"}, "launch 2")
  T.deepEq(GEAR.step(s, {dt = 1 / 60, v = 0, gear = 3, rpm = 800, stopped = true}), {gear = 1, reason = "launch"}, "no hold at a stop")
  T.eq(GEAR.step(s, {dt = 1 / 60, v = 0, gear = 1, rpm = 800, stopped = true}), nil, "already in it")
  T.deepEq(GEAR.step(s, {dt = 1 / 60, v = 0, gear = 1, rpm = 800, stopped = true, reverse = true}), {gear = -1, reason = "reverse"}, "reverse")
  T.deepEq(GEAR.step(s, {dt = 1 / 60, v = 0, gear = -1, rpm = 800, stopped = true}), {gear = 1, reason = "launch"}, "out of reverse")
  T.eq(GEAR.step(s, {dt = 1 / 60, v = 3, gear = -1, rpm = 2000}), nil, "reverse while moving: none")
end)

-- fearless_vgear on the fake car, without the own driver (Codex review of 0.3.5) ------------

-- fearless_vgear begun for run "r1" on `game`; returns it, its messages and the c it sends with.
local function vgearOn(game)
  E.loadExtension(game.venv, E.VEHICLE_DIR, "fearless_vgear")
  local VG = rawget(game.venv, "fearless_vgear")
  local msgs = {}
  local c = {send = function(kind, _, f) msgs[#msgs + 1] = {kind = kind, f = f} end,
    sendError = function(_, err) error(tostring(err)) end}
  T.ok(VG.begin("r1", c), "begun")
  return VG, msgs, c
end

local function sent(msgs, kind)
  local out = {}
  for _, m in ipairs(msgs) do if m.kind == kind then out[#out + 1] = m.f end end
  return out
end

T.test("vgear: a stall-prone manual waits in gear with the parking brake and leaves in 1st", function()
  local game = newCar({gearbox = FC.gearbox({stallProne = true, idleRPM = 500}), gear = 2})
  local VG, msgs, c = vgearOn(game)
  local waiting = true
  drive(game, function() return waiting and {throttle = 0, brake = 0, parkingbrake = 1} or FULL end,
    function(g, cmd)
      VG.step("r1", c, {dt = 1 / 60, v = forward(g), speed = FC.speed(g.car), thr = cmd.throttle,
        profile = {gear = {launch = {DIRT = {g = 3}}}}})
    end)
  -- Use the recorded 3rd-gear launch preference on the test surface.
  rawset(game.venv, "fearless_vlearn", {contactSurfaces = function() return nil, "DIRT" end})
  S.step(game)
  T.eq(vals(game).gearIndex, 2, "still in 2nd on the first parked frame")
  T.eq(vals(game).clutchRatio, 0, "clutch opened before the next physics step")
  seconds(game, 5)
  T.eq(vals(game).engineRunning, 1, "idles through the wait")
  T.eq(vals(game).clutchRatio, 0, "clutch remains open through the wait")
  T.eq(vals(game).clutch_input, 0, "the player's pedal remains released")
  for _, shift in ipairs(sent(msgs, "shift")) do T.ok(shift.to < shift.from, "no upshift while waiting") end
  waiting = false
  seconds(game, 0.75)
  T.eq(vals(game).gearIndex, 1, "moves off in 1st")
  T.ok(forward(game) > 1, "existing launch builds speed")
  T.eq(vals(game).clutchOverride, nil, "control returned to the game's launch clutch")
  T.eq(#sent(msgs, "gear_fallback"), 0, "no fallback")
end)

for _, locked in ipairs({false, true}) do
  T.test("vgear: the manual brakes to a stop from 11 m/s " .. (locked and "with wheel lock" or "with rolling wheels"),
    function()
      local game = newCar({gearbox = FC.gearbox({stallProne = true, idleRPM = 500, ratios = {3.4, 1.4, 1.0}}),
        gear = 2, speed = 11, abs = false, surfaceAt = function() return locked and FC.ICE or FC.ASPHALT end})
      local VG, msgs, c
      local target = {throttle = 0, brake = locked and 1 or 0.25, parkingbrake = 0}
      local openedAboveIdle, openedWhileMoving, wheelLock = false, false, false
      drive(game, function() return VG and target or COAST end, function(g, cmd)
        if not VG then return end
        local speed, rpm = FC.speed(g.car), vals(g).rpm
        VG.step("r1", c, {dt = 1 / 60, v = forward(g), speed = speed, thr = cmd.throttle, aPlan = 0})
        if vals(g).clutchRatio == 0 and not openedWhileMoving and speed > 1 then
          openedWhileMoving, openedAboveIdle = true, rpm > g.car.gb.idleRPM
        end
        wheelLock = wheelLock or (g.car.rear.locked and speed > 5)
      end)
      S.step(game) -- publish the moving car's rpm before hitting the brake
      VG, msgs, c = vgearOn(game)
      seconds(game, 10)
      T.eq(wheelLock, locked, "driven wheels actually lock while the body is moving in the lock case")
      T.ok(openedWhileMoving and openedAboveIdle, "declutched above idle while the body was moving")
      T.ok(FC.speed(game.car) < 0.5, "car reached a stop")
      T.eq(vals(game).engineRunning, 1, "engine still running")
      T.eq(vals(game).clutchRatio, 0, "clutch remains open at the stop")
      for _, shift in ipairs(sent(msgs, "shift")) do T.ok(shift.to < shift.from, "no upshift under braking") end
      T.eq(#sent(msgs, "gear_fallback"), 0, "no fallback")
      VG.finish("r1", c)
      T.eq(vals(game).clutchOverride, nil, "run finish releases the clutch override")
    end)
end

T.test("vgear: a sequential multi-step downshift waits for the gates (lateral, TCS, emergency) between its steps",
  function()
    for _, gate in ipairs({{lat = 0.8}, {tcs = true}, {emergency = true}}) do
      local name = next(gate)
      local game = moving(FC.gearbox({type = "sequentialGearbox"}), 20, 6)
      drive(game, COAST)
      local VG, msgs, c = vgearOn(game)
      local closed, closedT, afterGate = false, nil, {}
      for _ = 1, 60 * 4 do
        S.step(game)
        local gi = vals(game).gearIndex
        if not closed and gi == 5 then closed, closedT = true, game.t end
        local shut = closed and game.t - closedT < 2
        local obs = {dt = 1 / 60, v = forward(game), aPlan = 2, thr = 1, lat = 0}
        if shut then for k, v in pairs(gate) do obs[k] = v end end
        VG.step("r1", c, obs)
        if shut then afterGate[#afterGate + 1] = vals(game).gearIndex end
      end
      local first = sent(msgs, "shift")[1]
      T.ok(first and first.from == 6 and first.to <= 4, name .. ": a multi-step demand downshift: "
        .. tostring(first and first.to))
      T.ok(closed, name .. ": the first step engaged")
      local lowest = math.huge
      for _, g in ipairs(afterGate) do lowest = math.min(lowest, g) end
      T.eq(lowest, 5, name .. ": no further step while the gate is closed")
      T.ok(vals(game).gearIndex < 5, name .. ": down again once it opens: " .. tostring(vals(game).gearIndex))
      T.eq(#sent(msgs, "gear_fallback"), 0, name .. ": no fallback")
    end
  end)

T.test("vgear: moving in neutral (a run started rolling in N) -> gear_fallback neutral, arcade", function()
  local s = newS()
  local cmd, why = GEAR.step(s, {dt = 1 / 60, v = 20, gear = 0, rpm = 800, aPlan = 1, thr = 0.5})
  T.ok(cmd == nil and why == "neutral", "gear: moving in N -> nil, neutral: " .. tostring(why))
  T.eq(GEAR.step(s, {dt = 1 / 60, v = 20, gear = 0, rpm = 800, shifting = true}), nil, "not while shifting")
  local game = moving(FC.MANUAL6, 20, 0)
  drive(game, COAST)
  local VG, msgs, c = vgearOn(game)
  for _ = 1, 30 do
    S.step(game)
    VG.step("r1", c, {dt = 1 / 60, v = forward(game), aPlan = 1, thr = 0.5, lat = 0})
  end
  local fb = sent(msgs, "gear_fallback")[1]
  T.ok(fb and fb.reason == "neutral", "gear_fallback neutral: " .. tostring(fb and fb.reason))
  T.eq(main(game).gearboxMode, "arcade", "the arcade gearbox")
  T.eq(VG.debugState().mode, "arcade", "own shifting off for the run")
end)

T.test("gear: launchGear: stored, else 2 on a loose surface, else 1", function()
  T.eq(GEAR.launchGear(nil, "ASPHALT", 1.0), 1, "asphalt")
  T.eq(GEAR.launchGear({}, "DIRT", 0.6), 2, "loose")
  T.eq(GEAR.launchGear({launch = {DIRT = {g = 3, n = 4}}}, "DIRT", 0.6), 3, "stored")
  T.eq(GEAR.launchGear({launch = {DIRT = {g = 7}}}, "DIRT", 1.0), 1, "bad stored ignored")
  T.eq(GEAR.launchGear({launch = {DIRT = {g = 3}}}, "DIRT", 0.6, 2), 2, "at most maxGear")
end)

T.test("gear: launchStuck: a start that did not move drops the launch gear, down to 1st, and a smooth start keeps it", function()
  local pg = {}
  T.eq(GEAR.launchStuck(pg, "DIRT", 0.6), 1, "loose default 2 -> 1")
  T.eq(pg.launch.DIRT.g, 1, "learnt")
  T.eq(GEAR.launchGear(pg, "DIRT", 0.6), 1, "the next start is in 1st")
  T.eq(GEAR.launchLearn(pg, "DIRT", 0.0, 0.6), 1, "a smooth 1st stays (under the default)")
  T.eq(GEAR.launchStuck(pg, "DIRT", 0.6), 1, "not under 1st")
  T.eq(GEAR.launchLearn(pg, "DIRT", 0.8, 0.6), 2, "a spinning 1st moves up again")
  T.eq(GEAR.launchStuck({}, "ASPHALT", 1.0), 1, "asphalt 1st stays")
  T.eq(GEAR.launchStuck(nil, "DIRT", 0.6), 1, "no profile: the answer only")
end)

T.test("gear: launchLearn: wheelspin moves the launch gear up to 3, smooth launches back to the default", function()
  local pg = {}
  T.eq(GEAR.launchLearn(pg, "ASPHALT", 0.7, 1.0), 2, "spin 1 -> 2")
  T.eq(GEAR.launchLearn(pg, "ASPHALT", 0.9, 1.0), 3, "spin 2 -> 3")
  T.eq(GEAR.launchLearn(pg, "ASPHALT", 0.9, 1.0), 3, "max 3")
  T.eq(GEAR.launchLearn(pg, "ASPHALT", 0.3, 1.0), 3, "middle share keeps")
  T.eq(GEAR.launchLearn(pg, "ASPHALT", 0.0, 1.0), 2, "smooth 3 -> 2")
  T.eq(GEAR.launchLearn(pg, "ASPHALT", 0.0, 1.0), 1, "smooth 2 -> 1")
  T.eq(GEAR.launchLearn(pg, "ASPHALT", 0.0, 1.0), 1, "not under the default")
  T.deepEq(pg.launch.ASPHALT, {g = 1, n = 7}, "entry")
  T.eq(GEAR.launchLearn(pg, "DIRT", 0.0, 0.6), 2, "loose default 2 stays")
  T.eq(GEAR.launchLearn(pg, "DIRT", 0.8, 0.6), 3, "loose spin -> 3")
  T.eq(GEAR.launchGear(pg, "DIRT", 0.6), 3, "next launch reads it")
  T.eq(GEAR.launchLearn(pg, "GRAVEL", 0.8, 0.6, 2), 2, "maxGear caps")
  local none = {}
  T.eq(GEAR.launchLearn(none, "DIRT", 0 / 0, 0.6), 2, "NaN share: no lesson")
  T.ok(none.launch == nil, "nothing stored")
  T.eq(GEAR.launchLearn(nil, "DIRT", 0.9, 0.6), 2, "no profile: the gear only")
end)

-- profile.gear ------------------------------------------------------------------------

T.test("profile: validate keeps a good gear, drops bad entries alone, keeps unknown fields", function()
  local p = PR.defaults("m|c|h")
  p.gear = {launch = {ASPHALT = {g = 2, n = 5}, DIRT = {g = 4}, GRAVEL = {g = 1.5}, ICE = {g = "2"},
    MUD = "x", SAND = {g = 3, n = -1}, GRASS = {g = 1, n = 1e9, note = "kept"}}, future = {a = 1}}
  local out = assert(PR.validate(p, "m|c|h"))
  local L = out.gear.launch
  T.deepEq(L.ASPHALT, {g = 2, n = 5}, "good entry")
  T.ok(L.DIRT == nil and L.GRAVEL == nil and L.ICE == nil and L.MUD == nil, "bad entries dropped")
  T.deepEq(L.SAND, {g = 3}, "bad n dropped alone")
  T.eq(L.GRASS.n, GEAR.LAUNCH_N_MAX, "n capped")
  T.eq(L.GRASS.note, "kept", "unknown entry field kept")
  T.deepEq(out.gear.future, {a = 1}, "unknown gear field kept")
  p.gear = {launch = 5}
  out = assert(PR.validate(p, "m|c|h"))
  T.ok(out.gear.launch == nil, "launch not a table dropped")
  p.gear = "x"
  T.eq(select(2, PR.validate(p, "m|c|h")), "type:gear", "gear not a table")
end)

T.test("profile: a learnt gear on every surface stays far under the literal limit", function()
  local p = PR.defaults("m|c|h")
  for i = 1, 40 do GEAR.launchLearn(p.gear, "MATERIAL_" .. i, 0.9, 0.6) end
  local lit, why = PR.encode(assert(PR.validate(p, "m|c|h")))
  T.ok(why == nil, "encoded")
  T.ok(#lit < PR.MAX_LITERAL / 2, "size " .. #lit)
  local back = assert(PR.validate(assert(loadstring("return " .. lit))(), "m|c|h"))
  T.deepEq(back.gear.launch.MATERIAL_7, {g = 3, n = 1}, "round trip")
end)

T.test("gear startGear: the lowest gear with its over-rev speed >= 1.1 x v, else the highest; nil without k", function()
  local s = assert(GEAR.new({ratios = {4, 2, 1}, maxRPM = 1000}))
  -- over-rev speeds at k = 10: 0.97 * 1000 / (10 * ratio) = 24.25, 48.5, 97 m/s
  T.eq(GEAR.startGear(s, 10, 20), 1, "20 m/s: 1st (22 <= 24.25)")
  T.eq(GEAR.startGear(s, 10, 23), 2, "23 m/s: 2nd (25.3 > 24.25)")
  T.eq(GEAR.startGear(s, 10, 80), 3, "80 m/s: 3rd")
  T.eq(GEAR.startGear(s, 10, 200), 3, "past every gear: the highest")
  T.eq(GEAR.startGear(s, nil, 20), nil, "no k")
  T.eq(GEAR.startGear(s, 10, 0), nil, "no speed")
end)

T.test("gear: syncRelease holds the lever until the synchro's time (with margin), the cap and the fallbacks", function()
  local av = 250 -- rad/s: 1->2 at the limiter
  local need = av * GEAR.SYNC_MARGIN / GEAR.SYNC_RATE
  T.eq(GEAR.syncRelease(need * 0.9, av, nil, 0, nil), "wait", "under the time")
  T.eq(GEAR.syncRelease(need + 1e-6, av, nil, 0, nil), "go", "the default rate")
  T.eq(GEAR.syncRelease(need + 1e-6, -av, nil, 0, nil), "go", "a downshift's negative difference")
  T.eq(GEAR.syncRelease(need + 1e-6, av, 2500, 0, nil), "wait", "a slower synchro (the jbeam's maxSynchroRate)")
  T.eq(GEAR.syncRelease(2 * need + 1e-6, av, 2500, 0, nil), "go", "... twice the time")
  T.eq(GEAR.syncRelease(need + 1e-6, av, nil, 0.55, nil), "wait", "a worn synchro is slower (scale 0.7)")
  T.eq(GEAR.syncRelease(need / 0.7 + 1e-6, av, nil, 0.55, nil), "go", "... by its scale")
  T.eq(GEAR.syncRelease(0.01, av, nil, 0, 100), "nosync", "over maxSynchroRPMDifference: no time helps")
  T.eq(GEAR.syncRelease(0.01, 50, nil, 0, 100), "wait", "under the cap: the time")
  T.eq(GEAR.syncRelease(GEAR.SYNC_MAX_S, 1e6, nil, 0, nil), "go", "released at SYNC_MAX_S")
  T.eq(GEAR.syncRelease(GEAR.SYNC_FALLBACK_S * 0.5, nil, nil, nil, nil), "wait", "no AV: waits ...")
  T.eq(GEAR.syncRelease(GEAR.SYNC_FALLBACK_S, nil, nil, nil, nil), "go", "... SYNC_FALLBACK_S")
  T.eq(GEAR.syncRelease(0, 0, nil, 0, nil), "go", "no difference: at once")
  T.eq(GEAR.syncScale(0), 1, "new")
  T.eq(GEAR.syncScale(0.1), 1, "up to 0.1 (manualGearbox.lua:211)")
  T.near(GEAR.syncScale(0.55), 0.7, 1e-9, "half way")
  T.eq(GEAR.syncScale(1), 0.4, "worn out")
  T.eq(GEAR.syncScale(nil), 1, "unknown")
end)
