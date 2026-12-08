-- Fake car physics for the own driver tests (docs/v0.3-plan.md §3, §10).
-- W.gameLikeGE{car = opts} creates it (FC.new) before the vehicle VM, the
-- vehicle stubs get its APIs (FC.install), and sim.step's physics phase
-- integrates one frame (FC.step) after the extension hooks. A write in an
-- extension's updateGFX therefore moves the car only in the next frame, as
-- in the game (input.updateGFX maps it first, vehicle/main.lua:94-99).
--
-- Model (forces as accelerations; mass only scales downForceRaw):
--   * Front wheel angle d (right +) lags steering_input * maxWheelAngle
--     (steerTau); steering_input already went through the FILTER_AI rate
--     limit of the fake input module.
--   * Yaw rate r (right +) follows the kinematic bicycle with understeer,
--     u * tan(d) / (L * (1 + K * u^2)), within yawTau, capped where the
--     axles' lateral grip ends (the car plows wide).
--   * Velocity is a free 2D vector. Lateral tyre grip turns it towards the
--     heading (slipTau) within the friction circle each axle has left after
--     its longitudinal force (rearTracks: the rear axle's velocity, not the
--     centre's, as a slowly rolling car in a tight turn). Load moves between the axles with cgHeight.
--   * Throttle: accelMax, above accelMax * v = powerAccel the power limit
--     (reverseAccelMax in reverse). Brake torque per axle (brakeFront bias),
--     parking brake on the rear axle. Without ABS an axle whose brake
--     exceeds its grip locks: wheel speed 0, sliding friction muLocked
--     against the velocity, no lateral grip, until the brake drops under
--     the sliding force. With ABS the axle brakes at absGrip with slip
--     absSlip (the parking brake can still lock the rear). A driven axle
--     asked for more than its grip spins (half its lateral grip left; with
--     spinSlide a spinning rear axle has none, so the tail steps out).
--   * Rear axle without lateral grip (kicked, locked or spinning with
--     spinSlide): the yaw follows the axles' side forces instead, the
--     front's from its tyres' slip angle and a kicked rear's sliding
--     friction, and the same forces move the body sideways (car.slideForces
--     records the last substep's); a front wheel left straight spins the car,
--     one steered along the slide lets the rear's friction stop the yaw.
--     FC.kick starts one on purpose.
--   * Grade from the ground height field (fake_rays world); the car never
--     leaves the ground.
--   * Substeps of FC.PHYS_DT (the game's physics runs at 2000 Hz); pedals
--     and steering hold for the whole frame like the game's electrics.
-- Vehicle controller (after the base pedal copy in controller.updateGFX):
--   smoothShiftLogicAV = driven wheel AV * finalDrive through the nonlinear
--   smoother 5 (vehicleController.lua:465, 1024). Arcade only: pedal swap in
--   reverse, auto brake 0.3 below |AV| 5 without throttle, and the
--   neutral-gear selection with its 0.5 s delay: brake > 0, throttle <= 0,
--   AV <= 0.15 and airspeed < 2 select reverse, so locked wheels sliding
--   under 2 m/s do too (shiftLogic/manualGearbox.lua:235-307). Realistic:
--   none of these; the car stays in its gear (1 = drive).
-- Signs: obj:getYawAngularVelocity() > 0 when turning right (esc.lua:287
-- and :312 treat -getYawAngularVelocity() > 0 as turning left).
-- Gearbox (opts.gearbox, e.g. FC.MANUAL6; without it none of this exists and
-- the car is the direction-only one above): an engine with a piecewise
-- linear torque curve (rpm -> Nm) drives through ratios[gear] * finalDrive:
-- a = thr * T(rpm) * ratio * finalDrive / (wheelRadius * mass) through the
-- same axle grip and spin as above (accelMax and powerAccel unused), rpm =
-- driven wheel speed / wheelRadius * ratio * finalDrive. The fuel cut at
-- maxRPM - LIMITER_MARGIN; engineBrake Nm against the motion at throttle 0
-- with the clutch in. autoClutch keeps the rpm at idle + thr * (launchRPM -
-- idle) or more (a slipping clutch at a launch, no stall); without it a
-- realistic-mode wheel rpm under idle / 2 in gear stalls the engine. A
-- shift cuts the drive for shiftTime (isShifting), then the gear engages. A
-- wheel rpm over maxRPM in gear counts car.overRev frames (car.rpmMax the
-- highest). Realistic: gears only through mainController.shiftToGearIndex
-- (sequential +-1, gearboxSafety refuses an over-rev downshift as
-- manualGearbox.lua:189 and sequentialGearbox.lua:150); in arcade the call
-- switches to realistic first (vehicleController.lua:229). Arcade, and the
-- automatic types in D or S in either mode: up at ARCADE_UP * maxRPM, down
-- under ARCADE_DOWN * maxRPM, with the direction logic above. The automatic
-- types have a selector (spec.selector, default "D"; P and N put the box in
-- 0, R in -1): shiftToGearIndex selects the mode of FC.DCT_LOOKUP /
-- FC.CVT_LOOKUP (FC.selectIndex), electrics gear is getGearName's ("D",
-- "S<gear>", "M<gear>", "P", ...), arcade follows the direction (D / R / N);
-- spec.selectFail makes the call raise. Faults: stuck (shift
-- requests do nothing), stall = t (the engine dies t s into the run). Game
-- APIs: electrics gearIndex, isShifting, rpm, idlerpm, maxrpm, min/max
-- GearIndex, engineRunning; powertrain.getDevice("gearbox"/"mainEngine")
-- (getTorqueData() as combustionEngine.lua:25-240); settings.getValue
-- ("autoClutch"/"gearboxSafety"). Synchro (type manualGearbox, spec.synchro
-- ~= false; powertrain manualGearbox.lua:99-147, 199-245, shiftLogic
-- manualGearbox.lua:185-215, 519-557): clutchIn s after a shift starts the
-- box is in neutral (electrics and device gearIndex 0, car.gear kept, the
-- input shaft keeps its AV); shiftUpOnDown / shiftDownOnDown hold the lever
-- (the shift waits in neutral for shiftUpOnUp / shiftDownOnUp; a second
-- OnDown while held moves the target on), shiftToGearIndex syncs for two
-- frames only. At the engagement an AV difference over 50 rpm that
-- syncRate * scale(wear) * the sync time does not cover grinds: synchroWear
-- of the target += WEAR_COEF * syncInertia * (av^2 - 20^2) / 2 (the grinding
-- torque decelerates the shaft), isGrindingShift for that frame, gb.grinds.
-- A gearbox mode change during a shift of a manual box cuts it off
-- (gearboxBehaviorChanged, shiftLogic manualGearbox.lua:94-101): the box
-- stays in its gear (a simplification) and the desired index (gb.target)
-- stays, so the next lever press counts from it (:122, :155) until a shift
-- engages.
-- Device fields: gearRatios, gearIndex, outputAV1, inputAV, synchroWear,
-- shiftMaxSynchroRate, shiftMaxSynchroAVCapability (huge), isGrindingShift.
-- type "electric": no gearbox device and the direction-only drive; an
-- electricMotor device (powertrain.getDevicesByType) and the electric shift
-- logic's selector (shiftLogic electricMotor.lua: spec.selector, default
-- "D"; hShifterModeLookup = FC.CVT_LOOKUP; car.ev.sel, car.ev.selects):
-- realistic drives in the selector's direction (P / N none), arcade picks the
-- direction as above and the selector follows it; electrics gear = the mode
-- (spec.motor = false: no motor device).
-- Approximations: no Ackermann, roll, aero, ESC or TCS; one sliding friction
-- ratio for all surfaces; rolling resistance holds the car on grades under
-- ~1.2 %; sensors (g-forces) stay 0.
local R = require("fake_rays")

local FC = {}

local abs, min, max, sqrt, sin, cos, tan, exp, ceil, floor = math.abs, math.min, math.max, math.sqrt,
  math.sin, math.cos, math.tan, math.exp, math.ceil, math.floor

FC.G = 9.81
FC.PHYS_DT = 1 / 1000

-- Fake ground model ids (contactMaterialID1/2) and their peak friction.
FC.MATERIALS = {
  [10] = {name = "ASPHALT", mu = 1.0},
  [15] = {name = "DIRT", mu = 0.65},
  [21] = {name = "GRAVEL", mu = 0.55},
  [26] = {name = "ICE", mu = 0.2},
  [90] = {name = "GRIPPY", mu = 1.6}, -- racing tyres: the profile takes R 2 km at 111 m/s
}
FC.ASPHALT, FC.DIRT, FC.GRAVEL, FC.ICE, FC.GRIPPY = 10, 15, 21, 26, 90
FC.OVERHANG = 0.9 -- m of body beyond each axle

FC.DEFAULTS = {
  mass = 1500,
  wheelbase = 2.8,
  track = 1.6,
  frontWeight = 0.55,                 -- static front axle load share
  cgHeight = 0.55,
  wheelRadius = 0.33,
  finalDrive = 3.5,
  drive = "rear",                     -- "rear", "front" or "all"
  maxWheelAngle = math.rad(34),       -- front wheel angle at |steering_input| = 1
  steerTau = 0.05,
  understeerK = 0.0015,               -- s^2/m^2
  yawTau = 0.12,
  slipTau = 0.06,
  frontSlipPeak = math.rad(6),        -- front slip angle of the peak side force (slides)
  maxYawRate = 4,
  frictionCoefScale = 1,              -- getStaticFrictionCoef() = mu * this
  muLocked = 0.75,                    -- sliding / peak friction
  accelMax = 5,
  powerAccel = 130,                   -- m^2/s^3 (power per mass)
  reverseAccelMax = 3,
  brakeMax = 14,                      -- brake torque at full pedal, m/s^2
  brakeThermalEfficiency = 1,         -- scales the brake torque; every wheel reports it (wheels.lua 280)
  brakeFront = 0.65,
  parkingMax = 6,
  drag = 0.00045,                     -- a = drag * v^2
  rolling = 0.12,
  abs = true,
  absGrip = 0.9,
  absSlip = 0.12,
  arcadeAutoBrake = 0.3,
  spinSlide = false,                  -- a spinning rear axle loses all side grip (fishtail)
  airborne = nil,                     -- function(car) -> true: the wheels carry no load (a jump; vown cuts the throttle)
  wheelMaterial = nil,                -- function(i, car) -> material id of wheel i (0 FL, 1 FR, 2 RL, 3 RR); nil: the car's
  gear = 1,
  pedalTau = 0,                       -- s: the drive and the brake lag the pedals (first order)
}

-- A fast car (docs/v0.3.4-topspeed-plan.md 5), passed as `car = FC.FAST`
-- options: full throttle on flat asphalt tops out at ~115 m/s (powerAccel / v
-- = drag v^2 + rolling); the default car's top is ~64.8 m/s.
FC.FAST = {powerAccel = 260, drag = 0.00016}

-- A six-speed manual for `car = {gearbox = FC.MANUAL6}` (FC.gearbox(over)
-- copies it with overrides). Sized like the default car: the peak power,
-- 310 Nm at 6000 rpm = 194.8 kW, over 1500 kg is 129.9 m^2/s^3 (powerAccel
-- 130), well under maxRPM; 6th tops out near the default car's ~65 m/s.
-- rpm per m/s = ratio * finalDrive / wheelRadius * 30 / pi = 101.3 * ratio.
FC.MANUAL6 = {
  type = "manualGearbox",
  ratios = {3.4, 2.2, 1.6, 1.25, 1.0, 0.82},
  reverse = 3.3,
  idleRPM = 800,
  launchRPM = 2200,
  maxRPM = 7000,
  torque = {{0, 150}, {1000, 250}, {2000, 300}, {3500, 340}, {4500, 345}, {6000, 310}, {7000, 180}},
  shiftTime = 0.3,
  autoClutch = true,
  gearboxSafety = true,
  engineBrake = 40,
  stuck = false,
  stall = nil,
}
FC.LIMITER_MARGIN = 50 -- rpm under maxRPM where the fuel cut starts
FC.ARCADE_UP, FC.ARCADE_DOWN = 0.9, 0.35

-- A copy of `base` (default FC.MANUAL6) with the fields of `over`.
function FC.gearbox(over, base)
  local t = {}
  for k, v in pairs(base or FC.MANUAL6) do t[k] = v end
  for k, v in pairs(over or {}) do t[k] = v end
  return t
end

local function clamp(x, lo, hi) return min(max(x, lo), hi) end
local function sign(x) if x > 0 then return 1 elseif x < 0 then return -1 end return 0 end

-- filters.lua newTemporalSmoothing (rate towards zero = inRate, away = outRate).
local function linearSmoother(inRate, outRate) return {inRate = inRate, outRate = outRate, state = 0} end
local function linearGet(s, sample, dt)
  local st = s.state
  local dif = sample - st
  if dif == 0 then return st end
  local rate = dif * st >= 0 and s.outRate or s.inRate
  st = st + dif * min(rate * dt / abs(dif), 1)
  s.state = st
  return st
end

-- filters.lua newTemporalSmoothingNonLinear.
local function nonLinearGet(s, sample, dt)
  local ratedt = s.rate * dt
  s.state = s.state + (sample - s.state) * (ratedt / (1 + ratedt))
  return s.state
end

local function newAxle() return {locked = false, abs = false, spin = false, spinVel = 0, spinDir = 1, slip = 0, fx = 0} end

local function newShift() return {thr = linearSmoother(4, 10), brk = linearSmoother(4, 10), av = {rate = 5, state = 0}, timer = 0} end

-- opts: any FC.DEFAULTS key, plus x, y, heading (radians, 0 = +x, pi/2 =
-- +y = the fake world's north), speed (forward m/s), world (fake_rays
-- world: ground height and castRayStatic solids), surfaceAt(x, y) ->
-- material id (default asphalt).
function FC.new(game, opts)
  opts = opts or {}
  local p = {}
  for k, v in pairs(FC.DEFAULTS) do p[k] = v end
  for k, v in pairs(opts) do p[k] = v end
  local world = opts.world or R.newWorld()
  local car = {
    game = game, p = p, world = world, cast = R.caster(world),
    surfaceAt = opts.surfaceAt or function() return FC.ASPHALT end,
    x = opts.x or 0, y = opts.y or 0, th = opts.heading or math.pi / 2,
    vx = 0, vy = 0, r = 0, delta = 0, gear = p.gear,
    front = newAxle(), rear = newAxle(), shift = newShift(),
    axPrev = 0, rearFree = 0, ax = 0, ay = 0, avRaw = 0, frames = 0, brkPedal = 0,
  }
  local spec = p.gearbox
  if spec and spec.type ~= "electric" then car.gb = FC.newGearbox(spec) end
  if spec and spec.type == "electric" then
    car.ev = {sel = spec.selector or "D", selects = {}}
    car.gear = FC.SELECTOR_GEAR[car.ev.sel] or 1
  end
  if car.gb and car.gb.sel then car.gear = FC.SELECTOR_GEAR[car.gb.sel] or car.gear end
  local speed = opts.speed or 0
  car.vx, car.vy = cos(car.th) * speed, sin(car.th) * speed
  car.material = car.surfaceAt(car.x, car.y)
  car.mu = FC.muAt(car, car.x, car.y)
  FC.publish(car)
  return car
end

function FC.muAt(car, x, y)
  local m = FC.MATERIALS[car.surfaceAt(x, y)]
  return m and m.mu or FC.MATERIALS[FC.ASPHALT].mu
end

local function groundZ(car, x, y) return car.world.ground(x, y) end

-- Body frame helpers: forward (cos th, sin th), right (sin th, -cos th).
function FC.body(car)
  local c, s = cos(car.th), sin(car.th)
  local u = car.vx * c + car.vy * s
  local w = car.vx * s - car.vy * c
  return u, w, c, s
end

function FC.speed(car) return sqrt(car.vx * car.vx + car.vy * car.vy) end

-- Sideslip angle (radians, velocity relative to the heading), 0 when slow.
function FC.sideslip(car)
  local u, w = FC.body(car)
  if FC.speed(car) < 0.5 then return 0 end
  return math.atan2(w, abs(u))
end

-- Gearbox -------------------------------------------------------------------

local RPM_PER_AV = 30 / math.pi
local AUTO_TYPES = {automaticGearbox = true, dctGearbox = true, cvtGearbox = true}

-- The gearbox state of a spec (FC.MANUAL6's fields; missing ones from it).
function FC.newGearbox(spec)
  local d = FC.MANUAL6
  local function f(k) if spec[k] == nil then return d[k] end return spec[k] end
  local ratios = {}
  for i, r in ipairs(f("ratios")) do ratios[i] = r end
  ratios[0], ratios[-1] = 0, -f("reverse")
  local maxRPM = f("maxRPM")
  return {
    type = f("type"), ratios = ratios, n = #ratios, torque = f("torque"),
    idleRPM = f("idleRPM"), launchRPM = f("launchRPM"), maxRPM = maxRPM,
    limiterRPM = maxRPM - FC.LIMITER_MARGIN, shiftTime = f("shiftTime"),
    autoClutch = f("autoClutch") ~= false, stallProne = spec.stallProne == true, gearboxSafety = f("gearboxSafety") ~= false,
    engineBrake = f("engineBrake"), stuck = spec.stuck == true, stallAt = spec.stall,
    t = 0, rpm = f("idleRPM"), wheelRpm = 0, shifting = false, target = nil, left = 0,
    stalled = false, mode = nil, requests = 0, refused = 0,
    -- the automatic types' selector (spec.selector, default "D"); selectFail: shiftToGearIndex raises
    sel = AUTO_TYPES[f("type")] and (spec.selector or "D") or nil, selectFail = spec.selectFail == true,
    lookup = f("type") == "cvtGearbox" and FC.CVT_LOOKUP or FC.DCT_LOOKUP, selects = {},
    synchro = f("type") == "manualGearbox" and spec.synchro ~= false, clutchIn = spec.clutchIn or 0.06,
    syncRate = spec.syncRate or 5000, syncInertia = spec.syncInertia or 0.03, wear = {}, grinds = 0,
    held = false, direct = false, neutral = false, since = 0, nT = 0, inAV = 0,
  }
end

FC.WEAR_COEF = 0.000005 -- manualGearbox.lua:630's default synchroWearCoef
FC.SYNC_FREE_AV = 50 * math.pi / 30 -- manualGearbox.lua:626: maxClutchRPMDifference 50 rpm

-- The automatic types' selector (hShifterModeLookup: dctGearbox.lua:66,
-- cvtGearbox.lua:65) and the gear a selector mode puts the box in (nil: kept).
FC.DCT_LOOKUP = {[-1] = "R", [0] = "N", "P", "D", "S", "2", "1", "M1"}
FC.CVT_LOOKUP = {[-1] = "R", [0] = "N", "P", "D"}
FC.SELECTOR_GEAR = {P = 0, N = 0, R = -1}

-- shiftToGearIndex of an automatic type (dctGearbox.lua:278): the mode at
-- the index (an unknown one selects N), D / S / M1 engage a forward gear at
-- once (M1 becomes M<gear>). Realistic or arcade alike.
function FC.selectIndex(car, index)
  local gb = car.gb
  gb.requests = gb.requests + 1
  gb.selects[#gb.selects + 1] = index
  if gb.selectFail then error("fake: the selector cannot be set") end
  if gb.stuck then return false end
  local mode = gb.lookup[index] or "N"
  local g = FC.SELECTOR_GEAR[mode]
  if g then
    car.gear = g
  elseif car.gear < 1 then
    car.gear = 1
  end
  gb.shifting, gb.target = false, nil
  if mode == "M1" then mode = "M" .. tostring(math.max(car.gear, 1)) end
  gb.sel = mode
  return true
end

-- electrics.values.gear of an automatic type (getGearName: S<gear>, M<gear>, else the mode).
function FC.gearName(car)
  local sel = car.gb.sel
  if sel == "S" or sel:sub(1, 1) == "M" then return sel:sub(1, 1) .. tostring(car.gear) end
  return sel
end

-- Engine torque (Nm) at rpm: linear between the curve's points, flat beyond.
function FC.torqueAt(gb, rpm)
  local c = gb.torque
  if rpm <= c[1][1] then return c[1][2] end
  for i = 2, #c do
    local a, b = c[i - 1], c[i]
    if rpm <= b[1] then return a[2] + (b[2] - a[2]) * (rpm - a[1]) / (b[1] - a[1]) end
  end
  return c[#c][2]
end

-- Signed driven wheel speed (m/s along the heading) at forward speed u.
local function drivenWheelSpeed(car, u)
  local function axle(ax)
    if ax.locked then return 0 end
    if ax.spinVel > 0 then return u + ax.spinDir * ax.spinVel end
    return u
  end
  local d = car.p.drive
  if d == "front" then return axle(car.front) end
  if d == "all" then return (axle(car.front) + axle(car.rear)) / 2 end
  return axle(car.rear)
end

-- Engine rpm the driven wheels give in gear g (signed: < 0 against the gear).
function FC.wheelRpm(car, g, u)
  local gb, p = car.gb, car.p
  return drivenWheelSpeed(car, u) / p.wheelRadius * gb.ratios[g] * p.finalDrive * RPM_PER_AV
end

-- Drive acceleration of a gearbox car (signed along the heading); updates
-- the engine rpm.
local function gearDrive(car, u, thr)
  local gb, p, g = car.gb, car.p, car.gear
  if gb.stalled then gb.rpm, gb.wheelRpm = 0, 0 return 0 end
  if gb.shifting or g == 0 then
    if g == 0 then gb.rpm = gb.idleRPM + max(thr, 0) * (gb.limiterRPM - gb.idleRPM) * 0.5 end
    return 0
  end
  local wr = FC.wheelRpm(car, g, u)
  gb.wheelRpm = wr
  if car.electrics.values.clutchRatio == 0 then
    gb.rpm = gb.idleRPM + thr * (gb.launchRPM - gb.idleRPM)
    return 0
  end
  local rpm, engaged = wr, true
  -- The Junker's auto clutch allows the wheels to drag rpm below idle off
  -- throttle. Keep the default fake's launch behaviour when applying power.
  if gb.autoClutch and not (gb.stallProne and thr <= 0) then
    if wr < gb.launchRPM then
      rpm = max(wr, gb.idleRPM + max(thr, 0) * (gb.launchRPM - gb.idleRPM))
      engaged = wr >= gb.idleRPM
    end
  elseif gb.mode ~= "arcade" and wr < gb.idleRPM / 2 then
    gb.stalled, gb.rpm = true, 0
    return 0
  end
  gb.rpm = rpm
  local tq = 0
  if thr > 0 then
    if rpm < gb.limiterRPM then tq = thr * FC.torqueAt(gb, rpm) end
  elseif engaged and wr > gb.idleRPM then
    tq = -gb.engineBrake
  end
  return tq * gb.ratios[g] * p.finalDrive / (p.wheelRadius * p.mass)
end

-- Starts a shift to gear `to` (the drive is cut for shiftTime).
local function startShift(car, to, lever)
  local gb = car.gb
  if to == car.gear and not gb.shifting then return end
  if lever and gb.shifting and gb.held then gb.target = to return end
  gb.shifting, gb.target, gb.left = true, to, gb.shiftTime
  gb.held, gb.direct, gb.neutral, gb.since, gb.nT = lever == true and gb.synchro, not lever, false, 0, 0
end

-- The synchro at the engagement of gear `to` (see the header): grinding wears it.
local function engage(car, to, dt)
  local gb = car.gb
  gb.neutral = false
  if not gb.synchro or to == 0 or not gb.device then return end
  local avail = gb.direct and 2 * dt or gb.nT
  local av = abs(FC.wheelRpm(car, to, FC.body(car)) / RPM_PER_AV - gb.inAV)
  local w = gb.wear[to] or 0
  local k = w <= 0.1 and 1 or (w >= 1 and 0.4 or 1 - (w - 0.1) / 0.9 * 0.6)
  if av <= FC.SYNC_FREE_AV * k or avail * gb.syncRate * k >= av then return end
  gb.wear[to] = min(w + FC.WEAR_COEF * gb.syncInertia * max(av * av - 400, 0) / 2, 1)
  gb.grinds = gb.grinds + 1
  gb.device.isGrindingShift = true
end

-- mainController.shiftToGearIndex(index) of the fake gearbox: true when a
-- shift starts. Sequential: one step at a time (index 0 only from +-1);
-- gearboxSafety keeps the gear when the new one would over-rev the engine.
function FC.shiftToGearIndex(car, index, lever)
  local gb = car.gb
  gb.requests = gb.requests + 1
  if gb.stuck or type(index) ~= "number" then return false end
  local prev = gb.shifting and gb.target or car.gear
  if gb.type == "sequentialGearbox" then
    if index == 0 and abs(prev) > 1 then return false end
    index = clamp(index, prev - 1, prev + 1)
  end
  local gi = clamp(floor(index), -1, gb.n)
  if gb.gearboxSafety and gi ~= 0 then
    local u = FC.body(car)
    if FC.wheelRpm(car, gi, u) > gb.maxRPM then gb.refused = gb.refused + 1 return false end
  end
  if gi == prev then return false end
  startShift(car, gi, lever)
  return true
end

local function driveAccel(car, u, thr)
  if car.gb then return gearDrive(car, u, thr) end
  local p, g = car.p, car.gear
  if g == 0 or thr <= 0 then return 0 end
  if g < 0 then return -thr * p.reverseAccelMax end
  return thr * min(p.accelMax, p.powerAccel / max(abs(u), 1))
end

-- One axle: brake (main + parking, magnitudes) and drive (signed along the
-- heading). Returns the propulsive force, the dissipative force magnitude
-- and the lateral grip left; updates the axle's lock/ABS/spin state.
local function solveAxle(car, ax, cap, drive, brakeMain, brakePark, u, speed, h)
  local p = car.p
  local b = brakeMain + brakePark
  local lockable = p.abs and brakePark or b
  if ax.locked then
    if lockable < p.muLocked * cap * 0.95 or speed < 0.05 then ax.locked = false end
  elseif lockable > cap and abs(u) > 0.3 then
    ax.locked = true
  end
  ax.abs, ax.spin = false, false
  if ax.locked then
    ax.spinVel, ax.slip, ax.fx = 0, 1, -sign(u) * p.muLocked * cap
    return 0, p.muLocked * cap, 0
  end
  local diss = min(b, cap)
  if p.abs and car.brkPedal > 0.1 and abs(u) > 0.3 and b > cap * p.absGrip then
    ax.abs, diss = true, cap * p.absGrip
  end
  local prop = drive
  local avail = sqrt(max(0, cap * cap - diss * diss))
  if abs(drive) > avail then
    ax.spin, ax.spinDir, prop = true, sign(drive), sign(drive) * avail * 0.9
    ax.spinVel = min(ax.spinVel + 20 * h, 15)
  else
    ax.spinVel = max(ax.spinVel - 40 * h, 0)
  end
  local fx = prop - sign(u) * diss
  ax.fx = fx
  local lat = sqrt(max(0, cap * cap - fx * fx))
  if ax.spin then lat = lat * 0.5 end
  if ax.abs then ax.slip = p.absSlip else ax.slip = 0.08 * abs(fx) / max(cap, 1e-9) end
  return prop, diss, lat
end

local function substep(car, h, thr, brk, pbrk, steerGain)
  local p, G = car.p, FC.G
  local u, w, c, s = FC.body(car)
  local speed = FC.speed(car)
  local L = p.wheelbase
  local gmu = car.mu * G
  local shareF = clamp(p.frontWeight - car.axPrev * p.cgHeight / (L * G), 0.15, 0.85)
  local shareR = 1 - shareF
  local capF, capR = gmu * shareF, gmu * shareR

  local aDrive = driveAccel(car, u, thr)
  local splitF = p.drive == "front" and 1 or (p.drive == "all" and shareF or 0)
  local bMain = brk * p.brakeMax * p.brakeThermalEfficiency
  local propF, dissF, latF = solveAxle(car, car.front, capF, aDrive * splitF, bMain * p.brakeFront, 0, u, speed, h)
  local propR, dissR, latR = solveAxle(car, car.rear, capR, aDrive * (1 - splitF),
    bMain * (1 - p.brakeFront), pbrk * p.parkingMax, u, speed, h)
  local rearSpinSlide = p.spinSlide and car.rear.spin
  if car.rearFree > 0 or rearSpinSlide then latR = 0 end
  car.axPrev = car.front.fx + car.rear.fx

  -- Yaw rate.
  local kappa = car.front.locked and 0 or tan(car.delta) / (L * (1 + p.understeerK * u * u))
  local rTarget = u * kappa
  local uAbs = max(abs(u), 0.5)
  local rearGone = car.rear.locked or car.rearFree > 0 or rearSpinSlide
  -- Steady lateral accel the gripping axles allow (each carries its share).
  local aYmax = rearGone and latF / shareF or (car.front.locked and latR / shareR or min(latF / shareF, latR / shareR))
  aYmax = aYmax * 0.98
  if abs(rTarget) * uAbs > aYmax then rTarget = sign(rTarget) * aYmax / uAbs end
  local slideAY = nil -- the slide's lateral acceleration from the axle forces
  car.slideForces = nil
  if car.front.locked and rearGone then
    car.r = car.r * exp(-h / 0.6)
  elseif rearGone and speed > 2 then
    -- A slide turns the car by the axles' side forces (yaw inertia as two
    -- masses on the axles, Iz = m lf lr: r' = F_f / lr - F_r / lf). The
    -- front's follows its tyres' slip angle (wheel angle minus the axle's
    -- travel direction), linear up to frontSlipPeak, at most the grip it has
    -- left: a wheel left straight in a slide pushes the nose further round,
    -- one pointing along the slide does not. The sliding rear rubs at
    -- muLocked within the friction circle its drive or brake leaves, against
    -- its sideways motion (none when it locks or spins: the old spin cases).
    local lf, lr = L * (1 - p.frontWeight), L * p.frontWeight
    local alphaF = car.delta - math.atan2(w + car.r * lf, uAbs)
    local fF = latF * clamp(alphaF / p.frontSlipPeak, -1, 1)
    local slideR = (car.rear.locked or car.rear.spin) and 0
      or sqrt(max(0, (p.muLocked * capR) ^ 2 - car.rear.fx ^ 2))
    local fR = -slideR * clamp((w - car.r * lr) / 0.5, -1, 1)
    local rDot = fF / lr - fR / lf
    car.r = car.r + rDot * h
    -- The same forces move the body sideways (in body axes w' = aY - u r).
    slideAY = fF + fR
    car.slideForces = {fF = fF, fR = fR, aY = slideAY, rDot = rDot}
  else
    car.r = car.r + (rTarget - car.r) * min(h / p.yawTau, 1)
  end
  car.r = clamp(car.r, -p.maxYawRate, p.maxYawRate)

  -- Lateral grip turns the velocity towards the heading (gripping axles; a
  -- slide uses its axle forces).
  local latTot = latF + latR
  local wRoll = p.rearTracks and car.r * p.wheelbase * p.frontWeight or 0
  local aY = slideAY or clamp(u * car.r - (w - wRoll) / p.slipTau, -latTot, latTot)

  -- Grade along the heading.
  local rise = groundZ(car, car.x + c * 0.5, car.y + s * 0.5) - groundZ(car, car.x - c * 0.5, car.y - s * 0.5)
  local aLong = propF + propR - G * rise - wRoll * car.r -- (the steered front wheels' share: no speed out of the turn)

  local vx = car.vx + (aLong * c + aY * s) * h
  local vy = car.vy + (aLong * s - aY * c) * h
  local s1 = sqrt(vx * vx + vy * vy)
  local diss = dissF + dissR + p.rolling + p.drag * s1 * s1
  if s1 > 0 then
    local k = max(0, s1 - diss * h) / s1
    vx, vy = vx * k, vy * k
  end
  car.vx, car.vy = vx, vy
  car.x, car.y = car.x + vx * h, car.y + vy * h
  car.th = car.th - car.r * h
  car.delta = car.delta + (steerGain - car.delta) * (1 - exp(-h / p.steerTau))
  if car.rearFree > 0 then car.rearFree = max(car.rearFree - h, 0) end
end

-- Wheel slip, speed and AV from the axle states (after a frame).
local function updateWheels(car)
  local wheels = car.wheels
  if not wheels then return end
  local u, w = FC.body(car)
  local p = car.p
  local axles = {car.front, car.front, car.rear, car.rear}
  local shareF = clamp(p.frontWeight - car.axPrev * p.cgHeight / (p.wheelbase * FC.G), 0.15, 0.85)
  local lf, lr = p.wheelbase * (1 - p.frontWeight), p.wheelbase * p.frontWeight
  local sideF = abs(-u * sin(car.delta) + (w + car.r * lf) * cos(car.delta))
  local sideR = abs(w - car.r * lr)
  local avSum, avN = 0, 0
  for i = 0, 3 do
    local wd, ax = wheels[i], axles[i + 1]
    local ws
    if ax.locked then ws = 0
    elseif ax.abs then ws = u * (1 - p.absSlip)
    elseif ax.spinVel > 0 then ws = u + ax.spinDir * ax.spinVel
    else ws = u + sign(ax.fx) * ax.slip * abs(u) end
    wd.wheelSpeed = ws
    wd.angularVelocity = ws / wd.radius
    wd.lastSlip = abs(ws - u)
    wd.lastSideSlip = i < 2 and sideF or sideR
    local share = i < 2 and shareF or 1 - shareF
    wd.downForceRaw = (p.airborne and p.airborne(car)) and 0 or p.mass * FC.G * share / 2
    local mat = p.wheelMaterial and p.wheelMaterial(i, car) or car.material -- mixed contact (grip tests)
    wd.contactMaterialID1, wd.contactMaterialID2 = mat, mat
    wd.absActive = ax.abs
    wd.brakeThermalEfficiency = p.brakeThermalEfficiency
    local driven = p.drive == "all" or (p.drive == "front") == (i < 2)
    wd.isPropulsed = driven -- as the game's wheels: the axle the drivetrain drives
    if driven then avSum, avN = avSum + wd.angularVelocity, avN + 1 end
  end
  car.avRaw = avN > 0 and avSum / avN * p.finalDrive or 0
end

-- game.veh (what obj:getPosition/getVelocity/... and the GE vehicle read).
function FC.publish(car)
  local game = car.game
  local c, s = cos(car.th), sin(car.th)
  local z = groundZ(car, car.x, car.y)
  local gx = (groundZ(car, car.x + 0.5, car.y) - groundZ(car, car.x - 0.5, car.y))
  local gy = (groundZ(car, car.x, car.y + 0.5) - groundZ(car, car.x, car.y - 0.5))
  local fz = gx * c + gy * s
  local fl = sqrt(1 + fz * fz)
  local nl = sqrt(gx * gx + gy * gy + 1)
  local u = FC.body(car)
  game.veh.pos = {car.x, car.y, z}
  -- 5k: an optional ref node beside the body's lateral centre (p.refLat m,
  -- left +; default 0): obj:getPosition() is the ref node, car.x / car.y and
  -- obj:getCenterPosition() the body's true centre.
  game.veh.centre = {car.x, car.y, z}
  local rl = car.p.refLat or 0
  if rl ~= 0 then game.veh.pos = {car.x - s * rl, car.y + c * rl, z} end
  game.veh.vel = {car.vx, car.vy, u * fz}
  game.veh.dir = {c / fl, s / fl, fz / fl}
  game.veh.up = {-gx / nl, -gy / nl, 1 / nl}
end

-- One frame of physics (sim.step's physics phase).
function FC.step(car, dt)
  local vals = car.electrics.values
  local thr, brk = clamp(vals.throttle or 0, 0, 1), clamp(vals.brake or 0, 0, 1)
  local pbrk = clamp(vals.parkingbrake or 0, 0, 1)
  local steering = clamp(vals.steering_input or 0, -1, 1)
  local steerGain = car.p.steerAngle and car.p.steerAngle(steering) or steering * car.p.maxWheelAngle
  -- the engine's torque and the brake pressure follow the pedals with a lag
  -- (pedalTau s, first order; 0: at once)
  local tau = car.p.pedalTau or 0
  if tau > 0 then
    local k = min(1, dt / tau)
    car.thrLag = (car.thrLag or thr) + (thr - (car.thrLag or thr)) * k
    car.brkLag = (car.brkLag or brk) + (brk - (car.brkLag or brk)) * k
    thr, brk = car.thrLag, car.brkLag
  end
  car.brkPedal = brk
  car.material = car.surfaceAt(car.x, car.y)
  car.mu = FC.muAt(car, car.x, car.y)
  local n = max(1, ceil(dt / FC.PHYS_DT - 1e-9))
  local h = dt / n
  local vx0, vy0 = car.vx, car.vy
  local gb = car.gb
  if gb then
    gb.t = gb.t + dt
    if gb.stallAt and gb.t >= gb.stallAt then gb.stalled = true end
  end
  for _ = 1, n do substep(car, h, thr, brk, pbrk, steerGain) end
  if gb and not gb.stalled and not gb.shifting and car.gear ~= 0 then
    local wr = FC.wheelRpm(car, car.gear, (FC.body(car)))
    car.rpmMax = max(car.rpmMax or 0, wr)
    if wr > gb.maxRPM then car.overRev = (car.overRev or 0) + 1 end
  end
  local _, _, c, s = FC.body(car)
  local dvx, dvy = (car.vx - vx0) / dt, (car.vy - vy0) / dt
  car.ax, car.ay = dvx * c + dvy * s, dvx * s - dvy * c
  car.frames = car.frames + 1
  updateWheels(car)
  FC.publish(car)
  vals.wheelspeed = (car.wheels[0].wheelSpeed + car.wheels[1].wheelSpeed + car.wheels[2].wheelSpeed
    + car.wheels[3].wheelSpeed) / 4
  vals.airspeed = FC.speed(car)
  local anyAbs = car.front.abs or car.rear.abs
  vals.absActive = anyAbs
end

-- Vehicle controller additions (runs after the base pedal copy).
function FC.controller(car, vals, mode, dt)
  local sh, p = car.shift, car.p
  local thrIn, brkIn = vals.throttle or 0, vals.brake or 0
  local thrS = linearGet(sh.thr, thrIn, dt)
  local brkS = linearGet(sh.brk, brkIn, dt)
  local av = nonLinearGet(sh.av, car.avRaw, dt)
  local thr, brk, g = thrIn, brkIn, car.gear
  car.arcadeSwitched = false
  if mode == "arcade" then
    if (g < 0 and av <= 0.8) or (g <= 0 and av < -1) then
      thr, brk = brk, thr
      car.arcadeSwitched = true
    end
    sh.timer = max(sh.timer - dt, 0)
    if abs(g) <= 1 and sh.timer <= 0 then
      -- (an electric car's P: not on the frame it drops to N, electricMotor.lua:350)
      if abs(av) < 5 and thr <= 0 and not (car.ev and car.ev.sel == "P") then brk = max(brk, p.arcadeAutoBrake) end
      if thrS > 0 and brkS <= 0 and av > -1 and g < 1 then
        g, sh.timer = 1, 0.5
      elseif brkS > 0 and thrS <= 0 and av <= 0.15 and (vals.airspeed or 0) < 2 and g > -1 then
        g, sh.timer = -1, 0.5
      end
    end
  end
  if car.gb then
    if car.gb.type == "manualGearbox" then vals.clutchRatio = 1 - (vals.clutchOverride or vals.clutch or 0) end
    g = FC.gearboxController(car, vals, mode, dt, g)
  end
  if car.ev and mode == "arcade" then
    -- the arcade logic picks the direction, the selector follows (electricMotor.lua:334-390)
    local ev = car.ev
    if g > 0 then ev.sel = "D" elseif g < 0 then ev.sel = "R" elseif ev.sel ~= "P" then ev.sel = "N" end
    -- P at a standstill without throttle drops to N at once (:354, ignition on), no brake on that frame
    if ev.sel == "P" and abs(av) < 5 and thrS <= 0 then ev.sel = "N" end
  end
  -- realistic P holds the car with the auto brake (electricMotor.lua:409)
  if car.ev and mode ~= "arcade" and car.ev.sel == "P" then brk = max(brk, p.arcadeAutoBrake) end
  car.gear = g
  vals.throttle, vals.brake = thr, brk
  vals.smoothShiftLogicAV = av
  vals.gearIndex = (car.gb and car.gb.neutral) and 0 or g
  vals.gear = vals.gearIndex < 0 and "R" or (vals.gearIndex == 0 and "N" or tostring(g))
  if car.gb and car.gb.sel then vals.gear = FC.gearName(car) end
  if car.ev then vals.gear = car.ev.sel end
  vals.hasABS = p.abs
end

-- The gearbox's frame in the controller phase: a direction change of the
-- arcade logic above (g ~= car.gear) engages at once and ends a shift; a
-- running shift engages after shiftTime; the automatic shifting (arcade,
-- automatic types); the electrics. Returns the gear.
function FC.gearboxController(car, vals, mode, dt, g)
  local gb = car.gb
  gb.mode = mode
  if gb.device then gb.device.isGrindingShift = false end
  if g ~= car.gear then
    gb.shifting, gb.target, gb.held, gb.neutral = false, nil, false, false
  elseif gb.shifting then
    gb.left = gb.left - dt
    gb.since = gb.since + dt
    if gb.neutral then
      gb.nT = gb.nT + dt
    elseif gb.synchro and gb.since >= gb.clutchIn then
      gb.neutral, gb.nT, gb.inAV = true, 0, gb.rpm / RPM_PER_AV
    end
    if gb.left <= 0 and not gb.held then
      engage(car, gb.target, dt)
      g, gb.shifting, gb.target = gb.target, false, nil
    end
  end
  car.gear = g
  if gb.sel and mode == "arcade" then
    -- the arcade logic picks the direction (automaticGearbox.lua:166-176)
    if g > 0 and gb.sel ~= "D" and gb.sel ~= "S" then gb.sel = "D"
    elseif g < 0 then gb.sel = "R"
    elseif g == 0 and gb.sel ~= "P" then gb.sel = "N" end
  end
  local autoShift = mode == "arcade" or (AUTO_TYPES[gb.type] and (gb.sel == "D" or gb.sel == "S"))
  if autoShift and not gb.shifting and g >= 1 and not gb.stalled then
    local u = FC.body(car)
    local rpm = FC.wheelRpm(car, g, u)
    if g < gb.n and rpm >= FC.ARCADE_UP * gb.maxRPM then
      startShift(car, g + 1)
    elseif g > 1 and rpm < FC.ARCADE_DOWN * gb.maxRPM
      and FC.wheelRpm(car, g - 1, u) <= FC.ARCADE_UP * gb.maxRPM then
      startShift(car, g - 1)
    end
  end
  vals.isShifting = gb.shifting
  vals.rpm = gb.stalled and 0 or gb.rpm
  vals.idlerpm, vals.maxrpm = gb.idleRPM, gb.maxRPM
  vals.minGearIndex, vals.maxGearIndex = -1, gb.n
  vals.engineRunning = gb.stalled and 0 or 1
  if gb.device then
    local d = gb.device
    d.gearIndex = gb.neutral and 0 or g
    d.outputAV1 = FC.wheelRpm(car, 1, FC.body(car)) / gb.ratios[1] / RPM_PER_AV
    d.inputAV = gb.neutral and gb.inAV or gb.rpm / RPM_PER_AV
  end
  if gb.engine then gb.engine.isStalled = gb.stalled end
  return g
end

-- Light reset (W.resetVehicle): the car stops where it is.
function FC.reset(car)
  car.vx, car.vy, car.r, car.axPrev, car.rearFree = 0, 0, 0, 0, 0
  car.front, car.rear, car.shift = newAxle(), newAxle(), newShift()
  car.avRaw = 0
  local gb = car.gb
  if gb then
    gb.shifting, gb.target, gb.stalled, gb.rpm = false, nil, false, gb.idleRPM
    gb.held, gb.neutral = false, false
  end
  updateWheels(car)
  FC.publish(car)
end

-- Test hooks ---------------------------------------------------------------

-- Puts the car at (x, y) facing `heading` at forward `speed`.
function FC.place(car, x, y, heading, speed)
  car.x, car.y, car.th = x, y, heading or car.th
  speed = speed or 0
  car.vx, car.vy, car.r = cos(car.th) * speed, sin(car.th) * speed, 0
  FC.publish(car)
end

-- Adds yaw rate (rad/s, right +) and takes the rear axle's lateral grip for
-- `seconds` (a snap oversteer).
function FC.kick(car, yawRate, seconds)
  car.r = car.r + yawRate
  car.rearFree = seconds or 0.5
end

-- Wheel nodes (inner = node1, outer = node2) and their body offsets.
local WHEELS = {
  {name = "FL", front = true, side = -1}, {name = "FR", front = true, side = 1},
  {name = "RL", front = false, side = -1}, {name = "RR", front = false, side = 1},
}

-- Adds the car's APIs to the vehicle stubs (fake_world.lua vehicleStubs).
function FC.install(car, stubs, vec3)
  local game, p = car.game, car.p
  car.electrics = stubs.electrics
  local nodes = {}
  for i = 0, 3 do
    local def = WHEELS[i + 1]
    local wd = stubs.wheels.wheels[i] or {}
    stubs.wheels.wheels[i] = wd
    wd.name, wd.radius, wd.hasTire, wd.isBroken, wd.wheelDir = def.name, p.wheelRadius, true, false, 1
    wd.node1, wd.node2 = 1000 + i * 2, 1001 + i * 2
    nodes[wd.node1] = {wheel = def, outer = false}
    nodes[wd.node2] = {wheel = def, outer = true}
  end
  car.wheels = stubs.wheels.wheels
  updateWheels(car)
  local vals = stubs.electrics.values
  vals.hasABS, vals.smoothShiftLogicAV, vals.gearIndex = p.abs, 0, car.gear
  vals.gear = car.gear < 0 and "R" or (car.gear == 0 and "N" or tostring(car.gear))

  local o = stubs.obj
  function o:getYawAngularVelocity() return car.r end
  function o:getGroundSpeed() return FC.speed(car) end
  function o:getSmoothRefVelocityXYZ() return car.vx, car.vy, game.veh.vel[3] end
  function o:getStaticFrictionCoef() return car.mu * p.frictionCoefScale end
  function o:castRayStatic(origin, dir, len)
    assert(type(origin) == "cdata" and type(dir) == "cdata", "castRayStatic expects vec3 arguments")
    return car.cast(origin, dir, len)
  end
  -- Body size: FC.OVERHANG beyond each axle, the tyres' width beyond the track.
  local front = p.wheelbase * (1 - p.frontWeight) + FC.OVERHANG
  function o:getInitialLength() return p.wheelbase + 2 * FC.OVERHANG end
  function o:getInitialWidth() return p.track + 0.25 end
  -- The front bumper's centre at road level (the game AI's ego.pos).
  function o:getFrontPosition()
    local x, y = car.x + cos(car.th) * front, car.y + sin(car.th) * front
    return vec3(x, y, groundZ(car, x, y))
  end
  -- 5k: the body's centre (the ref node is p.refLat to its left).
  function o:getCenterPosition()
    local q = game.veh.centre
    return vec3(q[1], q[2], q[3])
  end
  -- World offset of a node from the reference node (the car's position).
  function o:getNodePosition(id)
    local n = assert(nodes[id], "unknown node " .. tostring(id))
    local L = p.wheelbase
    local along = n.wheel.front and L * (1 - p.frontWeight) or -L * p.frontWeight
    local across = n.wheel.side * (p.track / 2 + (n.outer and 0.1 or -0.1)) + (p.refLat or 0)
    local c, s = cos(car.th), sin(car.th)
    return vec3(along * c + across * s, along * s - across * c, 0)
  end
  -- Cosine between the planar node1 -> node2 vector and the car's right
  -- vector: the axle of a front wheel turns with the wheel angle.
  function o:nodeVecPlanarCosRightForward(id1, id2)
    local a, b = assert(nodes[id1], "unknown node"), assert(nodes[id2], "unknown node")
    assert(a.wheel == b.wheel, "nodes of different wheels")
    local outward = a.outer and -1 or 1
    local angle = a.wheel.front and car.delta or 0
    return a.wheel.side * outward * cos(angle)
  end

  stubs.v = {data = {input = {steeringWheelLock = game.steeringLock}}}
  stubs.vec3 = vec3 -- the game's global (lua/common/mathlib.lua)
  stubs.particles = {getMaterialsParticlesTable = function()
    local t = {}
    for id, m in pairs(FC.MATERIALS) do t[id] = {name = m.name} end
    return t
  end}

  if p.gearbox then FC.installGearbox(car, stubs) end

  local controller = stubs.controller
  local base = controller.updateGFX
  function controller.updateGFX(dt)
    base(dt)
    FC.controller(car, stubs.electrics.values, controller.mainController.gearboxMode, dt)
  end
end

-- The gearbox's game APIs (only with opts.gearbox): the mainController's
-- shift calls, powertrain devices, settings.
function FC.installGearbox(car, stubs)
  local gb, main = car.gb, stubs.controller.mainController
  local autoClutch = car.p.gearbox.autoClutch ~= false
  local safety = car.p.gearbox.gearboxSafety ~= false
  stubs.settings = {getValue = function(name, default)
    if name == "autoClutch" then return autoClutch end
    if name == "gearboxSafety" then return safety end
    return default
  end}
  local devices = {}
  if gb then
    local function toRealistic()
      if main.gearboxMode == "arcade" then main.setGearboxMode("realistic") end
    end
    function main.shiftToGearIndex(index)
      if gb.sel then return FC.selectIndex(car, index) end
      toRealistic()
      return FC.shiftToGearIndex(car, index)
    end
    function main.shiftUpOnDown() toRealistic() return FC.shiftToGearIndex(car, (gb.target or car.gear) + 1, true) end
    function main.shiftDownOnDown() toRealistic() return FC.shiftToGearIndex(car, (gb.target or car.gear) - 1, true) end
    function main.shiftUpOnUp() gb.held = false end
    if gb.type == "manualGearbox" then
      local setMode = main.setGearboxMode
      function main.setGearboxMode(mode)
        if gb.shifting then gb.shifting, gb.held, gb.neutral = false, false, false end
        return setMode(mode)
      end
    end
    main.shiftDownOnUp = main.shiftUpOnUp
    gb.device = {type = gb.type, gearRatios = gb.ratios, gearIndex = car.gear, minGearIndex = -1, maxGearIndex = gb.n}
    if gb.synchro then
      local rate, cap = {}, {}
      for i = -1, gb.n do rate[i], cap[i], gb.wear[i] = gb.syncRate, math.huge, 0 end
      gb.device.synchroWear, gb.device.shiftMaxSynchroRate, gb.device.shiftMaxSynchroAVCapability = gb.wear, rate, cap
      gb.device.isGrindingShift = false
    end
    gb.engine = {name = "mainEngine", maxRPM = gb.maxRPM, idleRPM = gb.idleRPM, isStalled = false}
    -- As combustionEngine.lua:25-240: torque and power (hp) per 1 rpm at
    -- index rpm + 1 below maxRPM, the final curve first.
    function gb.engine:getTorqueData()
      local torque, power, maxT, maxTR, maxP, maxPR = {}, {}, 0, 0, 0, 0
      for k = 0, gb.maxRPM - 1 do
        local t = FC.torqueAt(gb, k)
        torque[k + 1], power[k + 1] = t, t * k * 0.0001404345295653085
        if t > maxT then maxT, maxTR = t, k + 1 end
        if power[k + 1] > maxP then maxP, maxPR = power[k + 1], k + 1 end
      end
      return {maxRPM = gb.maxRPM, curves = {{torque = torque, power = power, name = "NA", priority = 10}},
        maxTorque = maxT, maxPower = maxP, maxTorqueRPM = maxTR, maxPowerRPM = maxPR, finalCurveName = 1}
    end
    devices.gearbox, devices.mainEngine = gb.device, gb.engine
    local vals = stubs.electrics.values
    vals.isShifting, vals.rpm, vals.idlerpm, vals.maxrpm = false, gb.rpm, gb.idleRPM, gb.maxRPM
    vals.minGearIndex, vals.maxGearIndex, vals.engineRunning = -1, gb.n, 1
    if gb.sel then vals.gear, vals.gearIndex = FC.gearName(car), car.gear end
  end
  if car.ev then
    local ev = car.ev
    -- shiftLogic electricMotor.lua:170 (realistic; arcade switches to realistic first): the mode at
    -- the index, an unknown one N; P and N no drive, R reverse, D forward
    function main.shiftToGearIndex(index)
      if main.gearboxMode == "arcade" then main.setGearboxMode("realistic") end
      ev.selects[#ev.selects + 1] = index
      local m = FC.CVT_LOOKUP[index] or "N"
      ev.sel, car.gear = m, FC.SELECTOR_GEAR[m] or 1
    end
    -- (spec.motor = false: no motor device either, as a car with neither)
    if car.p.gearbox.motor ~= false then devices.mainMotor = {type = "electricMotor", name = "mainMotor"} end
    stubs.electrics.values.gear = ev.sel
  end
  stubs.powertrain = {getDevice = function(name) return devices[name] end,
    getDevicesByType = function(t)
      local out = {}
      for _, d in pairs(devices) do if d.type == t then out[#out + 1] = d end end
      return out
    end}
end

-- Frame time generator for game.frameDt: fps wanders between minFps and
-- maxFps with per-frame jitter (deterministic for a seed).
function FC.frameDts(seed, minFps, maxFps)
  local state = (seed or 1) % 2147483646 + 1
  local function rnd()
    state = (state * 16807) % 2147483647
    return state / 2147483647
  end
  minFps, maxFps = minFps or 24, maxFps or 68
  local fps = (minFps + maxFps) / 2
  return function()
    fps = clamp(fps + (rnd() - 0.5) * 10, minFps, maxFps)
    return 1 / clamp(fps * (1 + (rnd() - 0.5) * 0.3), minFps, maxFps)
  end
end

return FC
