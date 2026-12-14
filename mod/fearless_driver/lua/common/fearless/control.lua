-- fearless/control: steering and pedal control laws (docs/v0.3-plan.md 5.2, 5.3).
-- Pure maths. Sign convention: right-positive (alpha, curvature, yaw rate r and
-- steering input > 0 = right, the game's input convention).
local P = require("fearless/path")

local M = {}

local sqrt, abs, sin, atan2, tan, max, min = math.sqrt, math.abs, math.sin, math.atan2, math.tan,
  math.max, math.min

local function clamp(x, lo, hi)
  if x < lo then return lo elseif x > hi then return hi end
  return x
end

local function num(x, default)
  if type(x) ~= "number" or x ~= x or x == math.huge or x == -math.huge then return default end
  return x
end

-- Pure-pursuit look-ahead distance (m) at speed v (m/s): clamp(0.6 v + 4, 6,
-- cap), cap 90 m (111 m/s -> 70.6 m, docs/v0.3.4-topspeed-plan.md 3.7): a
-- short look-ahead at top speed reacts to every tenth of a metre the window's
-- smoothing moves. Below 60 m/s the cap does not matter.
M.LOOKAHEAD_MAX = 90
-- Evasion keeps the old 40 m cap: a long look-ahead would cut the swerve.
M.EVADE_LOOKAHEAD_MAX = 40

function M.lookahead(v, cap)
  return clamp(0.6 * num(v, 0) + 4, 6, num(cap, M.LOOKAHEAD_MAX))
end

-- The evasion's look-ahead (fearless/evade plan, vown while a manoeuvre runs).
function M.evadeLookahead(v)
  return M.lookahead(v, M.EVADE_LOOKAHEAD_MAX)
end

-- Pure pursuit towards target (tx, ty). car = {x, y, fx, fy, beta} with (fx,
-- fy) the horizontal unit forward and beta (rad, right +, optional) the
-- reference point's slip angle: its travel direction right of the heading,
-- clamped to +-PURSUIT_BETA_MAX. The arc to the target starts along the
-- travel direction (0.3.6 8.2): from the heading, a rear axle that slips
-- outwards in a bend (its heading points inside its travel) sees the target
-- 2 beta / d less far round and asks for that much less curvature than the
-- circle it is on (R 30 at 3.7 m/s^2 on the fake car: beta 2.4 deg, -30 %),
-- so it settles ~0.2 m outside the line. With beta 0 it is the plain law.
-- Returns kCmd (1/m), alpha (rad, right-positive, from the travel direction)
-- and d (m, straight horizontal distance); d < 0.5 m gives 0, 0, d.
M.PURSUIT_BETA_MAX = math.rad(4) -- the slide weight's onset (SLIDE_ON): beyond, countersteer's
function M.pursuit(car, tx, ty)
  local dx, dy = tx - car.x, ty - car.y
  local d = sqrt(dx * dx + dy * dy)
  if not (d >= 0.5) then return 0, 0, num(d, 0) end
  local fx, fy = car.fx, car.fy
  local b = clamp(num(car.beta, 0), -M.PURSUIT_BETA_MAX, M.PURSUIT_BETA_MAX)
  if b ~= 0 then
    -- the heading turned by b to the right: cos b f + sin b (fy, -fx)
    local cb, sb = math.cos(b), sin(b)
    fx, fy = cb * fx + sb * fy, cb * fy - sb * fx
  end
  local fwd = dx * fx + dy * fy
  local right = dx * fy - dy * fx -- dot with the right vector (fy, -fx)
  local alpha = atan2(right, fwd)
  return 2 * sin(alpha) / d, alpha, d
end

-- Look-ahead target on the path for a car at arc length sCar (m) and speed v
-- (m/s); cap as in lookahead.
function M.pursuitPoint(path, sCar, v, cap)
  return P.pointAt(path, min(num(sCar, 0) + M.lookahead(v, cap), path.length))
end

-- The tracking correction (docs/v0.3.6-line-plan.md 3.4, 10.5; 0.3.6
-- subtask 8.2): a curvature (1/m, right-positive) added to pure pursuit's
-- kCmd from the rear axle's lateral error eLat (m, right of the path +) and
-- its course error ePsi (rad, the rear axle's travel direction right of the
-- path's tangent +, courseError). Zero when both are zero, and no curvature
-- feed-forward: pure pursuit from the travel direction (pursuit's beta)
-- already asks for 1/R on a circle it follows. The law is the second-order
-- one on the linearised lateral dynamics (eLat' = v ePsi, ePsi' = v (k -
-- kPath)): kc = -(w^2 / v^2) eLat - (2 zeta w / v) ePsi, a natural
-- frequency w independent of the speed on top of pure pursuit's own (whose
-- gains 2 / L^2 and 2 / L fall with the look-ahead L). Measured on the line
-- (tests/lua/test_line_track.lua, the largest swept offset): the slip-
-- corrected pursuit alone 0.094 m (the heading's pursuit 0.515 m), with w
-- 0.5 / 0.8 / 1.0 / 1.2 / 1.6 / 2.0 rad/s 0.081 / 0.079 / 0.111 / 0.160 /
-- 0.206 / 0.316 m: a stiffer w weaves with pure pursuit's own loop (and a
-- real car's steering and yaw lag ~0.4 s, not the fake car's ~0.15 s, has
-- less margin still), so w is the 1.25 s time constant. Above TRACK_V0 w
-- fades to 0 at TRACK_V1, so the 0.3.4 top speed's steering (its weave
-- margin, docs/v0.3.4-topspeed-plan.md 3.7) is unchanged; below
-- TRACK_V_MIN the gains stay at TRACK_V_MIN's. The errors are clamped to
-- TRACK_E_MAX / TRACK_PSI_MAX (a large offset is pure pursuit's to close: a
-- recovery or a manoeuvre's ramp is no tracking error to snap at) and the
-- result to +-TRACK_K_MAX. p = {w, zeta} overrides the defaults (tests).
-- Returns the curvature.
M.TRACK_W = 0.8          -- rad/s
M.TRACK_ZETA = 0.8
M.TRACK_V_MIN = 6        -- m/s
M.TRACK_V0, M.TRACK_V1 = 55, 75 -- m/s: full gain up to V0, none from V1
M.TRACK_E_MAX = 0.6      -- m
M.TRACK_PSI_MAX = 0.1    -- rad
M.TRACK_K_MAX = 0.01     -- 1/m

-- The weight (0..1) of the tracking terms at speed v (m/s): 1 up to
-- TRACK_V0, 0 from TRACK_V1 (the correction's w and pursuit's beta).
function M.trackFade(v)
  return clamp((M.TRACK_V1 - num(v, 0)) / (M.TRACK_V1 - M.TRACK_V0), 0, 1)
end

-- (q160) The weight (0..1) of the rear axle's slip angle betaR in pursuit's
-- heading and the course error: 0 up to BETA_V0 (m/s), 1 from BETA_V1 (m/s),
-- linear between. At crawl speed betaR = atan2(lateral velocity, u) is
-- sensor noise (+-5..8 deg from 0.1-0.3 m/s) and, through the 6 m look-ahead,
-- twitched the wheel (+-0.1 steering, sign flip every sample, log 220832).
M.BETA_V0, M.BETA_V1 = 3, 6 -- m/s
function M.betaFade(v)
  return clamp((num(v, 0) - M.BETA_V0) / (M.BETA_V1 - M.BETA_V0), 0, 1)
end

function M.trackCorrection(eLat, ePsi, v, p)
  v = num(v, 0)
  if not (v > 0) then return 0 end
  local w = p and num(p.w, nil) or M.TRACK_W
  local zeta = p and num(p.zeta, nil) or M.TRACK_ZETA
  w = num(w, 0) * M.trackFade(v)
  if not (w > 0) then return 0 end
  local vv = max(v, M.TRACK_V_MIN)
  local e = clamp(num(eLat, 0), -M.TRACK_E_MAX, M.TRACK_E_MAX)
  local psi = clamp(num(ePsi, 0), -M.TRACK_PSI_MAX, M.TRACK_PSI_MAX)
  return clamp(-(w * w) / (vv * vv) * e - 2 * num(zeta, 0) * w / vv * psi, -M.TRACK_K_MAX, M.TRACK_K_MAX)
end

-- The course error (rad, right +) for trackCorrection: the heading (fx, fy)
-- against the path's tangent (tx, ty) plus the rear axle's slip angle betaR
-- (its travel direction right of the heading +). With the heading alone a
-- steady rear slip in a bend would hold the car off the line by about
-- 2 zeta v / w * betaR.
function M.courseError(fx, fy, tx, ty, betaR)
  fx, fy, tx, ty = num(fx, 0), num(fy, 0), num(tx, 0), num(ty, 0)
  return atan2(fx * ty - fy * tx, fx * tx + fy * ty) + num(betaR, 0)
end

-- Understeer K (s^2/m^2) of G(v) = G0 / (1 + K v^2), learned from input s,
-- forward speed u (m/s) and yaw rate r (rad/s, right +) by recursive least
-- squares with forgetting on the steady-state relation G0 s u - r = K u^2 r
-- (acc = newUndersteer(), w = dt / tau). Linear in s and r, unlike the ratio
-- G0 s u / r: while the car weaves, the yaw lagging the input counts only
-- with its in-phase part, so K comes out lower (calmer steering), never
-- higher. Only where the curve is clear in the yaw rate: u > 8 and lateral
-- acceleration |r| u >= aMin, which at top speed means small inputs (R 3 km
-- at 111 m/s: |s| ~ 0.03), and up to aMax (beyond it the tyres may be
-- sliding: understeer that is not K). Returns K clamped to [0, kMax], or nil when the
-- sample did not count and nothing was learned yet, and whether this sample
-- counted (the run's steady learning seconds, fearless/profile steer). newUndersteer(k0, x0):
-- the prior K = k0 (0) weighs as one sample of u^2 r = x0 (0: none), which
-- the forgetting fades like any sample, so the first sample alone does not
-- set K.
function M.newUndersteer(k0, x0)
  local p = num(x0, 0) ^ 2
  return {P = p, Q = num(k0, 0) * p}
end

function M.understeerK(acc, G0, s, u, r, w, aMin, aMax, kMax)
  G0, s, u, r, w = num(G0, 0), num(s, 0), num(u, 0), num(r, 0), clamp(num(w, 0), 0, 1)
  local aLat = abs(r) * u
  local counted = G0 > 0 and u > 8 and aLat >= num(aMin, 1) and aLat <= num(aMax, math.huge)
  if counted then
    local x, y = u * u * r, G0 * s * u - r
    acc.P, acc.Q = acc.P + (x * x - acc.P) * w, acc.Q + (x * y - acc.Q) * w
  end
  if not (acc.P > 0) then return nil, counted end
  return clamp(acc.Q / acc.P, 0, num(kMax, 0.01)), counted
end

-- Yaw-rate feedback gain at speed v (m/s): 0.3 up to 60 m/s (where the
-- look-ahead stayed under the old 40 m cap), rising to 0.6 at 90 m/s. Above
-- it the pursuit loop's lateral swing meets the actuator's lag (wheels and
-- yaw ~0.4 s on a slow car: a ~2 s weave at 111 m/s) and a K learned short
-- of its value leaves the feed-forward weak; the extra yaw damping holds
-- both (task 4 of 0.3.4). Low speeds keep 0.3: the counter-steer is tuned to it.
local KR_LOW, KR_HIGH, KR_V0, KR_V1 = 0.3, 0.6, 60, 90
function M.yawGain(v)
  return KR_LOW + (KR_HIGH - KR_LOW) * clamp((num(v, 0) - KR_V0) / (KR_V1 - KR_V0), 0, 1)
end

-- Steering input for curvature kCmd (1/m) at speed v (m/s) and yaw rate r
-- (rad/s, right-positive). p = {G0, K = 0, kr = yawGain(v), fbMax = 0.3}; G0 =
-- curvature per unit input at standstill (1/m), G(v) = G0 / (1 + K v^2).
-- Returns s in [-1, 1], the feed-forward ff and the clamped feedback fb (0
-- below 3 m/s).
function M.steer(kCmd, v, r, p)
  local G0 = p and num(p.G0, 0) or 0
  if G0 <= 0 then return 0, 0, 0 end
  kCmd, v, r = num(kCmd, 0), num(v, 0), num(r, 0)
  local G = G0 / (1 + num(p.K, 0) * v * v)
  if not (G > 0) then return 0, 0, 0 end
  local ff = kCmd / G
  local fb = 0
  if v > 3 then
    local fbMax = num(p.fbMax, 0.3)
    fb = clamp(num(p.kr, M.yawGain(v)) * (kCmd - r / v) / G, -fbMax, fbMax)
  end
  return clamp(ff + fb, -1, 1), ff, fb
end

-- Estimates G0 (1/m per unit input) from samples {s = realised input,
-- delta = front-wheel angle (rad, same sign)}: least squares through the origin
-- on tan(delta) = G0 * wheelbase * s over |s| >= 0.1. Needs >= 2 such samples
-- with both signs or a |s| spread >= 0.2 and a positive result; else nil.
function M.calibrateG0(samples, wheelbase)
  wheelbase = num(wheelbase, 0)
  if wheelbase <= 0 or type(samples) ~= "table" then return nil end
  local sxy, sxx, count = 0, 0, 0
  local hasPos, hasNeg = false, false
  local minAbs, maxAbs = math.huge, 0
  for _, smp in ipairs(samples) do
    local s, delta = num(smp.s, 0), num(smp.delta, 0)
    if abs(s) >= 0.1 and abs(delta) < 1.5 then
      local x, y = wheelbase * s, tan(delta)
      sxy, sxx, count = sxy + x * y, sxx + x * x, count + 1
      if s > 0 then hasPos = true else hasNeg = true end
      minAbs, maxAbs = min(minAbs, abs(s)), max(maxAbs, abs(s))
    end
  end
  if count < 2 or sxx <= 0 then return nil end
  if not ((hasPos and hasNeg) or maxAbs - minAbs >= 0.2) then return nil end
  local G0 = sxy / sxx
  if not (G0 > 0) or G0 == math.huge then return nil end
  return G0
end

-- New longitudinal controller state (integrator I in m/s^2; brakeOn: the
-- brake engaged past the coast band, aMeas: the measured acceleration).
function M.newLong()
  return {I = 0}
end

-- With a coast band (p.aCoast > 0) the brake engages only this far (m/s^2)
-- past the lift's deceleration and stays until the demand is back within it.
local BRAKE_ON = 0.3
local A_MEAS_TAU = 0.2 -- s: the measured acceleration's smoothing
local UNWIND_LAG = 0.5 -- m/s^2: the acceleration lag under the plan that unwinds a negative I (p.unwind)
local UNWIND_K = 1     -- 1/s: the unwind's rate per m/s^2 of lag
local UNWIND_DV = 0.2  -- m/s: not while the car is this far ahead of the plan's speed
local UNWIND_T = 1     -- s: the lag holds this long first (a launch, a shift's or the pedal's lag pass sooner)
M.BRAKE_ON, M.UNWIND_LAG, M.UNWIND_K, M.UNWIND_DV, M.UNWIND_T = BRAKE_ON, UNWIND_LAG, UNWIND_K, UNWIND_DV, UNWIND_T

-- Pedals for planned speed vPlan (m/s) and acceleration aPlan (m/s^2) at
-- current speed v, frame dt (s). p = {kv = 0.8, ki = 0.3, iMax = 1.5, aAccel,
-- aBrake, hold, aCoast} (aAccel/aBrake = available accelerations now, m/s^2 > 0;
-- hold = true: the throttle is cut downstream, by traction control; aCoast =
-- the deceleration with both pedals released, m/s^2 >= 0, default 0; unwind =
-- true: a negative I unwinds while the car lags the plan's acceleration).
-- Returns throttle, brake (0..1, never both > 0) and aCmd (m/s^2). The
-- integrator does not wind further in the direction the output is saturated,
-- nor upwards while held (the car lags the plan on purpose; a wound-up I
-- would spin it again).
-- Coast band (aCoast > 0): -aCoast <= aCmd <= 0 releases both pedals (the
-- lift slows the car); the brake (-aCmd - aCoast) / aBrake engages only once
-- -aCmd > aCoast + BRAKE_ON and stays until -aCmd < aCoast. In the band the
-- integrator does not wind down while the car slows at least as fast as the
-- plan (the lift is already doing more than asked). aCoast 0: as without it.
function M.longitudinal(st, vPlan, aPlan, v, dt, p)
  p = p or {}
  local kv, ki, iMax = num(p.kv, 0.8), num(p.ki, 0.3), num(p.iMax, 1.5)
  local aAccel, aBrake = max(num(p.aAccel, 1), 0.1), max(num(p.aBrake, 1), 0.1)
  local aCoast = max(num(p.aCoast, 0), 0)
  v, aPlan = num(v, 0), num(aPlan, 0)
  local e = num(vPlan, 0) - v
  local aCmd = aPlan + kv * e + num(st.I, 0)
  dt = num(dt, 0)
  -- the car's own acceleration (the coast band and the unwind use it)
  if (aCoast > 0 or p.unwind == true) and dt > 0 and num(st.vPrev) then
    local a = (v - st.vPrev) / dt
    local am = num(st.aMeas, a)
    st.aMeas = am + (a - am) * min(1, dt / A_MEAS_TAU)
  end
  st.vPrev = v
  local brakeOn = false
  if aCoast > 0 then
    brakeOn = st.brakeOn == true
    if -aCmd > aCoast + BRAKE_ON then brakeOn = true elseif -aCmd < aCoast then brakeOn = false end
    st.brakeOn = brakeOn
  else
    st.brakeOn = nil
  end
  if dt > 0 then
    local dI = ki * e * dt
    local satHigh, satLow = aCmd >= aAccel or p.hold == true, -aCmd >= aCoast + aBrake
    -- coasting in the band (or short of the brake's engagement) while the
    -- car already slows at least as fast as the plan: no winding down
    local coasting = aCoast > 0 and aCmd <= 0 and not brakeOn and num(st.aMeas, 0) <= aPlan
    if not ((dI > 0 and satHigh) or (dI < 0 and (satLow or coasting))) then
      st.I = clamp(num(st.I, 0) + dI, -iMax, iMax)
    end
    -- (0.4.19, 72) unwind: a negative I while the car accelerates
    -- UNWIND_LAG under the plan's acceleration on a partial pedal (not at
    -- full: there I changes no pedal) and is not ahead of its speed, for
    -- UNWIND_T on end, returns towards 0 at UNWIND_K * the lag (the caller
    -- asks only where the profile follows the car's speed, so the speed
    -- error stays ~0 and the loop above never sees the lag). A car tracking the plan's acceleration
    -- keeps its I (a strong car's negative I is its steady state).
    if p.unwind == true and p.hold ~= true and num(st.I, 0) < 0 and num(st.aMeas) and aCmd < aAccel
      and st.aMeas < aPlan - UNWIND_LAG and e > -UNWIND_DV then
      st.lagT = num(st.lagT, 0) + dt
      if st.lagT >= UNWIND_T then st.I = min(0, st.I + UNWIND_K * (aPlan - st.aMeas) * dt) end
    else
      st.lagT = nil
    end
  end
  local throttle = clamp(aCmd / aAccel, 0, 1)
  local brake
  if aCoast > 0 then
    brake = brakeOn and clamp((-aCmd - aCoast) / aBrake, 0, 1) or 0
  else
    brake = clamp(-aCmd / aBrake, 0, 1)
  end
  return throttle, brake, aCmd
end

-- Traction control after the game AI's (ai.lua 534-589): throttle coefficient
-- for the driven wheels' largest slip (m/s) at speed v (m/s). As ai.lua:
-- max(0.05, vRef - slip^2) / vRef with vRef = max(|v|, 3), so the squared slip
-- cuts hard once the wheels really spin. Unlike ai.lua only the slip beyond a
-- tyre's working slip counts (TCS_SLIP_BASE + TCS_SLIP_SHARE * v: ~0.3-0.6 m/s
-- in the PC logs' normal driving, ~10 % at the grip peak), so driving that
-- does not spin keeps the full throttle. class "loose" (fearless/learn's
-- surfaceClass: gravel, dirt, sand, snow, ...) has a wider working slip,
-- TCS_LOOSE_BASE + TCS_LOOSE_SHARE * v (docs/v0.4.2-slide-plan.md 3.5): a
-- loose surface's grip peaks at a larger slip (the PC logs: 2-4 m/s of slip
-- on gravel still accelerated the car). nil, "asphalt" or any other class
-- keeps the asphalt's.
local TCS_SLIP_BASE, TCS_SLIP_SHARE = 0.5, 0.1
local TCS_LOOSE_BASE, TCS_LOOSE_SHARE = 0.8, 0.2
function M.tcsCoef(slip, v, class)
  v = abs(num(v, 0))
  local work = class == "loose" and TCS_LOOSE_BASE + TCS_LOOSE_SHARE * v or TCS_SLIP_BASE + TCS_SLIP_SHARE * v
  local spin = max(0, num(slip, 0) - work)
  local vRef = max(v, 3)
  return max(0.05, vRef - spin * spin) / vRef
end

-- The coefficient's smoother: {v = 1} (open) at a run's start.
function M.newTcs()
  return {v = 1}
end

-- One step of the game's newTemporalSmoothingNonLinear (filters.lua) towards
-- target: rate TCS_CUT (1/s) when the coefficient falls, TCS_OPEN when it
-- rises. ai.lua uses 0.4 and 0.9, a 2.5 s cut; a spin builds within tenths
-- of a second (the log: rear wheels 10-17 m/s over the car at once), so the
-- cut here acts within 0.1 s and the throttle returns within ~0.5 s.
local TCS_CUT, TCS_OPEN = 10, 2
function M.tcsSmooth(s, target, dt)
  dt = max(num(dt, 0), 0)
  local x = num(s.v, 1)
  local dif = num(target, 1) - x
  local rdt = (dif * x >= 0 and TCS_OPEN or TCS_CUT) * dt
  s.v = x + dif * rdt / (1 + rdt)
  return s.v
end

-- Oversteer recovery ---------------------------------------------------------------
-- When the rear axle slides sideways (power oversteer, lift-off, low grip) the
-- path law alone keeps steering for the path, and a front wheel that does not
-- point where the front axle travels pushes the nose further round. The
-- counter-steer points the front wheels along the front axle's own travel
-- (its tyres near zero slip) plus a front slip towards the path's yaw rate
-- within the tyre's linear range, so the front pulls the car back instead of
-- spinning it. A slide is stopped by the front's side force alone (the
-- sliding rear only rubs), so the slip it may ask for sits just under a
-- road tyre's peak (~6-10 degrees): about all of the front's force, never
-- past the peak where it falls off.
local SLIDE_ON, SLIDE_FULL = math.rad(4), math.rad(10) -- rear slip angle: weight 0 .. 1
local SLIDE_SPEED = 5                                -- m/s: slower, no slide weight
local SLIDE_ATTACK, SLIDE_RELEASE = 0.05, 0.3        -- s: catch fast, let go without chatter
local CS_FRONT_SLIP = math.rad(5)                     -- front slip the path may ask for (under the peak)
local CS_YAW_FULL = 0.5                               -- rad/s of yaw rate error that asks for all of it
local CS_LEAD, CS_RATE_MAX = 0.1, 2                   -- s ahead; rad/s of travel turn rate at most
M.SLIDE_ON, M.SLIDE_FULL, M.SLIDE_SPEED = SLIDE_ON, SLIDE_FULL, SLIDE_SPEED

-- Lateral velocity (m/s, right +) of the body point `a` m ahead of the
-- reference (behind: a < 0) for its lateral velocity w and yaw rate r (right
-- +): turning right moves the points ahead to the right, those behind left.
function M.lateralAt(w, r, a)
  return num(w, 0) + num(r, 0) * num(a, 0)
end

-- Slide weight target (0..1) for the rear slip angle betaR (rad) at forward
-- speed u (m/s): 0 up to SLIDE_ON, 1 from SLIDE_FULL, 0 at SLIDE_SPEED or slower.
function M.slideTarget(betaR, u)
  if not (num(u, 0) > SLIDE_SPEED) then return 0 end
  return clamp((abs(num(betaR, 0)) - SLIDE_ON) / (SLIDE_FULL - SLIDE_ON), 0, 1)
end

-- The slide weight's smoother: {v = 0} at a run's start.
function M.newSlide()
  return {v = 0}
end

-- One step towards target: time constant SLIDE_ATTACK while rising,
-- SLIDE_RELEASE while falling.
function M.slideSmooth(s, target, dt)
  dt = max(num(dt, 0), 0)
  local x, tgt = num(s.v, 0), clamp(num(target, 0), 0, 1)
  local tau = tgt > x and SLIDE_ATTACK or SLIDE_RELEASE
  x = x + (tgt - x) * (1 - math.exp(-dt / tau))
  if tgt == 0 and x < 0.005 then x = 0 end -- the release ends: back to the plain path law
  s.v = x
  return x
end

-- Counter-steer input for forward speed u (m/s), the front axle's lateral
-- velocity wf (m/s, right +), the yaw rate r and the path's yaw rate rPath
-- (rad/s, right +; pursuit's curvature * u). gl = G0 * wheelbase: tan(wheel
-- angle) per unit input (the calibration's relation). The wheel angle is the
-- front axle's travel direction atan2(wf, u) plus a front slip towards the
-- path's yaw rate: full CS_FRONT_SLIP once r is CS_YAW_FULL off it. (In a
-- slide the path law's angle means nothing, it assumes a gripping rear; the
-- front tyre's side force, about linear in its slip, is what turns the car.)
-- dRate (rad/s): how fast the travel direction turns; the wheel aims where it
-- will be CS_LEAD later (the frame, the steering rate limit and the wheel's
-- lag), else in a growing slide it trails it and pushes the nose round.
-- Returns the input in [-1, 1] and the travel direction (rad).
function M.counterSteer(u, wf, r, rPath, gl, dRate)
  gl = num(gl, 0)
  local dTravel = M.travelAngle(u, wf)
  if gl <= 0 then return 0, dTravel end
  local alpha = CS_FRONT_SLIP * clamp((num(rPath, 0) - num(r, 0)) / CS_YAW_FULL, -1, 1)
  local lead = clamp(num(dRate, 0), -CS_RATE_MAX, CS_RATE_MAX) * CS_LEAD
  return clamp(tan(dTravel + lead + alpha) / gl, -1, 1), dTravel
end

-- Travel direction (rad, right +) of the front axle: atan2(wf, u).
function M.travelAngle(u, wf)
  return atan2(num(wf, 0), max(num(u, 0), 0.1))
end

-- The steering of weight lambda (0 = path law, 1 = counter-steer), in [-1, 1].
function M.blendSteer(sPath, sCounter, lambda)
  lambda = clamp(num(lambda, 0), 0, 1)
  return clamp((1 - lambda) * num(sPath, 0) + lambda * num(sCounter, 0), -1, 1)
end

-- Arcade reverse guard (plan 5.3): wheelAV = smoothShiftLogicAV (rad/s), v in m/s.
-- Below wheelAV 3 the brake is released; slow (< 2 m/s) with no throttle the car
-- is held with the parking brake. Returns throttle, brake, parkingbrake (0/1).
function M.gate(throttle, brake, wheelAV, v)
  throttle, brake = num(throttle, 0), num(brake, 0)
  local pb = 0
  if num(wheelAV, 0) < 3 then
    brake = 0
    if num(v, 0) < 2 and throttle <= 0 then pb = 1 end
  end
  if throttle > 0 then pb = 0 end
  return throttle, brake, pb
end

-- The stopping capability of a car without ABS (vown stopCap) starts at
-- NOABS_STOP_SHARE of the emergency base: its anti-lock
-- (vown slipLimit) pumps the brake under the lock's brake, and the deficit
-- window learns only once the car brakes hard, too late for an obstacle
-- the plan approached with a higher capability (0.4.5 PF 2: the fake car
-- whose rear locks at a brake of ~0.45 gives 0.37 of the base, the game's
-- Junker 0.41-0.49; 0.6 let the car speed up towards a box 120 m ahead it
-- then could not stop for). (q116) 0.35, below every car measured, was far
-- too low for normal cars (the nine and the bx give ~1.0 of the base): the
-- start is about the Junker's best, the car's own brakings move it
-- (noAbsStep below), a measured deficit lowers it at once; never under NOABS.MIN.
M.NOABS_STOP_SHARE = 0.5
-- An obstacle's speed (vown radarMax) and the scan's reach plan with
-- OBS_STOP_SHARE of the stopping capability, as is the obstacle stop's ramp
-- (vown buildProfile) while it fits: a car whose real braking is 0.8-1.0
-- of stopCap never trips the deficit (vown DEFICIT_RATIO 0.8 of the plan),
-- so the plan must fit it (0.4.5 PF fix 1b: brakeMax 2.0 without ABS,
-- 2.15-2.6 m/s^2 against 2.61, hit a box entering the reach). = DEFICIT_RATIO.
M.OBS_STOP_SHARE = 0.8
-- The deficit window also counts while the anti-lock cuts a commanded brake
-- of DEFICIT_CUT_BRAKE or more (by more than DEFICIT_CUT_GAP).
M.DEFICIT_CUT_BRAKE, M.DEFICIT_CUT_GAP = 0.3, 0.05
-- The deficit window counts only on a steady surface (0.4.5 PF fix 5: a
-- 0.55 s ice patch in a hard stop cut the no-ABS run B car's stopCap 4.31
-- -> 1.4, the anti-lock still easing the brake it had locked on the ice,
-- and kept it ~22 s on dry): a window that ends within DEFICIT_SETTLE_S of
-- a change of the surfaces in contact, or of the friction estimate by more
-- than DEFICIT_MU_TOL of it, is discarded (the anti-lock re-probes its cap
-- at ~0.3 / s above the lock).
M.DEFICIT_SETTLE_S, M.DEFICIT_MU_TOL = 1, 0.05
-- A learned deficit goes back fast once later hard brakes meet the plan
-- without it: valid windows decelerating at DEFICIT_RATIO of the start value
-- (stopCap without the deficit) or more for RECOVER_PROOF_S in all (a valid
-- window under it, or a deficit, starts the sum again) raise the deficit cap
-- by the start value / RECOVER_FAST_S per s back to the start. A car whose
-- hard brakes stay under that (a real deficit) never proves it and keeps the
-- slow recovery.
M.RECOVER_PROOF_S, M.RECOVER_FAST_S = 0.1, 3

-- (q111) The measured share of a car without ABS (the bx brakes at 8-9 m/s^2
-- where NOABS_STOP_SHARE planned 2.9). A braking (applied brake of BRAKE or
-- more, or the anti-lock cutting it, above V m/s; a lift under GAP_S belongs to it) is cut into windows of
-- WIN_S from SETTLE_S after the brake came on, and gives one sample,
-- deceleration / emergency base:
--   * "full" (the anti-lock cutting the brake all through the window, or a
--     mean pedal of FULL or more): the mean of its full windows, kept also
--     when weak - this is what the car can do in a full stop;
--   * else its best window, when above the present cap. A part pedal just
--     under the lock can beat the pumped full stop (the rear-locking fake:
--     0.5 of the base against 0.37), so part pedals alone raise nothing.
-- With N samples or more, one of them full: share = KEEP x the median of the
-- last KEPT samples, at most KEEP x the median of the last KEPT full ones,
-- within MIN .. MAX. Steps under STEP wait; a rise starts the
-- samples again (the full ones stay). (q116) SETTLE_S and WIN_S are short
-- enough for the guard's 0.3 s pulses. A full braking measured for LONG_S or
-- more in one press under the share lowers it, when the full ones' median is under it too,
-- to KEEP x the higher of the two: an unmeasured weak car comes
-- down from its first one. A window on a grade over GRADE, one changing by
-- GRADE_D, one whose base moves by over BASE_D of it (other ground), or over
-- SANE of the base (an impact) is dropped, and
-- one with a slip angle over SLIP (a slide: its scrub is not the brakes').
M.NOABS = {BRAKE = 0.25, V = 5, GAP_S = 1, SETTLE_S = 0.15, WIN_S = 0.15, LONG_S = 0.45, FULL = 0.8, N = 3, KEPT = 5,
  KEEP = 0.85, MIN = 0.35, MAX = 0.85, BASE_D = 0.15, STEP = 0.02, GRADE = 0.08, GRADE_D = 0.04, SANE = 1.4,
  SLIP = math.rad(8)}

function M.validNoAbsShare(v)
  return type(v) == "number" and v >= M.NOABS.MIN and v <= M.NOABS.MAX
end

-- share: the car's stored one (nil or out of range: none).
function M.newNoAbs(share)
  return {share = M.validNoAbsShare(share) and share or nil, all = {}, full = {}}
end

-- The lower median (an even count takes the weaker of the middle two).
local function lowMedian(list)
  local s = {}
  for i, v in ipairs(list) do s[i] = v end
  table.sort(s)
  return s[math.floor((#s + 1) / 2)]
end

local function keepLast(list, v)
  list[#list + 1] = v
  if #list > M.NOABS.KEPT then table.remove(list, 1) end
end

-- The end of a braking: its sample, and the new share when that changed.
local function noAbsClose(n)
  local N, b = M.NOABS, n.b
  n.b = nil
  if not b or b.bad then return nil end
  local x = b.fullN and b.fullSum / b.fullN or b.best
  if not x then return nil end
  if b.fullN then keepLast(n.full, x) end
  keepLast(n.all, x)
  local now = n.share or M.NOABS_STOP_SHARE
  if b.long and now > N.MIN then
    local top = math.max(x, lowMedian(n.full))
    if top < now then
      n.share, n.all = math.max(N.MIN, N.KEEP * top), {}
      return n.share
    end
  end
  if #n.all < N.N or #n.full == 0 then return nil end
  local share = math.min(N.MAX, N.KEEP * math.min(lowMedian(n.all), lowMedian(n.full)))
  if share < now + N.STEP then return nil end
  n.share, n.all = share, {}
  return share
end

-- One frame. o: {dt, u (the car's whole speed: the forward one falls in a
-- slide without any braking), slip (the rear axle's slip angle, rad), brk (applied), cut (the anti-lock cuts the brake),
-- gs (gravity's pull along the car, m/s^2, + uphill), base (emergency), cap
-- (the capability now), ok (wheels on a settled surface), bad (damage: the
-- whole braking is void)}. Returns the new share when it changed, else nil.
function M.noAbsStep(n, o)
  local N, b = M.NOABS, n.b
  local on = (o.brk >= N.BRAKE or o.cut) and o.u > N.V -- (the pumped brake dips under BRAKE)
  if not b then
    if not on then return nil end
    b = {t = 0, off = 0}
    n.b = b
  end
  if o.bad then b.bad = true end
  if not on then
    b.t, b.w, b.run, b.off = 0, nil, nil, b.off + o.dt
    if b.off >= N.GAP_S or o.u < 1 then return noAbsClose(n) end
    return nil
  end
  b.off, b.t = 0, b.t + o.dt
  local grade = o.gs / 9.81
  if not o.ok or b.t < N.SETTLE_S or math.abs(grade) > N.GRADE or math.abs(o.slip or 0) > N.SLIP then
    b.w = nil
    return nil
  end
  local w = b.w
  if not w or w.cut ~= o.cut then
    b.w = {t = 0, u = o.u, cut = o.cut, gs = 0, brk = 0, lo = grade, hi = grade, bLo = o.base, bHi = o.base}
    return nil
  end
  w.t, w.gs, w.brk = w.t + o.dt, w.gs + o.gs * o.dt, w.brk + o.brk * o.dt
  w.lo, w.hi = math.min(w.lo, grade), math.max(w.hi, grade)
  w.bLo, w.bHi = math.min(w.bLo, o.base), math.max(w.bHi, o.base)
  if w.t < N.WIN_S - 0.6 * o.dt then return nil end -- (30 fps: a 0.3 s pulse still holds one window)
  b.w = nil
  local a = (w.u - o.u - w.gs) / w.t
  if w.hi - w.lo > N.GRADE_D or w.bHi - w.bLo > N.BASE_D * w.bHi or a > N.SANE * o.base then return nil end
  local x = math.max(a, 0) / o.base
  if w.cut or w.brk / w.t >= N.FULL then
    b.fullSum, b.fullN = (b.fullSum or 0) + x, (b.fullN or 0) + 1
    b.run = (b.run or 0) + w.t -- (one press: several short pulses are no long braking)
    if b.run >= N.LONG_S - 0.6 * o.dt then b.long = true end
  elseif a > o.cap then
    b.best = math.max(b.best or 0, x)
  end
  return nil
end

-- A measured deficit (x: the capped deceleration / base): the share falls
-- with it at once, and the rise starts again from this full braking. Returns
-- the share when it fell.
function M.noAbsLower(n, x)
  n.all, n.full = {}, {x}
  if not n.share or x >= n.share then return nil end
  n.share = math.max(x, M.NOABS.MIN)
  return n.share
end

return M
