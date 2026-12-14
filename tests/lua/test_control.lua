-- fearless/control: look-ahead, pure pursuit, steering, G0 calibration,
-- longitudinal controller, arcade reverse gate, closed-loop smoke test.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local P = require("fearless/path")
local C = require("fearless/control")

T.test("control: lookahead clamps to [6, 90] m, evasion to 40 m", function()
  T.eq(C.lookahead(0), 6, "standstill")
  T.near(C.lookahead(10), 10, 1e-12, "0.6 v + 4")
  T.near(C.lookahead(100), 64, 1e-12, "0.6 v + 4 at 100 m/s")
  T.eq(C.lookahead(200), 90, "upper clamp")
  T.eq(C.lookahead(100, 40), 40, "explicit cap")
  T.eq(C.evadeLookahead(100), 40, "evasion cap")
  T.near(C.evadeLookahead(10), 10, 1e-12, "evasion below its cap")
  T.eq(C.lookahead(0 / 0), 6, "NaN")
end)

T.test("control: pursuit geometry, right-positive", function()
  local car = {x = 0, y = 0, fx = 0, fy = 1} -- facing north, right = +x
  local k, alpha, d = C.pursuit(car, 0, 10)
  T.near(k, 0, 1e-12, "straight ahead k")
  T.near(alpha, 0, 1e-12, "straight ahead alpha")
  T.near(d, 10, 1e-12, "straight ahead d")
  k, alpha, d = C.pursuit(car, 10, 10)
  T.near(alpha, math.pi / 4, 1e-12, "45 degrees right")
  T.near(d, math.sqrt(200), 1e-12, "d")
  T.near(k, 2 * math.sin(math.pi / 4) / math.sqrt(200), 1e-12, "kCmd")
  local kl, al = C.pursuit(car, -10, 10)
  T.near(al, -math.pi / 4, 1e-12, "left negative alpha")
  T.near(kl, -k, 1e-12, "left negative k")
  -- an east-facing car: right is south
  local east = {x = 5, y = 5, fx = 1, fy = 0}
  T.ok(select(2, C.pursuit(east, 15, 0)) > 0, "south of an east-facing car is right")
  k, alpha, d = C.pursuit(car, 0.1, 0.2)
  T.eq(k, 0, "too close k")
  T.eq(alpha, 0, "too close alpha")
  T.near(d, math.sqrt(0.05), 1e-12, "too close d")
end)

T.test("control: pursuit from the travel direction (beta), clamped; beta 0 is the plain law", function()
  local car = {x = 0, y = 0, fx = 0, fy = 1}
  local k0 = C.pursuit(car, 0, 10)
  T.eq(C.pursuit({x = 0, y = 0, fx = 0, fy = 1, beta = 0}, 0, 10), k0, "beta 0: plain")
  -- travel 2 deg right of the heading: a target dead ahead is left of it
  local b = math.rad(2)
  local kb, ab, d = C.pursuit({x = 0, y = 0, fx = 0, fy = 1, beta = b}, 0, 10)
  T.near(ab, -b, 1e-12, "alpha from the travel direction")
  T.near(kb, 2 * math.sin(-b) / d, 1e-12, "the arc from the travel direction")
  -- on a circle of R 30 to the left with the rear slipping outwards (right):
  -- the heading points inside, the plain law asks for too little, beta's
  -- law for 1/R
  local R, L = 30, 12
  local th = L / R -- the target's arc angle from the car at (R, 0) going north round (0, 0)
  local tx, ty = R * math.cos(th), R * math.sin(th)
  local bb = math.rad(2.4)
  -- heading = the tangent (north) turned bb to the left: (-sin bb, cos bb)
  local hx, hy = -math.sin(bb), math.cos(bb)
  local plain = C.pursuit({x = R, y = 0, fx = hx, fy = hy}, tx, ty)
  local slip = C.pursuit({x = R, y = 0, fx = hx, fy = hy, beta = bb}, tx, ty)
  T.near(slip, -1 / R, 1e-9, "beta: 1/R (left: -)")
  T.ok(plain > -1 / R * 0.8, string.format("the heading's law asks for >= 20 %% less: %.4f", plain))
  local big = C.pursuit({x = 0, y = 0, fx = 0, fy = 1, beta = math.rad(30)}, 0, 10)
  T.near(big, C.pursuit({x = 0, y = 0, fx = 0, fy = 1, beta = C.PURSUIT_BETA_MAX}, 0, 10), 1e-12,
    "beta clamped to PURSUIT_BETA_MAX (a slide is countersteer's)")
  T.eq(C.pursuit({x = 0, y = 0, fx = 0, fy = 1, beta = 0 / 0}, 0, 10), k0, "NaN beta: plain")
end)

T.test("control: trackCorrection is zero on the path, against the error, faded at top speed, clamped", function()
  T.eq(C.trackCorrection(0, 0, 20), 0, "no error: 0")
  T.eq(C.trackCorrection(0, 0, 0), 0, "standstill: 0")
  T.eq(C.trackCorrection(0.2, 0.01, 0), 0, "standstill with an error: 0")
  -- right of the path or heading right: steer left (k < 0), and the reverse
  T.ok(C.trackCorrection(0.2, 0, 20) < 0, "right of the path: left")
  T.ok(C.trackCorrection(-0.2, 0, 20) > 0, "left of the path: right")
  T.ok(C.trackCorrection(0, 0.02, 20) < 0, "travelling right of the tangent: left")
  T.ok(C.trackCorrection(0, -0.02, 20) > 0, "travelling left: right")
  -- the law: -(w^2 / v^2) e - (2 zeta w / v) psi
  local w, z = C.TRACK_W, C.TRACK_ZETA
  T.near(C.trackCorrection(0.2, 0.01, 20), -(w * w) / 400 * 0.2 - 2 * z * w / 20 * 0.01, 1e-12, "the gains")
  T.near(C.trackCorrection(0.2, 0, 20, {w = 2, zeta = 1}), -4 / 400 * 0.2, 1e-12, "p overrides w")
  -- an error moving back towards the path is damped: e > 0 closing (psi < 0)
  T.ok(math.abs(C.trackCorrection(0.1, -0.002, 20)) < math.abs(C.trackCorrection(0.1, 0, 20)), "damped")
  -- below TRACK_V_MIN the gains stay at its value
  T.near(C.trackCorrection(0.1, 0, 1), C.trackCorrection(0.1, 0, C.TRACK_V_MIN), 1e-12, "slow: V_MIN's gains")
  -- top speed: full up to V0, none from V1
  T.near(C.trackCorrection(0.1, 0, C.TRACK_V0), -(w * w) / C.TRACK_V0 ^ 2 * 0.1, 1e-12, "full at V0")
  T.eq(C.trackCorrection(0.3, 0.05, C.TRACK_V1), 0, "none at V1")
  T.eq(C.trackCorrection(0.3, 0.05, 111), 0, "none at 111 m/s")
  local mid = C.trackCorrection(0.1, 0, (C.TRACK_V0 + C.TRACK_V1) / 2)
  T.near(mid, -0.25 * (w * w) / ((C.TRACK_V0 + C.TRACK_V1) / 2) ^ 2 * 0.1, 1e-12, "half way: half w (a quarter of w^2)")
  -- clamps: the errors and the result
  T.near(C.trackCorrection(5, 0, 20), C.trackCorrection(C.TRACK_E_MAX, 0, 20), 1e-12, "eLat clamped")
  T.near(C.trackCorrection(0, 1, 20), C.trackCorrection(0, C.TRACK_PSI_MAX, 20), 1e-12, "ePsi clamped")
  T.eq(C.trackCorrection(1, 1, 6, {w = 10, zeta = 1}), -C.TRACK_K_MAX, "the result clamped")
  T.eq(C.trackCorrection(0 / 0, 0 / 0, 20), 0, "NaN errors: 0")
  T.eq(C.trackCorrection(0.2, 0, 0 / 0), 0, "NaN speed: 0")
end)

T.test("control: courseError is the heading against the tangent plus the rear slip, right-positive", function()
  T.near(C.courseError(0, 1, 0, 1, 0), 0, 1e-12, "along the tangent: 0")
  local a = math.rad(5)
  T.near(C.courseError(math.sin(a), math.cos(a), 0, 1, 0), a, 1e-12, "heading right of a north tangent: +")
  T.near(C.courseError(-math.sin(a), math.cos(a), 0, 1, 0), -a, 1e-12, "left: -")
  -- heading inside (left) by beta in a left bend, the rear slipping out by beta: on course
  T.near(C.courseError(-math.sin(a), math.cos(a), 0, 1, a), 0, 1e-12, "slip cancels the heading")
  T.near(C.courseError(0, 1, 0, 1, 0 / 0), 0, 1e-12, "NaN beta: none")
end)

T.test("control: pursuitPoint is lookahead along the path, clamped to the end", function()
  local pts = {}
  for y = 0, 100, 10 do pts[#pts + 1] = {x = 0, y = y} end
  local path = P.build(pts)
  local p = C.pursuitPoint(path, 10, 10)
  T.near(p.s, 20, 1e-9, "s + L")
  T.near(p.y, 20, 1e-9, "point")
  T.near(C.pursuitPoint(path, 95, 30).s, 100, 1e-9, "clamped to the end")
end)

T.test("control: steer feed-forward, speed-dependent gain, feedback", function()
  local s, ff, fb = C.steer(0.02, 2, 0, {G0 = 0.1})
  T.near(ff, 0.2, 1e-12, "ff = kCmd / G0 at K = 0")
  T.eq(fb, 0, "no feedback below 3 m/s")
  T.near(s, 0.2, 1e-12, "s")
  _, fb = select(2, C.steer(0.02, 2, 5, {G0 = 0.1}))
  T.eq(fb, 0, "feedback off below 3 m/s even with a yaw error")
  -- K > 0 shrinks G at speed: more input for the same curvature
  local p = {G0 = 0.1, K = 0.002}
  local _, ffSlow = C.steer(0.01, 0, 0, p)
  local _, ffFast = C.steer(0.01, 20, 0.2, p)
  T.near(ffSlow, 0.1, 1e-12, "standstill ff")
  T.near(ffFast, 0.01 / (0.1 / (1 + 0.002 * 400)), 1e-12, "ff at 20 m/s")
  T.ok(ffFast > ffSlow, "more input at speed")
  -- yaw rate matches the command: no feedback
  local _, _, fb0 = C.steer(0.01, 20, 0.2, p)
  T.near(fb0, 0, 1e-12, "matched yaw rate")
  -- feedback sign: turning less right than commanded adds right input
  local _, _, fbPos = C.steer(0.01, 10, 0, {G0 = 0.1})
  T.near(fbPos, 0.3 * 0.01 / 0.1, 1e-12, "feedback value")
  -- clamped feedback and output
  local s2, _, fb2 = C.steer(0.05, 10, -5, {G0 = 0.1})
  T.eq(fb2, 0.3, "fb clamped to fbMax")
  T.eq(s2, 0.8, "s = ff + fb")
  local s3 = C.steer(0.5, 10, 0, {G0 = 0.1})
  T.eq(s3, 1, "s clamped")
  T.eq(C.steer(-0.5, 10, 0, {G0 = 0.1}), -1, "s clamped left")
  local z1, z2, z3 = C.steer(0.1, 10, 0, {})
  T.ok(z1 == 0 and z2 == 0 and z3 == 0, "no G0")
  T.eq(C.steer(0.1, 10, 0, {G0 = -1}), 0, "negative G0")
  T.eq(C.steer(0 / 0, 10, 0 / 0, {G0 = 0.1}), 0, "NaN inputs")
end)

T.test("control: calibrateG0 recovers G0 from noisy samples", function()
  local G0, wb = 0.085, 2.7
  local samples = {}
  local seed = 12345
  local function noise()
    seed = (seed * 1103515245 + 12345) % 2147483648
    return (seed / 2147483648 - 0.5) * 0.01 -- +-0.005 rad
  end
  for s = -1, 1.0001, 0.05 do
    samples[#samples + 1] = {s = s, delta = math.atan(G0 * wb * s) + noise()}
  end
  local est = C.calibrateG0(samples, wb)
  T.ok(est, "estimate")
  T.ok(math.abs(est - G0) / G0 < 0.05, "within 5 %: " .. tostring(est))
  -- one side only but spread enough
  local oneSide = {{s = 0.2, delta = math.atan(G0 * wb * 0.2)}, {s = 0.5, delta = math.atan(G0 * wb * 0.5)}}
  T.near(C.calibrateG0(oneSide, wb), G0, 1e-9, "one side with spread")
  -- rejects
  T.eq(C.calibrateG0({{s = 0.5, delta = 0.1}}, wb), nil, "one sample")
  T.eq(C.calibrateG0({{s = 0.3, delta = 0.07}, {s = 0.35, delta = 0.08}}, wb), nil, "too little spread")
  T.eq(C.calibrateG0({{s = 0.05, delta = 0.01}, {s = -0.05, delta = -0.01}}, wb), nil, "below |s| 0.1")
  T.eq(C.calibrateG0({{s = 0.5, delta = -0.1}, {s = -0.5, delta = 0.1}}, wb), nil, "negative result")
  T.eq(C.calibrateG0(samples, 0), nil, "no wheelbase")
  T.eq(C.calibrateG0({}, wb), nil, "empty")
end)

T.test("control: longitudinal throttle and brake are exclusive", function()
  local p = {aAccel = 3, aBrake = 6}
  local st = C.newLong()
  T.eq(st.I, 0, "new state")
  local th, br, a = C.longitudinal(st, 20, 0, 18, 0.05, p)
  T.ok(th > 0 and br == 0, "accelerate")
  T.near(a, 0.8 * 2, 1e-12, "aCmd uses the old I")
  st = C.newLong()
  th, br = C.longitudinal(st, 10, -2, 12, 0.05, p)
  T.ok(th == 0 and br > 0, "brake")
  T.near(br, (2 + 1.6) / 6, 1e-12, "brake value")
  for i = 1, 200 do
    local vPlan, v = (i * 7) % 31, (i * 13) % 29
    local t, b = C.longitudinal(st, vPlan, ((i % 5) - 2) * 1.5, v, 0.04, p)
    T.ok(not (t > 0 and b > 0), "never both")
    T.ok(t >= 0 and t <= 1 and b >= 0 and b <= 1, "in range")
  end
end)

T.test("control: integrator clamp, anti-windup and dt <= 0", function()
  -- unsaturated output: the integrator reaches iMax and stops
  local st = C.newLong()
  local p = {kv = 0, ki = 1, iMax = 1.5, aAccel = 100, aBrake = 100}
  for _ = 1, 100 do C.longitudinal(st, 10, 0, 9, 0.1, p) end
  T.near(st.I, 1.5, 1e-12, "clamped at iMax")
  for _ = 1, 100 do C.longitudinal(st, 0, 0, 9, 0.1, p) end
  T.near(st.I, -1.5, 1e-12, "clamped at -iMax")
  -- saturated throttle: no further positive integration, unwinding allowed
  st = C.newLong()
  local sat = {kv = 0.8, ki = 0.3, aAccel = 1, aBrake = 6}
  C.longitudinal(st, 20, 0, 10, 0.1, sat)
  T.eq(st.I, 0, "no windup while throttle saturated")
  st.I = 1
  C.longitudinal(st, 0, 3, 1, 0.1, sat) -- still saturated (aCmd = 3.2), error negative
  T.near(st.I, 1 - 0.03, 1e-12, "unwinding while saturated")
  -- saturated brake: no further negative integration
  st = C.newLong()
  C.longitudinal(st, 0, -10, 10, 0.1, sat)
  T.eq(st.I, 0, "no windup while brake saturated")
  -- dt <= 0: nothing integrates
  st = C.newLong()
  C.longitudinal(st, 20, 0, 19, 0, p)
  C.longitudinal(st, 20, 0, 19, -0.1, p)
  T.eq(st.I, 0, "dt <= 0")
end)

-- The coast band and the brake's hysteresis (0.4.2 9d): a small deceleration
-- is the lift's, the brake only beyond it.
T.test("control: longitudinal with aCoast 0 is the controller without it", function()
  local p0 = {aAccel = 4, aBrake = 10}
  local p1 = {aAccel = 4, aBrake = 10, aCoast = 0}
  local a, b = C.newLong(), C.newLong()
  for i = 1, 300 do
    local vPlan, v, aPlan = 20 + ((i * 7) % 11) * 0.1, 20 + ((i * 13) % 9) * 0.1, ((i % 7) - 3) * 0.7
    local t0, b0, c0 = C.longitudinal(a, vPlan, aPlan, v, 0.05, p0)
    local t1, b1, c1 = C.longitudinal(b, vPlan, aPlan, v, 0.05, p1)
    T.eq(t1, t0, "throttle " .. i)
    T.eq(b1, b0, "brake " .. i)
    T.eq(c1, c0, "aCmd " .. i)
  end
  T.eq(b.I, a.I, "the same integrator")
end)

T.test("control: coast band releases both pedals, the brake engages past aCoast + BRAKE_ON and holds to aCoast",
  function()
  local p = {kv = 1, ki = 0, aAccel = 4, aBrake = 10, aCoast = 0.5}
  local st = C.newLong()
  -- aCmd = aPlan (e = 0, I = 0)
  local function at(aCmd) return C.longitudinal(st, 20, aCmd, 20, 0.05, p) end
  local th, br = at(0.4)
  T.ok(th > 0 and br == 0, "a positive demand is throttle")
  T.near(th, 0.1, 1e-12, "throttle aCmd / aAccel")
  th, br = at(-0.3)
  T.ok(th == 0 and br == 0, "within the band: the lift")
  th, br = at(-0.7)
  T.ok(th == 0 and br == 0, "past aCoast but under aCoast + BRAKE_ON: still the lift")
  th, br = at(-0.5 - C.BRAKE_ON - 0.05)
  T.ok(th == 0 and br > 0, "past aCoast + BRAKE_ON: the brake engages")
  T.near(br, (C.BRAKE_ON + 0.05) / 10, 1e-12, "brake (-aCmd - aCoast) / aBrake")
  th, br = at(-0.7)
  T.ok(br > 0, "engaged: holds while -aCmd > aCoast")
  T.near(br, 0.2 / 10, 1e-12, "the brake from the band's edge")
  th, br = at(-0.45)
  T.ok(th == 0 and br == 0, "-aCmd < aCoast releases it")
  th, br = at(-0.7)
  T.ok(br == 0, "released: the same demand does not re-engage it")
  for i = 1, 200 do
    local t, b = at(((i * 37) % 41 - 20) * 0.1)
    T.ok(not (t > 0 and b > 0), "never both")
  end
end)

T.test("control: coasting in the band does not wind the integrator down while the car slows by itself", function()
  local p = {kv = 0.8, ki = 0.3, aAccel = 4, aBrake = 10, aCoast = 0.5}
  -- the car 0.3 m/s over a flat plan, slowing at 0.5 m/s^2 with both pedals released
  local st = C.newLong()
  local v = 20.3
  for _ = 1, 10 do -- down to 20.05 m/s
    local th, br = C.longitudinal(st, 20, 0, v, 0.05, p)
    T.ok(th == 0 and br == 0, "coasting")
    v = v - 0.5 * 0.05
  end
  T.eq(st.I, 0, "no winding down while the lift slows the car")
  -- downhill: the released car does not slow (it gains speed): I winds down, the brake comes in
  st = C.newLong()
  v = 20.3
  local braked = false
  for _ = 1, 200 do
    local th, br = C.longitudinal(st, 20, 0, v, 0.05, p)
    if br > 0 then braked = true break end
    v = v + 0.1 * 0.05
  end
  T.ok(st.I < 0, "winding down while the car does not slow: " .. st.I)
  T.ok(braked, "the brake engages once the lift is not enough")
  -- below the plan in the band: winds up as before
  st = C.newLong()
  C.longitudinal(st, 20, -0.6, 19.9, 0.05, p)
  C.longitudinal(st, 20, -0.6, 19.9, 0.05, p)
  T.ok(st.I > 0, "winds up below the plan")
end)

-- docs/v0.4.2-slide-plan.md 3.5: the loose class's working slip 0.8 + 0.2 v,
-- asphalt's (0.5 + 0.1 v) for nil, "asphalt" and any other class.
T.test("control: tcsCoef per surface class: asphalt unchanged, loose allows more slip", function()
  for _, cls in ipairs({false, "asphalt", "unknown", "LOOSE"}) do
    local c = cls or nil
    T.eq(C.tcsCoef(1.5, 10, c), 1, tostring(cls) .. ": 1.5 m/s at 10 m/s is the working slip")
    T.near(C.tcsCoef(3.5, 10, c), C.tcsCoef(3.5, 10), 1e-15, tostring(cls) .. ": as without a class")
    T.near(C.tcsCoef(3.5, 10, c), (10 - 2 * 2) / 10, 1e-12, tostring(cls) .. ": 2 m/s of spin")
  end
  T.eq(C.tcsCoef(2.8, 10, "loose"), 1, "loose: 0.8 + 0.2 v = 2.8 m/s at 10 m/s keeps the full throttle")
  T.near(C.tcsCoef(3.5, 10, "loose"), (10 - 0.7 * 0.7) / 10, 1e-12, "loose: only 0.7 m/s counts at 10 m/s")
  T.eq(C.tcsCoef(0.8, 0, "loose"), 1, "loose at a standstill: 0.8 m/s")
  T.near(C.tcsCoef(1.8, 0, "loose"), (3 - 1) / 3, 1e-12, "loose: the reference speed is at least 3 m/s")
  T.near(C.tcsCoef(30, 10, "loose"), 0.05 / 10, 1e-12, "loose: the same floor")
  for _, v in ipairs({0, 2, 5, 10, 20, 40}) do
    for _, slip in ipairs({0.5, 1, 2, 4, 8}) do
      T.ok(C.tcsCoef(slip, v, "loose") >= C.tcsCoef(slip, v), "loose never cuts more: " .. slip .. " at " .. v)
    end
  end
end)

T.test("control: arcade reverse gate", function()
  local th, br, pb = C.gate(0, 0.5, 1, 0.5)
  T.ok(th == 0 and br == 0 and pb == 1, "slow and stopping: parking brake hold")
  th, br, pb = C.gate(0, 1, 0, 15)
  T.ok(br == 0 and pb == 0, "locked wheels at 15 m/s: brake released, no parking brake")
  th, br, pb = C.gate(0.3, 0, 0, 0)
  T.ok(th == 0.3 and pb == 0, "throttle releases the parking brake")
  th, br, pb = C.gate(0, 0.8, 20, 10)
  T.ok(br == 0.8 and pb == 0, "normal braking passes")
  th, br, pb = C.gate(0, 0, 50, 0.5)
  T.ok(pb == 0, "wheels turning: no hold")
end)

T.test("control: closed loop on a 50 m circle stays within 0.5 m at 10 m/s", function()
  local R = 50
  local pts = {}
  for j = 0, 300 do
    local th = -2 * math.pi * 0.9 * j / 300 -- clockwise = right turn
    pts[#pts + 1] = {x = R * math.cos(th), y = R * math.sin(th)}
  end
  local path = P.build(pts)
  local G0, v, dt = 0.1, 10, 1 / 30
  local x, y, heading = R, 0, -math.pi / 2 -- on the path, heading south (tangent)
  local r, hint, worst, steps = 0, nil, 0, 0
  while true do
    local proj = P.project(path, x, y, hint)
    hint = proj.i
    if proj.s > path.length - 30 then break end
    if steps > 30 then worst = math.max(worst, math.abs(proj.lat)) end
    local car = {x = x, y = y, fx = math.cos(heading), fy = math.sin(heading)}
    local tgt = C.pursuitPoint(path, proj.s, v)
    local kCmd = C.pursuit(car, tgt.x, tgt.y)
    local s = C.steer(kCmd, v, r, {G0 = G0})
    r = v * G0 * s -- right-positive yaw rate
    heading = heading - r * dt
    x, y = x + v * math.cos(heading) * dt, y + v * math.sin(heading) * dt
    steps = steps + 1
  end
  T.ok(steps > 700, "drove the circle: " .. steps)
  T.ok(worst < 0.5, "max |lat| " .. worst)
end)

-- (q160) the steering law the way vown composes it (kCmd = pursuit + trackCorrection, then
-- steer), with betaR as the noisy rear-axle slip angle. fade(v) is the weight vown applies
-- to betaR: C.betaFade (the fix) or 1 (the law before q160).
local function q160Steer(v, betaR, fade)
  local car = {x = 0.05, y = 0, fx = 0, fy = 1} -- 0.05 m right of a straight north path
  local b = betaR * fade(v)
  local k = C.pursuit({x = car.x, y = car.y, fx = 0, fy = 1, beta = b * C.trackFade(v)}, 0, 6.5)
  k = k + C.trackCorrection(0.05, C.courseError(0, 1, 0, 1, b), v)
  return (C.steer(k, v, 0, {G0 = 0.17, K = 0}))
end

local function q160Run(v, fade)
  local out, flips, maxStep, prev, prevD = {}, 0, 0, nil, 0
  for i = 1, 90 do
    local s = q160Steer(v, (i % 2 == 0 and 1 or -1) * math.rad(5), fade)
    out[i] = s
    if prev then
      local d = s - prev
      maxStep = math.max(maxStep, math.abs(d))
      if math.abs(d) > 1e-9 then
        if prevD ~= 0 and (d > 0) ~= (prevD > 0) then flips = flips + 1 end
        prevD = d
      end
    end
    prev = s
  end
  return out, flips, maxStep
end

T.test("control: betaFade ramps 0 -> 1 over 3..6 m/s (q160)", function()
  T.eq(C.betaFade(0), 0, "standstill")
  T.eq(C.betaFade(3), 0, "3 m/s")
  T.near(C.betaFade(4.5), 0.5, 1e-12, "4.5 m/s")
  T.eq(C.betaFade(6), 1, "6 m/s")
  T.eq(C.betaFade(40), 1, "40 m/s")
  T.eq(C.betaFade(0 / 0), 0, "NaN")
end)

T.test("control: crawl speed ignores a noisy betaR, no steering twitch (q160)", function()
  local _, flips, maxStep = q160Run(2, C.betaFade)
  T.ok(maxStep < 0.03, "max per-sample steering change " .. maxStep)
  T.ok(flips < 4, "steering sign flips " .. flips)
  -- the law before q160 does twitch with the same input (the test's reason to exist)
  local _, flips0, maxStep0 = q160Run(2, function() return 1 end)
  T.ok(maxStep0 > 0.1 and flips0 > 20, "old law: step " .. maxStep0 .. " flips " .. flips0)
end)

T.test("control: from 6 m/s betaR acts as before q160 (identical output)", function()
  for _, v in ipairs({6, 12, 25, 60}) do
    local new = q160Run(v, C.betaFade)
    local old = q160Run(v, function() return 1 end)
    for i = 1, #old do T.near(new[i], old[i], 1e-9, "v " .. v .. " sample " .. i) end
  end
end)
