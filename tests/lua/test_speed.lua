-- fearless/speed: profile limits, braking, friction ellipse, slopes, forward pass.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local P = require("fearless/path")
local S = require("fearless/speed")

local G = 9.81

local function isNum(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end

local function allFinite(prof)
  for _, f in ipairs({"v", "a", "vLimit"}) do
    for i, x in ipairs(prof[f]) do
      if not isNum(x) then return false, f .. "[" .. i .. "]" end
    end
  end
  return isNum(prof.endS)
end

local function straight(len, slope)
  local pts = {}
  for x = 0, len, 5 do pts[#pts + 1] = {x = x, y = 0, z = x * (slope or 0)} end
  return P.build(pts)
end

-- 150 m straight east, then a right-hand arc of radius R (90 degrees), then 100 m south.
local function straightIntoCurve(R)
  local pts = {}
  for x = 0, 150, 5 do pts[#pts + 1] = {x = x, y = 0} end
  local m = math.ceil(R * math.pi / 2)
  for j = 1, m do
    local th = math.pi / 2 * j / m
    pts[#pts + 1] = {x = 150 + R * math.sin(th), y = -R + R * math.cos(th)}
  end
  for d = 5, 100, 5 do pts[#pts + 1] = {x = 150 + R, y = -R - d} end
  return P.build(pts)
end

-- fn with the drivable-curvature mean off (S.CURVE_MEAN_K): tests of the
-- limits' other rules on point curvatures (single-sample spikes, a polygon's
-- arc ends) that the mean would smooth.
local function pointK(fn)
  return function()
    local was = S.CURVE_MEAN_K
    S.CURVE_MEAN_K = math.huge
    local ok, err = pcall(fn)
    S.CURVE_MEAN_K = was
    if not ok then error(err, 0) end
  end
end

local function opts(t)
  local o = {aLat = S.const(5), aBrake = S.const(6), aAccel = S.const(3)}
  for k, v in pairs(t or {}) do o[k] = v end
  return o
end

T.test("speed: const helper", function()
  T.eq(S.const(4.2)(99), 4.2, "returns its value")
end)

T.test("speed: profile ends at exactly 0 at the window end", function()
  -- 150 m/s (the default vMax, docs/v0.3.4-topspeed-plan.md 3.1) needs 1 875 m at 6 m/s^2
  local path = straight(2500)
  local prof = S.profile(path, opts())
  T.ok(allFinite(prof), "finite")
  T.eq(prof.endS, path.length, "endS")
  T.eq(prof.v[path.n], 0, "last sample 0")
  T.eq(prof.v[1], 150, "vMax far from the end")
  local v, a = S.at(path, prof, path.length)
  T.eq(v, 0, "S.at at the end")
  T.eq(a, 0, "S.at a at the end")
  -- the last braking step uses the full deceleration
  local p = path.pts[path.n - 1]
  T.near(prof.v[path.n - 1], math.sqrt(2 * 6 * (path.length - p.s)), 1e-9, "stop from the last step")
end)

T.test("speed: stopS between samples stops exactly there", function()
  local path = straight(300)
  local prof = S.profile(path, opts({stopS = 101}))
  T.eq(prof.endS, 101, "endS")
  for i, p in ipairs(path.pts) do
    if p.s >= 101 then T.eq(prof.v[i], 0, "zero beyond stopS at " .. p.s) end
  end
  -- sample at s = 100 is 1 m before the stop: v^2 <= 2 * 1 * aBrake
  local i100 = 51
  T.near(path.pts[i100].s, 100, 1e-9, "sample 51 at 100 m")
  T.near(prof.v[i100], math.sqrt(12), 1e-9, "exact remaining distance")
  T.near(prof.a[i100], -6, 1e-9, "planned decel to the stop")
  T.eq((S.at(path, prof, 101)), 0, "S.at at stopS")
  T.eq((S.at(path, prof, 150)), 0, "S.at beyond stopS")
  T.near((S.at(path, prof, 100.5)), math.sqrt(12) / 2, 1e-9, "S.at interpolates to 0 at stopS")
  -- stopS before the start and an exact sample position
  local none = S.profile(path, opts({stopS = -5}))
  T.eq(none.endS, 0, "clamped endS")
  for i = 1, path.n do T.eq(none.v[i], 0, "all zero") end
  local exact = S.profile(path, opts({stopS = 100}))
  T.eq(exact.v[i100], 0, "zero at a sample equal to stopS")
  T.near(exact.v[i100 - 1], math.sqrt(24), 1e-9, "2 m before")
end)

T.test("speed: never exceeds the curve limit and brakes within aBrake", pointK(function()
  for _, R in ipairs({20, 50, 200}) do
    local path = straightIntoCurve(R)
    local prof = S.profile(path, opts())
    T.ok(allFinite(prof), "finite")
    local minV = math.huge
    for i, p in ipairs(path.pts) do
      local k = math.abs(p.k)
      if k > 1e-6 then
        T.ok(prof.v[i] <= math.sqrt(5 / k) + 1e-9, "curve limit R=" .. R .. " at " .. p.s)
      end
      T.ok(prof.v[i] <= prof.vLimit[i] + 1e-9, "below vLimit")
      if i < path.n then
        local ds = path.pts[i + 1].s - p.s
        T.ok(prof.v[i] ^ 2 - prof.v[i + 1] ^ 2 <= 2 * ds * 6 + 1e-6, "braking within aBrake at " .. p.s)
      end
      if p.s > 150 and p.s < 150 + R then minV = math.min(minV, prof.v[i]) end
    end
    T.near(minV, math.sqrt(5 * R), 0.06 * math.sqrt(5 * R), "curve speed R=" .. R)
  end
end))

T.test("speed: friction ellipse lowers speed before a curve vs pure braking", function()
  local path = straightIntoCurve(50)
  local prof = S.profile(path, opts())
  -- pure braking reference with the same limits
  local ref = {}
  ref[path.n] = 0
  for i = path.n - 1, 1, -1 do
    local ds = path.pts[i + 1].s - path.pts[i].s
    ref[i] = math.min(prof.vLimit[i], math.sqrt(ref[i + 1] ^ 2 + 2 * ds * 6))
  end
  local lower = 0
  for i = 1, path.n do
    T.ok(prof.v[i] <= ref[i] + 1e-9, "never above pure braking")
    if path.pts[i].s < 150 and prof.v[i] < ref[i] - 0.05 then lower = lower + 1 end
  end
  T.ok(lower >= 3, "lower before the curve on " .. lower .. " samples")
end)

T.test("speed: crest limit v^2 <= 0.8 g / kz", function()
  local pts = {}
  -- R = 100 parabola for |x| <= 20, then constant 20 % slopes (long run-out for braking)
  for x = -300, 300, 2 do
    local ax = math.abs(x)
    pts[#pts + 1] = {x = x, y = 0, z = ax <= 20 and -x * x / 200 or -(2 + 0.2 * (ax - 20))}
  end
  local path = P.build(pts)
  local prof = S.profile(path, opts())
  local top = 0
  for i, p in ipairs(path.pts) do
    if p.kz > 0 then T.ok(prof.v[i] ^ 2 <= 0.8 * G / p.kz + 1e-6, "crest limit at " .. p.s) end
    if math.abs(p.x) < 2 then top = prof.v[i] end
  end
  T.near(top, math.sqrt(0.8 * G * 100), 1.5, "speed at the top")
end)

T.test("speed: downhill needs a longer stopping distance than flat, uphill shorter", function()
  local flat, down, up = straight(300), straight(300, -0.1), straight(300, 0.1)
  local pf, pd, pu = S.profile(flat, opts()), S.profile(down, opts()), S.profile(up, opts())
  -- compare at the same distance before the end (the sloped paths are longer in 3D)
  local checked = 0
  for d = 4, 200, 3 do -- (inside the last segment S.at interpolates v linearly)
    local vf = S.at(flat, pf, flat.length - d)
    local vd = S.at(down, pd, down.length - d)
    local vu = S.at(up, pu, up.length - d)
    T.ok(vd < vf, "downhill slower " .. d .. " m before the end")
    T.ok(vu > vf, "uphill faster " .. d .. " m before the end")
    checked = checked + 1
  end
  T.ok(checked > 10, "distances compared")
  -- steep downhill: braking floored at minDecel, profile still reaches 0
  local steep = straight(300, -1)
  local ps = S.profile(steep, opts({minDecel = 0.5}))
  T.ok(allFinite(ps), "finite")
  T.eq(ps.v[steep.n], 0, "still ends at 0")
  T.ok(ps.v[steep.n - 1] > 0, "minDecel floor keeps a positive speed")
end)

T.test("speed: forward pass from v0 limited by aAccel", function()
  local path = straight(500)
  local prof = S.profile(path, opts({v0 = 0, sStart = 0}))
  T.ok(allFinite(prof), "finite")
  T.eq(prof.v[1], 0, "starts at v0")
  for i = 2, path.n do
    local ds = path.pts[i].s - path.pts[i - 1].s
    T.ok(prof.v[i] ^ 2 - prof.v[i - 1] ^ 2 <= 2 * ds * 3 + 1e-6, "accel within aAccel at " .. i)
  end
  T.near(prof.v[51], math.sqrt(2 * 3 * 100), 1e-6, "v at 100 m from standstill")
  T.near(prof.a[10], 3, 1e-6, "planned accel")
  -- samples behind the car hold its speed (S.at interpolates across the
  -- car's segment); car mid-segment
  local mid = S.profile(path, opts({v0 = 10, sStart = 101}))
  T.eq(mid.v[1], 10, "behind the car: v0")
  T.eq(mid.v[51], 10, "the sample just behind the car: v0")
  T.near(mid.v[52], math.sqrt(100 + 2 * 3 * 1), 1e-9, "1 m after the car")
  local vAt = S.at(path, mid, 101)
  T.ok(vAt >= 10 - 1e-9 and vAt <= mid.v[52] + 1e-9, "S.at at the car between v0 and the next sample: " .. vAt)
  -- from standstill 9 m into the window (GE's window starts 10 m behind the car)
  local still = S.profile(path, opts({v0 = 0, sStart = 9}))
  local v0At, a0At = S.at(path, still, 9)
  T.ok(v0At <= math.sqrt(2 * 3 * 1) + 1e-9 and a0At > 0,
    string.format("standing car: at most the next sample's speed, accelerating: %.2f m/s, %.2f m/s^2", v0At, a0At))
  -- uphill forward pass is weaker
  local up = straight(400, 0.1)
  local pu = S.profile(up, opts({v0 = 0}))
  T.ok(pu.v[40] < prof.v[40], "uphill accelerates slower")
end)

-- 0.4.2 play test (log 223149, 636.3 s): the car just past a sample whose bend
-- limit is below its speed (a corner of the snapped route's node polygon),
-- the limit rising again ahead. The sample behind kept its low limit while
-- the forward pass started from the car's speed at the next one: the
-- segment under the car planned +23 m/s^2 and a speed below the car's
-- (feed-forward 11.12, throttle 1, then brake 0.92).
T.test("speed: the segment under the car never plans more than the car can accelerate", function()
  local path = straight(200)
  local function at(sm)
    for i, p in ipairs(path.pts) do if math.abs(p.s - sm) < 1e-6 then return p end end
  end
  -- the sample at 100 m (the path is resampled every 2 m): the bend limit sqrt(5 / k) = 10 m/s
  at(100).k = 0.05
  for _, sStart in ipairs({100.2, 101, 101.8}) do
    local prof = S.profile(path, opts({v0 = 14.7, sStart = sStart}))
    local vAt, aAt = S.at(path, prof, sStart)
    T.ok(aAt <= 3 + 1e-6, string.format("at %.1f m: planned accel within aAccel: %.2f m/s^2", sStart, aAt))
    T.ok(vAt >= 14.7 - 1e-6, string.format("at %.1f m: planned speed not below the car's: %.2f", sStart, vAt))
  end
  -- the limit ahead still below the car's speed: the segment under the car
  -- held flat at the limit at the car (12.07 m/s, linear between 10 and
  -- 14.1: the speed loop brakes; 0.4.2 review), S.at blending in only the
  -- next segment's rise at the car's acceleration
  at(102).k = 0.025 -- 14.1 m/s at 102 m
  local prof = S.profile(path, opts({v0 = 14.7, sStart = 101}))
  local vAt, aAt = S.at(path, prof, 101)
  local i100
  for i, p in ipairs(path.pts) do if math.abs(p.s - 100) < 1e-6 then i100 = i end end
  T.ok(prof.a[i100] <= 0, "a lower limit ahead: the segment under the car does not rise: " .. prof.a[i100])
  T.ok(aAt <= 0.5 * 3 + 1e-6, "a lower limit ahead: planned accel within half of aAccel: " .. aAt)
  T.ok(vAt <= 14.7 + 1e-6 and vAt >= math.sqrt(0.2 * 100) - 1e-6, "between the limit ahead and the car's speed: " .. vAt)
end)

-- 0.4.2 review: the lift of the sample behind the car took the car's speed
-- and the next sample's plan only, so a limit still acting under the car was
-- lost: bend limits 10 m/s at 100 m and 12 m/s at 102 m, the car at 14.7 m/s
-- just past 100 m planned 12 m/s where the limit is ~10.2 (the speed loop
-- braked too late). The plan at the car stays within the static limit there
-- (linear between the samples, as S.at and vown staticCapAt), the
-- segment under the car flat; also with a cap (an evasion's or the lane mode's).
T.test("speed: the plan at the car never exceeds the limit at the car", function()
  local function limitAt(path, prof, s)
    for i = 1, path.n - 1 do
      local a, b = path.pts[i], path.pts[i + 1]
      if a.s <= s and s < b.s then
        local t = (s - a.s) / (b.s - a.s)
        return prof.vLimit[i] + (prof.vLimit[i + 1] - prof.vLimit[i]) * t
      end
    end
  end
  local cases = {
    {k100 = 0.05, k102 = 5 / 144},           -- bend limits 10 -> 12 m/s
    {k100 = 0.05, k102 = 0, caps = {{101, 101, 11}}}, -- bend 10 m/s, then a cap 11 m/s
  }
  for c, case in ipairs(cases) do
    local path, i100 = straight(200), nil
    for i, p in ipairs(path.pts) do
      if math.abs(p.s - 100) < 1e-6 then p.k, i100 = case.k100, i end
      if math.abs(p.s - 102) < 1e-6 then p.k = case.k102 end
    end
    for _, sStart in ipairs({100.2, 101, 101.8}) do
      local prof = S.profile(path, opts({v0 = 14.7, sStart = sStart, caps = case.caps}))
      local vAt, aAt = S.at(path, prof, sStart)
      local lim = limitAt(path, prof, sStart)
      -- the excess the interpolation can leave: at most the rise the car's
      -- acceleration (3 m/s^2) allows over the distance to the next sample
      local tol = 2 * (102 - sStart) * 3 / (2 * lim) + 1e-9
      T.ok(vAt <= lim + tol, string.format("case %d at %.1f m: plan %.3f within the limit at the car %.3f", c, sStart, vAt, lim))
      -- the segment under the car is flat (no throttle burst while the car
      -- brakes to the limit); S.at only blends in the next segment's rise
      -- towards 102 m, at most the car's acceleration
      T.ok(prof.a[i100] <= 1e-6, string.format("case %d at %.1f m: the segment under the car does not rise: %.3f m/s^2", c, sStart, prof.a[i100]))
      T.ok(aAt <= (sStart - 100) / 2 * 3 + 1e-6, string.format("case %d at %.1f m: planned accel %.3f m/s^2", c, sStart, aAt))
    end
  end
end)

-- 0.4.2 review: the curveSpan window started at sStart, so the slow sample
-- the car had just passed fell out of it the moment the car passed it: raw
-- limits 10 m/s at 100 m and 12 m/s at 102 m, a rebuild at 100.01 m raised
-- the filtered limit at 102 m from 10 to 12 (and the lift the target with
-- it), the step between nodes the filter removes. The window keeps the last
-- sample at or behind sStart.
T.test("speed: the curveSpan window keeps the sample the car has just passed", pointK(function()
  local path = straight(200)
  local i102
  for i, p in ipairs(path.pts) do
    if math.abs(p.s - 100) < 1e-6 then p.k = 0.05 end
    if math.abs(p.s - 102) < 1e-6 then p.k, i102 = 5 / 144, i end
  end
  for _, sStart in ipairs({99.99, 100, 100.01, 101.9}) do
    local prof = S.profile(path, opts({v0 = 10, sStart = sStart, curveSpan = S.CURVE_SPAN}))
    T.near(prof.vLimit[i102], 10, 1e-9, string.format("rebuilt at %.2f m: the limit at 102 m holds the passed bend's", sStart))
  end
  -- still only behind the car's sample: a sample further behind is out
  path.pts[i102 - 2].k = 0.08 -- 7.9 m/s at 98 m
  local prof = S.profile(path, opts({v0 = 10, sStart = 100.01, curveSpan = S.CURVE_SPAN}))
  T.near(prof.vLimit[i102], 10, 1e-9, "the sample before the passed one is out of the window")
end))

-- docs/v0.3.4-topspeed-plan.md 4: what binds each sample (prof.lim, S.limAt).
T.test("speed: lim names what binds the profile", function()
  local path = straight(2500)
  local prof = S.profile(path, opts())
  T.eq(prof.lim[1], "vmax", "a long straight: vmax")
  T.eq(S.limAt(path, prof, 3), "vmax", "S.limAt on the straight")
  T.eq(prof.lim[path.n - 1], "end", "the braking ramp to the end")
  T.eq(prof.lim[path.n], "end", "the last sample")
  T.eq(S.limAt(path, prof, path.length - 1), "end", "S.limAt before the end")
  T.eq(S.limAt(path, prof, path.length + 5), "end", "S.limAt past the end")
  T.eq(S.limAt(path, prof, 0 / 0), "end", "S.limAt NaN")
  local stop = S.profile(path, opts({stopS = 101}))
  T.eq(S.limAt(path, stop, 100.5), "end", "the sample after s lies past stopS")
  T.eq(stop.lim[path.n], "end", "past stopS")
  -- a braking ramp inherits the curve that it brakes for
  local curve = straightIntoCurve(60)
  local cp = S.profile(curve, opts())
  T.eq(S.limAt(curve, cp, 2), "curve", "straight before the curve brakes for it")
  local inCurve = nil
  for i, p in ipairs(curve.pts) do
    if p.s > 200 and p.s < 220 then inCurve = cp.lim[i] end
  end
  T.eq(inCurve, "curve", "in the curve")
  -- a crest (the R = 100 parabola of the crest test) on long gentle slopes
  local pts = {}
  for x = -1500, 1500, 2 do
    local ax = math.abs(x)
    pts[#pts + 1] = {x = x, y = 0, z = ax <= 20 and -x * x / 200 or -(2 + 0.2 * (ax - 20))}
  end
  local crest = P.build(pts)
  local kp = S.profile(crest, opts())
  T.eq(S.limAt(crest, kp, 1500), "crest", "at the top")
  T.eq(S.limAt(crest, kp, 1400), "crest", "braking for the crest")
  -- the forward pass: accelerating from v0
  local fwd = S.profile(path, opts({v0 = 0, sStart = 0}))
  T.eq(S.limAt(path, fwd, 50), "none", "accelerating: none")
  T.eq(fwd.lim[1], "none", "the car's sample")
  local mid = S.profile(path, opts({v0 = 10, sStart = 101}))
  T.eq(mid.lim[1], "none", "behind the car: its speed")
  T.eq(S.limAt(path, mid, 2400), "end", "the end binds after the forward pass")
  local fast = S.profile(path, opts({v0 = 150, sStart = 0}))
  T.eq(S.limAt(path, fast, 10), "vmax", "at vMax the forward pass does not bind")
  -- the menu's cap lowers aLat: a gentle curve binds where vMax did not
  local arc = straightIntoCurve(1500)
  local capped = S.profile(arc, opts({aLat = S.const(1)}))
  local un = S.profile(arc, opts({aLat = S.const(100)}))
  T.eq(S.limAt(arc, capped, 400), "curve", "a low aLat: curve")
  T.eq(S.limAt(arc, un, 400), "vmax", "a high aLat: vmax")
end)

T.test("speed: stopBrake brakes only the ramp down to stopS, the curve's ramp keeps aBrake", function()
  local path = straightIntoCurve(50) -- the arc from s 150 to about 228.5
  local stopS = 280
  local p6 = S.profile(path, opts({stopS = stopS}))
  local p9 = S.profile(path, opts({stopS = stopS, stopBrake = S.const(9)}))
  T.ok(allFinite(p9), "finite")
  local nEnd, nCurve = 0, 0
  for i, p in ipairs(path.pts) do
    if p.s >= 240 and p.s < stopS then
      nEnd = nEnd + 1
      T.near(p9.v[i] ^ 2, 2 * 9 * (stopS - p.s), 1e-6, "the stop's ramp at stopBrake at " .. p.s)
      T.near(p6.v[i] ^ 2, 2 * 6 * (stopS - p.s), 1e-6, "without it at aBrake at " .. p.s)
      T.eq(p9.lim[i], "end", "the stop binds at " .. p.s)
    elseif p.s <= 200 then
      T.eq(p9.v[i], p6.v[i], "the curve's ramp and the arc unchanged at " .. p.s)
      if p9.lim[i] == "curve" and p.s < 150 then nCurve = nCurve + 1 end
    end
  end
  T.ok(nEnd >= 5 and nCurve >= 1, "both ramps sampled: " .. nEnd .. ", " .. nCurve)
  local same = S.profile(path, opts({stopS = stopS, stopBrake = S.const(6)}))
  for i = 1, path.n do T.eq(same.v[i], p6.v[i], "stopBrake = aBrake: the same profile") end
end)

T.test("speed: S.at interpolation", function()
  local path = straight(400)
  local prof = S.profile(path, opts({v0 = 0}))
  local v, a = S.at(path, prof, 21)
  T.near(v, 0.5 * (prof.v[11] + prof.v[12]), 1e-9, "v halfway")
  T.near(a, 0.5 * (prof.a[11] + prof.a[12]), 1e-9, "a halfway")
  T.eq((S.at(path, prof, -4)), prof.v[1], "before the start")
  T.eq((S.at(path, prof, 0 / 0)), 0, "NaN s")
end)

T.test("speed: degenerate inputs stay finite", function()
  local short = P.build({{x = 0, y = 0}, {x = 1, y = 0}})
  local prof = S.profile(short, opts({v0 = 5}))
  T.ok(allFinite(prof), "two samples")
  T.eq(prof.v[2], 0, "end 0")
  local curve = straightIntoCurve(20)
  local zero = S.profile(curve, opts({aLat = S.const(0), aBrake = S.const(0 / 0), aAccel = S.const(-1)}))
  T.ok(allFinite(zero), "zero / NaN accelerations")
  local fn = S.profile(curve, {aLat = function(v) return 4 + 0.02 * v end,
    aBrake = function(v) return 7 - 0.03 * v end, aAccel = function() return 2 end, v0 = 3})
  T.ok(allFinite(fn), "speed-dependent functions")
end)

T.test("speed: opts.caps caps [s0, s1] (with the spans reaching into it), ramps at aBrake; without it the same", function()
  local path = straightIntoCurve(50) -- 2 m samples
  local base = S.profile(path, opts({stopS = 280}))
  -- an empty list and malformed entries change nothing, bit for bit
  for _, caps in ipairs({{}, {{10, 5, 3}}, {{0 / 0, 50, 3}}, {"x", {1, 2}}}) do
    local p = S.profile(path, opts({stopS = 280, caps = caps}))
    for i = 1, path.n do
      T.eq(p.v[i], base.v[i], "no cap: v at " .. i)
      T.eq(p.a[i], base.a[i], "no cap: a at " .. i)
      T.eq(p.lim[i], base.lim[i], "no cap: lim at " .. i)
    end
  end
  -- 8 m/s over [61, 75] (not on the 2 m grid), with the forward pass
  local s0, s1, vc = 61, 75, 8
  local p = S.profile(path, opts({stopS = 280, caps = {{s0, s1, vc}}, v0 = 20, sStart = 0}))
  T.ok(allFinite(p), "finite")
  for s = s0, s1, 0.25 do
    local v = S.at(path, p, s)
    T.ok(v <= vc + 1e-9, string.format("<= the cap at %.2f: %.4f", s, v))
  end
  T.ok(S.at(path, p, 68) == vc, "the cap binds inside")
  T.eq(S.limAt(path, p, 68), "cap", "lim names the cap")
  -- the ramp down to the cap brakes with aBrake (6): v^2 = vc^2 + 2 * 6 * (s_first - s)
  local first
  for i, q in ipairs(path.pts) do
    if q.s >= s0 - 2 and p.lim[i] == "cap" then first = first or i end
  end
  T.ok(first ~= nil and path.pts[first].s <= s0, "the sample before s0 is capped too")
  local nRamp = 0
  for i = 1, first - 1 do
    local q = path.pts[i]
    local want = vc ^ 2 + 2 * 6 * (path.pts[first].s - q.s)
    if want < base.v[i] ^ 2 and p.lim[i] == "cap" then
      nRamp = nRamp + 1
      T.near(p.v[i] ^ 2, want, 1e-6, "the ramp at aBrake at " .. q.s)
    end
  end
  T.ok(nRamp >= 3, "the ramp sampled: " .. nRamp)
  -- beyond the cap the profile accelerates again (forward pass) and from
  -- the curve on it is the one without the cap
  T.ok(S.at(path, p, 120) > vc + 3, "accelerates after the cap")
  local baseV0 = S.profile(path, opts({stopS = 280, v0 = 20, sStart = 0}))
  for i, q in ipairs(path.pts) do
    if q.s >= 160 then T.eq(p.v[i], baseV0.v[i], "unchanged from the curve on at " .. q.s) end
  end
  -- a cap above the profile changes nothing; two caps take the lower
  local high = S.profile(path, opts({stopS = 280, caps = {{0, 300, 200}}}))
  for i = 1, path.n do T.eq(high.v[i], base.v[i], "a cap above the profile: unchanged at " .. i) end
  local two = S.profile(path, opts({stopS = 280, caps = {{60, 80, 10}, {70, 90, 5}}}))
  T.ok(S.at(path, two, 65) <= 10 + 1e-9 and S.at(path, two, 85) <= 5 + 1e-9, "both caps hold")
  T.near(S.at(path, two, 75), 5, 1e-9, "the lower one where they overlap")
end)

-- An R 25 m circle of irregular nodes (3.7-9.4 m apart, up to 0.35 m off it,
-- like the snapped route's navgraph polygon): the curvature swings node to
-- node. The bend limit is the lowest raw one of the CURVE_SPAN behind it
-- (from the last sample at or behind sStart on, where the raw one is <= CURVE_SPAN_V): it holds past a
-- dip, never moves toward the car, never above the raw one; curveSpan 0 is
-- the raw one, and a fast line's limit stays raw.
T.test("speed: the bend limit is the lowest one of the curveSpan behind it (from sStart on), curveSpan 0 the raw one", function()
  T.eq(S.profile(straight(20), opts({})).vLimit[1], S.profile(straight(20), opts({curveSpan = 0})).vLimit[1], "off by default")
  local steps = {6.6, 4.1, 8.0, 3.8, 7.4, 4.5, 9.4, 5.3, 3.7, 6.7}
  local jit = {0.3, -0.2, 0.1, -0.35, 0.25, 0, -0.15, 0.2, -0.3}
  local pts, ang = {{x = 0, y = -25, z = 0}}, 0
  for j = 1, 24 do
    ang = ang + steps[(j - 1) % #steps + 1] / 25
    local r = 25 + jit[(j - 1) % #jit + 1]
    pts[#pts + 1] = {x = math.sin(ang) * r, y = -math.cos(ang) * r, z = 0}
  end
  local path = P.build(pts)
  local raw = S.profile(path, opts({curveSpan = 0}))
  for _, sStart in ipairs({-math.huge, 30}) do
    local o = opts({curveSpan = S.CURVE_SPAN})
    if sStart > -math.huge then o.v0, o.sStart = 30, sStart end
    local p = S.profile(path, o)
    -- the window starts at the last sample at or behind sStart (the one the car has just passed)
    local sFrom = sStart
    for j = 1, path.n do if path.pts[j].s <= sStart then sFrom = path.pts[j].s end end
    local lowered = 0
    for i = 1, path.n do
      local s, want = path.pts[i].s, raw.vLimit[i]
      for j = 1, path.n do
        local sj = path.pts[j].s
        if s >= sStart and raw.vLimit[i] <= S.CURVE_SPAN_V and sj <= s and sj >= math.max(s - S.CURVE_SPAN, sFrom) then
          want = math.min(want, raw.vLimit[j])
        end
      end
      T.near(p.vLimit[i], want, 1e-9, string.format("the window's lowest at %.1f (sStart %s)", s, tostring(sStart)))
      T.ok(p.vLimit[i] <= raw.vLimit[i] + 1e-12, "never above the raw limit")
      if p.vLimit[i] < raw.vLimit[i] - 1e-6 then lowered = lowered + 1 end
    end
    T.ok(lowered > 5, "the noise is filtered: " .. lowered .. " samples lowered")
  end
  -- the same polygon 6x larger (R 150): its limits are above CURVE_SPAN_V, left raw
  local big = {}
  for i, p in ipairs(pts) do big[i] = {x = p.x * 6, y = p.y * 6, z = 0} end
  local bp = P.build(big)
  local bRaw, bF = S.profile(bp, opts({curveSpan = 0})), S.profile(bp, opts({curveSpan = S.CURVE_SPAN}))
  local fast = 0
  for i = 1, bp.n do
    if bRaw.vLimit[i] > S.CURVE_SPAN_V then
      fast = fast + 1
      T.eq(bF.vLimit[i], bRaw.vLimit[i], "a fast bend's limit stays raw at " .. i)
    end
  end
  T.ok(fast > 5, "the large circle's limits are fast: " .. fast)
end)

-- A car 0.6 m/s below a braking ramp (rebuilt below its old plan): the
-- forward pass would rise +3 m/s^2 into the ramp and brake at once; the
-- peak (< HUMP_DV, back at the level within HUMP_T) is held flat. A rise to
-- a flat top (vMax, then the ramp down to stopS) is no peak.
T.test("speed: a short peak of the forward pass into a braking ramp is held flat, a flat top is not", function()
  local path = straight(300)
  local o = {stopS = 200, caps = {{6, 30, 9.5}}, v0 = 10, sStart = 0}
  local p = S.profile(path, opts(o))
  local off = S.profile(path, opts({stopS = 200, caps = {{6, 30, 9.5}}, v0 = 10, sStart = 0, humpDv = 0}))
  T.ok(S.at(path, off, 2) > 10.5, string.format("without the rule the plan peaks: %.3f", S.at(path, off, 2)))
  for s = 0, 4, 0.25 do
    T.ok(S.at(path, p, s) <= 10 + 1e-9, string.format("held at the car's speed at %.2f: %.4f", s, S.at(path, p, s)))
  end
  for i = 1, path.n do T.ok(p.v[i] <= off.v[i] + 1e-12, "only lowers at " .. i) end
  T.near(S.at(path, p, 20), 9.5, 1e-9, "the cap still binds")
  local flat = S.profile(path, opts({stopS = 200, vMax = 10.5, v0 = 10, sStart = 0}))
  T.near(S.at(path, flat, 40), 10.5, 1e-9, "a flat top: the car closes up to it")
end)

-- 0.4.3 M: the curve limit from a drivable curvature, and the grip prior ---------------

local GR = require("fearless/grip")
local STYLE = require("fearless/style")

-- vown's dirLimit on an empty profile (fearless/grip, mu 1.32 as the game log's
-- asphalt): with the style's gripShare prior or without it (prior nil); as
-- vown, the prior's braking only on the ramps into a bend (curveBrake, 0.4.3 5b).
local function gripOpts(prior, t)
  local mu = 1.32
  local function lim(dir, brakePrior)
    return function(v)
      local l = GR.minLimit(nil, nil, dir, v, 1, prior, brakePrior)
      return l.fp * (l.k / GR.K0) * 0.6 * 0.95 * mu * G
    end
  end
  local o = {aLat = lim("lat"), aBrake = lim("brake"), aAccel = lim("accel"), curveBrake = lim("brake", true),
    curveSpan = S.CURVE_SPAN}
  for k, v in pairs(t or {}) do o[k] = v end
  return o
end

-- A country road of gentle bends, R 300-1000 m, alternating, 5 m samples.
local function gentleRoad()
  local pts, x, y, h = {{x = 0, y = 0}}, 0, 0, 0
  for _, b in ipairs({{R = 600, len = 300}, {R = -300, len = 250}, {R = 1000, len = 400}, {R = -450, len = 300},
    {R = 350, len = 200}, {R = 0, len = 150}, {R = -800, len = 350}}) do
    for _ = 1, b.len / 5 do
      if b.R ~= 0 then h = h + 5 / b.R end
      x, y = x + 5 * math.cos(h), y + 5 * math.sin(h)
      pts[#pts + 1] = {x = x, y = y}
    end
  end
  return P.build(pts)
end

T.test("speed: a gentle-bend road's profile is bit for bit the same with the curvature mean and the grip prior", function()
  local path = gentleRoad()
  local maxK = 0
  for i = 1, path.n do maxK = math.max(maxK, math.abs(path.pts[i].k)) end
  T.ok(maxK < S.CURVE_MEAN_K, "gentle: |k| <= " .. maxK)
  local function profiles(o)
    local was = S.CURVE_MEAN_K
    S.CURVE_MEAN_K = math.huge
    local before = S.profile(path, o)
    S.CURVE_MEAN_K = was
    return before, S.profile(path, o)
  end
  local same, endDv = 0, 0
  for _, vMax in ipairs({25, 30, 35, 40, 45}) do
    for _, v0 in ipairs({false, 25, vMax}) do
      local o = gripOpts(nil, {vMax = vMax, v0 = v0 or nil, sStart = v0 and 0 or nil})
      local before, after = profiles(o)
      T.deepEq(after.v, before.v, "the curvature mean: v at vMax " .. vMax)
      T.deepEq(after.vLimit, before.vLimit, "vLimit")
      -- the prior: the gentle bends' limits (all over 30 m/s here) are today's ...
      local withPrior = S.profile(path, gripOpts(STYLE.fearless.gripShare, {vMax = vMax, v0 = v0 or nil,
        sStart = v0 and 0 or nil}))
      T.deepEq(withPrior.vLimit, before.vLimit, "the bends' limits with the prior at vMax " .. vMax)
      -- ... and where nothing brakes for a bend (no bend under vMax) the whole
      -- profile is too, but for the stop's ramp at the window's end: it brakes
      -- without the prior (0.4.3 5b), yet under 30 m/s on a gentle bend its
      -- brake / lateral ellipse takes the blended lateral prior (max dv below)
      local braking = false
      for i = 1, path.n do if before.lim[i] == "curve" and before.v[i] < vMax - 1e-9 then braking = true end end
      if not braking and not (v0 and v0 < vMax) then
        local n = 0
        for i = 1, path.n do
          if before.lim[i] ~= "end" then
            T.eq(withPrior.v[i], before.v[i], "v with the prior at vMax " .. vMax .. " at " .. i)
            n = n + 1
          else
            endDv = math.max(endDv, math.abs(withPrior.v[i] - before.v[i]))
          end
        end
        T.ok(n > path.n * 0.8, "compared " .. n .. " of " .. path.n)
        same = same + 1
      end
    end
  end
  T.ok(same >= 4, "cruising cases compared: " .. same)
  io.write(string.format("gentle road: the window end's ramp with the prior, max dv %.4f m/s (the lateral blend)\n",
    endDv))
  T.ok(endDv < 0.1, "the end ramp's ellipse: a small dv only")
end)

-- A 90 degree junction made of route nodes: 5 m nodes into a corner of three
-- nodes 2.5 m apart (driven R ~ 6 m), the corner node a kink.
local function nodeCorner()
  local pts = {}
  for x = -100, -5, 5 do pts[#pts + 1] = {x = x, y = 0} end
  pts[#pts + 1] = {x = -2.5, y = 0}
  pts[#pts + 1] = {x = 0, y = -0.3}
  pts[#pts + 1] = {x = 0.3, y = -2.5}
  for y = -5, -100, -5 do pts[#pts + 1] = {x = 0.3, y = y} end
  return P.build(pts)
end

T.test("speed: a junction's node kink no longer sets the curve limit; the minimum rises", function()
  local path = nodeCorner()
  local maxK = 0
  for i = 1, path.n do maxK = math.max(maxK, math.abs(path.pts[i].k)) end
  local was = S.CURVE_MEAN_K
  S.CURVE_MEAN_K = math.huge
  local before = S.profile(path, gripOpts(nil, {vMax = 20}))
  S.CURVE_MEAN_K = was
  local mean = S.profile(path, gripOpts(nil, {vMax = 20}))
  local after = S.profile(path, gripOpts(STYLE.fearless.gripShare, {vMax = 20}))
  local function minV(p)
    local m = math.huge
    for i = 1, path.n do
      local q = path.pts[i].s
      if q > 80 and q < 120 then m = math.min(m, p.v[i]) end
    end
    return m
  end
  io.write(string.format("node corner (peak |k| %.3f 1/m): min v %.2f -> %.2f (mean) -> %.2f m/s (mean + prior)\n",
    maxK, minV(before), minV(mean), minV(after)))
  T.ok(maxK > 0.15, "a kink: " .. maxK)
  T.ok(minV(mean) > minV(before) * 1.1, "the mean raises the minimum")
  T.ok(minV(after) > minV(mean) * 1.2, "the prior raises it further")
  for i = 1, path.n do T.ok(mean.vLimit[i] >= before.vLimit[i] - 1e-9 or math.abs(path.pts[i].k) > S.CURVE_MEAN_K,
    "under CURVE_MEAN_K nothing changes at " .. i) end
end)

T.test("speed: a tight R 30 bend at an unconfirmed bin takes gripShare (x 1.23), its braking zone shrinks", function()
  local path = straightIntoCurve(30)
  local old = S.profile(path, gripOpts(nil, {vMax = 30, v0 = 30, sStart = 0}))
  local new = S.profile(path, gripOpts(STYLE.fearless.gripShare, {vMax = 30, v0 = 30, sStart = 0}))
  local function apex(p)
    local m = math.huge
    for i, q in ipairs(path.pts) do if q.s > 160 and q.s < 190 then m = math.min(m, p.v[i]) end end
    return m
  end
  -- the braking zone: from where the plan leaves vMax to the bend's minimum
  local function zone(p)
    for i = 1, path.n do if p.v[i] < 30 - 1e-6 then return path.pts[i].s end end
    return nil
  end
  local vOld, vNew = apex(old), apex(new)
  T.near(vNew, math.sqrt(0.6 * 1.32 * G * 30), 0.04 * vNew, "the apex at 0.6 * mu * g")
  T.near(vNew / vOld, math.sqrt(0.6 / (0.7 * 0.57)), 0.03, "x 1.23")
  local zOld, zNew = 150 - zone(old), 150 - zone(new)
  io.write(string.format("R 30 bend: apex %.2f -> %.2f m/s (x%.3f), braking from %.1f -> %.1f m before the bend\n",
    vOld, vNew, vNew / vOld, zOld, zNew))
  T.ok(zNew < zOld * 0.8, "a shorter braking zone")
end)

-- 0.4.3 5b: opts.curveBrake brakes only the ramps into a bend ("curve" in
-- lim); a stop's ramp keeps aBrake (stopBrake), and without the option the
-- profile is bit for bit the one with curveBrake = aBrake.
T.test("speed: curveBrake brakes the ramps into a bend only, a stop's ramp keeps aBrake", function()
  local path = straightIntoCurve(30)
  local base = {aLat = S.const(4), aBrake = S.const(3), aAccel = S.const(3), vMax = 30, v0 = 30, sStart = 0}
  local function with(t)
    local o = {}
    for k, v in pairs(base) do o[k] = v end
    for k, v in pairs(t) do o[k] = v end
    return S.profile(path, o)
  end
  local plain, same = with({}), with({curveBrake = S.const(3)})
  T.deepEq(same.v, plain.v, "curveBrake = aBrake: bit for bit")
  local hard = with({curveBrake = S.const(6)})
  local function startOf(p, from)
    for i = 1, path.n do if path.pts[i].s >= from and p.v[i] < 30 - 1e-6 then return path.pts[i].s end end
    return nil
  end
  T.ok(startOf(hard, 0) > startOf(plain, 0) + 20, "the bend's ramp starts later with the harder curveBrake: "
    .. startOf(plain, 0) .. " -> " .. startOf(hard, 0))
  for i = 1, path.n do
    if plain.lim[i] ~= "curve" then T.eq(hard.v[i], plain.v[i], "not a bend's ramp: as before at " .. i) end
  end
  -- a stop on the straight before the bend: its ramp is the same with curveBrake
  local stop, stopHard = with({stopS = 100}), with({stopS = 100, curveBrake = S.const(6)})
  T.deepEq(stopHard.v, stop.v, "the stop's ramp keeps aBrake")
  T.eq(stop.lim[1], "end", "the stop binds")
end)

-- 0.4.3 5b: the lateral prior blends out between 20 and 30 m/s, so the bend's
-- static limit is a continuous, non-increasing function of |k| (no step where
-- the bend's speed crosses a prior boundary). Arcs of R 12-300 m, sampled
-- every 2 m: the limit inside the arc against the root of v^2 |k| = aLat(v).
local function arc(R)
  local pts, h = {}, 0
  for i = 0, 40 do
    h = i * 2 / R
    pts[#pts + 1] = {x = R * math.sin(h), y = R * (1 - math.cos(h))}
  end
  return P.build(pts)
end

T.test("speed: with the grip prior the bend limit is continuous and monotone in |k| (no step, no rise)", function()
  local o = gripOpts(STYLE.fearless.gripShare, {vMax = 60})
  local prevV, prevK, worst, jump = nil, nil, 0, 0
  for i = 0, 576 do
    local R = 12 * (300 / 12) ^ (i / 576)
    local path = arc(R)
    local p = S.profile(path, o)
    local mid = math.floor(path.n / 2)
    local k = math.abs(path.pts[mid].k)
    local v = p.vLimit[mid]
    -- the root by bisection (v^2 k - aLat(v) rises with v when aLat does not)
    local lo, hi = 0, 60
    for _ = 1, 60 do
      local m = 0.5 * (lo + hi)
      if m * m * k <= o.aLat(m) then lo = m else hi = m end
    end
    worst = math.max(worst, math.abs(v - lo))
    if prevV then
      T.ok(k <= prevK + 1e-12, "the sweep lowers |k|")
      T.ok(v >= prevV - 1e-6, string.format("no rise with |k|: R %.2f v %.3f after %.3f", R, v, prevV))
      jump = math.max(jump, v - prevV)
    end
    prevV, prevK = v, k
  end
  io.write(string.format("bend limit over |k| (R 12-300 m): worst |v - root| %.4f m/s, largest step %.3f m/s\n",
    worst, jump))
  T.ok(worst < 0.01, "the limit is the root: " .. worst)
  T.ok(jump < 0.2, "no step: " .. jump)
end)

-- 0.4.3 5b review (Codex 2): the curve mean is of |k|: an S the bounds force
-- (a 1 m side step at 2 m samples) is a tight curve, not cancelled as a
-- signed mean did (10.4 m/s there = 44 m/s^2 of the line).
T.test("speed: an S of opposite node kinks keeps its mean |k| as the curve limit (not cancelled)", function()
  local pts = {}
  for x = 0, 200, 2 do pts[#pts + 1] = {x = x, y = (x == 100) and 1 or 0} end
  local path = P.build(pts, {smoothIter = 0, smoothZIter = 0})
  local p = S.profile(path, opts({aLat = S.const(6), aBrake = S.const(4), vMax = 30}))
  local maxK, at = 0, 1
  for i = 1, path.n do
    if math.abs(path.pts[i].k) > maxK then maxK, at = math.abs(path.pts[i].k), i end
  end
  io.write(string.format("S of node kinks (peak |k| %.3f 1/m): limit %.2f m/s at the peak (signed mean: 10.40)\n",
    maxK, p.vLimit[at]))
  T.ok(maxK > 0.4, "a kink: " .. maxK)
  T.ok(p.vLimit[at] < 6, "the S's limit is a tight curve's: " .. p.vLimit[at])
  T.ok(p.vLimit[at] >= math.sqrt(6 / maxK) - 1e-9, "never below the point |k|'s: " .. p.vLimit[at])
end)

-- One sample of curvature k among neighbours of nk (2 m apart, no grade).
local function oneSample(k, nk)
  local q = {}
  for i = 1, 41 do q[i] = {x = (i - 1) * 2, y = 0, z = 0, s = (i - 1) * 2, k = (i == 21) and k or nk, grade = 0, kz = 0} end
  return {pts = q, n = 41, length = 80}
end

-- 0.4.3 5b review (Codex 3): the mean |k| starts continuously at CURVE_MEAN_K
-- (min(|k|, max(CURVE_MEAN_K, mean |k|))): a lone sample just over the
-- threshold no longer jumps its limit up (14.14 -> 22.36 m/s with a step).
T.test("speed: a lone sample just over CURVE_MEAN_K keeps its limit (no step up)", function()
  local o = opts({aLat = S.const(6), aBrake = S.const(4), vMax = 60})
  local at = S.profile(oneSample(S.CURVE_MEAN_K, 0), o).vLimit[21]
  local over = S.profile(oneSample(S.CURVE_MEAN_K + 1e-8, 0), o).vLimit[21]
  io.write(string.format("lone sample at / just over CURVE_MEAN_K: limit %.3f / %.3f m/s\n", at, over))
  T.ok(math.abs(at - math.sqrt(6 / S.CURVE_MEAN_K)) < 1e-6, "at the threshold the point |k|: " .. at)
  T.ok(over <= at + 1e-6, "no rise: " .. over)
end)

T.test("speed: one sample's limit over its |k| (fixed neighbours) is continuous and non-increasing", function()
  local o = opts({aLat = S.const(6), aBrake = S.const(4), vMax = 60})
  for _, nk in ipairs({0, 0.01, 0.04, -0.04}) do
    local prevV, jump = nil, 0
    for j = 0, 4000 do
      local k = 0.01 + 0.49 * j / 4000
      local v = S.profile(oneSample(k, nk), o).vLimit[21]
      if prevV then
        T.ok(v <= prevV + 1e-6, string.format("no rise with |k|: nk %.2f k %.5f v %.3f after %.3f", nk, k, v, prevV))
        jump = math.max(jump, prevV - v)
      end
      prevV = v
    end
    io.write(string.format("one sample's |k| 0.01-0.5 beside %.2f: largest drop per step %.3f m/s\n", nk, jump))
    T.ok(jump < 0.5, "continuous: " .. jump)
  end
end)

-- 0.4.8 fix F (F4): opts.ramp (vown's comfort entry) is one more static
-- limit, the min with every other: where a tighter curve, crest or caps
-- range binds, that limit and its lim name hold; elsewhere the ramp binds
-- with lim "entry", at its own speed. (F1) A ramp steeper than aBrake keeps
-- its own rate: the backward pass braked aBrake into it, re-ramping it from
-- its low end, and the plan at its start stepped under it.
T.test("speed: fix F4, opts.ramp meets a tighter curve, crest and caps range -> the min, each with its lim;"
  .. " a ramp steeper than aBrake keeps its rate", function()
  local function rampAt(rp, s)
    return math.sqrt(math.max(rp[4] ^ 2, rp[2] ^ 2 - 2 * rp[3] * math.max(s - rp[1], 0)))
  end
  local pts = {}
  for x = -150, 450, 2 do
    local ax = math.abs(x)
    pts[#pts + 1] = {x = x + 150, y = 0, z = ax <= 20 and -x * x / 200 or -(2 + 0.05 * (ax - 20))}
  end
  local cases = {
    {name = "curve", path = straightIntoCurve(30), o = {}},
    {name = "crest", path = P.build(pts), o = {}},
    {name = "cap", path = straight(600), o = {caps = {{250, 300, 9}}}},
  }
  for _, c in ipairs(cases) do
    local rp = {0, 40, 1.5, 8}
    local base = S.profile(c.path, opts(c.o))
    local o = {ramp = rp}
    for k, v in pairs(c.o) do o[k] = v end
    local p = S.profile(c.path, opts(o))
    T.ok(allFinite(p), c.name .. ": finite")
    local nTight, nEntry = 0, 0
    for i, q in ipairs(c.path.pts) do
      local vr = rampAt(rp, q.s)
      T.ok(p.v[i] <= vr + 1e-6 and p.v[i] <= base.v[i] + 1e-6, string.format("%s: the min at %.1f: %.3f (ramp %.3f,"
        .. " the rest %.3f)", c.name, q.s, p.v[i], vr, base.v[i]))
      if base.lim[i] == c.name and base.v[i] == base.vLimit[i] and base.v[i] < vr - 0.5 then
        nTight = nTight + 1
        T.eq(p.lim[i], c.name, string.format("%s binds at %.1f", c.name, q.s))
        T.near(p.v[i], base.v[i], 1e-6, string.format("%s: its own speed at %.1f", c.name, q.s))
      end
      if p.lim[i] == "entry" then
        nEntry = nEntry + 1
        T.near(p.v[i], vr, 1e-6, string.format("%s: the ramp's speed where it binds at %.1f", c.name, q.s))
      end
    end
    T.ok(nTight >= 1, c.name .. ": the tighter limit binds somewhere: " .. nTight)
    T.ok(nEntry >= 3, c.name .. ": the ramp binds elsewhere: " .. nEntry)
  end
  -- (F1) a ramp at 8 m/s^2 (aBrake 6) from 40 m/s down to 10: its own speed over its run
  local path = straight(600)
  local rp = {0, 40, 8, 10}
  local p = S.profile(path, opts({ramp = rp}))
  local n = 0
  for i, q in ipairs(path.pts) do
    if q.s <= 90 then
      n = n + 1
      T.eq(p.lim[i], "entry", string.format("steep ramp: entry at %.1f", q.s))
      T.near(p.v[i], rampAt(rp, q.s), 1e-6, string.format("steep ramp: its own speed at %.1f", q.s))
    end
  end
  T.ok(n >= 10, "steep ramp sampled: " .. n)
end)
