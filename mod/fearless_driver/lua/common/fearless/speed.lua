-- fearless/speed: speed profile along a fearless/path (docs/v0.3-plan.md 5.3).
-- Pure maths: curve and crest limits, a backward braking pass with the
-- friction ellipse (two-step check like the game AI, ai.lua solver_b_acc_profile)
-- and an optional forward pass from the car's current speed. The profile is
-- always 0 at its end (window end or stopS), so a car whose route stops being
-- updated stops on the route.
local M = {}

local sqrt, abs, min, max = math.sqrt, math.abs, math.min, math.max

local DEFAULT_ACCEL = 5 -- m/s^2, used only when the caller passes no function
M.HUMP_DV = 1          -- m/s: a plan peaking at most this much above a level ...
M.HUMP_T = 1           -- s: ... and back at it this soon is held flat (opts.humpDv / humpT, humpDv 0: off)
M.CURVE_SPAN = 5        -- m: opts.curveSpan for a route of navgraph nodes: a bend limit holds this far past
                        -- its point (the lowest one this far behind; without opts.curveSpan: off) ...
M.CURVE_SPAN_V = 15     -- m/s: ... where the raw limit is at most this (a slow bend)
M.CURVE_MEAN_K = 0.03   -- 1/m: above this |k| (R < 33 m) the curve limit takes min(|k|, max(this, mean |k|)) ...
M.CURVE_MEAN_H = 2.5    -- m: ... over +-this of arc around the sample (0.4.3 M: one route node's
                        -- kink at a junction, |k| 0.16-0.52 where the car drove R 10 / 5.4 m, set
                        -- the bend's limit; curveSpan then held it). Continuous and never above the
                        -- point's |k|: up to CURVE_MEAN_K the point's |k| as before (the gentle road bit
                        -- for bit), a lone spike its mean floored at CURVE_MEAN_K, a valley its point
                        -- value (the brake / accel ellipse keeps the point's |k| everywhere)

-- A non-negative finite number, else 0.
local function pos(x)
  if type(x) ~= "number" or x ~= x or x <= 0 or x == math.huge then return 0 end
  return x
end

-- Returns a function that always returns x (an acceleration model with a constant value).
function M.const(x)
  return function() return x end
end

-- Friction ellipse factor sqrt(max(0, 1 - (v^2 |k| / aLat)^2)), in [0, 1].
local function ellipse(vsq, absK, aLat)
  if absK <= 0 then return 1 end
  if aLat <= 0 then return 0 end
  local u = vsq * absK / aLat
  if u >= 1 then return 0 end
  return sqrt(1 - u * u)
end

local function finite(x)
  return type(x) == "number" and x == x and x > -math.huge and x < math.huge
end

-- The mean |k| over [s - h, s + h] (clipped to the path) of sample i, |k|
-- linear between the samples (as M.at interpolates): what a car can drive
-- through a single node's kink, not the kink's point value. Of |k|, not of
-- the signed k (0.4.3 5b review): a signed mean also cancelled a drivable S
-- the bounds force (a 1 m side step at 2 m samples: |k| 0.41 at its peak,
-- the profile allowed 10.4 m/s = 44 m/s^2 of the line).
local function meanAbsK(pts, n, i, h)
  local s0, s1 = pts[i].s - h, pts[i].s + h
  local area, len = 0, 0
  local j = i
  while j > 1 and pts[j].s > s0 do j = j - 1 end
  for m = j, n - 1 do
    local a, b = pts[m], pts[m + 1]
    if a.s >= s1 then break end
    local ds = b.s - a.s
    if ds > 0 then
      local lo, hi = max(a.s, s0), min(b.s, s1)
      if hi > lo then
        local ka, kb = abs(a.k), abs(b.k)
        local klo = ka + (kb - ka) * (lo - a.s) / ds
        local khi = ka + (kb - ka) * (hi - a.s) / ds
        area, len = area + 0.5 * (klo + khi) * (hi - lo), len + (hi - lo)
      end
    end
  end
  if len <= 0 then return abs(pts[i].k) end
  return area / len
end

-- opts.caps on the static limits (see M.profile): sample i is capped when
-- it is in [s0, s1] or an end of a sample span that reaches into it (M.at
-- interpolates linearly; before the first sample it holds the first's).
local function applyCaps(pts, n, caps, vLimit, src)
  for _, c in ipairs(caps) do
    local s0, s1, vc = type(c) == "table" and c[1], type(c) == "table" and c[2], type(c) == "table" and c[3]
    if finite(s0) and finite(s1) and finite(vc) and s1 >= s0 then
      vc = max(vc, 0)
      for i = 1, n do
        local s = pts[i].s
        local prevS = i > 1 and pts[i - 1].s or -math.huge
        local nextS = i < n and pts[i + 1].s or math.huge
        local hit = (s >= s0 and prevS < s1) or (s <= s1 and nextS > s0)
        if hit and vc < vLimit[i] then vLimit[i], src[i] = vc, "cap" end
      end
    end
  end
end

-- (q115) A lane change's samples (fearless/line p.chg) have a short gentle bend of their own: CHANGE_SHARE times
-- the side limit, at most CHANGE_LAT m/s^2 (or the limit itself), so that a change does not slow the car.
M.CHANGE_SHARE = 1.6
M.CHANGE_LAT = 7

-- Builds the speed profile. opts: aLat(v), aBrake(v), aAccel(v) (m/s^2,
-- safety factor already applied), vMax (150 m/s, a technical ceiling:
-- docs/v0.3.4-topspeed-plan.md 3.1), g (9.81), stopS (m, optional), v0 +
-- sStart (optional forward pass from the current speed), minDecel (0.5),
-- stopBrake(v) (optional: the braking of the ramp down to endS only, e.g. a
-- car ahead's stopping point planned with the stopping capability; the
-- ramps of curves and crests keep aBrake; without it aBrake everywhere),
-- curveBrake(v) (optional: the braking of the ramps down to a bend's limit,
-- "curve" in lim, e.g. with the style's grip prior; every other ramp keeps
-- aBrake or stopBrake; without it aBrake, bit for bit),
-- caps (optional: {{s0, s1, v}, ...}, hard speed caps v (m/s) over the arc
-- length [s0, s1], e.g. the lane mode's slow-down before a meeting: every
-- sample whose interpolation span reaches into [s0, s1] is capped, so M.at
-- stays <= v over the whole range; the ramps down to a cap brake with
-- aBrake; malformed entries are ignored; without caps the profile is bit
-- for bit the one without the option), ramp (optional: {s, v, a, vMin},
-- a static limit from s on, the speed from v braking at a (m/s^2) down to
-- vMin and vMin on, v behind s; "entry" in lim; e.g. vown's comfort entry
-- from the car's speed: in the static limits, not a cap the backward pass
-- ramps down to, so a stop ramp braking harder does not hide it; without
-- it bit for bit).
-- Returns {v, a, vLimit, endS, lim}: arrays indexed like path.pts (m/s,
-- m/s^2); lim[i] = what binds the sample (docs/v0.3.4-topspeed-plan.md 4):
-- "curve" (side limit |k|), "crest" (kz limit), "vmax", "cap" (opts.caps), "entry" (opts.ramp),
-- "end" (braking for endS) or "none" (the forward pass from v0: the
-- profile does not limit).
function M.profile(path, opts)
  opts = opts or {}
  local aLat0 = opts.aLat or M.const(DEFAULT_ACCEL)
  local function aChange(v)
    local a = pos(aLat0(v))
    return max(a, min(M.CHANGE_SHARE * a, M.CHANGE_LAT))
  end
  -- (q103) the lateral limit the friction ellipse's longitudinal share is measured against (opts.aLatEllipse; default
  -- aLat): a bend overshoot scales the bend speed's aLat only, the braking and acceleration keep the real limit
  local aLatE0 = opts.aLatEllipse or aLat0
  local function aChangeE(v)
    local a = pos(aLatE0(v))
    return max(a, min(M.CHANGE_SHARE * a, M.CHANGE_LAT))
  end
  local aBrakeF = opts.aBrake or M.const(DEFAULT_ACCEL)
  local aAccelF = opts.aAccel or M.const(DEFAULT_ACCEL)
  local stopBrakeF = opts.stopBrake or aBrakeF
  local curveBrakeF = opts.curveBrake or aBrakeF
  local vMax = pos(opts.vMax or 150)
  local g = opts.g or 9.81
  local minDecel = max(pos(opts.minDecel or 0.5), 1e-3)
  local pts, n = path.pts, path.n

  local endS = path.length
  if type(opts.stopS) == "number" and opts.stopS == opts.stopS then endS = min(endS, opts.stopS) end
  endS = max(endS, 0)

  -- static limits
  local vLimit, src = {}, {}
  for i = 1, n do
    local p = pts[i]
    local absK = abs(p.k)
    local aLatF = p.chg and aChange or aLat0
    -- min(|k|, max(CURVE_MEAN_K, mean |k|)): no step at the threshold, and
    -- non-decreasing in the sample's own |k| (its mean rises with it)
    if absK > M.CURVE_MEAN_K then absK = min(absK, max(M.CURVE_MEAN_K, meanAbsK(pts, n, i, M.CURVE_MEAN_H))) end
    local v, why = vMax, "vmax"
    if absK > 1e-9 then
      for _ = 1, 3 do v = min(vMax, sqrt(pos(aLatF(v)) / absK)) end
      -- a speed-dependent aLat (learned grip bins) can leave the fixed point
      -- oscillating above the speed the bend allows: then the highest
      -- speed found by bisection below it where v^2 |k| <= aLat(v)
      if v * v * absK > pos(aLatF(v)) * (1 + 1e-9) then
        local lo, hi = 0, v
        for _ = 1, 30 do
          local mid = 0.5 * (lo + hi)
          if mid * mid * absK <= pos(aLatF(mid)) then lo = mid else hi = mid end
        end
        v = lo
      elseif v < vMax then
        -- ... and an aLat that falls with speed (the grip prior blending out
        -- between 20 and 30 m/s, 0.4.3 5b) can leave it below the root: then
        -- the highest speed up to the next iterate where v^2 |k| <= aLat(v);
        -- only where aLat falls between the two (a constant aLat's iterate is
        -- the root itself, and learned bins whose aLat rises keep the fixed
        -- point as before: nothing changes there)
        local aV = pos(aLatF(v))
        local nxt = min(vMax, sqrt(aV / absK))
        if nxt > v * (1 + 1e-9) and pos(aLatF(nxt)) < aV then
          local lo, hi = v, nxt
          for _ = 1, 30 do
            local mid = 0.5 * (lo + hi)
            if mid * mid * absK <= pos(aLatF(mid)) then lo = mid else hi = mid end
          end
          v = lo
        end
      end
      if v < vMax then why = "curve" end
    end
    vLimit[i], src[i] = v, why
  end
  -- A bend limit holds curveSpan past its point: each limit is the lowest
  -- one of the curveSpan behind it, from the last sample at or behind
  -- sStart on (the one the car has just passed: dropped the moment the car
  -- passed it, a rebuild raised the limit ahead to the next node's, the
  -- step the filter removes, 0.4.2 review; the samples further behind
  -- carry the kink the window starts with). The snapped
  -- route's node polygon gives a roundabout's samples a curvature swinging
  -- +-40 % node to node, and the limit's dips and rises made the plan ramp
  -- down and up every few metres (throttle <-> brake every ~1.5 s at
  -- 8-10 m/s, 0.4.2 play test). Trailing only: a limit never moves closer
  -- to the car (a kink's braking starts where it did), it only lasts
  -- longer. Only where the raw limit is a slow bend (<= CURVE_SPAN_V): on a
  -- fast line the noise is no matter, and a fallback line's kinks carried
  -- on there changed the line the car settled on and braked it hard (line
  -- jump test B; 15-20 m/s ones with the peak rule below left the 25 fps
  -- integration run parked). Only lowers a limit.
  local span = opts.curveSpan or 0
  if span > 0 then
    local vc, lo = {}, 1
    local sMin = type(opts.sStart) == "number" and opts.sStart or -math.huge
    for i = 1, n do vc[i] = vLimit[i] end
    for i = 1, n do
      local s = pts[i].s
      while lo < i and (pts[lo].s < s - span or pts[lo + 1].s <= sMin) do lo = lo + 1 end
      if s >= sMin and vc[i] <= M.CURVE_SPAN_V then
        for j = lo, i - 1 do
          if vc[j] < vLimit[i] then vLimit[i], src[i] = vc[j], "curve" end
        end
      end
    end
  end
  for i = 1, n do
    local p = pts[i]
    if p.kz > 1e-9 then
      local vz = sqrt(0.8 * g / p.kz)
      if vz < vLimit[i] then vLimit[i], src[i] = vz, "crest" end
    end
  end
  if type(opts.caps) == "table" then applyCaps(pts, n, opts.caps, vLimit, src) end
  local rp = opts.ramp
  -- (0.4.8 fix F1) the backward pass into an "entry" sample brakes at least
  -- at the ramp's own rate: braking aBrake there re-ramped a ramp steeper
  -- than aBrake from its low end, the plan at the car stepped under it
  local entryBrakeF = aBrakeF
  if type(rp) == "table" and finite(rp[1]) and finite(rp[2]) and finite(rp[3]) and rp[3] > 0 then
    local ra = rp[3]
    entryBrakeF = function(v) return max(aBrakeF(v), ra) end
    local vMin = finite(rp[4]) and max(rp[4], 0) or 0
    local v2 = max(rp[2], 0) ^ 2
    for i = 1, n do
      local vr = sqrt(max(vMin * vMin, v2 - 2 * rp[3] * max(pts[i].s - rp[1], 0)))
      if vr < vLimit[i] then vLimit[i], src[i] = vr, "entry" end
    end
  end

  -- longitudinal braking available at speed^2 vsq on a sample (k, grade)
  -- with the braking function bf
  local function brakeAt(vsq, p, bf)
    local v = sqrt(vsq)
    local ax = pos(bf(v)) * ellipse(vsq, abs(p.k), pos((p.chg and aChangeE or aLatE0)(v))) + g * p.grade
    return max(ax, minDecel)
  end

  -- two-step backward estimate of v^2 at sample p1, distance ds before a point
  -- with speed^2 v2sq on sample p2 (mirrors ai.lua solver_b_acc_profile)
  local function backStep(v2sq, ds, p1, p2, bf)
    local vx = v2sq + 2 * ds * brakeAt(v2sq, p2, bf)
    local vtmp = v2sq + 2 * ds * brakeAt(vx, p1, bf)
    if vx > vtmp then
      vtmp = v2sq + 2 * ds * brakeAt(vtmp, p1, bf)
      vx = min(vx, vtmp)
    end
    return vx
  end

  -- last sample strictly before endS
  local last = 0
  for i = 1, n do
    if pts[i].s < endS then last = i else break end
  end

  -- a braking ramp inherits what binds the sample it brakes for
  local vsq = {}
  for i = 1, n do vsq[i] = 0 end
  for i = last + 1, n do src[i] = "end" end
  if last >= 1 then
    local pl = pts[last]
    local b = backStep(0, endS - pl.s, pl, pl, stopBrakeF)
    if b < vLimit[last] ^ 2 then vsq[last], src[last] = b, "end" else vsq[last] = vLimit[last] ^ 2 end
    for i = last - 1, 1, -1 do
      local ds = pts[i + 1].s - pts[i].s
      local lim = vLimit[i] ^ 2
      if ds <= 0 then
        if vsq[i + 1] < lim then vsq[i], src[i] = vsq[i + 1], src[i + 1] else vsq[i] = lim end
      elseif lim <= vsq[i + 1] then
        vsq[i] = lim
      else
        -- the ramp down to endS brakes with stopBrake, the one into a bend
        -- with curveBrake, the others with aBrake
        local s1 = src[i + 1]
        local bf = s1 == "end" and stopBrakeF or s1 == "curve" and curveBrakeF or s1 == "entry" and entryBrakeF
          or aBrakeF
        local bs = backStep(vsq[i + 1], ds, pts[i], pts[i + 1], bf)
        if bs < lim then vsq[i], src[i] = bs, src[i + 1] else vsq[i] = lim end
      end
    end
  end

  -- optional forward pass from the current speed
  if type(opts.v0) == "number" and opts.v0 == opts.v0 and last >= 1 then
    local function accelAt(vs, p)
      local v = sqrt(vs)
      local ax = pos(aAccelF(v)) * ellipse(vs, abs(p.k), pos((p.chg and aChangeE or aLatE0)(v))) - g * p.grade
      return max(ax, 0)
    end
    local sStart = opts.sStart or 0
    local first = nil
    for i = 1, last do
      if pts[i].s >= sStart then first = i break end
    end
    if first then
      local cur = max(opts.v0, 0) ^ 2
      -- Samples behind the car hold its speed: M.at interpolates between the
      -- sample before sStart and the first one after it.
      -- where the forward pass binds, the engine limits ("none")
      for i = 1, first - 1 do
        if cur < vsq[i] then vsq[i], src[i] = cur, "none" end
      end
      local pPrev = first > 1 and pts[first - 1] or pts[first]
      local d = max(pts[first].s - sStart, 0)
      -- The forward pass starts at the car from its speed, at most the
      -- static limit there (linear between the samples, as M.at and vown
      -- staticCapAt): from the car's speed alone, the lift below planned a
      -- car above a limit still acting under it at the next sample's plan
      -- (bend limits 10 and 12 m/s 2 m apart, the car at 14.7 m/s just past
      -- the first: 12 m/s planned where the limit is 10.2, 0.4.2 review).
      -- Lifting the sample behind only up to that limit would bring back
      -- the rise under the car; started from it, the segment is flat.
      local curCar = cur
      if first > 1 and d > 0 then
        local span0 = pts[first].s - pPrev.s
        local t = span0 > 1e-9 and (sStart - pPrev.s) / span0 or 0
        local lim = vLimit[first - 1] + (vLimit[first] - vLimit[first - 1]) * min(max(t, 0), 1)
        curCar = min(cur, lim * lim)
      end
      local f = curCar + 2 * d * accelAt(curCar, pPrev)
      if f < vsq[first] then vsq[first], src[first] = f, "none" end
      -- The sample just behind the car is never below both the car's speed
      -- and the next sample's plan: a limit the car has already passed
      -- above (a corner of the snapped route's node polygon) planned the
      -- segment under the car from that low speed up to the forward pass
      -- from the car's speed, +23 m/s^2 over 2 m and a planned speed below
      -- the car's (feed-forward 11.12, throttle 1, then brake 0.92: 0.4.2
      -- play test). Lifted, the segment rises at most at the car's
      -- acceleration; a lower plan ahead is held flat (the speed loop brakes).
      if first > 1 then
        local lift = min(curCar, vsq[first])
        if vsq[first - 1] < lift then vsq[first - 1], src[first - 1] = lift, "none" end
      end
      for i = first, last - 1 do
        local ds = pts[i + 1].s - pts[i].s
        if ds > 0 and vsq[i + 1] > vsq[i] then
          f = vsq[i] + 2 * ds * accelAt(vsq[i], pts[i])
          if f < vsq[i + 1] then vsq[i + 1], src[i + 1] = f, "none" end
        end
      end
      -- A short peak is held flat: where the plan rises straight into a
      -- fall (no flat top between) less than humpDv above a level and is
      -- back at it within humpT, the samples between hold that level. A car
      -- rebuilt below a braking ramp (the old plan 0.9 m/s above it at
      -- 20 fps) planned +3 m/s^2 for 4 m into the ramp and then -3.3
      -- (throttle 0.8 for 0.1 s inside a roundabout's entry braking, 0.4.2
      -- play test). A flat top (a cruise, a comfort target) is no peak: the
      -- car closes up to it; nor is a fall down to endS (a car ahead's
      -- stopping point moves every look: the comfort gap smooths it, and
      -- held flat it pumped more behind a car downhill). Only lowers the plan.
      local hump, humpT = opts.humpDv or M.HUMP_DV, opts.humpT or M.HUMP_T
      if hump > 0 then
        local i = max(first - 1, 1)
        while i < last do
          local base, j = vsq[i], i + 1
          local top, sEnd = (sqrt(base) + hump) ^ 2, pts[i].s + sqrt(base) * humpT
          while j <= last and vsq[j] > vsq[j - 1] and vsq[j] <= top and pts[j].s <= sEnd do j = j + 1 end
          if j > i + 1 then
            while j <= last and vsq[j] < vsq[j - 1] and vsq[j] > base and src[j] ~= "end" and pts[j].s <= sEnd do
              j = j + 1
            end
          end
          if j > i + 1 and j <= last and vsq[j] <= base and vsq[j] < vsq[j - 1] and src[j] ~= "end"
              and pts[j].s <= sEnd then
            for q = i + 1, j - 1 do vsq[q], src[q] = base, src[i] end
            i = j
          else
            i = i + 1
          end
        end
      end
    end
  end

  local v, a = {}, {}
  for i = 1, n do v[i] = sqrt(vsq[i]) end
  for i = 1, n do
    local nextS, nextVsq
    if i == last then
      nextS, nextVsq = endS, 0
    elseif i < last then
      nextS, nextVsq = pts[i + 1].s, vsq[i + 1]
    end
    local ds = nextS and nextS - pts[i].s or 0
    a[i] = ds > 1e-9 and (nextVsq - vsq[i]) / (2 * ds) or 0
  end
  return {v = v, a = a, vLimit = vLimit, endS = endS, lim = src}
end

-- Planned speed (m/s) and acceleration (m/s^2) at arc length s, linearly
-- interpolated; 0, 0 at or beyond prof.endS.
function M.at(path, prof, s)
  if type(s) ~= "number" or s ~= s or s >= prof.endS then return 0, 0 end
  local pts, n = path.pts, path.n
  if s <= pts[1].s then return prof.v[1], prof.a[1] end
  local lo, hi = 1, n
  while hi - lo > 1 do
    local mid = math.floor((lo + hi) / 2)
    if pts[mid].s <= s then lo = mid else hi = mid end
  end
  local s0, s1 = pts[lo].s, pts[hi].s
  local v1, a1 = prof.v[hi], prof.a[hi]
  if s1 > prof.endS then s1, v1, a1 = prof.endS, 0, prof.a[lo] end
  local span = s1 - s0
  local t = span > 1e-9 and (s - s0) / span or 0
  return prof.v[lo] + (v1 - prof.v[lo]) * t, prof.a[lo] + (a1 - prof.a[lo]) * t
end

-- What binds the plan at arc length s (prof.lim of the sample after s, the
-- one M.at interpolates towards); "end" at or beyond prof.endS.
function M.limAt(path, prof, s)
  if type(s) ~= "number" or s ~= s or s >= prof.endS then return "end" end
  local pts, n = path.pts, path.n
  if s <= pts[1].s then return prof.lim[1] end
  local lo, hi = 1, n
  while hi - lo > 1 do
    local mid = math.floor((lo + hi) / 2)
    if pts[mid].s <= s then lo = mid else hi = mid end
  end
  if pts[hi].s > prof.endS then return "end" end
  return prof.lim[hi]
end

return M
