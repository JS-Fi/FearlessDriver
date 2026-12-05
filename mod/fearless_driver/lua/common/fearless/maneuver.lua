-- fearless/maneuver: the profiling test manoeuvres M1-M3, pure (no game API;
-- docs/v0.3.7-profiling-plan.md 3.2-3.5 and 10, which overrides 3-8; task
-- 9.1b). vprofile (9.2) drives one manoeuvre per run: it builds a plan, calls
-- step() every frame with the car's sample and hands the target to vown,
-- then turns the result into grip observations (observations) and steering
-- records (result.steer). The GE profiler (9.3) scans footprint() for room.
--
-- Priors p (SI): g0 (1/m, steering gain: curvature = g0 * steer at low
-- lateral acceleration), kappaMax (1/m, full lock), aAccel and aBrake (m/s^2;
-- aBrake = vown's stopCap), carLen and carWidth (m), mu (the game's friction
-- estimate). Local frame of the start pose: x forward, y left, heading rad
-- (counter-clockwise).
--
--   * Plans (3.2, 3.3, 10.2, 10.3): M.m1(p), M.m2a(L, p), M.m2b(L, p, aMeasured)
--     (nil when L < M2_MIN_L or the margins leave no room), M.m3(r, side, p)
--     (side +1 left, -1 right; the circle's centre r to that side, the car
--     on its rim). M.m3Radii(fits, kappaMax) -> the M3_RADII r with fits(r)
--     and r >= M3_KAPPA_SHARE / kappaMax. M.plans(room, p) -> the session's
--     plans with the priors, in order M1, M2a, M2b, M3 rising (room = {L =
--     free straight m, fits = function(plan) -> bool, the GE scan of the
--     plan's footprint}); {} = not enough room. M2b and M3 are planned again
--     by the caller with M2a's result.brakeA and M1's steer.kappaMax.
--   * Program: run = M.start(plan); target = M.step(run, sample) every frame
--     (sample below; t rising). target = {phase, v (target speed) or
--     throttle/brake (pedals 0..1), steer (-1..1, right + as the game's
--     steering_input) or radius (signed m, + left),
--     done}. Phases: M1 accel, step (target.i = step index), slow, lock;
--     M2 accel, cruise, brake; M3 accel, ramp; all end in stop (vown's
--     controlled stop at v = 0), done once u < STOP_V. M.abort(run, why):
--     damage, area, stuck or player (3.7) -> no result. M.result(run) -> nil
--     until done, then {kind, why, void, events, gate, steer (M1), brakeA
--     (M2)}; why "done" (M1, M2), "loss", "line", "lock", "power",
--     "timeout" (M3; M1/M2 timeout too) or the abort's.
--   * M.footprint(plan) -> {samples = {{x, y, heading}, ...} every <= SAMPLE_M
--     of the swept path (M3's circle once round), halfWidth (m: car half width +
--     CORRIDOR, M3 + M3_SLIDE), margin (m: stopping reserve past the end)}:
--     the program run on a kinematic bicycle model with the plan's priors
--     (10.3, 10.7).
--   * Buffer (3.3): M.newBuffer(span) keeps the samples of the last span s
--     (nil: all, M1/M2 measure the whole manoeuvre, 10.6); M.push(buf, s)
--     drops shifting samples and SHIFT_HOLD_S after a shift (0.3.5 3.9).
--     sample = {t, u, ax, ay (= u * r), steer (realised), throttle, brake,
--     beta (rad), latErr (m), mu, surf (material carrying the most load),
--     share (its load share), shifting, abs, tcsActive, recoverActive,
--     lossSign (learn's sign this frame: "beta", "countersteer", "abs",
--     "yaw", "line" or nil)}.
--   * M.classify(buf, t) -> nil while M3 goes on, else {why, events, gate}
--     (3.4 with learn's thresholds; limit gates 10.4).
--   * M.observations(result) -> {{kind = "limit" | "floor", src = "profile",
--     surf, dir, bin = learn.bin(v), v, mu, a_ok, a_pre (limit)}, ...} (3.5).
local L = require("fearless/learn")

local M = {}

local abs, max, min, sqrt, floor, cos, sin, pi = math.abs, math.max, math.min, math.sqrt, math.floor,
  math.cos, math.sin, math.pi

-- Constants (docs/v0.3.7-profiling-plan.md) ------------------------------------------------

M.BUFFER_S = 2                   -- s, M3's ring buffer (3.3)
M.STOP_V = 0.2                   -- m/s: stopped (3.2)
M.TIMEOUT_S = 60                 -- s per manoeuvre (3.4)
M.V_REACH = 0.95                 -- a target speed is reached at this share of it
M.GAP_S = 0.25                   -- s between samples: a gap (a shift dropped them) breaks a period
-- M1 (3.3, 10.3)
M.M1_V = 8                       -- m/s
M.M1_STEPS = {0.1, -0.1, 0.2, -0.2, 0.3, -0.3} -- steering steps, M1_STEP_S each, alternating
M.M1_STEP_S = 1
M.M1_LOCK_V = 4                  -- m/s, full lock for one revolution
M.M1_SETTLE_S = 0.5              -- a step's second half is its steady part
M.M1_SMALL_ALAT = 2              -- m/s^2: the G0 check's linear range
M.M1_K_ALAT = 0.3                -- m/s^2: K from samples over this (vown K_ALAT)
M.G0_OK_MIN, M.G0_OK_MAX = 0.8, 1.25 -- curvature / (G0 * steer) accepted (3.5)
M.DELAY_SHARE = 0.63             -- the delay: 63 % of the yaw-rate change (3.3)
M.LOCK_SETTLE_S = 1              -- s into the lock before kappaMax is read
-- M2 (3.2, 10.2, 10.6)
M.M2A_V = 15                     -- m/s
M.M2_V_MAX = 50
M.M2_MIN_L = 100                 -- m of free straight
M.M2_MARGIN = 10                 -- m + the car's length: stopped this far before L
M.M2_REACT_S = 0.3               -- s of reaction at v
M.M2_BRAKE_FACTOR = 1.3          -- the braking distance's reserve (3.3)
M.M2_BRAKE_ON = 0.8              -- the braking interval: brake >= this
-- M3 (3.2, 3.3)
M.M3_RADII = {20, 40, 80, 150}
M.M3_START = 0.3                 -- start speed sqrt(0.3 * mu * g * r)
M.M3_RAMP = 0.5                  -- m/s per s
M.M3_KAPPA_SHARE = 1.5           -- r >= 1.5 / kappaMax
M.M3_SLIDE = 10                  -- m: a slide's reserve around the circle (3.2: r + 10 m)
-- Classification (3.4)
M.TRACK_ERR = 2                  -- m: the tracking fails
M.LOCK_STEER = 0.95              -- the steering is at the lock ...
M.LOCK_S = 0.3                   -- ... this long
M.POWER_THR = 0.95               -- full throttle ...
M.POWER_AX = 0.1                 -- ... and a_x under this (m/s^2) ...
M.POWER_S = 2                    -- ... this long: out of power
M.SAT_S = 0.5                    -- M3: a_y does not grow over this ...
M.SAT_EDGE_S = 0.1               -- ... (the means of its first and last SAT_EDGE_S) ...
M.SAT_AY_GROW = 0.1              -- ... by this (m/s^2) while the steering grows learn.STEER_GROW
M.PRE_S = 0.5                    -- a_pre: the largest median over this (3.5)
M.RAMP_CHUNK_S = 0.25            -- the ramp before the onset in chunks of this: each chunk's
M.RAMP_DROP = 0.3                -- mean a at most this under the previous one ...
M.RAMP_JUMP = 1.0                -- ... and at most this over it (m/s^2): no transient (10.4)
-- Footprint (10.3, 10.7)
M.SIM_DT = 0.05                  -- s
M.SAMPLE_M = 2                   -- m between footprint samples
M.CORRIDOR = 1                   -- m past the car's half width

local function num(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end
-- Driving summaries. The tracker keeps only the open row and its last samples.
M.LAT_DT = 0.1                   -- s: lateral acceleration step
function M.aimJump(oldX, oldY, newX, newY, fx, fy)
  return abs((newX - oldX) * fy - (newY - oldY) * fx)
end

function M.trackClose(track, t)
  local row = track.row
  if row then row.dur = min(6, max(0, t - row.t0)) end
  track.row = nil
  return row
end

function M.trackOpen(track, row, vx, vy, steer, steerT)
  local previous = M.trackClose(track, row.t0)
  row.lat_peak, row.steer_rate_peak = 0, 0
  track.row, track.t, track.vx, track.vy = row, row.t0, vx, vy
  track.steer, track.steerT, track.quietT = steer, steerT, row.t0
  return previous
end

function M.trackStep(track, t, vx, vy, fx, fy, steer)
  local row = track.row
  if not row then return nil end
  if track.steer ~= nil and t > track.steerT then
    row.steer_rate_peak = max(row.steer_rate_peak, abs(steer - track.steer) / (t - track.steerT))
  end
  track.steer, track.steerT = steer, t
  -- Differentiate over at least LAT_DT: per-frame velocity steps are noisy
  -- (single-frame spikes of 14 m/s² at low speed in the 5.12. logs).
  if t - track.t >= M.LAT_DT then
    -- Differentiate world velocity before projecting onto the car's right axis.
    local ay = abs(((vx - track.vx) * fy - (vy - track.vy) * fx) / (t - track.t))
    row.lat_peak = max(row.lat_peak, ay)
    if ay >= 1 then track.quietT = nil
    else track.quietT = track.quietT or track.t end
    track.vx, track.vy, track.t = vx, vy, t
  end
  if t - row.t0 >= 6 or (track.quietT and t - track.quietT >= 0.5) then
    return M.trackClose(track, t)
  end
end

local function round(x, d)
  local m = 10 ^ (d or 2)
  return floor(x * m + 0.5) / m
end
local function clamp(x, lo, hi) return max(lo, min(hi, x)) end
local function sign(x) return x < 0 and -1 or 1 end

local function quantile(list, q)
  local s = {}
  for i, x in ipairs(list) do s[i] = x end
  table.sort(s)
  local n = #s
  if n == 0 then return nil end
  local pos = 1 + (n - 1) * q
  local i = floor(pos)
  return s[i] + (s[min(i + 1, n)] - s[i]) * (pos - i)
end

local function priors(p)
  p = type(p) == "table" and p or {}
  return {g0 = p.g0, kappaMax = p.kappaMax, aAccel = p.aAccel, aBrake = p.aBrake,
    carLen = num(p.carLen) and p.carLen or 0, carWidth = num(p.carWidth) and p.carWidth or 0, mu = p.mu}
end

local function positive(...)
  for i = 1, select("#", ...) do
    local x = select(i, ...)
    if not (num(x) and x > 0) then return false end
  end
  return true
end

-- Plans ----------------------------------------------------------------------------------

function M.m1(p)
  local plan = priors(p)
  if not positive(plan.g0, plan.kappaMax, plan.aAccel, plan.aBrake) then return nil end
  plan.kind, plan.v = "m1", M.M1_V
  return plan
end

-- M2's test speed (3.2 with 10.2's margins): accelerating at aAccel and
-- braking at aBrake with BRAKE_FACTOR's reserve and REACT_S of reaction, the
-- car stops MARGIN + carLen before L: A v^2 + REACT_S v = D.
local function m2(L_, p, aBrake, vMax)
  local plan = priors(p)
  plan.aBrake = aBrake
  if not positive(L_, plan.aAccel, aBrake) or L_ < M.M2_MIN_L then return nil end
  local D = L_ - M.M2_MARGIN - plan.carLen
  local A = 1 / (2 * plan.aAccel) + M.M2_BRAKE_FACTOR / (2 * aBrake)
  if D <= 0 then return nil end
  local v = (-M.M2_REACT_S + sqrt(M.M2_REACT_S ^ 2 + 4 * A * D)) / (2 * A)
  plan.L, plan.v, plan.stopAt = L_, min(v, vMax), D
  return plan
end

function M.m2a(L_, p)
  local plan = m2(L_, p, p and p.aBrake, M.M2A_V)
  if plan then plan.kind = "m2a" end
  return plan
end

-- aMeasured: M2a's result.brakeA (10.2: a_brake = min(stopCap, measured)).
function M.m2b(L_, p, aMeasured)
  local aB = p and p.aBrake
  if num(aB) and num(aMeasured) and aMeasured > 0 then aB = min(aB, aMeasured) end
  local plan = m2(L_, p, aB, M.M2_V_MAX)
  if plan then plan.kind = "m2b" end
  return plan
end

function M.m3(r, side, p)
  local plan = priors(p)
  if not positive(r, plan.mu, plan.aAccel, plan.aBrake) then return nil end
  plan.kind, plan.r, plan.side = "m3", r, side == -1 and -1 or 1
  plan.v0 = sqrt(M.M3_START * plan.mu * L.GRAVITY * r)
  return plan
end

function M.m3Radii(fits, kappaMax)
  local out = {}
  local rMin = num(kappaMax) and kappaMax > 0 and M.M3_KAPPA_SHARE / kappaMax or 0
  for _, r in ipairs(M.M3_RADII) do
    if r >= rMin and fits(r) then out[#out + 1] = r end
  end
  return out
end

function M.plans(room, p)
  local out = {}
  local fits = type(room) == "table" and type(room.fits) == "function" and room.fits or function() return false end
  local m1 = M.m1(p)
  if m1 and fits(m1) then out[#out + 1] = m1 end
  local L_ = room and room.L
  local a, b = M.m2a(L_, p), M.m2b(L_, p)
  if a and b then
    out[#out + 1] = a
    out[#out + 1] = b
  end
  local chosen = {}
  local function fitsR(r)
    for _, side in ipairs({1, -1}) do
      local plan = M.m3(r, side, p)
      if plan and fits(plan) then
        chosen[r] = plan
        return true
      end
    end
    return false
  end
  for _, r in ipairs(M.m3Radii(fitsR, p and p.kappaMax)) do out[#out + 1] = chosen[r] end
  return out
end

-- Buffer ---------------------------------------------------------------------------------

function M.newBuffer(span)
  return {s = {}, span = span}
end

function M.push(buf, sample)
  if type(sample) ~= "table" or not num(sample.t) then return false end
  if sample.shifting then
    buf.shiftT = sample.t
    return false
  end
  if buf.shiftT and sample.t - buf.shiftT < L.SHIFT_HOLD_S - 1e-9 then return false end
  local e = {}
  for k, v in pairs(sample) do e[k] = v end
  e.u = num(e.u) and e.u or 0
  e.ax = num(e.ax) and e.ax or 0
  e.ay = num(e.ay) and e.ay or 0
  local s = buf.s
  e.dt = buf.lastT and sample.t - buf.lastT or 0
  buf.lastT = sample.t
  s[#s + 1] = e
  if buf.span then
    while #s > 2 and s[2].t <= e.t - buf.span do table.remove(s, 1) end
  end
  return true
end

-- Sample signs -----------------------------------------------------------------------------

-- A slide (3.4): learn's loss sign other than the line, or the rear slip
-- angle over learn's SLIDE_BETA_DEG on the sample's surface class.
local function slide(e)
  if e.lossSign and e.lossSign ~= "line" then return true end
  return num(e.beta) and abs(e.beta) > L.slideBeta(L.surfaceClass(e.surf))
end

local function aOf(e) return sqrt(e.ax * e.ax + e.ay * e.ay) end
local function lateral(e) return abs(e.ax) < L.COMBINED_RATIO * aOf(e) end
local function longitudinal(e) return abs(e.ay) < L.COMBINED_RATIO * aOf(e) end
local function oneSurf(e, surf) return e.surf == surf and not (num(e.share) and e.share < L.SHARE_MIN) end

-- The trailing run of samples where pred holds: its duration and first index.
local function held(smp, pred)
  local n = #smp
  if n == 0 or not pred(smp[n]) then return 0, nil end
  local k = n
  while k > 1 and smp[k].dt <= M.GAP_S and pred(smp[k - 1]) do k = k - 1 end
  local lead = smp[k].dt <= M.GAP_S and smp[k].dt or 0
  return smp[n].t - smp[k].t + lead, k
end

-- Steady periods of D seconds among smp[i1..i2]: contiguous samples (no gap,
-- one surface) where val(e) gives the acceleration. Each window ending at a
-- sample gives {a = its q-quantile, v, mu (means), surf}.
local function windows(smp, i1, i2, D, val, q)
  local out = {}
  local start
  for i = i1, i2 do
    local e = smp[i]
    local a = val(e)
    if a == nil or (start and (e.dt > M.GAP_S or e.surf ~= smp[start].surf)) then start = nil end
    if a ~= nil then
      start = start or i
      local j = i
      while j > start and e.t - smp[j].t < D - 1e-9 do j = j - 1 end
      if e.t - smp[j].t >= D - 1e-9 then
        local vals, vSum, muSum, muN = {}, 0, 0, 0
        for k = j, i do
          vals[#vals + 1] = val(smp[k])
          vSum = vSum + smp[k].u
          if num(smp[k].mu) and smp[k].mu > 0 then muSum, muN = muSum + smp[k].mu, muN + 1 end
        end
        out[#out + 1] = {a = quantile(vals, q), v = vSum / #vals, mu = muN > 0 and muSum / muN or nil,
          surf = e.surf, i = i}
      end
    end
  end
  return out
end

local function best(list)
  local b
  for _, w in ipairs(list) do
    if not b or w.a > b.a then b = w end
  end
  return b
end

local function latVal(surf)
  return function(e)
    if not oneSurf(e, surf) or e.recoverActive or e.tcsActive or e.abs or slide(e) or e.u < L.MIN_SPEED
      or aOf(e) < L.A_MIN or not lateral(e) then return nil end
    return abs(e.ay)
  end
end

-- Classification (3.4, 10.4) -----------------------------------------------------------------

-- Why a lateral limit at smp[onset] is not a valid measurement (nil: it is).
-- cut: the first sample after the onset or the recovery's activation.
local function limitGate(buf, onset, cut, surf)
  local smp = buf.s
  if cut < onset then return "recover" end
  local on = smp[onset]
  local w = {}
  for i = 1, onset - 1 do
    if smp[i].t >= on.t - L.STEADY_LAT_S - 1e-9 then w[#w + 1] = smp[i] end
  end
  if #w == 0 or on.t - w[1].t < L.STEADY_LAT_S - M.SAT_EDGE_S then return "short" end
  if buf.shiftT and buf.shiftT >= w[1].t - L.SHIFT_HOLD_S then return "shift" end
  for _, e in ipairs(w) do
    if e.dt > M.GAP_S then return "shift" end
    if e.recoverActive or e.tcsActive or e.abs then return "assist" end
    if not oneSurf(e, surf) then return "surface" end
    if not lateral(e) then return "direction" end
  end
  -- the demand rose steadily: chunk means neither drop nor jump (no transient)
  local means, kMax, prev = {}, 0, nil
  for _, e in ipairs(w) do
    local k = floor((e.t - w[1].t) / M.RAMP_CHUNK_S) + 1
    local m = means[k] or {sum = 0, n = 0}
    means[k], kMax = m, max(kMax, k)
    m.sum, m.n = m.sum + abs(e.ay), m.n + 1
  end
  for k = 1, kMax do
    if means[k] then
      local m = means[k].sum / means[k].n
      if prev and (m < prev - M.RAMP_DROP or m > prev + M.RAMP_JUMP) then return "transient" end
      prev = m
    end
  end
  -- M3: the tyres saturated, a_y stopped growing over SAT_S up to now while the
  -- steering grew (a rear slide needs no steering growth: it countersteers)
  local last = smp[#smp]
  local first, firstSum, firstN, lastSum, lastN = nil, 0, 0, 0, 0
  for i = 1, #smp do
    local e = smp[i]
    if e.t >= last.t - M.SAT_S - 1e-9 then
      first = first or e
      if e.t <= first.t + M.SAT_EDGE_S + 1e-9 then firstSum, firstN = firstSum + abs(e.ay), firstN + 1 end
      if e.t >= last.t - M.SAT_EDGE_S - 1e-9 then lastSum, lastN = lastSum + abs(e.ay), lastN + 1 end
    end
  end
  if lastSum / lastN - firstSum / firstN >= M.SAT_AY_GROW then return "not_saturated" end
  local rear = on.lossSign == "beta" or on.lossSign == "countersteer"
    or (not on.lossSign and num(on.beta) and abs(on.beta) > L.slideBeta(L.surfaceClass(on.surf)))
  local sGrow = num(last.steer) and num(first.steer) and abs(last.steer) - abs(first.steer) or 0
  if not rear and sGrow < L.STEER_GROW - 1e-9 then return "not_saturated" end
  return nil
end

-- The lateral event at onset (index into buf.s; past the end = after the
-- last sample) for a termination why. A limit reads only the samples before
-- the onset (10.4); a floor also those after it (the car still held them:
-- the line, the lock or the power ended the run, not the grip). Both stop
-- at the recovery's activation.
local function latEvent(buf, onset, why)
  local smp = buf.s
  local on = smp[min(onset, #smp)]
  if not on then return nil end
  local rec = #smp + 1
  for i = 1, #smp do
    if smp[i].recoverActive then
      rec = i
      break
    end
  end
  local cut = why == "loss" and min(onset, rec) or rec
  local surf = on.surf
  local ok = best(windows(smp, 1, cut - 1, L.STEADY_LAT_S, latVal(surf), 0.25))
  if not ok then return nil, "no_steady" end
  local ev = {kind = "floor", dir = "lat", surf = surf, v = on.u, mu = on.mu, a_ok = ok.a}
  if why ~= "loss" then return ev end
  local gate = limitGate(buf, onset, cut, surf)
  local pre = not gate and best(windows(smp, 1, cut - 1, M.PRE_S, latVal(surf), 0.5))
  if gate or not pre then return ev, gate or "no_pre" end
  ev.kind, ev.a_pre = "limit", pre.a
  return ev
end

function M.classify(buf, t)
  local smp = buf.s
  local fast = function(e) return e.u >= L.MIN_SPEED end
  local why, dur, k
  dur, k = held(smp, function(e) return fast(e) and slide(e) end)
  if dur >= L.LOSS_S - 1e-9 then why = "loss" end
  if not why then
    dur, k = held(smp, function(e) return fast(e) and num(e.latErr) and abs(e.latErr) > M.TRACK_ERR end)
    if dur >= L.LOSS_S - 1e-9 then why = "line" end
  end
  if not why then
    dur, k = held(smp, function(e) return fast(e) and num(e.steer) and abs(e.steer) >= M.LOCK_STEER end)
    if dur >= M.LOCK_S - 1e-9 then why = "lock" end
  end
  if not why then
    dur, k = held(smp, function(e) return num(e.throttle) and e.throttle >= M.POWER_THR and e.ax < M.POWER_AX end)
    if dur >= M.POWER_S - 1e-9 then why = "power" end
  end
  if not why and num(t) and t >= M.TIMEOUT_S - 1e-9 then why, k = "timeout", #smp + 1 end
  if not why then return nil end
  local ev, gate = latEvent(buf, k, why)
  return {why = why, events = {ev}, gate = gate}
end

-- Program ----------------------------------------------------------------------------------

function M.start(plan)
  local m3 = plan.kind == "m3"
  return {plan = plan, phase = "accel", t = 0, dist = 0, yaw = 0, steps = {},
    buf = M.newBuffer(m3 and M.BUFFER_S or nil)}
end

local function brakePoint(run, u)
  local p = run.plan
  return run.dist + M.M2_REACT_S * u + M.M2_BRAKE_FACTOR * u * u / (2 * p.aBrake) >= p.stopAt - 1e-9
end

-- Phase changes for this frame's sample.
local function advance(run, u)
  local p, ph = run.plan, run.phase
  if ph ~= "stop" and run.t >= M.TIMEOUT_S - 1e-9 and p.kind ~= "m3" then
    run.phase, run.why = "stop", "timeout"
  elseif p.kind == "m1" then
    if ph == "accel" and u >= M.V_REACH * M.M1_V then
      run.phase, run.i = "step", 1
      run.steps[1] = {s = M.M1_STEPS[1], t0 = run.t}
    elseif ph == "step" and run.t - run.steps[run.i].t0 >= M.M1_STEP_S - 1e-9 then
      run.i = run.i + 1
      if M.M1_STEPS[run.i] then
        run.steps[run.i] = {s = M.M1_STEPS[run.i], t0 = run.t}
      else
        run.phase = "slow"
      end
    elseif ph == "slow" and u <= M.M1_LOCK_V * (2 - M.V_REACH) then
      run.phase, run.yaw0, run.lockT = "lock", run.yaw, run.t
    elseif ph == "lock" and abs(run.yaw - run.yaw0) >= 2 * pi then
      run.phase = "stop"
    end
  elseif p.kind == "m3" then
    if ph == "accel" and u >= M.V_REACH * p.v0 then run.phase, run.rampT = "ramp", run.t end
  else -- m2a, m2b: the braking starts from the distance left (10.2), reached or not
    if (ph == "accel" or ph == "cruise") and brakePoint(run, u) then
      run.phase = "brake"
    elseif ph == "accel" and u >= M.V_REACH * p.v then
      run.phase = "cruise"
    elseif ph == "brake" and u < M.STOP_V then
      run.phase = "stop"
    end
  end
end

local function target(run)
  local p, ph = run.plan, run.phase
  local out = {phase = ph}
  if p.kind == "m1" then
    out.steer = 0
    if ph == "accel" then out.v = M.M1_V
    elseif ph == "step" then out.v, out.steer, out.i = M.M1_V, M.M1_STEPS[run.i], run.i
    elseif ph == "slow" then out.v = M.M1_LOCK_V
    elseif ph == "lock" then out.v, out.steer = M.M1_LOCK_V, 1
    else out.v = 0 end
  elseif p.kind == "m3" then
    out.radius = p.side * p.r
    if ph == "accel" then out.v = p.v0
    elseif ph == "ramp" then out.v = p.v0 + M.M3_RAMP * (run.t - run.rampT)
    else out.v = 0 end
  else
    out.steer = 0
    if ph == "accel" then out.throttle, out.brake = 1, 0
    elseif ph == "cruise" then out.v = p.v
    elseif ph == "brake" then out.throttle, out.brake = 0, 1
    else out.v = 0 end
  end
  out.done = run.done or nil
  return out
end

function M.step(run, sample)
  if run.done then return target(run) end
  local t = type(sample) == "table" and sample.t
  if not num(t) then return target(run) end
  local u = num(sample.u) and sample.u or 0
  local dt = run.lastT and t - run.lastT or 0
  run.lastT = t
  run.t, run.dist = run.t + dt, run.dist + u * dt
  if u > 0.5 and num(sample.ay) then run.yaw = run.yaw + sample.ay / u * dt end
  -- the sample was driven by the last target's phase
  local e = {}
  for k, v in pairs(sample) do e[k] = v end
  e.phase, e.i = run.phase, run.i
  M.push(run.buf, e)
  if run.plan.kind == "m3" and (run.phase == "accel" or run.phase == "ramp") then
    local c = M.classify(run.buf, run.t)
    if c then run.phase, run.why, run.events, run.gate = "stop", c.why, c.events, c.gate end
  end
  advance(run, u)
  if run.phase == "stop" and u < M.STOP_V then run.done = true end
  return target(run)
end

function M.abort(run, why)
  run.done, run.void, run.why = true, true, why or "abort"
end

-- Results ----------------------------------------------------------------------------------

local function median(list) return quantile(list, 0.5) end
local function meanYaw(smp, t0, t1)
  local sum, n = 0, 0
  for _, e in ipairs(smp) do
    if e.t > t0 + 1e-9 and e.t <= t1 + 1e-9 and e.u > 0.5 then sum, n = sum + e.ay / e.u, n + 1 end
  end
  return n > 0 and sum / n or nil
end

-- M1 (3.5): the G0 check at low a_lat, K, the delay and kappaMax.
local function m1Steer(run)
  local smp, g0 = run.buf.s, run.plan.g0
  local ratios, ks, delays, kappas = {}, {}, {}, {}
  for i, st in ipairs(run.steps) do
    local t1 = st.t0 + M.M1_STEP_S
    for _, e in ipairs(smp) do
      if e.phase == "step" and e.i == i and e.t >= st.t0 + M.M1_SETTLE_S - 1e-9 and e.u >= L.MIN_SPEED
        and num(e.steer) and abs(e.steer) >= 0.05 then
        local kappa = e.ay / (e.u * e.u)
        if abs(e.ay) <= M.M1_SMALL_ALAT then ratios[#ratios + 1] = kappa / (g0 * e.steer) end
        if abs(e.ay) >= M.M1_K_ALAT and kappa * e.steer > 0 then
          ks[#ks + 1] = (g0 * e.steer / kappa - 1) / (e.u * e.u)
        end
      end
    end
    local rOld = meanYaw(smp, st.t0 - 0.2, st.t0) or 0
    local rNew = meanYaw(smp, t1 - 0.2, t1)
    if rNew and abs(rNew - rOld) > 0.02 then
      for _, e in ipairs(smp) do
        if e.phase == "step" and e.i == i and e.u > 0.5 and (e.ay / e.u - rOld) / (rNew - rOld) >= M.DELAY_SHARE then
          delays[#delays + 1] = e.t - st.t0
          break
        end
      end
    end
  end
  for _, e in ipairs(smp) do
    if e.phase == "lock" and run.lockT and e.t >= run.lockT + M.LOCK_SETTLE_S - 1e-9 and e.u >= 1 then
      kappas[#kappas + 1] = abs(e.ay) / (e.u * e.u)
    end
  end
  local ratio = median(ratios)
  return {g0Ratio = ratio, g0Ok = ratio ~= nil and ratio >= M.G0_OK_MIN and ratio <= M.G0_OK_MAX,
    K = median(ks), delay = median(delays), kappaMax = median(kappas)}
end

-- M2 (10.6): per direction and bin over the whole manoeuvre; the braking from
-- its longest interval of brake >= BRAKE_ON without a gap (a shift).
local function m2Events(run)
  local smp = run.buf.s
  local events = {}
  local function lonVal(sgn, allowAbs)
    return function(e)
      if e.u < L.MIN_SPEED or e.recoverActive or (e.abs and not allowAbs) or (num(e.share) and e.share < L.SHARE_MIN)
        or sgn * e.ax <= 0 or aOf(e) < L.A_MIN or not longitudinal(e) then return nil end
      return abs(e.ax)
    end
  end
  local function byKey(list)
    local out, order = {}, {}
    for _, w in ipairs(list) do
      local key = tostring(w.surf) .. "|" .. L.bin(w.v)
      if not out[key] then order[#order + 1] = key end
      if not out[key] or w.a > out[key].a then out[key] = w end
    end
    return out, order
  end
  -- accelerating: always a floor (3.5)
  local lastAcc = 0
  for i, e in ipairs(smp) do
    if e.phase == "accel" or e.phase == "cruise" then lastAcc = i end
  end
  local acc, order = byKey(windows(smp, 1, lastAcc, L.STEADY_LON_S, lonVal(1, false), 0.25))
  for _, key in ipairs(order) do
    local w = acc[key]
    events[#events + 1] = {kind = "floor", dir = "accel", surf = w.surf, v = w.v, mu = w.mu, a_ok = w.a}
  end
  -- the braking interval
  local i1, i2, s
  for i, e in ipairs(smp) do
    if e.phase == "brake" and num(e.brake) and e.brake >= M.M2_BRAKE_ON then
      if not (s and e.dt <= M.GAP_S) then s = i end
      if not i1 or e.t - smp[s].t > smp[i2].t - smp[i1].t then i1, i2 = s, i end
    else
      s = nil
    end
  end
  if not i1 or smp[i2].t - smp[i1].t < L.STEADY_LON_S - 1e-9 then return events, nil end
  local decel = {}
  for i = i1, i2 do
    if smp[i].u >= L.MIN_SPEED then decel[#decel + 1] = -smp[i].ax end
  end
  local okW, okOrder = byKey(windows(smp, i1, i2, L.STEADY_LON_S, lonVal(-1, true), 0.25))
  local preW = byKey(windows(smp, i1, i2, M.PRE_S, lonVal(-1, true), 0.5))
  for _, key in ipairs(okOrder) do
    local w = okW[key]
    local bin, hasAbs, clean = L.bin(w.v), false, true
    for i = i1, i2 do
      local e = smp[i]
      if e.u >= L.MIN_SPEED and L.bin(e.u) == bin then
        hasAbs = hasAbs or e.abs == true
        if e.recoverActive or e.tcsActive or not oneSurf(e, w.surf) or not longitudinal(e) then clean = false end
      end
    end
    local ev = {kind = "floor", dir = "brake", surf = w.surf, v = w.v, mu = w.mu, a_ok = w.a}
    if hasAbs and clean and preW[key] then ev.kind, ev.a_pre = "limit", preW[key].a end
    events[#events + 1] = ev
  end
  return events, quantile(decel, 0.25)
end

function M.result(run)
  if not run.done then return nil end
  if run.result then return run.result end
  local kind = run.plan.kind
  local res = {kind = kind, why = run.why or "done", void = run.void == true, events = {}}
  if not res.void then
    if kind == "m1" then res.steer = m1Steer(run)
    elseif kind == "m3" then res.events, res.gate = run.events or {}, run.gate
    else res.events, res.brakeA = m2Events(run) end
  end
  run.result = res
  return res
end

function M.observations(result)
  local out = {}
  if type(result) ~= "table" or result.void then return out end
  for _, ev in ipairs(result.events or {}) do
    local ok = (ev.kind == "limit" or ev.kind == "floor") and L.surfaceClass(ev.surf) ~= nil
      and num(ev.a_ok) and ev.a_ok > 0 and num(ev.mu) and ev.mu > 0 and num(ev.v)
      and (ev.kind == "floor" or (num(ev.a_pre) and ev.a_pre > 0))
    if ok then
      out[#out + 1] = {kind = ev.kind, src = "profile", surf = ev.surf, dir = ev.dir, bin = L.bin(ev.v),
        v = round(ev.v, 1), mu = round(ev.mu, 3), a_ok = round(ev.a_ok),
        a_pre = ev.kind == "limit" and round(ev.a_pre) or nil}
    end
  end
  return out
end

-- Footprint (10.3, 10.7) ---------------------------------------------------------------------

function M.footprint(plan)
  local run = M.start(plan)
  local x, y, h, u, t = 0, 0, 0, 0, 0
  local pts = {{x = 0, y = 0, heading = 0}}
  local since = 0
  -- M3 drives its circle again and again: once round is its footprint
  local function lapped() return plan.kind == "m3" and abs(h) >= 2 * pi end
  local tg = M.step(run, {t = 0, u = 0, ax = 0, ay = 0, steer = 0})
  local maxT = M.TIMEOUT_S + 120
  while not tg.done and t < maxT do
    -- at most SAMPLE_M / 4 per step: the samples stay <= SAMPLE_M apart
    local dt = min(M.SIM_DT, M.SAMPLE_M / 4 / max(u, 1))
    local a
    if (tg.throttle or 0) > 0 then a = plan.aAccel
    elseif (tg.brake or 0) > 0 then a = -plan.aBrake
    else a = clamp(((tg.v or 0) - u) / dt, -plan.aBrake, plan.aAccel) end
    local uNew = max(0, u + a * dt)
    a = (uNew - u) / dt
    u = uNew
    -- k: the curvature in the game's sense (right +, as steering_input and
    -- the yaw rate); the local frame's heading turns left +, so by -k
    local k, steer
    if tg.radius then
      k = -1 / tg.radius
      steer = num(plan.g0) and plan.g0 > 0 and clamp(k / plan.g0, -1, 1) or 0
    else
      steer = tg.steer or 0
      k = sign(steer) * min(plan.g0 * abs(steer), plan.kappaMax)
    end
    local hMid = h - u * k * dt / 2
    h = h - u * k * dt
    x, y, t = x + u * cos(hMid) * dt, y + u * sin(hMid) * dt, t + dt
    since = since + u * dt
    if since >= M.SAMPLE_M - max(u, 1) * dt - 1e-9 and not lapped() then
      since = 0
      pts[#pts + 1] = {x = x, y = y, heading = h}
    end
    tg = M.step(run, {t = t, u = u, ax = a, ay = u * u * k, steer = steer, throttle = tg.throttle,
      brake = tg.brake})
  end
  local last = pts[#pts]
  if not lapped() and (last.x - x) ^ 2 + (last.y - y) ^ 2 > 1e-6 then pts[#pts + 1] = {x = x, y = y, heading = h} end
  local half = plan.carWidth / 2 + M.CORRIDOR + (plan.kind == "m3" and M.M3_SLIDE or 0)
  return {samples = pts, halfWidth = half, margin = M.M2_MARGIN + plan.carLen}
end

return M
