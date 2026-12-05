-- fearless/shadow: the pedal model in shadow mode and the traction control
-- episodes (docs/v0.3.5-grip-plan.md 3.6, 4; 8 task 5b). Pure: no game API
-- (fearless_vlearn reads the game and calls it every frame of the own AI's
-- run). Nothing here reaches a pedal: the model is measured and logged next
-- to the speed loop's feedforward, it lives for the run only (not in the
-- profile) and is put to use later, once the game's logs show it holds.
--   * The model per gear (gearIndex; a car without one is gear 1): the
--     driving resistance R(v) = r0 + cd * v^2 (m/s^2, coasting: rolling,
--     drag, engine braking), the brake B (m/s^2 at full pedal) and the
--     throttle P(v) (m/s^2 at full pedal) in SPEED_BIN wide bins.
--     a = P(v) * throttle - R(v) - B * brake, a the longitudinal acceleration
--     corrected for the slope (a + g * sin(pitch)).
--   * A sample is a WINDOW_S window of frames that are all eligible: the
--     same gear for GEAR_HOLD_S, no shift, no ABS nor a locking wheel,
--     traction control open (tcs >= TCS_OPEN), no wheelspin (the driven
--     wheels' slip within fearless/control's TCS working slip), no slide nor
--     countersteer, over MIN_SPEED; and the same pedal class all through:
--     "off" (throttle < THR_OFF) or "throttle" (throttle >= THR_MIN, brake <
--     BRK_OFF). A frame's speed change belongs to the pedals read in the
--     frame before (a write takes effect in the next frame, and the
--     electrics the game drove the physics with are the ones read then).
--     The window's sums (speed change over its time) keep a frame rate that
--     varies from biasing the acceleration; an interval lasts the mean of
--     its two frames' steps (whether a frame's dt is the physics time before
--     or after its read, the error is half a frame's jitter per window).
--   * R and B: one weighted least squares over the "off" windows,
--     -a = r0 + cd * v^2 + B * brake (the speed loop rarely leaves both
--     pedals at 0: a light brake would bias a coast-only R by B * brake),
--     each window weighing its seconds / (1 + (a / A_SCALE)^2): a timing
--     error (a frame's jitter, the pedal's lag) grows with |a|, so the
--     coasting windows carry R and the braking ones B (a hard braking's
--     error must not move the small R), forgetting TAU_S of the samples' own
--     time. R is valid from N_R "off" windows over V_SPREAD of speeds, B
--     from N_B windows braking BRK_MIN or more.
--   * P(v): per bin P = sum(thr * (a + R(v))) / sum(thr^2) over the
--     "throttle" windows, with the R of the moment (so the throttle's samples
--     before R is known count too), from N_P windows.
--   * The model's feedforward for the speed loop's requested acceleration
--     aReq: throttle (aReq + R(v)) / P(v), brake (-aReq - R(v)) / B, 0..1;
--     nil without the parts it needs.
--   * A traction control episode starts when tcs < TCS_OPEN and ends once
--     it is open again for TCS_END_S (or at the end of the run): a "tcs"
--     event {surf, gear, v0, v1, dur, slipMax, slipMean, aMean, tcsMin}
--     (surf and gear at its start; slip the driven wheels' largest, m/s;
--     aMean the slope-corrected longitudinal acceleration while cut). One
--     shorter than TCS_SHORT_S only counts (the run's pedal_model event).
local C = require("fearless/control")

local S = {}

S.WINDOW_S = 0.5       -- s of eligible frames per sample (a frame step's jitter ~1 % of it)
S.GEAR_HOLD_S = 1      -- s in the same gear before a sample
S.MIN_SPEED = 3        -- m/s
S.TCS_OPEN = 0.99      -- the traction control coefficient counts as open from this
S.BETA_MAX = math.rad(4) -- rear slip angle (fearless/learn's STEADY_BETA_DEG)
S.THR_OFF = 0.02       -- throttle under this is off
S.BRK_OFF = 0.02       -- brake under this is off
S.THR_MIN = 0.2        -- a throttle sample from this
S.BRK_MIN = 0.1        -- a brake sample (B's count) from this
-- The forgetting: 60 s of a quantity's own samples (a minute of coasting
-- and braking) follows the brakes' heat within a run, yet a long full
-- throttle stretch leaves R as it was (only its own samples age it).
S.TAU_S = 60
S.SPEED_BIN = 5        -- m/s per P bin
-- Validity (windows): 5 s of off-pedal windows over 10 m/s of speeds (cd
-- needs the spread), 2 s of braking, 1 s of throttle in a bin.
S.N_R = 10
S.V_SPREAD = 10        -- m/s
S.N_B = 4
S.N_P = 2
S.TCS_END_S = 0.2      -- s open before an episode ends
S.TCS_SHORT_S = 0.1    -- s: a shorter episode only counts
S.GRAVITY = 9.81

-- The least squares in scaled features {1, (v / V_REF)^2, brake}, with a
-- RIDGE (sample seconds) towards PRIOR so a missing column (no braking yet,
-- one speed) stays solvable; the validity counts decide what is reported.
local V_REF = 30
local RIDGE = 1e-7
local PRIOR = {0.15, 0.3, 10}
local A_SCALE = 1      -- m/s^2: a window's weight halves at this |a|

local abs, exp, floor, max, min, sin = math.abs, math.exp, math.floor, math.max, math.min, math.sin

local function num(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end
local function clamp01(x) return max(0, min(1, x)) end
local function round(x, d)
  if not num(x) then return nil end
  local m = 10 ^ (d or 2)
  return floor(x * m + 0.5) / m
end

function S.new()
  return {t = 0, gear = nil, gearT = 0, prev = nil, win = nil, gears = {}, ep = nil, tcsN = 0, tcsShort = 0,
    tcsShortS = 0}
end

local function newGear()
  return {A = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}, b = {0, 0, 0}, nOff = 0, nCoast = 0, nBrake = 0, nThr = 0,
    vMin = nil, vMax = nil, bins = {}, dirty = true}
end

-- Solves the 3 x 3 system M x = y (Gaussian elimination, partial pivoting); nil if singular.
local function solve3(Mx, y)
  local a = {{Mx[1][1], Mx[1][2], Mx[1][3], y[1]}, {Mx[2][1], Mx[2][2], Mx[2][3], y[2]},
    {Mx[3][1], Mx[3][2], Mx[3][3], y[3]}}
  for c = 1, 3 do
    local p = c
    for r = c + 1, 3 do if abs(a[r][c]) > abs(a[p][c]) then p = r end end
    if abs(a[p][c]) < 1e-12 then return nil end
    a[c], a[p] = a[p], a[c]
    for r = c + 1, 3 do
      local f = a[r][c] / a[c][c]
      for k = c, 4 do a[r][k] = a[r][k] - f * a[c][k] end
    end
  end
  local x = {0, 0, 0}
  for r = 3, 1, -1 do
    local s = a[r][4]
    for k = r + 1, 3 do s = s - a[r][k] * x[k] end
    x[r] = s / a[r][r]
  end
  return x
end

-- The gear's model {r0, cd, B, bins = {[i] = {v, p, n}}} (nil parts: not
-- valid yet), cached until the next sample.
local function solved(gm)
  if not gm.dirty then return gm.model end
  gm.dirty = false
  local m = {bins = {}}
  local Mx = {{}, {}, {}}
  local y = {}
  for i = 1, 3 do
    for j = 1, 3 do Mx[i][j] = gm.A[i][j] + (i == j and RIDGE or 0) end
    y[i] = gm.b[i] + RIDGE * PRIOR[i]
  end
  local x = solve3(Mx, y)
  if x and gm.nOff >= S.N_R and gm.vMin and gm.vMax - gm.vMin >= S.V_SPREAD then
    m.r0, m.cd = x[1], x[2] / (V_REF * V_REF)
    if gm.nBrake >= S.N_B and x[3] > 0 then m.B = x[3] end
  end
  if m.r0 then
    for i, bn in pairs(gm.bins) do
      if bn.n >= S.N_P and bn.tt > 0 then
        local p = (bn.ta + m.r0 * bn.t + m.cd * bn.tv2) / bn.tt
        if p > 0 then m.bins[i] = {v = bn.ttv / bn.tt, p = p, n = bn.n} end
      end
    end
  end
  gm.model = m
  return m
end

local function binOf(v) return floor(max(v, 0) / S.SPEED_BIN) end

-- One window into its gear's sums (w: its seconds; a, thr, brk, v, v2 its means).
local function addSample(s, g, cls, w)
  local gm = s.gears[g]
  if not gm then
    gm = newGear()
    s.gears[g] = gm
  end
  gm.dirty = true
  local T = w.T
  if cls == "off" then
    local d = exp(-T / S.TAU_S)
    local x = {1, w.v2 / (V_REF * V_REF), w.brk}
    local y = -w.a
    local wt = T / (1 + (w.a / A_SCALE) ^ 2)
    for i = 1, 3 do
      for j = 1, 3 do gm.A[i][j] = gm.A[i][j] * d + wt * x[i] * x[j] end
      gm.b[i] = gm.b[i] * d + wt * x[i] * y
    end
    gm.nOff = gm.nOff + 1
    if w.brk < S.BRK_OFF then gm.nCoast = gm.nCoast + 1 end
    if w.brk >= S.BRK_MIN then gm.nBrake = gm.nBrake + 1 end
    gm.vMin, gm.vMax = min(gm.vMin or w.vMin, w.vMin), max(gm.vMax or w.vMax, w.vMax)
  else
    local i = binOf(w.v)
    local bn = gm.bins[i]
    if not bn then
      bn = {tt = 0, ta = 0, t = 0, tv2 = 0, ttv = 0, n = 0}
      gm.bins[i] = bn
    end
    local d = exp(-T / S.TAU_S)
    local th = w.thr
    bn.tt = bn.tt * d + T * th * th
    bn.ta = bn.ta * d + T * th * w.a
    bn.t = bn.t * d + T * th
    bn.tv2 = bn.tv2 * d + T * th * w.v2
    bn.ttv = bn.ttv * d + T * th * th * w.v
    bn.n = bn.n + 1
    gm.nThr = gm.nThr + 1
  end
end

-- Whether the frame's state lets its pedals drive a sample.
local function eligible(s, o, u)
  if u <= S.MIN_SPEED or s.gearT < S.GEAR_HOLD_S then return false end
  if o.shifting or o.abs then return false end
  if num(o.tcs) and o.tcs < S.TCS_OPEN then return false end
  if num(o.slip) and C.tcsCoef(o.slip, u) < 1 then return false end
  if num(o.slide) and o.slide > 0 then return false end
  if num(o.beta) and abs(o.beta) >= S.BETA_MAX then return false end
  return num(o.thr) and num(o.brk)
end

local function pedalClass(thr, brk)
  if thr < S.THR_OFF then return "off" end
  if thr >= S.THR_MIN and brk < S.BRK_OFF then return "throttle" end
  return nil
end

-- The interval from the previous frame (driven by its pedals) into the window.
local function sampleStep(s, prev, u, aDt, dtIn)
  local dt = (dtIn + prev.dt) / 2
  local cls = prev.ok and prev.cls
  local w = s.win
  if not cls or (w and (w.cls ~= cls or w.gear ~= prev.gear)) then
    s.win = nil
    w = nil
    if not cls then return end
  end
  if not w then
    w = {cls = cls, gear = prev.gear, T = 0, aDt = 0, thr = 0, brk = 0, v = 0, v2 = 0, vMin = u, vMax = u}
    s.win = w
  end
  local vm = (u + prev.u) / 2
  w.T, w.aDt = w.T + dt, w.aDt + aDt
  w.thr, w.brk = w.thr + prev.thr * dt, w.brk + prev.brk * dt
  w.v, w.v2 = w.v + vm * dt, w.v2 + vm * vm * dt
  w.vMin, w.vMax = min(w.vMin, vm), max(w.vMax, vm)
  if w.T >= S.WINDOW_S - 1e-9 then
    addSample(s, w.gear, w.cls, {T = w.T, a = w.aDt / w.T, thr = w.thr / w.T, brk = w.brk / w.T,
      v = w.v / w.T, v2 = w.v2 / w.T, vMin = w.vMin, vMax = w.vMax})
    s.win = nil
  end
end

local function closeEpisode(s, out)
  local e = s.ep
  s.ep = nil
  local endT = e.endT or s.t
  local dur = endT - e.t0
  if dur < S.TCS_SHORT_S - 1e-9 then
    s.tcsShort, s.tcsShortS = s.tcsShort + 1, s.tcsShortS + dur
    return
  end
  s.tcsN = s.tcsN + 1
  out[#out + 1] = {kind = "tcs", fields = {surf = e.surf, gear = e.gear, v0 = round(e.v0, 1),
    v1 = round(e.v1 or e.vLast, 1), dur = round(dur), slipMax = round(e.slipMax), slipMean = round(e.T > 0 and e.slip / e.T or 0),
    aMean = round(e.T > 0 and e.a / e.T or 0), tcsMin = round(e.tcsMin)}}
end

-- The traction control episode with this frame (tcs the coefficient, aDt its slope-corrected speed change).
local function episodeStep(s, o, u, aDt, dt, out)
  if not num(o.tcs) then return end
  local e = s.ep
  if o.tcs < S.TCS_OPEN then
    if not e then
      e = {t0 = s.t - dt, surf = o.surf, gear = s.gear, v0 = u, tcsMin = 1, slipMax = 0, slip = 0, a = 0, T = 0}
      s.ep = e
    end
    e.endT, e.v1, e.vLast = nil, nil, u
    e.tcsMin = min(e.tcsMin, o.tcs)
    local slip = num(o.slip) and o.slip or 0
    e.slipMax = max(e.slipMax, slip)
    e.slip, e.a, e.T = e.slip + slip * dt, e.a + aDt, e.T + dt
  elseif e then
    if not e.endT then e.endT, e.v1 = s.t - dt, u end
    e.vLast = u
    if s.t - e.endT >= S.TCS_END_S - 1e-9 then closeEpisode(s, out) end
  end
end

-- One frame. o: {u (forward m/s), pitch (rad, nose up), gear (gearIndex),
-- shifting, abs (ABS or a locking wheel), thr, brk (the electrics' pedals),
-- tcs (the own traction control's coefficient), slip (driven wheels' largest,
-- m/s), slide (countersteer weight), beta (rear slip angle, rad), surf}.
-- Returns the events it completed ({kind, fields}; usually none).
function S.step(s, o, dt)
  local out = {}
  if type(o) ~= "table" or not num(dt) or dt <= 0 or not num(o.u) then return out end
  s.t = s.t + dt
  local g = num(o.gear) and o.gear or 1
  if g ~= s.gear then s.gear, s.gearT = g, 0 else s.gearT = s.gearT + dt end
  local u = o.u
  local prev = s.prev
  local aDt
  if prev then
    local pitch = num(o.pitch) and o.pitch or 0
    aDt = u - prev.u + S.GRAVITY * sin(pitch) * dt
    sampleStep(s, prev, u, aDt, dt)
  end
  episodeStep(s, o, u, aDt or 0, dt, out)
  local ok = eligible(s, o, u)
  s.prev = {u = u, dt = dt, gear = g, ok = ok, thr = ok and o.thr or 0, brk = ok and o.brk or 0,
    cls = ok and pedalClass(o.thr, o.brk) or nil}
  return out
end

-- The gear's model (default: the current gear): {r0, cd, B, bins = {[i] =
-- {v (mean m/s), p, n}}}, nil parts not valid yet; nil without samples.
function S.model(s, gear)
  local gm = s.gears[gear or s.gear or 1]
  return gm and solved(gm) or nil
end

-- The model's feedforward for the requested acceleration aReq at speed v
-- in the current gear: throttle, brake (0..1; nil without the parts each needs).
function S.feedforward(s, aReq, v)
  local m = S.model(s)
  if not m or not m.r0 or not num(aReq) or not num(v) then return nil, nil end
  local R = m.r0 + m.cd * v * v
  local bn = m.bins[binOf(v)]
  local thr = bn and clamp01((aReq + R) / bn.p) or nil
  local brk = m.B and clamp01((-aReq - R) / m.B) or nil
  return thr, brk
end

-- The end of the run: the open episode and the pedal_model event (each
-- gear's model rounded, its sample counts; the run's episode counts).
function S.finish(s)
  local out = {}
  if s.ep then closeEpisode(s, out) end
  local gears = {}
  for g, gm in pairs(s.gears) do
    local m = solved(gm)
    local bins = {}
    for i, bn in pairs(m.bins) do bins[#bins + 1] = {v0 = i * S.SPEED_BIN, v = round(bn.v, 1), p = round(bn.p, 3), n = bn.n} end
    table.sort(bins, function(x, y) return x.v0 < y.v0 end)
    gears[#gears + 1] = {gear = g, r0 = round(m.r0, 4), cd = round(m.cd, 7), B = round(m.B, 3), p = bins,
      nOff = gm.nOff, nCoast = gm.nCoast, nBrake = gm.nBrake, nThr = gm.nThr, vMin = round(gm.vMin, 1), vMax = round(gm.vMax, 1)}
  end
  table.sort(gears, function(x, y) return x.gear < y.gear end)
  out[#out + 1] = {kind = "pedal_model", fields = {gears = gears, tcsN = s.tcsN, tcsShort = s.tcsShort,
    tcsShortS = round(s.tcsShortS)}}
  return out
end

return S
