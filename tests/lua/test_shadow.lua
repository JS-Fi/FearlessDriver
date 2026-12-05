-- The pedal model in shadow mode and the traction control episodes
-- (docs/v0.3.5-grip-plan.md 3.6, 5; 8 task 5b): fearless/shadow on
-- synthetic frames (a known r0, cd, B, P(v) within 2 %, the ineligible
-- frames left out, the feedforward), the episodes (fields, a short spike
-- only counted), and through fearless_vlearn on the fake car: the own AI's
-- route gives R(v), B and P(v) within 10 % of the car's, and the pedal and
-- steering writes are the same frame by frame with the model stubbed out.
local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local FC = require("fake_car")

local env = E.newEnv()
local SH = env.require("fearless/shadow")
local PR = env.require("fearless/profile")

local abs, max, min, rad = math.abs, math.max, math.min, math.rad
local HW = 3.5

local function within(x, ref, share) return type(x) == "number" and abs(x - ref) <= share * abs(ref) end

-- Synthetic frames ---------------------------------------------------------------------

-- A straight-line car a = P(v) * thr - R(v) - B * brk; the pedals read in a
-- frame drive the speed change seen in the next (as the game's electrics);
-- the frame step jitters between 1/75 and 1/50 s (a seeded sequence).
local TRUE = {r0 = 0.12, cd = 0.00045, B = 12.6, accelMax = 5, powerAccel = 130}
local function trueP(v) return min(TRUE.accelMax, TRUE.powerAccel / max(v, 1)) end
local function trueA(v, thr, brk) return trueP(v) * thr - TRUE.r0 - TRUE.cd * v * v - TRUE.B * brk end

-- Pedal phases {thr, brk, to (the speed it runs to)}. flag(t, frame) may
-- set ineligibility fields on a frame and bend its physics (its return: an
-- acceleration added).
local PHASES = {
  {thr = 1, brk = 0, to = 45}, {thr = 0, brk = 0, to = 30}, {thr = 0, brk = 0.3, to = 15},
  {thr = 0.5, brk = 0, to = 40}, {thr = 0, brk = 0.6, to = 20}, {thr = 0, brk = 0, to = 14},
  {thr = 0.3, brk = 0, to = 26}, {thr = 0, brk = 0.15, to = 6}, {thr = 1, brk = 0, to = 35},
  {thr = 0, brk = 0.45, to = 8},
}
local function runSynthetic(flag)
  local s = SH.new()
  local u, t, seed = 5, 0, 12345
  local events = {}
  for _, ph in ipairs(PHASES) do
    local rising = ph.thr > 0
    local n = 0
    while (rising and u < ph.to or not rising and u > ph.to) and n < 200000 do
      n = n + 1
      seed = (seed * 1103515245 + 12345) % 2147483648
      local dt = 1 / 75 + (seed / 2147483648) * (1 / 50 - 1 / 75)
      local o = {u = u, pitch = 0, gear = 3, thr = ph.thr, brk = ph.brk, tcs = 1, slip = 0.2, slide = 0, beta = 0,
        surf = "ASPHALT"}
      local bogus = flag and flag(t, o)
      for _, e in ipairs(SH.step(s, o, dt)) do events[#events + 1] = e end
      local a = trueA(u, ph.thr, ph.brk) + (bogus or 0)
      t = t + dt
      u = max(0.5, u + a * dt) -- seen in the next frame
    end
  end
  return s, events
end

local function checkModel(m, share, label)
  T.ok(m and m.r0, label .. ": R is valid")
  if not (m and m.r0) then return end
  T.ok(within(m.r0, TRUE.r0, share), string.format("%s: r0 %.4f vs %.4f", label, m.r0, TRUE.r0))
  T.ok(within(m.cd, TRUE.cd, share), string.format("%s: cd %.7f vs %.7f", label, m.cd, TRUE.cd))
  for _, v in ipairs({10, 20, 30, 40}) do
    local R, Rt = m.r0 + m.cd * v * v, TRUE.r0 + TRUE.cd * v * v
    T.ok(within(R, Rt, share), string.format("%s: R(%d) %.4f vs %.4f", label, v, R, Rt))
  end
  T.ok(within(m.B, TRUE.B, share), label .. ": B " .. tostring(m.B) .. " vs " .. TRUE.B)
  local nBins = 0
  for _, bn in pairs(m.bins) do
    nBins = nBins + 1
    T.ok(within(bn.p, trueP(bn.v), share), string.format("%s: P(%.1f) %.3f vs %.3f", label, bn.v, bn.p, trueP(bn.v)))
  end
  T.ok(nBins >= 6, label .. ": P bins with samples: " .. nBins)
end

T.test("shadow: synthetic frames from a known r0, cd, B and P(v) -> the model within 2 %", function()
  local s = runSynthetic()
  local m = SH.model(s, 3)
  checkModel(m, 0.02, "synthetic")
  io.write(string.format("shadow synthetic: r0 %.4f cd %.7f B %.3f, %d P bins\n", m.r0, m.cd, m.B,
    (function() local n = 0 for _ in pairs(m.bins) do n = n + 1 end return n end)()))
end)

-- Each kind of ineligible frame gets a bogus 3 m/s^2 more: taken in, it
-- would throw R (0.2-0.8 m/s^2) far off and P by over half.
for _, case in ipairs({
  {name = "a shift", set = function(o) o.shifting = true end},
  {name = "ABS", set = function(o) o.abs = true end},
  {name = "traction control", set = function(o) o.tcs = 0.95 end},
  {name = "wheelspin", set = function(o) o.slip = 8 end},
  {name = "a slide", set = function(o) o.slide = 0.3 end},
  {name = "a rear slip angle", set = function(o) o.beta = rad(6) end},
  -- 0.6 s in gear 4, then 0.5 s of gear 3 again before its hold
  {name = "a gear held under 1 s", set = function(o, t) if t % 6 < 0.6 then o.gear = 4 end end, bogusS = 1.1},
}) do
  T.test("shadow: frames with " .. case.name .. " are left out", function()
    local s = runSynthetic(function(t, o)
      if t % 6 < (case.bogusS or 0.6) then
        case.set(o, t)
        return 3
      end
    end)
    checkModel(SH.model(s, 3), 0.02, case.name)
    T.eq(s.gears[4], nil, "no sample in a gear held under 1 s")
  end)
end

T.test("shadow: only ineligible frames -> no model, no feedforward", function()
  local s = runSynthetic(function(_, o) o.abs = true end)
  local m = SH.model(s, 3)
  T.ok(m == nil or (m.r0 == nil and m.B == nil and next(m.bins) == nil), "nothing valid")
  local thr, brk = SH.feedforward(s, 1, 20)
  T.eq(thr, nil, "no throttle")
  T.eq(brk, nil, "no brake")
  local thr0, brk0 = SH.feedforward(SH.new(), -2, 20)
  T.eq(thr0, nil, "a fresh model: no throttle")
  T.eq(brk0, nil, "a fresh model: no brake")
end)

T.test("shadow: the model's feedforward (aReq + R) / P and (-aReq - R) / B, 0..1", function()
  local s = runSynthetic()
  local m = SH.model(s, 3)
  local v = 22
  local bn = m.bins[math.floor(v / SH.SPEED_BIN)]
  T.ok(bn, "a P bin at 22 m/s")
  local R = m.r0 + m.cd * v * v
  local thr, brk = SH.feedforward(s, 1.5, v)
  T.near(thr, (1.5 + R) / bn.p, 1e-12, "throttle")
  T.eq(brk, 0, "no brake while accelerating")
  thr, brk = SH.feedforward(s, -4, v)
  T.eq(thr, 0, "no throttle while braking")
  T.near(brk, (4 - R) / m.B, 1e-12, "brake")
  thr, brk = SH.feedforward(s, -50, v)
  T.eq(brk, 1, "the brake up to 1")
  thr = SH.feedforward(s, 40, v)
  T.eq(thr, 1, "the throttle up to 1")
  local thrNoBin = SH.feedforward(s, 1, 200)
  T.eq(thrNoBin, nil, "no throttle where no P bin has samples")
end)

-- Traction control episodes -------------------------------------------------------------

local function feed(s, frames, out)
  for _, f in ipairs(frames) do
    for _, e in ipairs(SH.step(s, f.o, f.dt)) do out[#out + 1] = e end
  end
end

local function frames(n, dt, fn)
  local list = {}
  for i = 1, n do list[#list + 1] = {dt = dt, o = fn(i)} end
  return list
end

T.test("shadow: a TCS episode -> one tcs event with its fields; a short spike only counts", function()
  local s, out = SH.new(), {}
  local dt = 1 / 60
  local u = 5
  feed(s, frames(3, dt, function() return {u = u, gear = 2, tcs = 1, slip = 0.2, surf = "GRAVEL"} end), out)
  -- 0.5 s of cut (tcs falls to 0.6, slip up to 4 m/s), a 0.1 s open gap, 0.3 s more, then open
  feed(s, frames(30, dt, function(i)
    u = u + 2 * dt
    return {u = u, gear = 2, tcs = 1 - 0.4 * i / 30, slip = 4 * i / 30, surf = "GRAVEL", thr = 1, brk = 0}
  end), out)
  feed(s, frames(6, dt, function() u = u + 2 * dt return {u = u, gear = 2, tcs = 1, slip = 0.5, surf = "GRAVEL"} end), out)
  feed(s, frames(18, dt, function() u = u + 2 * dt return {u = u, gear = 2, tcs = 0.9, slip = 2, surf = "GRAVEL"} end), out)
  local vEnd = u + 2 * dt
  feed(s, frames(30, dt, function() u = u + 2 * dt return {u = u, gear = 2, tcs = 1, slip = 0.3, surf = "ASPHALT"} end), out)
  T.eq(#out, 1, "one event")
  local e = out[1] and out[1].fields
  T.eq(out[1] and out[1].kind, "tcs", "kind tcs")
  T.eq(e.surf, "GRAVEL", "the surface at its start")
  T.eq(e.gear, 2, "the gear at its start")
  T.near(e.dur, 0.9, 0.011, "dur: 0.5 + 0.1 + 0.3 s")
  T.near(e.v0, 5 + 2 * dt, 0.051, "v0")
  T.near(e.v1, vEnd, 0.051, "v1: the speed as it opened")
  T.near(e.slipMax, 4, 1e-9, "slipMax")
  T.ok(e.slipMean > 2 and e.slipMean < 2.2, "slipMean (time-weighted over the cut frames): " .. e.slipMean)
  T.near(e.aMean, 2, 0.011, "aMean")
  T.near(e.tcsMin, 0.6, 1e-9, "tcsMin")
  -- a spike of 3 frames (0.05 s)
  feed(s, frames(3, dt, function() u = u + dt return {u = u, gear = 2, tcs = 0.98, slip = 1} end), out)
  feed(s, frames(30, dt, function() u = u + dt return {u = u, gear = 2, tcs = 1, slip = 0.3} end), out)
  T.eq(#out, 1, "the spike is no event")
  local fin = SH.finish(s)
  T.eq(#fin, 1, "the end: pedal_model alone")
  T.eq(fin[1].kind, "pedal_model", "pedal_model")
  T.eq(fin[1].fields.tcsN, 1, "one episode")
  T.eq(fin[1].fields.tcsShort, 1, "one short one counted")
  T.near(fin[1].fields.tcsShortS, 0.05, 0.006, "its seconds")
end)

T.test("shadow: an episode still open at the end of the run closes there", function()
  local s, out = SH.new(), {}
  feed(s, frames(30, 1 / 60, function() return {u = 4, gear = 1, tcs = 0.7, slip = 3, surf = "ICE"} end), out)
  T.eq(#out, 0, "nothing yet")
  local fin = SH.finish(s)
  T.eq(#fin, 2, "tcs and pedal_model")
  T.eq(fin[1].kind, "tcs", "the open episode first")
  T.near(fin[1].fields.dur, 0.5, 0.011, "its duration up to the end")
  T.eq(fin[1].fields.surf, "ICE", "surf")
end)

-- On the fake car through fearless_vlearn ----------------------------------------------------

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

-- stub: fearless/shadow replaced by a module that does nothing.
local STUB = {new = function() return {} end, step = function() return {} end, finish = function() return {} end,
  feedforward = function() return nil, nil end}
local function newGame(car, stub)
  local game = W.gameLikeGE({car = car or {}})
  game.vmsgs = {}
  rawset(game.genv, "fearless_main", {onVehicleMessage = function(m)
    if m.kind ~= "sample" then game.vmsgs[#game.vmsgs + 1] = m end
  end})
  if stub then game.venv.package.loaded["fearless/shadow"] = STUB end
  E.loadExtension(game.venv, E.VEHICLE_DIR, "fearless_vdrive")
  return game
end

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

local function cmd(game, code) game.vehQueue[#game.vehQueue + 1] = code end
local function vown(game) return rawget(game.venv, "fearless_vown") end

local function start(game, pts, goal)
  local p = PR.defaults("test|shadow|0", {model = "test", config = "shadow", hash = "0"})
  cmd(game, string.format("fearless_vdrive.start(%q, {}, {driver = %q, cap = 0.99, path = %s, profile = %s})", "r1",
    "own", lit({seq = 1, pts = pts, goalDist = goal}), PR.literal(p)))
end

-- One run to the goal; each(game, plan) every frame. Returns the frames' writes.
local function drive(game, maxS, each)
  local t0 = game.t
  local writes = {}
  while not (find(game, "parked") or find(game, "stopped")) and game.t - t0 < maxS do
    cmd(game, string.format("fearless_vdrive.heartbeat(%q, %d)", "r1", game.frame))
    S.step(game)
    local w = rawget(game.venv, "input").lastInputs.fearless
    if w then
      writes[#writes + 1] = {w.steering, w.throttle, w.brake, w.parkingbrake}
    end
    if each then each(game, vown(game) and vown(game).plan()) end
  end
  return writes
end

-- Straights for the full throttle and the speed loop's lifts, R 60 m bends
-- to brake for: acceleration, braking and the throttle-off frames in between.
local ROUTE = {{len = 700}, {r = 60, deg = 90, right = true}, {len = 500}, {r = 60, deg = 90, right = true},
  {len = 900}, {r = 60, deg = 90}, {len = 300}, {r = 60, deg = 90}, {len = 400}}

for _, case in ipairs({{name = "the default car", car = {}}, {name = "FC.FAST", car = FC.FAST}}) do
  T.test("shadow on the fake car (" .. case.name .. "): the own AI's route -> R(v), B, P(v) within 10 %", function()
    local p = {}
    for k, v in pairs(FC.DEFAULTS) do p[k] = v end
    for k, v in pairs(case.car) do p[k] = v end
    local game = newGame(case.car)
    local pts, total = track(ROUTE)
    start(game, pts, total)
    local planKeys = {}
    drive(game, 240, function(_, plan)
      if plan and plan.mode == "drive" then
        for _, k in ipairs({"gear", "ffT", "ffB", "mT", "mB"}) do
          if plan[k] ~= nil then planKeys[k] = (planKeys[k] or 0) + 1 end
        end
      end
    end)
    T.ok(find(game, "parked", "arrived"), "arrived")
    for _, k in ipairs({"gear", "ffT", "ffB", "mT", "mB"}) do T.ok((planKeys[k] or 0) > 0, "plan." .. k .. " logged") end
    local pm = kinds(game, "pedal_model")
    T.eq(#pm, 1, "one pedal_model event at the end")
    local g = pm[1] and pm[1].gears and pm[1].gears[1]
    T.ok(g and g.gear == 1, "gear 1 (the fake's)")
    if not g then return end
    io.write(string.format("shadow fake car %s: r0 %s cd %s B %s, windows off %d (coast %d, brake %d), throttle %d,"
      .. " v %s..%s m/s\n", case.name, tostring(g.r0), tostring(g.cd), tostring(g.B), g.nOff, g.nCoast, g.nBrake, g.nThr,
      tostring(g.vMin), tostring(g.vMax)))
    T.ok(g.r0 and g.cd, "R measured")
    if g.r0 then
      local worst = 0
      for v = 15, g.vMax, 5 do
        local R, Rt = g.r0 + g.cd * v * v, p.rolling + p.drag * v * v
        worst = max(worst, abs(R / Rt - 1))
        T.ok(within(R, Rt, 0.1), string.format("R(%d) %.4f vs %.4f", v, R, Rt))
      end
      io.write(string.format("  R worst %.1f %% (15..%.0f m/s)\n", worst * 100, g.vMax))
    end
    local Bt = p.brakeMax * p.brakeThermalEfficiency
    T.ok(within(g.B, Bt, 0.1), "B " .. tostring(g.B) .. " vs " .. Bt)
    if g.B then io.write(string.format("  B %.3f vs %.1f: %.1f %%\n", g.B, Bt, (g.B / Bt - 1) * 100)) end
    T.ok(#g.p >= 3, "P bins with samples: " .. #g.p)
    local worstP = 0
    for _, bn in ipairs(g.p) do
      local Pt = min(p.accelMax, p.powerAccel / bn.v)
      worstP = max(worstP, abs(bn.p / Pt - 1))
      T.ok(within(bn.p, Pt, 0.1), string.format("P(%.1f) %.3f vs %.3f (%d windows)", bn.v, bn.p, Pt, bn.n))
      io.write(string.format("  P bin %d: v %.1f P %.3f vs %.3f (%+.1f %%), %d windows\n", bn.v0, bn.v, bn.p, Pt,
        (bn.p / Pt - 1) * 100, bn.n))
    end
    io.write(string.format("  P worst %.1f %%\n", worstP * 100))
  end)
end

T.test("shadow on the fake car: the pedal and steering writes are the same frame by frame with the model stubbed",
  function()
    local pts, total = track({{len = 400}, {r = 60, deg = 90, right = true}, {len = 300}})
    -- Bit-exact comparison: both drives in LuaJIT's interpreter. A JIT trace
    -- may fuse a multiply-add (one rounding instead of two), and which code
    -- gets traced differs between the two drives, so a last-bit difference in
    -- the closed loop grew into a different frame (flaky since 0.4.2 9c).
    local on, off
    if jit then jit.flush() jit.off() end
    local ok, a, b = pcall(function()
      on = newGame()
      start(on, pts, total)
      local x = drive(on, 120)
      off = newGame(nil, true)
      start(off, pts, total)
      return x, drive(off, 120)
    end)
    if jit then jit.on() end
    if not ok then error(a, 0) end
    T.ok(#kinds(on, "pedal_model") == 1 and #kinds(off, "pedal_model") == 0, "the model ran in one of them only")
    T.ok(#a > 1000, "frames: " .. #a)
    T.eq(#a, #b, "as many frames")
    local diff = 0
    for i = 1, min(#a, #b) do
      for j = 1, 4 do if a[i][j] ~= b[i][j] then diff = diff + 1 end end
    end
    T.eq(diff, 0, "identical writes")
  end)

-- The luxsedan of test_vown_tcs: rear drive, far more drive than gravel's rear grip.
local LUXSEDAN = {drive = "rear", accelMax = 12, powerAccel = 400, spinSlide = true,
  surfaceAt = function() return FC.GRAVEL end}

T.test("shadow on the fake car: a slippery pull-away -> a tcs event with its fields", function()
  local game = newGame(LUXSEDAN)
  local pts, total = track({{len = 250}})
  start(game, pts, total)
  local minTcs = 1
  drive(game, 90, function(_, plan) if plan and plan.tcs then minTcs = min(minTcs, plan.tcs) end end)
  T.ok(find(game, "parked", "arrived"), "arrived")
  local ev = kinds(game, "tcs")
  T.ok(#ev >= 1, "tcs events: " .. #ev)
  local e = ev[1]
  if not e then return end
  io.write(string.format("shadow tcs: %d events, first surf %s gear %s v %.1f -> %.1f m/s, %.2f s, slip max %.2f"
    .. " mean %.2f m/s, a %.2f m/s^2, tcs min %.2f\n", #ev, tostring(e.surf), tostring(e.gear), e.v0, e.v1, e.dur,
    e.slipMax, e.slipMean, e.aMean, e.tcsMin))
  T.eq(e.surf, "GRAVEL", "on gravel")
  T.eq(e.gear, 1, "gear 1")
  T.ok(e.v1 > e.v0, "it pulled away")
  T.ok(e.dur >= SH.TCS_SHORT_S, "not a spike")
  T.ok(e.slipMax > 0.5 + 0.1 * e.v0 and e.slipMean > 0 and e.slipMean <= e.slipMax, "slip beyond the working slip")
  T.ok(e.aMean > 0 and e.aMean < 12, "a positive pull, under accelMax: " .. e.aMean)
  T.ok(e.tcsMin < SH.TCS_OPEN and abs(e.tcsMin - minTcs) <= 0.011, "tcsMin as plan.tcs's lowest " .. minTcs)
  local pm = kinds(game, "pedal_model")[1]
  T.ok(pm and pm.tcsN == #ev, "pedal_model counts the episodes")
end)
