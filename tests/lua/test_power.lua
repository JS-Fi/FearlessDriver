-- fearless/power (docs/briefs/v0.4.3-traffic.md Part 3, 0.4.3 5f): the
-- full-throttle envelope's bins, percentile, interpolation, constant-power
-- extrapolation and the step's gating (partial throttle, a shift, slip /
-- traction, the grade's correction), and the pass's acceleration from it.
local T = require("testlib")
local E = require("env")

local env = E.newEnv()
local PW = env.require("fearless/power")

-- n samples of a at speed v.
local function fill(e, v, a, n)
  for _ = 1, n or PW.N_MIN do PW.add(e, v, a) end
end

-- s seconds of frames at dt with acceleration a (u from u0) on grade, ok(t) per frame.
local function drive(e, u0, a, s, grade, ok, dt)
  dt = dt or 1 / 60
  local u, t = u0, 0
  while t < s do
    t = t + dt
    u = u + (a - PW.GRAVITY * (grade or 0)) * dt
    PW.step(e, dt, u, grade or 0, ok == nil or ok(t))
  end
  return u
end

T.test("power: a bin counts only with N_MIN samples, its value the P-th percentile", function()
  local e = PW.new()
  PW.add(e, 12, 5)
  PW.add(e, 12, 6)
  T.eq(PW.at(e, 12), nil, "two samples: unknown")
  T.eq(PW.accel(e, 12, 4.2, 7), 4.2, "unknown: today's value")
  for _, a in ipairs({7, 4, 9, 6.5}) do PW.add(e, 12, a) end
  -- samples 4 5 6 6.5 7 9: p80 at index 1 + 0.8 * 5 = 5 -> 7
  T.near(PW.at(e, 12), 7, 1e-9, "p80 of the bin")
  T.near(PW.pct({1, 2, 3, 4, 5}, 0.5), 3, 1e-9, "the median")
  local bins = PW.bins(e)
  T.eq(#bins, 1, "one counted bin")
  T.eq(bins[1].v, 12.5, "the bin's centre")
  T.eq(bins[1].n, 6, "its samples")
end)

T.test("power: an outlier does not move the bin, the latest KEEP samples count", function()
  local e = PW.new()
  fill(e, 22, 5, 10)
  PW.add(e, 22, 12) -- a bump
  T.near(PW.at(e, 22), 5, 1e-9, "one high sample: p80 stays")
  fill(e, 22, 3, PW.KEEP)
  T.near(PW.at(e, 22), 3, 1e-9, "the car's state now: older samples rolled out")
  PW.add(e, 22, 40)
  PW.add(e, 0.5, 5)
  T.eq(e.bins[0], nil, "a creep's sample dropped")
  T.near(PW.at(e, 22), 3, 1e-9, "a measuring fault (40 m/s^2) dropped")
end)

T.test("power: linear between adjacent bin centres, a gap between bins and below the lowest unknown", function()
  local e = PW.new()
  fill(e, 12, 7) -- bin 10-15, centre 12.5
  fill(e, 27, 4) -- bin 25-30, centre 27.5 (15-25 not measured)
  T.eq(PW.at(e, 9.9), nil, "below the lowest bin: unknown")
  T.near(PW.at(e, 10.5), 7, 1e-9, "the lowest bin below its centre: flat")
  T.near(PW.at(e, 14), 7, 1e-9, "the lowest bin above its centre, no adjacent bin: flat")
  -- Codex 5e/5f #3: 12.5 -> 7 and 32.5 -> 2 gave 4.5 at 22.5 (a shift or a weak gear may lie between)
  T.eq(PW.at(e, 20), nil, "a gap between counted bins: unknown")
  T.eq(PW.at(e, 15), nil, "the gap from the bin's upper edge")
  T.near(PW.accel(e, 20, 3, 9), 3, 1e-9, "the gap: today's value")
  T.near(PW.at(e, 26), 4, 1e-9, "the highest bin below its centre, no adjacent bin below: flat")
  T.near(PW.at(e, 27.5), 4, 1e-9, "the highest centre")
  fill(e, 17, 6) -- bin 15-20, centre 17.5: adjacent to 10-15
  local a, m = PW.at(e, 15)
  T.near(a, 6.5, 1e-9, "between adjacent centres: linear")
  T.eq(m, true, "measured")
  T.near(PW.at(e, 19), 6, 1e-9, "17.5's bin above its centre, 20-25 not counted: flat")
  T.eq(PW.at(e, 22.5), nil, "20-25 still a gap")
end)

T.test("power: constant power above the highest centre, beyond its bin only lowering today's", function()
  local e = PW.new()
  fill(e, 27, 4) -- centre 27.5
  local a, m = PW.at(e, 29)
  T.near(a, 4 * 27.5 / 29, 1e-9, "within the bin: a_m v_m / v")
  T.eq(m, true, "within the highest bin: measured")
  a, m = PW.at(e, 55)
  T.near(a, 2, 1e-9, "twice the speed: half")
  T.eq(m, false, "beyond it: extrapolated")
  T.near(PW.accel(e, 55, 4.2, 7), 2, 1e-9, "a weak car's high speed: the extrapolation lowers today's")
  local s = PW.new()
  fill(s, 27, 6.5)
  T.near(PW.accel(s, 32, 4.2, 7), 4.2, 1e-9, "a strong car beyond its measured bins: never above today's")
end)

-- (0.4.8 fix B, F5) The customer's 29.11. luxsedan: only the launch's bin (0-5 m/s, 3.59 m/s^2) was measured;
-- its constant power read 0.45 m/s^2 at 20 m/s, so the pass's wish profile reached the lead's speed + 0.9 in
-- GAIN_T and no tPass within MAX_T: ~30 s behind a 20 m/s lead on a free road ("gain", "horizon:tpass"). A bin
-- below POWER_V is the traction's / the first gear's, not the engine's power: nothing beyond it is known.
T.test("power: a highest bin below POWER_V says nothing beyond its bin (the launch is no power limit)", function()
  local e = PW.new()
  fill(e, 2.5, 3.59)
  T.near(PW.at(e, 2.5), 3.59, 1e-9, "its centre: measured")
  local a, m = PW.at(e, 4.5)
  T.near(a, 3.59, 1e-9, "within its bin above the centre: flat, not a_m v_m / v")
  T.eq(m, true, "within the bin: measured")
  T.eq(PW.at(e, 20), nil, "20 m/s: unknown")
  T.near(PW.accel(e, 20, 4.2, 7), 4.2, 1e-9, "the pass at 20 m/s: today's value, not 0.45")
  fill(e, 7.5, 5) -- bin 5-10 (centre 7.5 < POWER_V)
  T.eq(PW.at(e, 25), nil, "a 5-10 bin: still unknown beyond it")
  fill(e, 12.5, 6) -- bin 10-15 (centre 12.5 >= POWER_V)
  T.near(PW.at(e, 25), 6 * 12.5 / 25, 1e-9, "a bin from POWER_V on: constant power as before")
end)

-- (0.4.8 fix D, M3) Codex: a weak car with only a 5-10 m/s bin at 1.1 m/s^2 read unknown beyond it, the planner
-- took today's 4.2 at 20 m/s, backed out, retried and hit the lead. A low bin under POWER_TRACTION_A is the
-- engine's power already: the constant-power extrapolation holds (a provisional bound for a tight pass).
T.test("power: a weak low bin (under POWER_TRACTION_A) is power-limited: constant power beyond it", function()
  local e = PW.new()
  fill(e, 7.5, 1.1)
  local a, m = PW.at(e, 20)
  T.near(a, 1.1 * 7.5 / 20, 1e-9, "20 m/s: a_m v_m / v")
  T.eq(m, false, "beyond its bin: extrapolated")
  T.near(PW.at(e, 9), 1.1 * 7.5 / 9, 1e-9, "within the bin above the centre: constant power")
  T.near(PW.accel(e, 20, 4.2, 7), 1.1 * 7.5 / 20, 1e-9, "the pass at 20 m/s: the weak car's real limit, not 4.2")
  local t = PW.new()
  fill(t, 7.5, PW.POWER_TRACTION_A)
  T.eq(PW.at(t, 20), nil, "at POWER_TRACTION_A: the traction, unknown beyond")
end)

T.test("power: measured bins take the envelope, capped by the traction, both ways", function()
  local e = PW.new()
  fill(e, 12, 7.6)
  fill(e, 52, 2.3)
  T.near(PW.accel(e, 12, 4.2, 7.0), 7.0, 1e-9, "strong at low speed: the traction caps")
  T.near(PW.accel(e, 12, 4.2, 9.0), 7.6, 1e-9, "under the traction: the envelope")
  T.near(PW.accel(e, 52.5, 4.2, 7.0), 2.3, 1e-9, "weak at high speed: what the car really does")
  T.near(PW.accel(PW.new(), 30, 4.2, 7), 4.2, 1e-9, "nothing learned: today's")
end)

T.test("power: step - full throttle at 5 m/s^2 from 10 m/s gives samples of 5 in the passed bins", function()
  local e = PW.new()
  local u = drive(e, 10, 5, 3)
  T.near(u, 25, 0.2, "driven up to ~25 m/s")
  local bins = PW.bins(e)
  T.ok(#bins >= 2, "bins counted: " .. #bins)
  for _, b in ipairs(bins) do T.near(b.a, 5, 0.05, "bin " .. b.v .. " m/s at 5") end
end)

T.test("power: step - grade corrected (uphill's pull counts)", function()
  local e = PW.new()
  drive(e, 10, 5, 3, 0.08) -- 5 m/s^2 of drive on 8 %: the speed rises 4.2 m/s^2
  local bins = PW.bins(e)
  T.ok(#bins >= 1, "bins counted")
  for _, b in ipairs(bins) do T.near(b.a, 5, 0.05, "the level road's equivalent in bin " .. b.v) end
end)

T.test("power: step - not ok (partial throttle, a shift, slip) drops the span and settles again", function()
  local e = PW.new()
  -- ok only for 0.4 s spans: SETTLE 0.2 + one WIN 0.3 never fits
  drive(e, 10, 5, 6, 0, function(t) return (t % 0.4) < 0.38 end)
  T.eq(#PW.bins(e), 0, "spans broken every 0.4 s (each a shift / a partial pedal): no sample")
  local n = 0
  for _ in pairs(e.bins) do n = n + 1 end
  T.eq(n, 0, "nothing stored")
  -- the first SETTLE s after the pedal comes in are no sample (the torque's lag)
  local f = PW.new()
  local got
  local u, t = 10, 0
  while t < 0.45 do
    t = t + 1 / 60
    u = u + 5 / 60
    got = PW.step(f, 1 / 60, u, 0, true) or got
  end
  T.eq(got, nil, "0.45 s: settle + less than one window")
  T.eq(PW.step(f, 0.1, u + 0.5, 0, true) ~= nil, true, "the window closes after SETTLE + WIN")
  T.eq(PW.step(f, 1 / 60, u, 0, false), nil, "not ok: nothing")
  T.eq(f.w, nil, "the span dropped")
  T.eq(PW.step(f, 1 / 60, u, nil, true), nil, "no grade: nothing")
end)

-- 0.4.7 pass-047 4: the shadowed manual driving's wheelspin (16:05:07, gravel: the rear wheels at ~2x the car's
-- speed, 4.0 m/s^2) is the car's shown floor, not its envelope: it raises the plan to what the car did (capped by
-- the traction), never lowers today's (asphalt's 5.6 stays), and is no envelope sample (at: nil).
T.test("power: a traction-limited (spinning) stretch is a floor - raises today's to it under the traction cap, "
  .. "never lowers it, no envelope", function()
  local e = PW.new()
  -- (a full-throttle spin at 4 m/s^2 from 13 to 22 m/s, every frame traction-limited)
  local u, t = 13, 0
  while u < 22 do
    t = t + 1 / 60
    u = u + 4 / 60
    PW.step(e, 1 / 60, u, 0, true, true)
  end
  T.eq(#PW.bins(e), 0, "no envelope bin from a spin")
  T.ok(#PW.floors(e) >= 1, "floor bins " .. #PW.floors(e))
  T.eq(PW.at(e, 17.5), nil, "at: unknown")
  local f = PW.floorAt(e, 17.5)
  T.ok(f and math.abs(f - 4) < 0.1, "the floor at 17.5 " .. tostring(f))
  -- gravel: today's grip estimate 2.55, traction 4.25 -> the floor (4)
  T.ok(math.abs(PW.accel(e, 17.5, 2.55, 4.25) - f) < 1e-9, "gravel: the floor over the estimate")
  T.near(PW.accel(e, 17.5, 2.55, 3.5), 3.5, 1e-9, "the traction caps the floor")
  T.near(PW.accel(e, 17.5, 5.6, 9.3), 5.6, 1e-9, "asphalt: today's value, never lowered")
  T.near(PW.accel(e, 40, 2.55, 4.25), 2.55, 1e-9, "a speed without a floor or envelope: today's")
  -- an envelope bin and a floor at the same speed: the higher, under the traction
  for _ = 1, PW.N_MIN do PW.add(e, 17.5, 3) end
  -- (pass-047 6, Codex M5: was "the floor"; a measured bin wins over any floor)
  T.near(PW.accel(e, 17.5, 2.55, 4.25), 3, 1e-9, "envelope 3 under the floor: the measured 3")
  -- a span switching kind drops (no mixed sample)
  local g = PW.new()
  for _ = 1, 30 do PW.step(g, 1 / 60, 10, 0, true, false) end
  T.ok(g.w and g.w.fl == false, "an envelope span")
  PW.step(g, 1 / 60, 10.1, 0, true, true)
  T.ok(g.w and g.w.fl == true and g.w.t == nil, "a floor frame starts a new span")
end)

-- 0.4.7 pass-047 6 (Codex M5): a spin floor is its surface class's, and a measured bin wins over it: a measured
-- 1.4 m/s^2 in the bin stays 1.4 under a 4.0 floor from another surface (the traction cap 4.17).
T.test("power: a floor counts only on its own surface class's unmeasured bin, the measured value wins", function()
  local e = PW.new()
  for _ = 1, PW.N_MIN do PW.addFloor(e, 17.5, 4.0, "loose") end
  T.near(PW.accel(e, 17.5, 2.55, 4.17, "loose"), 4.0, 1e-9, "loose, unmeasured: the loose floor")
  T.near(PW.accel(e, 17.5, 2.55, 4.17, "asphalt"), 2.55, 1e-9, "asphalt: no loose floor")
  T.near(PW.accel(e, 17.5, 2.55, 4.17, nil), 2.55, 1e-9, "unknown surface: no loose floor")
  for _ = 1, PW.N_MIN do PW.add(e, 17.5, 1.4) end
  T.near(PW.accel(e, 17.5, 2.55, 4.17, "loose"), 1.4, 1e-9, "measured 1.4 wins over the 4.0 floor")
  T.near(PW.accel(e, 17.5, 2.55, 4.17, "asphalt"), 1.4, 1e-9, "measured 1.4 on another surface")
  -- (a floor through step keeps its class)
  local g = PW.new()
  local u = 13
  while u < 22 do u = u + 4 / 60; PW.step(g, 1 / 60, u, 0, true, true, "watch", "loose") end
  T.ok(PW.floorAt(g, 17.5, "loose") ~= nil, "step's floor under loose")
  T.eq(PW.floorAt(g, 17.5, "asphalt"), nil, "none under asphalt")
  T.eq(PW.floorAt(g, 17.5), nil, "none unknown")
end)

-- 0.4.7 pass-047 6 (Codex m1): an unfinished sample never continues into the next measuring stretch: a run ending
-- mid-span at 11 m/s and the next starting at 13 m/s read 6.67 m/s^2. The span key or a speed jump drops it; the
-- finished bins stay.
T.test("power: a new span (run id) or a speed gap drops the unfinished sample, finished bins kept", function()
  local e = PW.new()
  for _ = 1, PW.N_MIN do PW.add(e, 7.5, 2) end
  -- run 1: flat at 11 m/s until a span runs (past SETTLE, inside WIN)
  for _ = 1, 20 do PW.step(e, 1 / 60, 11, 0, true, false, 1) end
  T.ok(e.w and e.w.t ~= nil, "a span runs")
  -- run 2 at 13 m/s: no sample from the 11 -> 13 jump
  local got
  for _ = 1, 25 do got = got or PW.step(e, 1 / 60, 13, 0, true, false, 2) end
  T.eq(got, nil, "no sample across the runs")
  T.ok(#PW.bins(e) == 1 and PW.bins(e)[1].a == 2, "the finished bin kept")
  -- the same span, a gap's jump (11 -> 13 in one frame): dropped too
  local g = PW.new()
  for _ = 1, 20 do PW.step(g, 1 / 60, 11, 0, true, false, 1) end
  local got2
  for _ = 1, 25 do got2 = got2 or PW.step(g, 1 / 60, 13, 0, true, false, 1) end
  T.eq(got2, nil, "no sample across a speed gap")
end)
