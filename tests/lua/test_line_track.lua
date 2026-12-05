-- The own driver on the full road's line (docs/v0.3.6-line-plan.md 3.4, 5,
-- 10.5; 0.3.6 subtask 8.1 part B): how far the car's swept corners leave
-- the line's nominal car edges (the tracking measurement behind
-- fearless/line TRACK), whether the full road's line is faster than the
-- road's centre, and the run's line plumbing (plan fields, the fallback).
-- The car follows GE's window chain (chain_lib) on an 8 m road.
local T = require("testlib")
local S = require("sim")
local FC = require("fake_car")
local CL = require("chain_lib")
local P = require("fearless/path")
local LN = require("fearless/line")
local PR = require("fearless/profile")

local abs, max, min, huge, sqrt = math.abs, math.max, math.min, math.huge, math.sqrt
local HW = 4 -- m: an 8 m road
-- The menu cap 0.99 keeps the limit search off (it would learn during the
-- runs, and it does not probe at the bounds: the comparisons need the same
-- limits on both lines); cap 0.5 / 0.8 scale the planned curve speed.
local NO_PROBE_CAP = 0.99

local function fresh() return PR.defaults("test|line|0", {model = "test", config = "line", hash = "0"}) end

-- The car's four body corners (fake_car: the position is the centre of
-- gravity, FC.OVERHANG beyond each axle, the width track + 0.25).
local function corners(car)
  local p = FC.DEFAULTS
  local front = p.wheelbase * (1 - p.frontWeight) + FC.OVERHANG
  local rear = p.wheelbase * p.frontWeight + FC.OVERHANG
  local half = (p.track + 0.25) / 2
  local c, s = math.cos(car.th), math.sin(car.th)
  local out = {}
  for _, f in ipairs({front, -rear}) do
    for _, side in ipairs({1, -1}) do
      -- forward (c, s), right (s, -c)
      out[#out + 1] = {x = car.x + f * c + side * half * s, y = car.y + f * s - side * half * c}
    end
  end
  return out, half
end

-- One run of route segments (chain_lib.route, no jitter) at the menu cap
-- `cap`, the game's mu scaled by `mu`, on line mode `line`. each(game, st,
-- plan, raw) per driving frame. Returns {t = s to the goal, game, state}.
local function drive(segments, line, cap, mu, each, maxS)
  local saved = CL.HW
  CL.HW = HW
  local nodes = CL.route(segments, 5, 0)
  CL.HW = saved
  local raw = P.build(nodes, {hw = HW, smoothIter = 0, smoothZIter = 0})
  local v0 = 10
  local car = {speed = v0, frictionCoefScale = mu}
  local game = CL.newGame(car)
  CL.HW = HW
  CL.start(game, nodes, raw, v0, fresh(), string.format('line = %q, cap = %s', line, tostring(cap)))
  local feed = CL.feeder(game, nodes, raw, FC.speed)
  local res = {t = nil, game = game, raw = raw}
  while game.t < (maxS or 120) do
    feed.tick()
    S.step(game)
    local vown = CL.vown(game)
    local st = vown and vown.debugState()
    if not st then break end
    local plan = vown.plan()
    if plan and plan.mode == "drive" and each then each(game, st, plan, raw) end
    if not res.t and P.project(raw, game.car.x, game.car.y).s >= raw.length - 30 then res.t = game.t end
  end
  CL.HW = saved
  res.state = rawget(game.venv, "fearless_vdrive").onSerialize("save").run
  res.state = res.state and res.state.state or "manual"
  res.trail = CL.trail(game)
  return res
end

-- Tracking measurement (3.4, 10.5) -------------------------------------------------------

-- The swept corners against the line: per frame, every corner projected on
-- the path the car drives at that moment (st.path, the line), its offset
-- beyond the nominal car edge (line +- half-width) towards the bend's
-- outside (out) and inside (in); on a straight (|k| < 1e-4) both count as
-- out. A row per frame: the largest offset, the line's largest |k| at the
-- corners and the speed. The start (the first START_M of the route) counts
-- like the rest (0.3.6 8.2: the run's first window is anchored to the car's
-- lateral place; in 8.1 it was not, and the car started up to 0.76 m off the
-- line); its largest offset is also printed apart.
local START_M = 50
local function tracker()
  local m = {out = 0, inn = 0, start = 0, rows = {}}
  function m.each(game, st, plan, raw)
    local cs, half = corners(game.car)
    local v = FC.speed(game.car)
    local starting = P.project(raw, game.car.x, game.car.y).s < START_M
    local kc, d = 0, -huge
    for _, q in ipairs(cs) do
      local pr = P.project(st.path, q.x, q.y)
      local k = P.pointAt(st.path, pr.s).k
      kc = max(kc, abs(k))
      local right, left = pr.lat - half, -pr.lat - half
      local dOut, dIn
      if abs(k) < 1e-4 then
        dOut, dIn = max(right, left), -huge
      elseif k > 0 then -- bends right: the inside is +
        dOut, dIn = left, right
      else
        dOut, dIn = right, left
      end
      if starting then m.start = max(m.start, dOut, dIn) end
      m.out, m.inn = max(m.out, dOut), max(m.inn, dIn)
      d = max(d, dOut, dIn)
    end
    m.rows[#m.rows + 1] = {k = kc, v = v, d = d}
  end
  return m
end

local TRACK_CASES = {
  {name = "R 30", segs = {{len = 80}, {r = 30, deg = 90}, {len = 60}}},
  {name = "R 100", segs = {{len = 80}, {r = 100, deg = 90, right = true}, {len = 60}}},
  {name = "R 300", segs = {{len = 80}, {r = 300, deg = 45}, {len = 60}}},
  {name = "R 1000", segs = {{len = 80}, {r = 1000, deg = 20, right = true}, {len = 60}}},
  {name = "S R 60", segs = {{len = 80}, {r = 60, deg = 60}, {r = 60, deg = 60, right = true}, {len = 60}}},
}
local CAPS = {0.5, 0.8, NO_PROBE_CAP}
-- the |k| classes of the printed table (line.TRACK's rows)
local K_CLASSES = {0.002, 0.005, 0.012, 0.025, huge}
local MUS = {1, 0.55}

T.test("line track: the swept corners on the full road's line stay within the tracking allowance", function()
  print("line track: swept corner offset beyond the line's nominal car edge (m), out / in, per cap and mu")
  local worst, worstAt, measured, allRows, startWorst = 0, "", {}, {}, 0
  for _, c in ipairs(TRACK_CASES) do
    local parts = {}
    for _, mu in ipairs(MUS) do
      for _, cap in ipairs(CAPS) do
        local m = tracker()
        local vMax = 0
        local r = drive(c.segs, "full", cap, mu, function(g, st, plan, raw)
          m.each(g, st, plan, raw)
          vMax = max(vMax, FC.speed(g.car))
        end, 90)
        T.ok(r.t ~= nil, string.format("%s cap %.2f mu %.2f: reached the end (%s)", c.name, cap, mu, r.trail))
        parts[#parts + 1] = string.format("mu %.2f cap %.2f: %.3f / %.3f, start %.3f (v %.1f)", mu, cap, m.out, m.inn,
          m.start, vMax)
        for _, row in ipairs(m.rows) do
          allRows[#allRows + 1] = row
          -- the allowance in the bounds where the car was
          local allow = LN.track(row.v, row.k)
          if row.d > allow + 1e-9 then
            measured[#measured + 1] = string.format("%s v %.1f k %.4f: %.3f > %.3f", c.name, row.v, row.k, row.d, allow)
          end
        end
        startWorst = max(startWorst, m.start)
        local d = max(m.out, m.inn)
        if d > worst then worst, worstAt = d, string.format("%s cap %.2f mu %.2f", c.name, cap, mu) end
      end
    end
    print("  " .. c.name .. ": " .. table.concat(parts, "; "))
  end
  local cls = {}
  for _, row in ipairs(allRows) do
    for i, kc in ipairs(K_CLASSES) do
      if row.k <= kc then cls[i] = max(cls[i] or 0, row.d) break end
    end
  end
  local cells = {}
  for i, kc in ipairs(K_CLASSES) do cells[i] = string.format("|k| <= %g: %.3f", kc, cls[i] or 0) end
  print("line track: largest swept offset per |k| class: " .. table.concat(cells, ", "))
  print(string.format("line track: largest swept offset %.3f m (%s), in the first %d m %.3f m", worst, worstAt,
    START_M, startWorst))
  -- 3.4 / 10.5: the swept offset within 0.3 m everywhere, the start included
  -- (8.1 without the correction: 0.515 m, the start 0.76 m; 8.2: 0.079 m,
  -- the start 0.077 m)
  T.ok(worst <= 0.3, string.format("the largest swept offset %.3f m (%s) <= 0.3 m", worst, worstAt))
  T.eq(#measured, 0, "every frame within line.TRACK: " .. table.concat(measured, ", ", 1, min(#measured, 5)))
end)

-- Faster (5) ------------------------------------------------------------------------

-- A winding road: bends of R 40-150 m both ways with short straights.
local WINDING = {{len = 60}, {r = 60, deg = 90}, {len = 30}, {r = 40, deg = 100, right = true}, {len = 40},
  {r = 120, deg = 60}, {len = 20}, {r = 80, deg = 80, right = true}, {r = 150, deg = 45}, {len = 30},
  {r = 50, deg = 120}, {len = 40}, {r = 100, deg = 70, right = true}, {len = 60}}

T.test("line faster: the full road's line against the road's centre on a winding 8 m road (mu 1, 0.55)", function()
  -- both mus are driven and printed before anything is asserted
  local runs = {}
  for _, mu in ipairs(MUS) do
    local res, edge, trail = {}, {}, {}
    for _, line in ipairs({"full", "centre"}) do
      local worst = 0
      local r = drive(WINDING, line, NO_PROBE_CAP, mu, function(g, st, plan, raw)
        for _, q in ipairs((corners(g.car))) do
          worst = max(worst, abs(P.project(raw, q.x, q.y).lat))
        end
      end, 200)
      res[line], edge[line], trail[line] = r.t or huge, worst, r.t and r.trail or "no end: " .. r.trail
    end
    local gain = 1 - res.full / res.centre
    print(string.format("line faster mu %.2f: full %.2f s, centre %.2f s (%.1f %% faster); corners from the raw route"
      .. " full %.2f m, centre %.2f m (hw %.1f)", mu, res.full, res.centre, 100 * gain, edge.full, edge.centre, HW))
    runs[#runs + 1] = {mu = mu, res = res, edge = edge, trail = trail}
  end
  for _, run in ipairs(runs) do
    local mu = run.mu
    for _, line in ipairs({"full", "centre"}) do
      T.ok(run.res[line] < huge, line .. " mu " .. mu .. ": reached the end: " .. run.trail[line])
      T.ok(not run.trail[line]:find("off_road", 1, true) and not run.trail[line]:find("lost_control", 1, true),
        line .. " mu " .. mu .. ": no guard stop: " .. run.trail[line])
    end
    -- The plan's >= 5 % (decision 12) is reported, not asserted: measured
    -- 2.9 % (mu 1) and 2.7 % (mu 0.55) in 0.3.6 subtask 8.1 part B; in 8.2
    -- (the tracking correction and TRACK 0.2 m: a wider corridor) 52.43 vs
    -- 53.97 s = 2.8 % (mu 1) and 69.73 vs 72.10 s = 3.3 % (mu 0.55), the
    -- centre's runs faster too (its tracking improved alike), the line's
    -- peak curvature being only a few per cent below the centre's (decision
    -- 20). The line must not be slower, nor cross the road's edge.
    T.ok(run.res.full <= run.res.centre, string.format("mu %.2f: full not slower (%.2f vs %.2f s)", mu,
      run.res.full, run.res.centre))
    T.ok(run.edge.full <= HW + 0.1, string.format("mu %.2f: the corners stay within hw + 0.1 m: %.3f", mu, run.edge.full))
  end
end)

-- The run's tracking raises the allowance (3.4, 0.3.6 8.2 decision 7): on a
-- long straight the car is thrown 0.6 m sideways every second (alternating
-- sides; a crosswind gust or a bump the steering takes back over ~1-2 s), so
-- the p95 of |lat_err| over the last 20 s grows well past the table's 0.2 m
-- and the later windows are built with it: plan.track shows it and the room
-- (bnd_l, bnd_r) narrows by as much. The same road without the throws keeps
-- the table's 0.2 m.
T.test("line track: the run's own tracking (p95 of lat_err) raises plan.track and narrows the bounds", function()
  local function run(throw)
    local m = {maxTrack = 0, firstBnd = nil, lastBnd = nil, lastTrack = nil, nextT = 2, side = 1}
    drive({{len = 1500}}, "full", NO_PROBE_CAP, 1, function(g, st, plan)
      if throw and g.t >= m.nextT then
        local d = 0.6 * m.side
        g.car.x, g.car.y = g.car.x + math.sin(g.car.th) * d, g.car.y - math.cos(g.car.th) * d
        m.nextT, m.side = m.nextT + 1, -m.side
      end
      if plan.track and plan.bnd_l then
        m.maxTrack = max(m.maxTrack, plan.track)
        -- the first window's bounds are the centre until the edge probe
        -- has accepted the road's edge (0.3.6 8.3; then they widen at
        -- line.BOUND_SLOPE): the room before the allowance rose is the
        -- widest one seen
        m.firstBnd = max(m.firstBnd or plan.bnd_l, plan.bnd_l)
        m.lastBnd, m.lastTrack = plan.bnd_l, plan.track
      end
    end, 40)
    return m
  end
  local calm, thrown = run(false), run(true)
  print(string.format("line track p95: calm max track %.2f m (bnd_l %.2f); thrown max track %.2f m, bnd_l %.2f -> %.2f",
    calm.maxTrack, calm.lastBnd or -1, thrown.maxTrack, thrown.firstBnd or -1, thrown.lastBnd or -1))
  T.near(calm.maxTrack, LN.TRACK_FLOOR, 1e-9, "calm: the table's allowance throughout")
  T.ok(thrown.maxTrack >= LN.TRACK_FLOOR + 0.1, "thrown: the run's p95 raises plan.track: " .. thrown.maxTrack)
  T.ok(thrown.firstBnd and thrown.lastBnd and thrown.firstBnd - thrown.lastBnd >= 0.1 - 0.02,
    string.format("thrown: the room narrows with it: %.2f -> %.2f", thrown.firstBnd or -1, thrown.lastBnd or -1))
  T.near(thrown.firstBnd - thrown.lastBnd, thrown.lastTrack - LN.TRACK_FLOOR, 0.02, "narrowed by the allowance's rise")
end)

-- Plumbing --------------------------------------------------------------------------

T.test("line run: full by default, the plan carries the line fields; centre drives the 0.3.5 path", function()
  local seen = {}
  drive({{len = 60}, {r = 60, deg = 90}, {len = 60}}, "full", NO_PROBE_CAP, 1, function(g, st, plan)
    if not seen.full and plan.bnd_l then seen.full = plan end
    seen.st = st
  end, 20)
  local p = seen.full
  T.ok(p and p.line == "full", "plan.line full")
  T.ok(p and type(p.dev) == "number" and p.bnd_l > 0 and p.bnd_r > 0 and p.track >= 0.2 and p.path_ms >= 0,
    "plan dev, bnd_l, bnd_r, track, path_ms")
  T.ok(seen.st.win.line and seen.st.win.line.ok, "the window chose a line")
  local c = {}
  drive({{len = 60}, {r = 60, deg = 90}, {len = 60}}, "centre", NO_PROBE_CAP, 1, function(g, st, plan)
    c.plan, c.st = c.plan or plan, st
  end, 20)
  T.eq(c.plan.line, "centre", "plan.line centre")
  T.eq(c.plan.bnd_l, nil, "no bounds in the centre mode")
  T.eq(c.st.win.line, nil, "the centre mode builds without bounds")
end)

T.test("line run: a failed line choice drives the centre line and logs line solve_fail", function()
  local realBounds = LN.bounds
  local events = {}
  local r
  -- every bounds call gives an empty interval: the choice fails each window
  local env = nil
  r = drive({{len = 60}, {r = 60, deg = 90}, {len = 60}}, "full", NO_PROBE_CAP, 1, function(g, st, plan)
    if not env then
      env = true
      local vreq = rawget(g.venv, "require")
      local VLN = vreq and vreq("fearless/line") or nil
      if VLN then
        VLN.bounds = function() return function(pts)
          local lo, hi = {}, {}
          for i = 1, #pts do lo[i], hi[i] = 1, -1 end
          return lo, hi
        end end
      end
    end
    events.last = plan
    events.st = st
  end, 6)
  LN.bounds = realBounds
  local fail = nil
  for _, m in ipairs(r.game.vmsgs) do if m.kind == "line" then fail = m end end
  T.ok(fail and fail.why == "solve_fail" and fail.value == "centre", "line event solve_fail: " .. r.trail)
  T.eq(events.last.line, "centre", "plan.line centre after the failure")
  T.eq(events.st.win.line, nil, "the window is the centre line (built without bounds)")
  T.eq(r.state, "driving", "the run goes on")
end)

T.test("line run: a window without road widths drives the centre (line hw_missing), widths back -> restored", function()
  local saved = CL.HW
  CL.HW = HW
  local nodes = CL.route({{len = 120}, {r = 100, deg = 60}, {len = 120}}, 5, 0)
  local raw = P.build(nodes, {hw = HW, smoothIter = 0, smoothZIter = 0})
  local game = CL.newGame({speed = 10, frictionCoefScale = 1})
  CL.start(game, nodes, raw, 10, fresh(), string.format('line = "full", cap = %s', tostring(NO_PROBE_CAP)))
  local feed = CL.feeder(game, nodes, raw, FC.speed)
  -- route[1] is the car's place (cutAt gives it CL.HW): with no width
  -- anywhere in the window the leading fill has nothing to copy, so the
  -- path at the car is not given
  local function widths(hw)
    CL.HW = hw
    for _, n in ipairs(nodes) do n.hw = hw end
  end
  -- the car's width memory (0.4.2 9a) would fill the gap from the earlier
  -- windows over the same road: cleared, the car is beyond all memory (a
  -- road it has not seen with widths)
  local function forget()
    local vown = CL.vown(game)
    local st = vown and vown.debugState()
    if st then st.hwMem = nil end
  end
  local phase, lines = 1, {}
  while game.t < 6 do
    if phase == 1 and game.t >= 2 then phase = 2 widths(nil) forget() end
    if phase == 2 and game.t >= 4 then phase = 3 widths(HW) end
    feed.tick()
    S.step(game)
    local vown = CL.vown(game)
    local plan = vown and vown.plan()
    if plan and plan.mode == "drive" then lines[phase] = plan.line end
  end
  CL.HW = saved
  local trail = CL.trail(game)
  local ev = {}
  for _, m in ipairs(game.vmsgs) do if m.kind == "line" then ev[#ev + 1] = m end end
  T.eq(lines[1], "full", "full line before: " .. trail)
  T.eq(lines[2], "centre", "centre line without widths: " .. trail)
  T.eq(lines[3], "full", "full line again with widths: " .. trail)
  T.ok(ev[1] and ev[1].value == "centre" and ev[1].why == "hw_missing", "line event hw_missing: " .. trail)
  T.ok(ev[2] and ev[2].value == "full" and ev[2].why == "restored", "line event restored: " .. trail)
  T.eq(#ev, 2, "two line events")
end)

-- 0.4.4 P4 (play test 28.11., a phantom curve on a straight): a window
-- without road widths at the car while the full road's line ran 2.3 m off
-- the centre (out of a bend) put the line onto the centre under the car
-- (the anchor covers a sample only within the CENTRE bounds + its reach);
-- the restored full line then sampled the car's way back as tracking error
-- (p95 0.2 -> 1.94 m). Now the centre fades in from the driving path at the
-- car, and the run's tracking takes no samples for TRACK_HOLD_S after a
-- line-state change.
T.test("line run: hw_missing out of a bend fades the centre in at the car; no tracking samples in the hold", function()
  local saved = CL.HW
  CL.HW = HW
  local nodes = CL.route({{len = 60}, {r = 60, deg = 90}, {len = 400}}, 5, 0)
  local raw = P.build(nodes, {hw = HW, smoothIter = 0, smoothZIter = 0})
  local game = CL.newGame({speed = 10, frictionCoefScale = 1})
  CL.start(game, nodes, raw, 10, fresh(), string.format('line = "full", cap = %s', tostring(NO_PROBE_CAP)))
  local feed = CL.feeder(game, nodes, raw, FC.speed)
  local function widths(hw)
    CL.HW = hw
    for _, n in ipairs(nodes) do n.hw = hw end
  end
  local phase, m = 1, {lat = 0, kPath = 0, track = 0, devOff = 0, held = 0, after = nil}
  local hold = nil -- {t0, n0}: the restored line's hold
  while game.t < 16 do
    if phase == 1 and game.t >= 9 then
      phase = 2
      widths(nil)
      local st = CL.vown(game).debugState()
      st.hwMem = nil -- (as above: a road the car has not seen with widths)
    end
    if phase == 2 and game.t >= 11 then phase = 3 widths(HW) end
    feed.tick()
    S.step(game)
    local vown = CL.vown(game)
    local st = vown and vown.debugState()
    local plan = vown and vown.plan()
    if plan and plan.mode == "drive" then
      if phase == 1 then m.devOff = plan.dev or m.devOff end
      if plan.k_path and plan.k_path >= 0.01 and not m.kLog then m.kLog = plan end
      if phase >= 2 then
        m.lat = max(m.lat, abs(plan.lat_err or 0))
        m.kPath = max(m.kPath, plan.k_path or 0)
        m.track = max(m.track, plan.track or 0)
      end
      if phase == 3 and plan.line == "full" and st.lineT then
        hold = hold or {t0 = st.lineT, n0 = st.trackWin.n}
        if st.t - hold.t0 < 2 - 0.05 then
          m.held = max(m.held, st.trackWin.n - hold.n0)
        elseif st.t - hold.t0 > 3 then
          m.after = st.trackWin.n - hold.n0
        end
      end
      m.jumpT = st.jumpT
    end
  end
  CL.HW = saved
  local trail = CL.trail(game)
  local ev = {}
  for _, e in ipairs(game.vmsgs) do if e.kind == "line" then ev[#ev + 1] = e.value .. "/" .. e.why end end
  print(string.format("hw_missing out of a bend: dev before %.2f, max |lat_err| %.2f, k_path %.4f, track %.2f, held %d, after %s, events %s",
    m.devOff, m.lat, m.kPath, m.track, m.held, tostring(m.after), table.concat(ev, " ")))
  T.ok(abs(m.devOff) >= 1.5, "the line ran off the centre before the gap: " .. m.devOff)
  T.ok(ev[1] == "centre/hw_missing", "line event hw_missing: " .. trail)
  T.ok(m.lat <= 0.3, "the car stays on its line (no jump at the switch): " .. m.lat)
  T.eq(m.jumpT, nil, "no line jump")
  T.ok(m.kPath <= 0.02, "no curve on the straight: k_path " .. m.kPath)
  T.ok(m.track <= 0.3, "the tracking stays the table's: " .. m.track)
  T.ok(hold ~= nil, "the full line came back")
  T.eq(m.held, 0, "no tracking samples in the hold after the line-state change")
  T.ok(m.after and m.after > 0, "sampling resumes after the hold: " .. tostring(m.after))
  -- the max-k sample's fields (from k_path >= 0.01: the bend)
  local q = m.kLog
  T.ok(q and type(q.k_ds) == "number" and q.k_ds >= 0 and type(q.k_lo) == "number" and type(q.k_hi) == "number"
    and q.k_lo <= q.k_hi and type(q.k_dev) == "number" and (q.k_held == 0 or q.k_held == 1),
    "plan k_ds, k_lo, k_hi, k_dev, k_held at a curve")
end)

T.test("line run: no tracking samples for TRACK_HOLD_S after a line jump (st.jumpT)", function()
  local m = {}
  drive({{len = 600}}, "full", NO_PROBE_CAP, 1, function(g, st, plan)
    if not m.t0 and st.t >= 4 then
      st.jumpT = st.t -- (as VEH.jumpCheck on a jump)
      m.t0, m.n0 = st.t, st.trackWin.n
    end
    if m.t0 then
      if st.t - m.t0 < 2 - 0.05 then m.held = max(m.held or 0, st.trackWin.n - m.n0) end
      if st.t - m.t0 > 3 then m.after = st.trackWin.n - m.n0 end
    end
  end, 8)
  T.ok(m.t0 ~= nil, "the jump was set")
  T.eq(m.held, 0, "no samples in the hold")
  T.ok(m.after and m.after > 0, "sampling resumes after it: " .. tostring(m.after))
end)

-- 0.4.7 (d2 fix 1): the guard braking the car to a standstill, the car
-- standing there thrown 0.8 m off its line at 1 Hz (a line rebuilt under a
-- standing car), then driving off: none of it enters the tracking window
-- (VEH.trackSkip "guard" / "slow" / "after"), plan.track stays at the
-- table's floor, the skipped slots are logged by reason (plan trk_skip) and
-- sampling resumes at speed. Before 0.4.7 every one of these frames was a
-- sample (16:25: p95 0.2 -> 0.98 m).
T.test("line run: no tracking samples while the guard holds, the car stands or crawls, nor TRACK_HOLD_S after", function()
  local m = {quiet = 0, maxTrack = 0, side = 1}
  drive({{len = 900}}, "full", NO_PROBE_CAP, 1, function(g, st, plan)
    local VEH = CL.vown(g).debugVeh()
    local w = st.trackWin
    local took = m.head ~= nil and w.head ~= m.head
    m.head = w.head
    local v = FC.speed(g.car)
    if st.t >= 4 and st.t < 12 then
      st.vehBrake = {id = 1, tc = 1, t0 = st.t, action = "brake", clear = 0}
      m.guard = true
      if v < 0.2 and (not m.nextT or st.t >= m.nextT) then
        local d = 0.8 * m.side
        g.car.x, g.car.y = g.car.x + math.sin(g.car.th) * d, g.car.y - math.cos(g.car.th) * d
        m.nextT, m.side, m.thrown = st.t + 1, -m.side, (m.thrown or 0) + 1
      end
      if took then m.quiet = m.quiet + 1 end
      m.skip = plan.trk_skip
    elseif m.guard then
      -- (no traffic here, so no guard step releases it: as its release)
      if not m.released then st.vehBrake, m.released = nil, st.t end
      if v >= VEH.TRACK_VMIN and not m.fastT then m.fastT = st.t end
      if (not m.fastT or st.t - m.fastT < VEH.TRACK_HOLD_S - 0.05) and took then m.quiet = m.quiet + 1 end
      if m.fastT and st.t - m.fastT > VEH.TRACK_HOLD_S + 0.5 and took then m.after = (m.after or 0) + 1 end
    end
    if plan.track then m.maxTrack = max(m.maxTrack, plan.track) end
    m.n, m.p95 = plan.trk_n, plan.trk_p95
  end, 30)
  print(string.format("line track guard/stand: thrown %d, quiet samples %d, after %s, max track %.2f, skip %s",
    m.thrown or 0, m.quiet, tostring(m.after), m.maxTrack,
    m.skip and string.format("guard %s slow %s", tostring(m.skip.guard), tostring(m.skip.slow)) or "nil"))
  T.ok((m.thrown or 0) >= 3, "the car stood and was thrown: " .. tostring(m.thrown))
  T.eq(m.quiet, 0, "no samples while the guard held, while slow, nor TRACK_HOLD_S after")
  T.ok(m.after and m.after > 0, "sampling resumes at speed: " .. tostring(m.after))
  T.near(m.maxTrack, LN.TRACK_FLOOR, 1e-9, "plan.track stays at the table's floor")
  T.ok(m.skip and (m.skip.guard or 0) > 0, "plan trk_skip counts the guard's slots")
  T.ok(type(m.n) == "number" and type(m.p95) == "number", "plan trk_n, trk_p95")
end)

T.test("line run: VEH.trackSkip's reasons (slow, guard, after, a junction turn record at the car)", function()
  local m = {}
  drive({{len = 300}}, "full", NO_PROBE_CAP, 1, function(g, st, plan)
    if m.done or st.t < 3 then return end
    m.done = true
    local VEH = CL.vown(g).debugVeh()
    local saved = {st.turns, st.vehBrake, st.trafficWait, st.trackQuietT}
    local k = {speed = 20, rx = 0, ry = 0}
    st.turns, st.vehBrake, st.trafficWait, st.trackQuietT = nil, nil, nil, nil
    m.free = VEH.trackSkip(k)
    m.slow = VEH.trackSkip({speed = VEH.TRACK_VMIN - 0.1, rx = 0, ry = 0})
    m.after = VEH.trackSkip(k)
    st.trackQuietT = st.t - VEH.TRACK_HOLD_S - 0.01
    m.free2 = VEH.trackSkip(k)
    st.trafficWait = {t0 = st.t}
    m.guard = VEH.trackSkip(k)
    st.trafficWait, st.trackQuietT = nil, nil
    st.turns = {{vx = VEH.TRACK_TURN_R - 1, vy = 0}}
    m.turn = VEH.trackSkip(k)
    st.turns = {{vx = VEH.TRACK_TURN_R + 1, vy = 0}}
    m.far = VEH.trackSkip(k)
    st.turns, st.vehBrake, st.trafficWait, st.trackQuietT = saved[1], saved[2], saved[3], saved[4]
  end, 5)
  T.eq(m.free, nil, "a car at speed, nothing holding it: sampled")
  T.eq(m.slow, "slow", "below TRACK_VMIN")
  T.eq(m.after, "after", "within TRACK_HOLD_S of the last slow frame")
  T.eq(m.free2, nil, "TRACK_HOLD_S later: sampled")
  T.eq(m.guard, "guard", "a traffic wait holds it")
  T.eq(m.turn, "turn", "a turn record within TRACK_TURN_R")
  T.eq(m.far, nil, "a turn record beyond TRACK_TURN_R")
end)

-- (0.4.12 game test 5.12.) The frames whose lateral error is a manoeuvre's,
-- not the driver's tracking: "pass" (a pass in prep / probe, st.passObs, no
-- record yet), "stop" (braking hard for a vehicle: lim "vehicle", the
-- planned speed under TRACK_STOP_F of the car's; ge 168-170: v 0 at 41 m/s,
-- lat_err 2.3 m) and "return" (after a pass or an evasion ended, until the
-- car is back within TRACK_RET_LAT of its line, at most TRACK_RET_MAX_S;
-- ge 630: a pass ended "back" at dev -2.4, the path rebuilt to the lane, the
-- return sampled -1.2 .. -4.48 m and the p95 went 0.03 -> 4.21 m). A window
-- of good tracking fed those frames keeps its p95.
T.test("line run: VEH.trackSkip 0.4.12: a pass in prep, a hard vehicle stop and the return after a pass are "
  .. "skipped; the window's p95 stays", function()
  local m = {}
  drive({{len = 300}}, "full", NO_PROBE_CAP, 1, function(g, st, plan)
    if m.done or st.t < 3 then return end
    m.done = true
    local VEH = CL.vown(g).debugVeh()
    local keys = {"turns", "vehBrake", "trafficWait", "trackQuietT", "passObs", "pass", "trackRetT", "trackRetOk",
      "trackRetPrevT"}
    local saved = {}
    for i, key in ipairs(keys) do saved[i], st[key] = st[key], nil end
    local t0 = st.t
    local k = {speed = 41, rx = 0, ry = 0}
    m.free = VEH.trackSkip(k, {lat = 0.1}, "none", 41)
    m.stop = VEH.trackSkip(k, {lat = 2.3}, "vehicle", 0)
    st.trackQuietT = nil
    m.follow = VEH.trackSkip(k, {lat = 0.1}, "vehicle", 39)
    -- the window: 200 samples of good tracking, then the game's frames
    local w = LN.newTrackWindow()
    for _ = 1, 200 do LN.trackSample(w, 0.1, 0.1, 16) end
    m.p0 = LN.trackP95Env(w)
    local function frame(kk, lat, lim, vPlan)
      st.t = st.t + 0.1
      local why = VEH.trackSkip(kk, lat and {lat = lat} or nil, lim, vPlan)
      if why then LN.trackSkip(w, 0.1, why) else LN.trackSample(w, 0.1, lat, kk.speed) end
      return why
    end
    -- ge 168-170: the pass in prep while the guard's stop brakes the car, the line 2.3 m aside
    st.passObs = {id = 48145}
    m.pass = frame(k, 0.8, "none", 41)
    st.passObs = nil
    for i = 1, 20 do m.stop2 = frame(k, 2.3, "vehicle", 0) end
    st.trackQuietT = nil
    -- ge 630: the pass ended "back" at dev -2.4, the path rebuilt to the lane: the return
    st.pass = {id = 48145}
    frame({speed = 17, rx = 0, ry = 0}, -2.4, "none", 17)
    st.pass = nil
    st.trackQuietT = nil
    local k17 = {speed = 17, rx = 0, ry = 0}
    m.ret = frame(k17, -4.48, "none", 17)
    for i = 1, 30 do frame(k17, -4.48 + i * 0.1, "none", 17) end
    m.ret2 = frame(k17, -1.2, "none", 17)
    -- (0.4.12 review 3) right after the switch the line is anchored to the
    -- old one: one reading 0.1 m off, then the lateral return's 1.5 m; a
    -- frame without a projection keeps the state
    m.blip = frame(k17, 0.1, "none", 17)
    m.blip2 = frame(k17, 1.5, "none", 17)
    m.nopr = frame(k17, nil, "none", 17)
    m.back = frame(k17, 0.3, "none", 17)
    for _ = 1, 4 do m.settle = frame(k17, 0.2, "none", 17) end
    m.settled = frame(k17, 0.2, "none", 17)
    m.later = frame(k17, 0.8, "none", 17)
    m.p1 = LN.trackP95Env(w)
    -- a return that never comes back is skipped TRACK_RET_MAX_S at most
    st.trackRetT = st.t - VEH.TRACK_RET_MAX_S - 0.01
    m.capped = VEH.trackSkip(k17, {lat = -3}, "none", 17)
    for i, key in ipairs(keys) do st[key] = saved[i] end
    st.t = t0
  end, 5)
  T.eq(m.free, nil, "a car at speed on its line: sampled")
  T.eq(m.stop, "stop", "braking hard for a vehicle (v 0 at 41 m/s)")
  T.eq(m.follow, nil, "following a vehicle at about its speed: sampled")
  T.eq(m.pass, "pass", "a pass in prep or probe")
  T.eq(m.stop2, "stop", "the game's stop frames")
  T.eq(m.ret, "return", "the return after a pass: skipped")
  T.eq(m.ret2, "return", "1.2 m off: still the return")
  T.eq(m.blip, "return", "one reading within TRACK_RET_LAT right after the switch: still the return")
  T.eq(m.blip2, "return", "the lateral return's 1.5 m after it: skipped")
  T.eq(m.nopr, "return", "a frame without a projection keeps the return")
  T.eq(m.back, "return", "back within TRACK_RET_LAT: settling")
  T.eq(m.settle, "return", "within TRACK_RET_LAT under TRACK_RET_SETTLE_S: settling")
  T.eq(m.settled, nil, "TRACK_RET_SETTLE_S within TRACK_RET_LAT: sampled")
  T.eq(m.later, nil, "a later offset is the tracking's again")
  T.eq(m.capped, nil, "the return skipped TRACK_RET_MAX_S at most")
  T.ok(m.p0 and m.p0 <= 0.1 + 1e-9, "the window's p95 before: " .. tostring(m.p0))
  T.ok(m.p1 and m.p1 <= 0.3, string.format("the window's p95 after the game's frames: %s (<= 0.3)", tostring(m.p1)))
end)

-- (0.4.12 re-review, finding 4) The return's settle time counts only frames with a projection, and it
-- has hysteresis: (a) one reading of 0.10 m and 0.5 s without a projection ended the return, the next 1.50 m
-- entered the window; (b) readings oscillating 0.45 / 0.55 m kept the skip to the TRACK_RET_MAX_S backstop;
-- (c) a reading beyond TRACK_RET_BREAK breaks the settling.
T.test("line run: VEH.trackSkip 0.4.12 re-review 4: the return settles on projected frames, with hysteresis",
  function()
  local m = {}
  drive({{len = 300}}, "full", NO_PROBE_CAP, 1, function(g, st, plan)
    if m.done or st.t < 3 then return end
    m.done = true
    local VEH = CL.vown(g).debugVeh()
    local keys = {"turns", "vehBrake", "trafficWait", "trackQuietT", "passObs", "pass", "trackRetT", "trackRetOk",
      "trackRetPrevT"}
    local saved = {}
    for i, key in ipairs(keys) do saved[i], st[key] = st[key], nil end
    local t0 = st.t
    local k17 = {speed = 17, rx = 0, ry = 0}
    local function frame(lat)
      st.t = st.t + 0.1
      return VEH.trackSkip(k17, lat and {lat = lat} or nil, "none", 17)
    end
    local function startReturn()
      st.trackRetT, st.trackRetOk, st.trackRetPrevT = nil, nil, nil
      st.pass = {id = 1}
      frame(-2.4)
      st.pass, st.trackQuietT = nil, nil
    end
    -- (a)
    startReturn()
    m.a0 = frame(0.10)
    for _ = 1, 6 do m.aGap = frame(nil) end
    m.a1 = frame(1.50)
    -- (b)
    startReturn()
    m.b = {}
    for i = 1, 8 do m.b[i] = frame(i % 2 == 1 and 0.45 or 0.55) end
    -- (c)
    startReturn()
    m.c0 = frame(0.3)
    for _ = 1, 3 do frame(0.3) end
    m.c1 = frame(1.2)
    for _ = 1, 5 do m.c2 = frame(0.3) end
    m.c3 = frame(0.3)
    for i, key in ipairs(keys) do st[key] = saved[i] end
    st.t = t0
  end, 5)
  T.eq(m.a0, "return", "(a) one reading within TRACK_RET_LAT: settling")
  T.eq(m.aGap, "return", "(a) frames without a projection add no settle time")
  T.eq(m.a1, "return", "(a) the next 1.50 m: still the return")
  T.ok(m.b and m.b[1] == "return", "(b) settling starts")
  T.eq(m.b and m.b[5], "return", "(b) under TRACK_RET_SETTLE_S of 0.45 / 0.55 m: settling")
  T.eq(m.b and m.b[7], nil, "(b) 0.45 / 0.55 m for TRACK_RET_SETTLE_S: settled, sampled")
  T.eq(m.c0, "return", "(c) settling")
  T.eq(m.c1, "return", "(c) 1.2 m breaks it")
  T.eq(m.c2, "return", "(c) settling again from 0")
  T.eq(m.c3, nil, "(c) settled")
end)

-- (0.4.12 game test 5.12., ge 630-709) A long skip keeps no stale outliers:
-- skipped slots push no sample out, so a return's 4 m samples froze the
-- p95 at 4.21 m for a 70 s stand and every standing-queue evasion around
-- three parked cars was "empty" (cut gap marginOf + half + track 1.72 m).
-- Samples older than TRACK_AGE_S of window time no longer count: the
-- evasion's track (max(TRACK_FLOOR, trackP95)) is back at the floor.
T.test("line track: 0.4.12 a 70 s skip ages the window's old outliers out", function()
  local w = LN.newTrackWindow()
  for _ = 1, 15 do LN.trackSample(w, 0.1, 4, 16) end
  for _ = 1, 185 do LN.trackSample(w, 0.1, 0.1, 16) end
  T.ok(LN.trackP95(w) >= 4 - 1e-9, "the outliers lift the p95: " .. LN.trackP95(w))
  for _ = 1, 5 do LN.trackSkip(w, 0.1, "slow") end
  T.ok(LN.trackP95(w) >= 4 - 1e-9, "a 0.5 s skip: within TRACK_AGE_S they count: " .. LN.trackP95(w))
  for _ = 1, 695 do LN.trackSkip(w, 0.1, "slow") end
  local track = max(LN.TRACK_FLOOR, LN.trackP95(w))
  T.ok(track <= 0.3, string.format("after 70 s the standing evasion's track: %.2f m", track))
  T.ok(LN.trackP95Env(w) <= 0.3, "the envelope too: " .. LN.trackP95Env(w))
  T.eq(w.n, 200, "the kept samples (trackSpan's) are untouched")
  -- fresh samples count again
  for _ = 1, 30 do LN.trackSample(w, 0.1, 0.15, 5) end
  T.near(LN.trackP95(w), 0.15, 1e-9, "fresh samples after the stand")
end)

-- (0.4.12 review, finding 2) One stale sample never drops a real tracking
-- error to the floor: 20 samples of 1.2 m, the first one aging out, left 19
-- fresh (< TRACK_P95_MIN) and the p95 and its envelope read 0, the line's
-- and the evasions' margin at the floor though every fresh sample was
-- 1.2 m. With fewer than TRACK_P95_MIN fresh samples of a class that had
-- them, their max counts; the floor (0) only once none is fresh.
T.test("line track: 0.4.12 review 2: one sample aging out of 20 keeps the fresh ones' error", function()
  local w = LN.newTrackWindow()
  LN.trackSample(w, 0.1, 1.2, 16)
  for _ = 1, 5 do LN.trackSkip(w, 0.1, "slow") end
  for _ = 1, 19 do LN.trackSample(w, 0.1, 1.2, 16) end
  T.near(LN.trackP95(w, 16), 1.2, 1e-9, "20 samples: the p95")
  -- (the first sample, at 0.1 s, ages out at 21.1 s; the second, at 0.7 s, stays)
  for _ = 1, 187 do LN.trackSkip(w, 0.1, "slow") end
  T.near(LN.trackP95(w, 16), 1.2, 1e-9, "19 fresh: their max, not the floor")
  T.near(LN.trackP95Env(w, 16), 1.2, 1e-9, "the envelope too")
  T.near(LN.trackP95(w), 1.2, 1e-9, "every class")
  -- a class with too few samples of its own stays 0 as before (not an aging case)
  local v = LN.newTrackWindow()
  for _ = 1, 25 do LN.trackSample(v, 0.1, 0.5, 30) end
  for _ = 1, 5 do LN.trackSample(v, 0.1, 1.5, 5) end
  T.eq(LN.trackP95(v, 5), 0, "5 samples in the slow class: 0 as before")
  -- every sample aged out: the floor
  for _ = 1, 250 do LN.trackSkip(w, 0.1, "slow") end
  T.eq(LN.trackP95(w, 16), 0, "none fresh: 0 (the floor)")
  T.eq(LN.trackP95Env(w, 16), 0, "none fresh: the envelope 0")
end)

-- (0.4.12 re-review, finding 3) (a) A class's "had TRACK_P95_MIN samples" is kept outside the ring: 20 samples
-- of 1.2 m at 10 m/s, 180 at 30 m/s fill the ring, one more at 30 m/s overwrites the slow class's oldest: 19
-- fresh 1.2 m samples remained and the slow class read 0. (b) Fewer than TRACK_P95_MIN fresh samples drop
-- their top one, as the nearest-rank p95 over a full window does, instead of taking the max: 19 of 0.10 m and
-- one of 3.00 m read 0.10, and one good sample aging out jumped it to 3.00.
T.test("line track: 0.4.12 re-review 3: a class's count outside the ring; few fresh samples drop the top one",
  function()
  local w = LN.newTrackWindow()
  for _ = 1, 20 do LN.trackSample(w, 0.1, 1.2, 10) end
  for _ = 1, 180 do LN.trackSample(w, 0.1, 0.5, 30) end
  T.near(LN.trackP95(w, 10), 1.2, 1e-9, "(a) 20 slow samples: the p95")
  LN.trackSample(w, 0.1, 0.5, 30)
  T.near(LN.trackP95(w, 10), 1.2, 1e-9, "(a) one overwritten by a faster class: 19 fresh keep it")
  T.near(LN.trackP95Env(w, 10), 1.2, 1e-9, "(a) the envelope too")
  local u = LN.newTrackWindow()
  LN.trackSample(u, 0.1, 0.1, 16)
  for _ = 1, 5 do LN.trackSkip(u, 0.1, "slow") end
  for _ = 1, 18 do LN.trackSample(u, 0.1, 0.1, 16) end
  LN.trackSample(u, 0.1, 3.0, 16)
  T.near(LN.trackP95(u, 16), 0.1, 1e-9, "(b) 20 samples, one outlier: the p95")
  for _ = 1, 187 do LN.trackSkip(u, 0.1, "slow") end
  T.near(LN.trackP95(u, 16), 0.1, 1e-9, "(b) one good sample aged out: the top one dropped, not the outlier")
  T.near(LN.trackP95Env(u, 16), 0.1, 1e-9, "(b) the envelope too")
  -- (c) one fresh sample: that sample; two: the lower one
  local q = LN.newTrackWindow()
  for _ = 1, 18 do LN.trackSample(q, 0.1, 0.2, 16) end
  for _ = 1, 50 do LN.trackSkip(q, 0.1, "slow") end
  LN.trackSample(q, 0.1, 0.4, 16)
  LN.trackSample(q, 0.1, 0.9, 16)
  for _ = 1, 175 do LN.trackSkip(q, 0.1, "slow") end
  T.near(LN.trackP95(q, 16), 0.4, 1e-9, "(c) two fresh: the lower one")
  LN.trackSkip(q, 3.45, "slow") -- (the 0.4 at ~6.9 s ages out at ~27.9 s, the 0.9 at ~28.0 s)
  T.near(LN.trackP95(q, 16), 0.9, 1e-9, "(c) one fresh: that sample")
end)

-- (0.4.12 review, finding 4) The p95 memo never outlives a sample's age:
-- a frame that completes no slot (trackSample's clock only) aging the
-- outliers out returned the memo's stale value. 5 good samples, 10 of 4 m
-- (5 % of the window: the p95 is theirs while all are fresh), 185 good; a
-- long frame shifts the slot phase, so the outlier at 0.6 s ages out at
-- 21.6 s between the slots at 21.59 and 21.69.
T.test("line track: 0.4.12 review 4: a non-sample frame that ages a sample out refreshes the p95", function()
  local w = LN.newTrackWindow()
  for _ = 1, 5 do LN.trackSample(w, 0.1, 0.1, 16) end
  for _ = 1, 10 do LN.trackSample(w, 0.1, 4, 16) end
  for _ = 1, 185 do LN.trackSample(w, 0.1, 0.1, 16) end
  LN.trackSkip(w, 0.29, "slow")
  for _ = 1, 13 do LN.trackSkip(w, 0.1, "slow") end
  T.near(LN.trackP95(w), 4, 1e-9, "all 10 outliers fresh: theirs")
  T.near(LN.trackP95Env(w, 16), 4, 1e-9, "the envelope: theirs")
  LN.trackSample(w, 0.02, 0.1, 16)
  T.near(LN.trackP95(w), 0.1, 1e-9, "the first outlier aged out on a non-sample frame: the good ones'")
  T.near(LN.trackP95Env(w, 16), 0.1, 1e-9, "the envelope too")
end)

-- (0.4.12 review 5) On the centre line (a line solve failed: 70 s in the
-- game) no sample is taken, but the window's clock runs on, so the kept
-- samples age out; it froze there.
T.test("line run: 0.4.12 review 5: the tracking window's clock runs on the centre line", function()
  local m = {}
  drive({{len = 400}}, "centre", NO_PROBE_CAP, 1, function(g, st, plan)
    if st.lineNow ~= "centre" or not st.trackWin then return end
    if st.t >= 2 and not m.c0 then m.c0, m.t0 = st.trackWin.clock or 0, st.t end
    if st.t >= 6 and m.c0 and not m.c1 then m.c1, m.t1 = st.trackWin.clock or 0, st.t end
  end, 8)
  T.ok(m.c0 and m.c1, "the centre line driven")
  if not (m.c0 and m.c1) then return end
  T.ok(math.abs((m.c1 - m.c0) - (m.t1 - m.t0)) < 0.2, string.format("the clock ran %.2f s of %.2f s",
    m.c1 - m.c0, m.t1 - m.t0))
end)

-- 0.4.8 fix J: the customer hands the car to the AI at speed, 2 m off its
-- line (15:53: 6.8 m/s, ~2.1 m off). The run's first second converging on
-- the line is not its tracking: VEH.trackSkip "after" for TRACK_HOLD_S from
-- the run's start (st.trackQuietT = 0 in newState), as a drive-off gets.
-- Before the fix those samples raised the p95 to ~1.9 m for the window's 20 s
-- and closed the own-lane corridor at the next meeting.
T.test("line run: a rolling start 2 m off its line keeps the start's convergence out of the tracking window", function()
  local m = {maxTrack = 0, maxP95 = 0}
  drive({{len = 600}}, "full", NO_PROBE_CAP, 1, function(g, st, plan)
    if not m.shifted then
      m.shifted = true
      local d = 2
      g.car.x, g.car.y = g.car.x + math.sin(g.car.th) * d, g.car.y - math.cos(g.car.th) * d
      m.t0 = st.t
    end
    if type(plan.lat_err) == "number" and st.t - m.t0 < 0.3 then m.lat0 = max(m.lat0 or 0, abs(plan.lat_err)) end
    if (plan.trk_n or 0) >= LN.TRACK_P95_MIN then
      if plan.track then m.maxTrack = max(m.maxTrack, plan.track) end
      if type(plan.trk_p95) == "number" then m.maxP95 = max(m.maxP95, plan.trk_p95) end
      m.full = true
    end
  end, 15)
  print(string.format("line track rolling start: lat0 %.2f, max p95 %.2f, max track %.2f", m.lat0 or -1, m.maxP95,
    m.maxTrack))
  T.ok((m.lat0 or 0) >= 1.5, "the car started ~2 m off its line: " .. tostring(m.lat0))
  T.ok(m.full, "the window filled past TRACK_P95_MIN")
  -- (the fake car at 10 m/s is still 0.2-0.32 m off at TRACK_HOLD_S: that
  -- tail is sampled, the slow speed class's p95 0.24 m for the window's
  -- 20 s; the 2 m start is not: 2.02 m before the fix)
  T.ok(m.maxP95 <= 0.3, "only the convergence's tail past TRACK_HOLD_S is sampled: " .. m.maxP95)
  T.ok(m.maxTrack <= 0.3, "plan.track within 0.1 m of the table's floor: " .. m.maxTrack)
end)

-- 0.4.4 P4 step 2: the bounds' planned speed (VEH.speedAtFn) is the highest
-- limit within VEH.SPEED_AT_REACH of the sample, so a node kink's own lower
-- limit (or a per-sample alternation) does not widen the bound there.
T.test("line run: the bounds' planned speed is the highest limit within SPEED_AT_REACH (no local dips)", function()
  local m = {}
  drive({{len = 600}}, "full", NO_PROBE_CAP, 1, function(g, st, plan)
    if m.done or st.t < 2 or not (st.path and st.path.n and st.path.n > 20) then return end
    m.done = true
    local VEH = CL.vown(g).debugVeh()
    local saved, path = st.prof, st.path
    local function query(vl)
      st.prof = {vLimit = vl}
      local fn = VEH.speedAtFn()
      st.prof = saved
      local out = {}
      for i = 2, path.n - 1 do out[i] = fn(path.pts[i]) end
      return out
    end
    local alt, dip = {}, {}
    local mid = math.floor(path.n / 2)
    for i = 1, path.n do alt[i], dip[i] = i % 2 == 0 and 10 or 30, i == mid and 8 or 25 end
    local a, d = query(alt), query(dip)
    m.altMin, m.dipAt = huge, d[mid]
    for i = 2, path.n - 1 do m.altMin = min(m.altMin, a[i] or -1) end
    m.reach = VEH.SPEED_AT_REACH
  end, 4)
  T.ok(m.done, "queried")
  T.eq(m.altMin, 30, "limits alternating 10 / 30 per sample: 30 everywhere")
  T.eq(m.dipAt, 25, "one sample's 8 m/s dip: its neighbours' 25")
  T.ok(m.reach and m.reach >= 10 and m.reach <= 20, "the reach")
end)

-- Codex P4 review #7 / #8: VEH.centreAtCar (the hw_missing fade). On a
-- straight: a driving path 2.5 m right of the car's centre path with known
-- line bounds of +-1.7 m from 2 m ahead: the fade is within them from 15 m
-- on (it was 2.06 m aside at 20 m); a driving path skewed 0.06 rad and
-- starting 6 m behind the car: no kink at its start (|k| 0.29 before).
T.test("line run: the hw_missing fade keeps the known bounds and has no kink at the old path's start", function()
  local m = {}
  drive({{len = 600}}, "full", NO_PROBE_CAP, 1, function(g, st, plan)
    if m.done or st.t < 3 or not (st.path and st.path.n and st.path.n > 20) then return end
    m.done = true
    local VEH = CL.vown(g).debugVeh()
    local centre = st.path
    local sCar = P.project(centre, g.car.x, g.car.y).s
    -- 7: bounds
    local bounded = {pts = {}}
    for i, p in ipairs(centre.pts) do
      local dv = p.dev or 0
      bounded.pts[i] = {s = p.s, blo = dv - 1.7, bhi = dv + 1.7, hwGiven = p.s >= sCar + 2}
    end
    st.path = P.shift(centre, function() return 2.5 end)
    local out = VEH.centreAtCar(centre, bounded)
    local plain = VEH.centreAtCar(centre)
    st.path = centre
    m.worst, m.plain20 = 0, nil
    for i, p in ipairs(out.pts) do
      local o = p.dev - (centre.pts[i].dev or 0)
      if p.s >= sCar + 15 then m.worst = max(m.worst, abs(o)) end
      if not m.plain20 and p.s >= sCar + 20 then m.plain20 = plain.pts[i].dev - (centre.pts[i].dev or 0) end
    end
    -- 8: a skewed driving path from 6 m behind the car
    local a = P.pointAt(centre, sCar - 6)
    local skew = {}
    for d = 0, 80, 2 do
      skew[#skew + 1] = {x = a.x + a.tx * d + a.ty * 0.06 * d, y = a.y + a.ty * d - a.tx * 0.06 * d, z = a.z or 0, hw = HW}
    end
    st.path = P.build(skew, {hw = HW, smoothIter = 0, smoothZIter = 0})
    local out2 = VEH.centreAtCar(centre)
    st.path = centre
    m.k = 0
    for _, p in ipairs(out2.pts) do
      if p.s >= sCar - 20 and p.s <= sCar + 40 then m.k = max(m.k, abs(p.k or 0)) end
    end
  end, 6)
  T.ok(m.done, "ran")
  print(string.format("hw_missing fade: within +-1.7 from 15 m: %.3f (unbounded at 20 m %.3f); skewed start |k| %.4f",
    m.worst, m.plain20 or -1, m.k))
  T.ok(abs(m.plain20 or 0) > 1.7, "without bounds the fade is outside them at 20 m: " .. tostring(m.plain20))
  T.ok(m.worst <= 1.7 + 1e-6, "within the known bounds from 15 m on: " .. m.worst)
  T.ok(m.k <= 0.02, "no kink at the skewed driving path's start: " .. m.k)
end)

-- Codex P4 review #10: a line state flapping every 0.5 s restarted the
-- tracking hold each time, so no sample came in and old (polluted) ones
-- never left the window. A burst holds for VEH.TRACK_HOLD_MAX_S from its
-- first change; then the tracking samples again while it flaps on.
T.test("line run: a flapping line state does not freeze the tracking window (the hold is capped per burst)", function()
  local m = {}
  local cap = 3.5
  drive({{len = 1200}}, "full", NO_PROBE_CAP, 1, function(g, st, plan)
    if not m.t0 and st.t >= 2 then
      cap = CL.vown(g).debugVeh().TRACK_HOLD_MAX_S
      for _ = 1, 400 do LN.trackSample(st.trackWin, LN.TRACK_SAMPLE_S, 2.0, 10) end
      m.t0, m.p0 = st.t, LN.trackP95(st.trackWin)
      m.head0 = st.trackWin.head
    end
    if m.t0 then
      if not m.flip or st.t - m.flip >= 0.5 then m.flip = st.t st.lineT = st.t end -- (as lineState)
      local d = st.t - m.t0
      if d < cap - 0.3 and st.trackWin.head ~= m.head0 then m.early = true end
      if not m.resumed and d > cap + 0.5 and d < cap + 1.5 and st.trackWin.head ~= m.head0 then m.resumed = d end
      if d > cap + LN.TRACK_WINDOW_S + 1 and not m.p1 then
        local big = 0
        for _, x in pairs(st.trackWin.buf) do if x >= 1.9 then big = big + 1 end end
        m.p1, m.big = LN.trackP95(st.trackWin), big
      end
    end
  end, 2 + 3.5 + LN.TRACK_WINDOW_S + 3)
  T.ok(m.p0 and m.p0 >= 1.9, "the window polluted first: " .. tostring(m.p0))
  T.ok(not m.early, "no samples in the burst's first TRACK_HOLD_MAX_S")
  T.ok(m.resumed, "sampling resumed after the cap while flapping on")
  T.eq(m.big, 0, "the polluted samples left the window")
  T.ok(m.p1 and m.p1 < 1, "p95 back to the driving's own: " .. tostring(m.p1))
end)

-- Codex P4 review #9: the p95 by speed is not monotone. A window whose
-- slow samples are poor (p95 1.4 m at <= 15 m/s) and fast ones good (0.1 m
-- overall): the bounds planned at a neighbour's 25 m/s would have widened
-- a curve's bound beyond the local 10 m/s one; with the envelope
-- (LN.trackP95Env) never. And the opposite window (good slow, poor fast):
-- a 3 m lane is not marked narrow by the higher speed (the narrow test
-- takes speedLocal / trackLocal).
local function window(slowErr, fastErr, nSlow, nSlowBig, nFast)
  local w = LN.newTrackWindow()
  for i = 1, nSlow do LN.trackSample(w, LN.TRACK_SAMPLE_S, i <= nSlowBig and slowErr or 0.1, 10) end
  for _ = 1, nFast do LN.trackSample(w, LN.TRACK_SAMPLE_S, fastErr, 25) end
  return w
end

local function samples(hw, k, lanes)
  local pts = {}
  for i = 0, 50 do
    pts[#pts + 1] = {s = 2 * i, hw = hw, hwGiven = true, k = k, lf = lanes and 1 or nil, lb = lanes and 1 or nil}
  end
  return pts
end

T.test("line bounds: a higher planned speed never widens a bound (p95 envelope) nor marks a lane narrow", function()
  local car = {halfWidth = 0.925}
  local w = window(1.4, 0.1, 20, 10, 180)
  T.ok(abs(LN.trackP95(w, 10) - 1.4) < 1e-9 and abs(LN.trackP95(w, 25) - 0.1) < 1e-9,
    "Codex's case: p95 1.4 at 10 m/s, 0.1 at 25 m/s: " .. LN.trackP95(w, 10) .. " " .. LN.trackP95(w, 25))
  T.ok(LN.trackP95Env(w, 25) >= LN.trackP95(w, 10), "the envelope at 25 m/s is not under the p95 at 10")
  local prev = 0
  for v = 0, 40, 0.5 do
    local e = LN.trackP95Env(w, v)
    T.ok(e >= prev - 1e-12 and e >= LN.trackP95(w, v) - 1e-12, "monotone and over the p95 at " .. v)
    prev = e
  end
  local function hiOf(speed, trackAt)
    local pts = samples(4, 0.02)
    local lo, hi = LN.bounds("full", car, {speedAt = function() return speed end, trackAt = trackAt})(pts)
    return hi[25] - lo[25]
  end
  local plainLocal = hiOf(10, function(v) return LN.trackP95(w, v) end)
  local plainHigh = hiOf(25, function(v) return LN.trackP95(w, v) end)
  local envHigh = hiOf(25, function(v) return LN.trackP95Env(w, v) end)
  print(string.format("curve bound width: local 10 m/s %.3f, at 25 m/s plain %.3f, envelope %.3f",
    plainLocal, plainHigh, envHigh))
  T.ok(plainHigh > plainLocal + 0.5, "the plain p95 at the higher speed would widen it")
  T.ok(envHigh <= plainLocal + 1e-9, "the envelope never widens it")
  -- a 3 m own lane, good slow tracking, poor fast tracking
  local w2 = window(0.1, 1.4, 180, 0, 40)
  local function narrowN(opts)
    local pts = samples(3, 0, true)
    LN.bounds("lane", car, opts)(pts)
    local n = 0
    for _, p in ipairs(pts) do if p.narrow or p.blocked then n = n + 1 end end
    return n
  end
  local high = {speedAt = function() return 25 end, trackAt = function(v) return LN.trackP95Env(w2, v) end}
  T.ok(narrowN(high) > 0, "the conservative allowance alone would mark it narrow")
  high.speedLocal, high.trackLocal = function() return 10 end, function(v) return LN.trackP95(w2, v) end
  T.eq(narrowN(high), 0, "the local speed's test: not narrow, not blocked")
end)

-- Codex re-review of P3c/P3d (0.4.4 P3e item 1): the same 3 m own lane
-- (1.85 m car, planned 25 m/s at p95 1.4 m, local 10 m/s at 0.1 m) with an
-- oncoming car in range (opts.oncoming): LANE_MIN_W's widening put the body
-- over the centre line (8.75 cm into the oncoming lane in Codex's solved
-- line) while the lane was not narrow, so no narrow stop. Now the narrow
-- test takes the bounds' own allowance there: the lane counts narrow
-- (lanemode's meet.narrow, the narrow stop / strip logic) and no sample not
-- marked narrow has the body over the centre. Without an oncoming car as
-- P3d (not narrow). rhd and lhd.
T.test("line bounds: an oncoming car in range: the min width never puts the body over the centre, the lane counts narrow", function()
  local LM = require("fearless/lanemode")
  local car = {halfWidth = 0.925}
  local w2 = window(0.1, 1.4, 180, 0, 40)
  for _, rhd in ipairs({true, false}) do
    local function run(onc)
      local pts = samples(3, 0, true)
      local o = {rhd = rhd, speedAt = function() return 25 end, trackAt = function(v) return LN.trackP95Env(w2, v) end,
        speedLocal = function() return 10 end, trackLocal = function(v) return LN.trackP95(w2, v) end, oncoming = onc}
      local lo, hi = LN.bounds("lane", car, o)(pts)
      local cross, nar = -huge, 0
      for i, p in ipairs(pts) do
        if p.narrow then
          nar = nar + 1
        else
          -- (the body's edge on the oncoming side past the divider at 0)
          cross = max(cross, rhd and hi[i] + car.halfWidth or car.halfWidth - lo[i])
        end
      end
      return cross, nar, pts
    end
    local c0, n0 = run(nil)
    print(string.format("rhd %s: no oncoming car: narrow %d, the body's reach over the centre %.4f", tostring(rhd), n0, c0))
    T.eq(n0, 0, "no oncoming car: not narrow (P3d)")
    local c1, n1, pts = run(true)
    print(string.format("rhd %s: oncoming car: narrow %d, the body's reach over the centre %.4f", tostring(rhd), n1, c1))
    T.ok(c1 <= 1e-9, "no sample not narrow has the body over the centre: " .. c1)
    T.ok(n1 > 0, "the lane counts narrow")
    local tracks = {[1] = {class = "oncoming", ds = 30, speed = 10, cosPsi = -1}}
    local _, _, best = LM.step(LM.new(), {tracks = tracks}, {pts = pts}, {s = 0, v = 10}, nil, 0)
    T.ok(best and best.narrow == true, "the meeting is narrow (the narrow stop's)")
    -- the meeting's stretch only (vown's VEH.oncNear): outside it as P3d
    local _, _, sp = run({sA = 40, sZ = 60})
    local inN, outN = 0, 0
    for _, p in ipairs(sp) do
      if p.narrow and p.s >= 40 and p.s <= 60 then inN = inN + 1 end
      if p.narrow and (p.s < 40 or p.s > 60) then outN = outN + 1 end
    end
    T.ok(inN == 11 and outN == 0, "narrow on the meeting's stretch only: " .. inN .. " in, " .. outN .. " out")
    -- a lane wide enough by the allowance whose own side an edge record caps
    -- (sideLimit 0.5 m): the floor's widening reached over the centre; with
    -- an oncoming car the divider caps it and the closed corridor is narrow
    local function capped(onc)
      local pts = samples(3, 0, true)
      local o = {rhd = rhd, speedAt = function() return 10 end, oncoming = onc, sideLimit = function(ps)
        local l, r = {}, {}
        for i = 1, #ps do if rhd then l[i] = 0.5 else r[i] = 0.5 end end
        return l, r
      end}
      local lo, hi = LN.bounds("lane", car, o)(pts)
      local cross, nar, blk = -huge, 0, 0
      for i, p in ipairs(pts) do
        if p.narrow then nar = nar + 1 end
        if p.blocked then blk = blk + 1 end
        cross = max(cross, rhd and hi[i] + car.halfWidth or car.halfWidth - lo[i])
      end
      return cross, nar, blk
    end
    local cc0, cn0 = capped(nil)
    local cc1, cn1, cb1 = capped(true)
    print(string.format("rhd %s: an edge-capped own side: no oncoming car: narrow %d, reach %.4f; oncoming: narrow %d, "
      .. "blocked %d, reach %.4f", tostring(rhd), cn0, cc0, cn1, cb1, cc1))
    T.ok(cn0 == 0 and cc0 > 0, "the edge-capped case reaches over the centre without an oncoming car")
    T.ok(cc1 <= 1e-9, "with one, the body stays on its side: " .. cc1)
    T.ok(cn1 > 0 and cb1 > 0, "and the closed corridor is narrow and blocked")
  end
end)

-- P3e item 3: the envelope covers every lower speed class the band still
-- reaches (Codex: 20 samples at 20 m/s, half of them 1.4 m, then 180 at
-- 24 m/s, 0.1 m: the p95 at 15 m/s 1.4 m, the envelope at 24 m/s was 0.1 m
-- and a bend's bound widened +-0.75 -> +-1.475 m), at float class
-- boundaries too, whatever order the speeds are asked in.
T.test("line bounds: the p95 envelope is never under the p95 at any lower speed (every class, float boundaries)", function()
  local car = {halfWidth = 0.925}
  local function codex()
    local w = LN.newTrackWindow()
    for i = 1, 20 do LN.trackSample(w, LN.TRACK_SAMPLE_S, i <= 10 and 1.4 or 0.1, 20) end
    for _ = 1, 180 do LN.trackSample(w, LN.TRACK_SAMPLE_S, 0.1, 24) end
    return w
  end
  local w = codex()
  T.ok(abs(LN.trackP95(w, 15) - 1.4) < 1e-9, "Codex's case: the p95 at 15 m/s 1.4: " .. LN.trackP95(w, 15))
  T.ok(LN.trackP95Env(w, 24) >= 1.4 - 1e-9, "the envelope at 24 m/s not under it: " .. LN.trackP95Env(w, 24))
  local function width(speed, trackAt)
    local pts = samples(4, 0.02)
    local lo, hi = LN.bounds("full", car, {speedAt = function() return speed end, trackAt = trackAt})(pts)
    return hi[25] - lo[25]
  end
  local wLocal = width(15, function(v) return LN.trackP95(w, v) end)
  local wHigh = width(24, function(v) return LN.trackP95Env(w, v) end)
  print(string.format("bend bound width: local 15 m/s %.3f, at 24 m/s by the envelope %.3f", wLocal, wHigh))
  T.ok(wHigh <= wLocal + 1e-9, "a higher planned speed never widens the bend's bound")
  -- a grid with the class boundaries (integers, +-1 ulp-ish, tiny) asked
  -- in both orders on fresh windows: monotone and over every lower p95
  local vs = {1e-17, 1e-12}
  for n = 0, 40 do
    vs[#vs + 1] = n
    vs[#vs + 1] = n + 1e-12
    vs[#vs + 1] = n - 1e-12
    vs[#vs + 1] = n + 0.5
  end
  table.sort(vs)
  local function mixed()
    local x = LN.newTrackWindow()
    for i = 1, 200 do
      local sp = (i * 7) % 31 + (i % 3) * 1e-12
      LN.trackSample(x, LN.TRACK_SAMPLE_S, (sp % 6 < 1) and 1.2 or 0.05 + 0.001 * (i % 9), sp)
    end
    return x
  end
  for _, mk in ipairs({codex, mixed}) do
    for _, order in ipairs({1, -1}) do
      local x = mk()
      local env = {}
      local a, b = 1, #vs
      if order < 0 then a, b = #vs, 1 end
      for j = a, b, order do env[j] = LN.trackP95Env(x, vs[j]) end
      local bad, prev = nil, -huge
      for j = 1, #vs do
        if env[j] < prev - 1e-12 then bad = bad or ("not monotone at " .. vs[j]) end
        prev = max(prev, env[j])
        for u = 1, j do
          if env[j] < LN.trackP95(x, vs[u]) - 1e-12 then
            bad = bad or string.format("envelope %.3f at %.17g under the p95 %.3f at %.17g", env[j], vs[j],
              LN.trackP95(x, vs[u]), vs[u])
          end
        end
      end
      T.ok(bad == nil, "envelope ok (order " .. order .. "): " .. tostring(bad))
    end
  end
end)

-- P3e item 2: a line jump past a flip burst's cap (Codex: mode and jump
-- stamps alternating every 0.5 s, a 3 m line shift at 3.51 s: jumpCheck
-- logged it but the burst's cap let 14 samples in over the next 1.5 s, the
-- p95 0.10 -> 1.34 m). A logged jump holds the tracking for its whole
-- TRACK_HOLD_S whatever the burst says; sampling resumes after it.
T.test("line run: a line jump holds the tracking for its full TRACK_HOLD_S past a flip burst's cap", function()
  local m = {}
  drive({{len = 1200}}, "full", NO_PROBE_CAP, 1, function(g, st, plan)
    if not m.t0 and st.t >= 2 then
      local VEH = CL.vown(g).debugVeh()
      m.cap, m.hold, m.t0 = VEH.TRACK_HOLD_MAX_S, VEH.TRACK_HOLD_S, st.t
    end
    if not m.t0 then return end
    if not m.jT then
      if not m.flip or st.t - m.flip >= 0.5 then
        m.flip, m.k = st.t, (m.k or 0) + 1
        if m.k % 2 == 0 then st.jumpT = st.t else st.lineT = st.t end -- (as jumpCheck / lineState)
      end
      if st.t - m.t0 >= m.cap + 0.01 then
        st.jumpT, m.jT, m.head = st.t, st.t, st.trackWin.head
      end
      return
    end
    local e = st.t - m.jT
    if e < m.hold - 0.05 and st.trackWin.head ~= m.head then m.leak = true end
    if e > m.hold + 1 and m.after == nil then m.after = st.trackWin.head ~= m.head end
  end, 2 + 3.5 + 2 + 2)
  T.ok(m.jT ~= nil, "the jump past the burst's cap was set")
  T.ok(not m.leak, "no samples in the jump's hold")
  T.ok(m.after == true, "sampling resumes after it")
end)

-- Codex review B of 0.4.4 (P1k item 5): a sample already narrow bypassed
-- the oncoming car's divider cap (its LANE_NARROW_CROSS reached 0.3 m over
-- the centre beside a moving oncoming car without a plan): its line moved
-- off the divider now as far as its room allows, the narrow test's own
-- decision (narrow, blocked) unchanged. A stopped car facing us
-- (opts.oncStopped) only caps the line too: the P3e 3 m lane's minimum
-- corridor, centred over the divider, moved to the own side, no sample made
-- narrow or blocked by it. rhd and lhd.
T.test("line bounds: an oncoming car moves a narrow sample's line off the divider too; a stopped one facing us "
  .. "the same, neither makes a sample narrow or blocked (P1k item 5)", function()
  local car = {halfWidth = 0.925}
  for _, rhd in ipairs({true, false}) do
    local function reach(lo, hi, i) return rhd and hi[i] + car.halfWidth or car.halfWidth - lo[i] end
    -- a 4.4 m (5 m) road with a lane each way: every sample narrow
    local function narrowRun(onc, hug, hw)
      local pts = samples(hw or 2.2, 0, true)
      local lo, hi = LN.bounds("lane", car, {rhd = rhd, speedAt = function() return 10 end, oncoming = onc,
        narrowHug = hug})(pts)
      local cross, nar, blk = -huge, 0, 0
      for i, p in ipairs(pts) do
        if p.narrow then nar = nar + 1 end
        if p.blocked then blk = blk + 1 end
        cross = max(cross, reach(lo, hi, i))
      end
      return cross, nar, blk
    end
    local c0, n0, b0 = narrowRun(nil)
    local c1, n1, b1 = narrowRun(true)
    local c2, n2, b2 = narrowRun(true, true)
    local c3, n3, b3 = narrowRun(true, false, 2.5)
    local _, _, b4 = narrowRun(nil, false, 2.5)
    print(string.format("rhd %s: narrow road: no oncoming car: narrow %d, reach %.4f; oncoming: narrow %d, blocked %d, "
      .. "reach %.4f; hug: narrow %d, reach %.4f; 5 m: narrow %d, blocked %d, reach %.4f", tostring(rhd), n0, c0, n1, b1,
      c1, n2, c2, n3, b3, c3))
    T.ok(n0 == 51 and c0 > 0.1, "without an oncoming car the narrow road's line reaches over the centre: " .. c0)
    -- (4.4 m: the room's own limit leaves the minimum corridor's inner edge 5 cm over)
    T.ok(n1 == 51 and c1 <= c0 - 0.2, "with one, the narrow samples' line moved off the centre to the room: " .. c1)
    T.ok(b1 == b0, "and none made blocked by it: " .. b1 .. " / " .. b0)
    T.ok(n2 == 51 and c2 <= c0 - 0.2 and b2 == b0, "as with the narrow hug: " .. c2)
    T.ok(n3 == 51 and c3 <= 1e-9 and b3 == b4, "a 5 m road: no narrow sample has the body over the centre: " .. c3)
    -- the P3e 3 m lane (25 m/s planned at p95 1.4 m, local 10 m/s): a stopped car facing us
    local w2 = window(0.1, 1.4, 180, 0, 40)
    local function laneRun(onc, stp)
      local pts = samples(3, 0, true)
      local lo, hi = LN.bounds("lane", car, {rhd = rhd, speedAt = function() return 25 end,
        trackAt = function(v) return LN.trackP95Env(w2, v) end, speedLocal = function() return 10 end,
        trackLocal = function(v) return LN.trackP95(w2, v) end, oncoming = onc, oncStopped = stp})(pts)
      local cross, nar, blk = -huge, 0, 0
      for i, p in ipairs(pts) do
        if p.narrow then nar = nar + 1 end
        if p.blocked then blk = blk + 1 end
        if p.s >= 20 and p.s <= 60 then cross = max(cross, reach(lo, hi, i)) end
      end
      return cross, nar, blk
    end
    local s0, sn0, sb0 = laneRun(nil, nil)
    local s1, sn1, sb1 = laneRun(nil, {sA = 20, sZ = 60})
    print(string.format("rhd %s: 3 m lane: no car: narrow %d, blocked %d, reach %.4f; a stopped car facing us: narrow %d, "
      .. "blocked %d, reach %.4f", tostring(rhd), sn0, sb0, s0, sn1, sb1, s1))
    T.ok(s0 > 0.05, "without it the minimum corridor has the body over the centre: " .. s0)
    T.ok(s1 <= 1e-9, "beside a stopped car facing us the body stays on its side: " .. s1)
    T.ok(sn1 == sn0 and sb1 == sb0, "and no sample made narrow or blocked by it")
  end
end)

-- Codex review m2 of 0.4.7: the kept samples' time span apart from the
-- skipped slots (LN.trackSpan): a full window of samples, then a 30 s hold
-- skipped: the slot ring counts 200 skipped, the 200 kept samples are 30 to
-- 50 s old.
T.test("line track: trackSpan gives the kept samples' time span, a long skip included", function()
  local w = LN.newTrackWindow()
  T.eq(LN.trackSpan(w), 0, "empty: 0")
  for _ = 1, 100 do LN.trackSample(w, 0.1, 0.2, 10) end
  T.ok(math.abs(LN.trackSpan(w) - 9.9) < 0.15, string.format("half full: %.2f s", LN.trackSpan(w)))
  for _ = 1, 100 do LN.trackSample(w, 0.1, 0.2, 10) end
  for _ = 1, 300 do LN.trackSkip(w, 0.1, "guard") end
  local cap = math.floor(LN.TRACK_WINDOW_S / LN.TRACK_SAMPLE_S + 0.5)
  T.eq(w.n, cap, "the kept samples")
  T.eq(w.skip.guard, cap, "the slot ring: all skipped")
  local span = LN.trackSpan(w)
  T.ok(math.abs(span - (19.9 + 30)) < 0.15, string.format("the kept samples span %.2f s", span))
end)
