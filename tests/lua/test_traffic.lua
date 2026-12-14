-- fearless/traffic (docs/v0.4-traffic-plan.md 3.2, 3.3, 10.1, 10.7, 10.10):
-- tracking, the continuity projection, classification, prediction and the
-- swept conflict check, pure; then fearless_vtraffic in the fake world with
-- three scripted cars (tests/lua/fake_traffic.lua). Observation only.
local T = require("testlib")
local E = require("env")
local FT = require("fake_traffic")

local env = E.newEnv({})
local TR = env.require("fearless/traffic")

local H = require("ge_drive")
local vown, geState, newGame, step, stepUntil, startOwn, events =
  H.vown, H.geState, H.newGame, H.step, H.stepUntil, H.startOwn, H.events

local sqrt, cos, sin, atan2, pi = math.sqrt, math.cos, math.sin, math.atan2, math.pi

local function near(a, b, tol, msg)
  T.ok(type(a) == "number" and math.abs(a - b) <= tol, string.format("%s: %s vs %.4f", msg, tostring(a), b))
end

-- A straight centre north along x = 0 (y from -100 to 400, 5 m apart), hw 3.5, one lane each way.
local function straight()
  local pts = {}
  for y = -100, 400, 5 do pts[#pts + 1] = {x = 0, y = y, z = 0, hw = 3.5, lf = 1, lb = 1} end
  return pts
end

-- One car of track()'s list: place, velocity, heading (the velocity's unless given).
local function car(id, x, y, vx, vy, o)
  o = o or {}
  local hx, hy = o.hx, o.hy
  if not hx then
    local v = sqrt(vx * vx + vy * vy)
    if v > 0 then hx, hy = vx / v, vy / v else hx, hy = 0, 1 end
  end
  return {id = id, pos = {x = x, y = y, z = o.z or 0}, vel = {x = vx, y = vy, z = 0}, dir = {x = hx, y = hy, z = 0},
    up = {x = 0, y = 0, z = 1}, len = o.len or 4.5, wid = o.wid or 1.9, parked = o.parked, damage = 0}
end

local EGO = {x = 1.75, y = 0, z = 0, halfLen = 2.25}

local function run(T0, list, now, centre, ego, rhd)
  TR.track(T0, list, now)
  TR.project(T0, centre, ego or EGO, rhd)
  TR.classify(T0)
  return T0
end

-- Classification -------------------------------------------------------------------------------

-- 0.4.19: a car behind the own car and slightly off the road, drifting towards it, was "crossing"
-- (the not-on-road branch came before the behind test): noise events with a negative sIn.
T.test("traffic: an off-road car behind is behind; an off-road crossing car ahead is still crossing", function()
  local C = straight()
  local S = TR.new({})
  run(S, {
    car("behindOff", 8, -30, -2, 10), -- 8 m off the centre (hw 3.5, margin 3), moving in, 30 m behind
    car("behindOffStill", 12, -30, 0, 0),
    car("aheadOff", 8, 80, -2, 10),
    car("crossAhead", -30, 80, 15, 0),
  }, 0, C)
  T.eq(S.tracks.behindOff.onRoad, false, "behindOff: off the road, onRoad assigned")
  T.eq(S.tracks.behindOff.class, "behind", "off-road car behind (moving in)")
  T.eq(S.tracks.behindOffStill.class, "behind", "off-road car behind, standing")
  T.eq(S.tracks.aheadOff.onRoad, false, "aheadOff: off the road")
  T.eq(S.tracks.crossAhead.class, "crossing", "off-road crossing car ahead")
  T.eq(S.tracks.crossAhead.onRoad, false, "crossAhead: onRoad assigned")
  local a = S.tracks.aheadOff.class
  T.ok(a == "crossing" or a == "off", "off-road car ahead is never behind: " .. tostring(a))
end)

T.test("traffic: lead, oncoming, crossing, parked, stopped, behind and off on a straight", function()
  local C = straight()
  local S = TR.new({})
  local function list()
    return {
      car("lead", 1.75, 50, 0, 15),
      car("oncoming", -1.75, 100, 0, -15),
      car("crossing", -30, 80, 15, 0),
      car("parked", 3.0, 150, 0, 0, {parked = true}),
      car("stopped", 1.75, 200, 0, 0),
      car("behind", 1.75, -30, 0, 10),
      car("off", 50, 100, 0, 10),
      car("player", 1.75, 120, 0, 10), -- mapmgr says active = true: no field here, tracked all the same
    }
  end
  run(S, list(), 0, C)
  local want = {lead = "lead", oncoming = "oncoming", crossing = "crossing", parked = "parked",
    stopped = "stopped", behind = "behind", off = "off", player = "lead"}
  for id, class in pairs(want) do
    T.ok(S.tracks[id], "tracked: " .. id)
    T.eq(S.tracks[id] and S.tracks[id].class, class, "class of " .. id)
  end
  T.eq(S.stats.tracked, 8, "stats: tracked")
  T.eq(S.stats.classes.lead, 2, "stats: two leads")
  near(S.tracks.lead.d, 1.75, 1e-6, "lead d (right-positive)")
  near(S.tracks.lead.ds, 50, 1e-6, "lead ds from the ego")
  near(S.tracks.oncoming.d, -1.75, 1e-6, "oncoming d")
end)

-- (0.4.8 fix B, F4) The 29.11. respawns (26192 at 396.07, 25747 at 23:14:36, 26306 / 26281 at 23:20:22): a
-- pooled car's first samples read v 0, then 13-16 m/s. A respawned track's (gen > 1) slow samples are "speed unknown" (tr.vUnk)
-- until VUNK_S after its first fix: no "stopped" class, no stillFor / slowFor; a really standing car is stopped by
-- its sample VUNK_S later.
T.test("traffic: a respawn's first sample v 0 is speed unknown, not stopped; a standing car stops 0.5 s later",
  function()
  local C = straight()
  local S = TR.new({})
  -- (the pool's cars seen before, far behind: their respawn ahead is a jump, a new generation)
  run(S, {car("resp", 1.75, -90, 0, 15), car("onc", -1.75, -80, 0, -15), car("still", 1.75, -70, 0, 15)}, -0.2, C)
  run(S, {car("fresh", 1.75, 120, 0, 0, {hx = 0, hy = 1})}, -0.1, C)
  T.eq(S.tracks.fresh.vUnk, nil, "a first-seen car (gen 1): its v 0 is trusted")
  T.eq(S.tracks.fresh.class, "stopped", "gen 1: stopped at once, as before")
  local function list(t)
    return {car("resp", 1.75, 200, 0, t >= 0.1 and 13.5 or 0, {hx = 0, hy = 1}),
      car("onc", -1.75, 220, 0, t >= 0.1 and -13.5 or 0, {hx = 0, hy = -1}),
      car("still", 1.75, 150, 0, 0, {hx = 0, hy = 1})}
  end
  run(S, list(0), 0, C)
  T.eq(S.tracks.resp.gen, 2, "respawned: a new generation")
  T.eq(S.tracks.resp.vUnk, true, "the first sample v 0: speed unknown")
  T.eq(S.tracks.resp.class, "lead", "not stopped on its first sample")
  T.eq(S.tracks.still.class, "lead", "a standing car's first sample: not stopped yet")
  T.eq(S.tracks.onc.class, "oncoming", "a v 0 sample facing us: oncoming, not stopped")
  run(S, list(0.1), 0.1, C)
  T.eq(S.tracks.resp.vUnk, nil, "13.5 m/s on its second sample: known")
  T.eq(S.tracks.resp.class, "lead", "moving lead")
  T.eq(S.tracks.resp.stillFor, 0, "no stillness")
  T.eq(S.tracks.resp.slowFor, 0, "no slowFor")
  T.eq(S.tracks.onc.slowFor, 0, "the oncoming one: no slowFor")
  T.eq(S.tracks.still.vUnk, true, "still unknown at 0.1 s")
  T.eq(S.tracks.still.slowFor, 0, "no slowFor while unknown")
  run(S, list(0.3), 0.3, C)
  run(S, list(0.6), 0.6, C)
  run(S, list(TR.VUNK_S), TR.VUNK_S, C)
  T.eq(S.tracks.still.vUnk, nil, "its sample VUNK_S after the first: known")
  T.eq(S.tracks.still.class, "stopped", "a really standing car: stopped")
  run(S, list(TR.VUNK_S + 0.1), TR.VUNK_S + 0.1, C)
  T.ok(S.tracks.still.stillFor > 0 and S.tracks.still.slowFor > 0, "standing grows from then")
end)

-- (q126) The PC logs of 7.12.: a car respawned ~200 m ahead reads its old velocity (from behind us, the other way), then
-- 0 rising to 9 m/s over 0.7 s, then its driving speed. It counts as driving along its heading all that time.
T.test("traffic: a far respawn with a stale velocity and then 0 drives along its heading until its speed is set", function()
  local C = straight()
  local S = TR.new({})
  local up = {hx = 0, hy = 1}
  run(S, {car("a", 1.75, -190, 0, -25, {hx = 0, hy = -1}), car("b", 1.75, -190, 0, 14, up)}, -0.1, C)
  for _, q in ipairs({{0, -25, 14}, {0.1, 0, 0}, {0.3, 1, 0}, {0.5, 5, 5}, {0.7, 9, 9}}) do
    run(S, {car("a", 1.75, 200, 0, q[2], up), car("b", 1.75, 240, 0, q[3], up)}, q[1], C)
    T.eq(S.tracks.a.class, "lead", "a lead, never oncoming or stopped, at " .. q[1])
    T.near(S.tracks.a.vy, TR.SPAWN_V, 1e-6, "driving along its heading at " .. q[1])
    T.ok(S.tracks.b.vy >= 14 - 1e-6, "the aligned old velocity, then the guess, at " .. q[1])
    T.eq(S.tracks.a.accel, 0, "no braking read from it")
  end
  run(S, {car("a", 1.75, 206, 0, 26, up), car("b", 1.75, 245, 0, 0, up)}, 0.8, C)
  T.eq(S.tracks.a.vUnk, nil, "its speed set: known")
  T.near(S.tracks.a.vy, 26, 1e-6, "the measured speed")
  run(S, {car("b", 1.75, 245, 0, 0, up)}, TR.VUNK_S, C)
  T.eq(S.tracks.b.speed, 0, "one that stands is standing after VUNK_S")
end)

-- (0.4.8 fix D, M4) Codex: a retained track with no new sample stayed vUnk past VUNK_S. The clock ends it.
T.test("traffic: vUnk ends VUNK_S after the first fix also without a new sample", function()
  local C = straight()
  local S = TR.new({})
  run(S, {car("resp", 1.75, -90, 0, 15)}, -0.2, C)
  run(S, {car("resp", 1.75, 150, 0, 0, {hx = 0, hy = 1})}, 0, C)
  T.eq(S.tracks.resp.vUnk, true, "the respawn's first sample: speed unknown")
  run(S, {}, 0.3, C)
  T.eq(S.tracks.resp.vUnk, true, "0.3 s, no sample: still unknown")
  run(S, {}, TR.VUNK_S, C)
  T.ok(S.tracks.resp ~= nil, "retained")
  T.eq(S.tracks.resp.vUnk, nil, "VUNK_S without a sample: known (its v 0)")
  T.eq(S.tracks.resp.class, "stopped", "a standing car: stopped")
end)

T.test("traffic: standing 5 s at the edge is parked without isParked, nearer the centre stopped", function()
  local C = straight()
  local S = TR.new({})
  for k = 0, 52 do
    run(S, {car("edge", 3.0, 100, 0, 0), car("middle", 0.5, 120, 0, 0), car("lane", 1.75, 130, 0, 0)}, k * 0.1, C)
    if k == 45 then
      T.eq(S.tracks.edge.class, "stopped", "4.5 s at the edge: still stopped")
    end
  end
  T.ok(S.tracks.edge.stillFor >= 5, "stillFor " .. S.tracks.edge.stillFor)
  T.eq(S.tracks.edge.class, "parked", "5 s at the edge: parked")
  T.eq(S.tracks.middle.class, "stopped", "5 s near the centre: stopped")
  T.eq(S.tracks.lane.class, "stopped", "5 s in its lane centre (a queue at a red light): stopped")
  -- isParked while rolling at 2 m/s does not count
  run(S, {car("rolling", 3.0, 140, 0, 2, {parked = true})}, 5.3, C)
  T.eq(S.tracks.rolling.class, "lead", "isParked at 2 m/s is not parked")
end)

-- 0.4.3 5e case E (Earth log 20261127_211632 ge 538.02, 565.99): GE's velocity on a respawn frame is the
-- teleport over the frame (vl 26471, 19161 m/s); beyond V_MAX it is not taken.
T.test("traffic: a velocity beyond V_MAX -> velBad (unknown on a new track, the previous one on a known track)",
  function()
  local C = straight()
  local S = TR.new({})
  run(S, {car("a", 1.75, 50, 0, 26471)}, 0, C)
  T.eq(S.tracks.a.velBad, true, "the respawn frame's velocity rejected: velBad")
  T.eq(S.tracks.a.speed, 0, "unknown: 0 (the users read velBad)")
  run(S, {car("a", 1.75, 50, 0, 26471)}, 0.1, C)
  T.eq(S.tracks.a.stillFor, 0, "an unknown speed grows no stillness")
  run(S, {car("a", 1.75, 51, 0, 12)}, 0.2, C)
  T.eq(S.tracks.a.velBad, nil, "the next valid sample clears it")
  T.ok(math.abs(S.tracks.a.speed - 12) < 1e-9, "its velocity now: " .. S.tracks.a.speed)
  run(S, {car("a", 1.75, 52.2, 0, 19161)}, 0.3, C)
  T.eq(S.tracks.a.gen, 1, "no jump: the same track")
  T.eq(S.tracks.a.velBad, true, "rejected again: velBad")
  T.ok(math.abs(S.tracks.a.vy - 12) < 1e-9, "beyond V_MAX: the previous valid velocity kept: " .. S.tracks.a.vy)
  run(S, {car("a", 1.75, 53.4, 0, 99)}, 0.4, C)
  T.ok(math.abs(S.tracks.a.speed - 99) < 1e-9, "a fast car under V_MAX is taken")
  T.eq(S.tracks.a.velBad, nil, "valid: cleared")
  -- a first observation with a plausible velocity is trusted at once
  run(S, {car("b", 1.75, 80, 0, 15)}, 0.4, C)
  T.eq(S.tracks.b.velBad, nil, "a plausible first sample: no velBad")
  T.ok(math.abs(S.tracks.b.speed - 15) < 1e-9, "its velocity taken at once")
end)

T.test("traffic: lost after 1 s, a respawn jump starts a new track, no dimensions give 4.5 x 1.9", function()
  local C = straight()
  local S = TR.new({})
  run(S, {car("a", 1.75, 50, 0, 10)}, 0, C)
  T.eq(S.tracks.a.gen, 1, "first track")
  run(S, {}, 0.9, C)
  T.ok(S.tracks.a, "0.9 s unseen: kept")
  run(S, {}, 1.1, C)
  T.eq(S.tracks.a, nil, "1.1 s unseen: dropped")
  run(S, {car("a", 1.75, 61, 0, 10)}, 1.2, C)
  T.eq(S.tracks.a.gen, 2, "seen again: a new track")
  -- respawn: 51 -> 400 in 0.1 s at 10 m/s
  run(S, {car("b", 1.75, 51, 0, 10)}, 2.0, C)
  run(S, {car("b", 1.75, 52, 0, 10)}, 2.1, C)
  T.eq(S.tracks.b.gen, 1, "a normal step keeps the track")
  run(S, {car("b", 1.75, 400, 0, 10)}, 2.2, C)
  T.eq(S.tracks.b.gen, 2, "the jump is a respawn: gen 2")
  T.eq(S.tracks.b.stillFor, 0, "a fresh track's state")
  local e = car("c", 1.75, 70, 0, 10)
  e.len, e.wid = nil, nil
  run(S, {e}, 2.3, C)
  T.eq(S.tracks.c.len, 4.5, "default length")
  T.eq(S.tracks.c.wid, 1.9, "default width")
  e = car("d", 1.75, 80, 0, 10)
  e.len, e.wid = -1, 0 / 0
  run(S, {e}, 2.4, C)
  T.eq(S.tracks.d.len, 4.5, "a bad length: default")
  T.eq(S.tracks.d.wid, 1.9, "a NaN width: default")
end)

-- Prediction -----------------------------------------------------------------------------------

-- A left bend R 60 around (-60, 0) from (0, 0) north: d = |p - C| - R.
local R, CX = 60, -60
local function arc()
  local pts = {}
  for k = 0, 36 do
    local th = k * 5 / R
    pts[#pts + 1] = {x = CX + R * cos(th), y = R * sin(th), z = 0, hw = 3.5, lf = 1, lb = 1}
  end
  return pts
end
local function onArc(s, d)
  local th = s / R
  return CX + (R + d) * cos(th), (R + d) * sin(th), th + pi / 2
end
local function radial(x, y) return sqrt((x - CX) ^ 2 + y * y) - R end

T.test("traffic: an oncoming car in its lane through a bend stays out of our lane 0-4 s", function()
  local C = arc()
  local S = TR.new({})
  local ox, oy, oyaw = onArc(120, -1.75)
  local ex, ey = onArc(60, 1.75)
  local v = 15
  run(S, {car("o", ox, oy, -v * cos(oyaw), -v * sin(oyaw))}, 0, C, {x = ex, y = ey, z = 0, halfLen = 2.25})
  local tr = S.tracks.o
  T.eq(tr.class, "oncoming", "classified oncoming")
  near(tr.d, -1.75, 0.1, "its d")
  for t = 0, 4, 0.5 do
    local p = TR.predict(S, tr, t)
    near(radial(p.x, p.y), -1.75, 0.15, "the prediction keeps its lane at t " .. t)
  end
  -- our car along our lane at 15 m/s: no conflict
  local function egoAt(t)
    local x, y, yaw = onArc(60 + v * t, 1.75)
    return {x = x, y = y, z = 0, yaw = yaw, hl = 2.25, hw = 0.95}
  end
  local function otherAt(t) return TR.predict(S, tr, t) end
  T.eq(TR.sweep(egoAt, otherAt, 0, 4), nil, "they pass each other")
  -- our car standing in our lane where a straight prediction would cut the bend
  local cut = sqrt((R + 1.75) ^ 2 - (R - 1.75) ^ 2)
  local th = 2 - math.atan(cut / (R - 1.75))
  local sx, sy, syaw = onArc(th * R, 1.75)
  local function still() return {x = sx, y = sy, z = 0, yaw = syaw, hl = 2.25, hw = 0.95} end
  T.eq(TR.sweep(still, otherAt, 0, 4), nil, "along the road: no conflict with our lane")
  tr.class = "crossing" -- the same car predicted straight in the world
  local tc = TR.sweep(still, otherAt, 0, 4)
  T.ok(tc and tc > 0.8 and tc < 1.8, "a straight prediction cuts our lane: " .. tostring(tc))
end)

T.test("traffic: a crossing car is predicted straight, its turn capped at 0.5 rad/s for 3 s", function()
  local C = straight()
  local S = TR.new({})
  run(S, {car("x", -20, 50, 10, 0)}, 0, C)
  local tr = S.tracks.x
  T.eq(tr.class, "crossing", "classified crossing")
  local p = TR.predict(S, tr, 2)
  near(p.x, 0, 1e-6, "x at 2 s")
  near(p.y, 50, 1e-6, "y at 2 s")
  near(p.hl, 2.25 + TR.UNC_LON * 10 * 2, 1e-9, "the length grows with the uncertainty")
  near(p.hw, 0.95 + TR.UNC_LAT0 + TR.UNC_LAT_RATE * 2, 1e-9, "the width grows")
  -- turning 2 rad/s seen: capped
  local S2 = TR.new({})
  run(S2, {car("w", -60, 50, 10, 0)}, 0, C)
  run(S2, {car("w", -59, 50, 10 * cos(0.2), 10 * sin(0.2))}, 0.1, C)
  local w = S2.tracks.w
  near(w.omega, TR.OMEGA_MAX, 1e-9, "omega capped")
  local q = TR.predict(S2, w, 5)
  near(q.yaw, w.byaw + TR.OMEGA_MAX * TR.OMEGA_T, 1e-9, "turning for 3 s only")
end)

-- Continuity -----------------------------------------------------------------------------------

-- A hairpin: branch A north along x = 0 (y 0..100), a half circle r 4.5, branch B south along x = -9.
local function hairpin(from)
  local pts = {}
  for y = from or 0, 100, 5 do pts[#pts + 1] = {x = 0, y = y, z = 0, hw = 3.5} end
  for k = 1, 5 do
    local a = k * pi / 6
    pts[#pts + 1] = {x = -4.5 + 4.5 * cos(a), y = 100 + 4.5 * sin(a), z = 0, hw = 3.5}
  end
  for y = 100, 0, -5 do pts[#pts + 1] = {x = -9, y = y, z = 0, hw = 3.5} end
  return pts
end

T.test("traffic: the continuity projection keeps a car on its branch of a hairpin", function()
  local C = hairpin()
  local S = TR.new({})
  local ego = {x = 0, y = 0, z = 0, halfLen = 2.25}
  run(S, {car("h", 0, 50, 0, 10)}, 0, C, ego)
  near(S.tracks.h.s, 50, 1e-6, "on branch A")
  near(S.tracks.h.d, 0, 1e-6, "on the centre")
  run(S, {car("h", -4.8, 51, 0, 10)}, 0.1, C, ego)
  near(S.tracks.h.s, 51, 1e-6, "drifted towards B: still on A")
  near(S.tracks.h.d, -4.8, 1e-6, "d on A")
  run(S, {car("fresh", -4.8, 51, 0, 10)}, 0.1, C, ego)
  T.ok(S.tracks.fresh.s > 110, "a fresh car at the same place goes to the nearer branch B: s "
    .. S.tracks.fresh.s)
  near(S.tracks.fresh.d, -4.2, 1e-6, "d on B (heading south: east is left)")
  -- a new window that starts later: the old foot point leads back to A
  local C2 = hairpin(20)
  run(S, {car("h", -4.8, 52, 0, 10)}, 0.2, C2, ego)
  near(S.tracks.h.s, 32, 1e-6, "new window: still on A")
  near(S.tracks.h.d, -4.8, 1e-6, "new window: d on A")
end)

-- Sweep ----------------------------------------------------------------------------------------

local function box(x, y, z, yaw) return {x = x, y = y, z = z or 0, yaw = yaw, hl = 2.25, hw = 0.95} end

T.test("sweep: a fast crossing car between two fixed 0.5 s samples is found", function()
  local function ego() return box(0, 0, 0, pi / 2) end
  local function other(t) return box(-30 + 40 * t, 0, 0, 0) end
  for _, t in ipairs({0, 0.5, 1.0}) do
    T.eq(TR.overlap(ego(t), other(t), 0), false, "no overlap at the fixed sample " .. t)
  end
  local tc = TR.sweep(ego, other, 0, 2)
  near(tc, (30 - 2.25 - 0.95) / 40, 0.005, "the first contact")
  T.eq(TR.sweep(ego, function(t) return box(-30 + 40 * t, 0, 5, 0) end, 0, 2), nil, "a bridge 5 m up: none")
  local tz = TR.sweep(ego, function(t) return box(-30 + 40 * t, 0, 2, 0) end, 0, 2)
  T.ok(tz ~= nil, "2 m up is the same level")
end)

T.test("sweep: passing side by side 0.6 m apart is no conflict, -0.1 m is", function()
  local function ego(t) return box(0, 20 * t, 0, pi / 2) end
  local gap = 0.6
  local function other(t) return box(0.95 + 0.95 + gap, -20 + 30 * t, 0, pi / 2) end
  T.eq(TR.sweep(ego, other, 0, 4), nil, "0.6 m: no conflict")
  gap = -0.1
  local tc = TR.sweep(ego, other, 0, 4)
  near(tc, (20 - 4.5) / 10, 0.005, "-0.1 m: rear meets front")
  gap = 0.6
  T.ok(TR.sweep(ego, other, 0, 4, {pad = 0.7}) ~= nil, "a 0.7 m tracking allowance closes the 0.6 m gap")
end)

-- Review finding 1 (0.4.0 10.7): a corner touch of ~2.5 ms between two samples, with and
-- without the vRel jump (which shifts the samples): the step's widened check finds it.
T.test("sweep: a brief corner touch between two samples is found, with and without the vRel jump", function()
  local function ego(t) return {x = 20 * t, y = 0, z = 0, yaw = 0, hl = 2.3, hw = 0.95} end
  -- the bodies alone touch at 0.3375 .. 0.3400 s (its rear corner leaves our front corner)
  local function body(t) return {x = 10, y = 1.5 + 5 * t, z = 0, yaw = pi / 2, hl = 2.25, hw = 0.95} end
  local tc = TR.sweep(ego, body, 0, 4)
  T.ok(tc and tc >= 0.3374 and tc <= 0.3401, "bodies, no jump: " .. tostring(tc))
  tc = TR.sweep(ego, body, 0, 4, {vRel = 38.8})
  T.ok(tc and tc >= 0.3374 and tc <= 0.3401, "bodies, vRel 38.8: " .. tostring(tc))
  -- with the guard's uncertainty (lat0 0.2, the usual growth) the touch starts at ~0.325 s
  local function unc(t)
    return {x = 10, y = 1.5 + 5 * t, z = 0, yaw = pi / 2, hl = 2.25 + TR.UNC_LON * 5 * t,
      hw = 0.95 + 0.2 + TR.UNC_LAT_RATE * t}
  end
  near(TR.sweep(ego, unc, 0, 4), 0.325, 0.003, "uncertain, no jump")
  near(TR.sweep(ego, unc, 0, 4, {vRel = 38.8}), 0.325, 0.003, "uncertain, vRel 38.8")
  -- a near miss stays a miss: 10 cm farther out (its corner ~8 cm off ours) never touches; the
  -- widening only counts a touch within ~2 cm (SWEEP_DT_MIN at ~20 m/s)
  local function miss(t) return {x = 10, y = 1.6 + 5 * t, z = 0, yaw = pi / 2, hl = 2.25, hw = 0.95} end
  T.eq(TR.sweep(ego, miss, 0, 4), nil, "10 cm off: no jump")
  T.eq(TR.sweep(ego, miss, 0, 4, {vRel = 38.8}), nil, "10 cm off: vRel")
end)

-- fearless_vtraffic in the fake world ----------------------------------------------------------

T.test("vtraffic: lead, oncoming and parked cars classified in a run, traffic logged at start and every 5 s", function()
  local game = newGame()
  local north = {{0, 0, 0}, {0, 1000, 0}}
  local F = FT.install(game, {
    {id = 201, path = north, s0 = 60, speed = 30, offset = 1.75, len = 4.6, wid = 1.9},
    {id = 202, path = {{0, 350, 0}, {0, -400, 0}}, speed = 15, offset = 1.75, len = 4.5, wid = 1.8},
    {id = 203, path = north, s0 = 200, speed = 0, offset = 3.0, parked = true, len = 4.5, wid = 1.9},
  })
  local ev0 = #game.events + 1
  startOwn(game)
  local t0 = game.t
  T.ok(stepUntil(game, function(g) return g.t >= t0 + 6.5 end, 3000), "6.5 s of driving")
  T.eq(geState(game), "driving", "the run drives")
  T.ok(F.calls > 30, "getObjects polled: " .. F.calls)
  local tr = vown(game).debugState().traffic
  T.ok(tr and tr.tracks, "st.traffic is there")
  local cls = {}
  for id, k in pairs(tr.tracks) do cls[id] = k.class end
  T.eq(cls[201], "lead", "the car ahead")
  T.eq(cls[202], "oncoming", "the oncoming car")
  T.eq(cls[203], "parked", "the parked car")
  T.eq(tr.tracks[101], nil, "the own car is not tracked")
  T.eq(tr.tracks[201].len, 4.6, "length from getObjectInitialLength + 0.3")
  T.eq(tr.tracks[202].wid, 1.8, "width from getObjectInitialWidth")
  local car, ge = {}, {}
  for _, e in ipairs(events(game, "traffic", ev0)) do
    if e.rec.source == "ge" then ge[#ge + 1] = e.rec else car[#car + 1] = e.rec end
  end
  T.eq(#ge, 1, "GE logs traffic once at the run start")
  T.ok(ge[1] and ge[1].active ~= nil, "GE: the traffic state")
  T.ok(#car >= 2, "the car logs traffic: " .. #car)
  T.eq(car[1] and car[1].phase, "start", "first: at the run start")
  T.eq(car[1] and car[1].objects, 4, "getObjects' cars, the own one included")
  T.eq(car[1] and car[1].mode, "full", "the lane mode: full (no lane counts)")
  T.eq(car[2] and car[2].phase, "periodic", "then every 5 s")
  T.eq(car[2] and car[2].tracked, 3, "three tracked")
  T.eq(car[2] and car[2].lead, 1, "one lead")
  T.eq(car[2] and car[2].parked, 1, "one parked")
  T.eq(car[2] and car[2].oncoming, 1, "one oncoming")
  T.ok(car[2] and type(car[2].ms) == "number", "ms")
end)

-- Re-review of 5e/5f #2: the picture is valid only when every returned car was read; one car without a usable
-- position (dropped from the list) or a getObjects gone mid-run is an invalid picture: T.readBad, okT held
T.test("vtraffic: a returned car without a usable position or getObjects gone -> readBad, okT not advanced", function()
  local game = newGame()
  local F = FT.install(game, {{id = 211, path = {{0, 350, 0}, {0, -400, 0}}, speed = 15, offset = 1.75, len = 4.5,
    wid = 1.8}})
  local mm = game.venv.mapmgr
  local orig = mm.getObjects
  startOwn(game)
  local t0 = game.t
  T.ok(stepUntil(game, function(g) return g.t >= t0 + 1 end, 3000), "1 s of driving")
  local T0 = vown(game).debugState().traffic
  T.ok(T0 and T0.readBad == nil and type(T0.okT) == "number", "a whole read: valid")
  -- a car the read cannot place (no pos, no centre): no longer a valid picture
  mm.getObjects = function()
    local out = orig()
    out[777] = {id = 777, active = false, damage = 0, vel = {x = 0, y = 0, z = 0}, isParked = false}
    return out
  end
  local okT = T0.okT
  t0 = game.t
  T.ok(stepUntil(game, function(g) return g.t >= t0 + 0.5 end, 3000), "0.5 s more")
  local T1 = vown(game).debugState().traffic
  T.eq(T1.readBad, true, "one car not read: readBad")
  T.eq(T1.okT, okT, "okT held")
  T.ok(F.calls > 0 and T1.tracks[211] ~= nil, "the readable car still tracked")
  -- whole again: valid
  mm.getObjects = orig
  t0 = game.t
  T.ok(stepUntil(game, function(g) return g.t >= t0 + 0.3 end, 3000), "0.3 s more")
  T.eq(vown(game).debugState().traffic.readBad, nil, "a whole read again: valid")
  -- getObjects gone: readBad too
  mm.getObjects = nil
  t0 = game.t
  T.ok(stepUntil(game, function(g) return g.t >= t0 + 0.3 end, 3000), "0.3 s more")
  T.eq(vown(game).debugState().traffic.readBad, true, "no getObjects: readBad")
  mm.getObjects = orig
end)

-- 0.4.4 P6b item 5 (Codex review A of c8f9311): a failing getObjects fed the
-- tracker an empty list, so the last tracks dropped out in ~1 s (LOST_S)
-- while the picture was bad; a bad read keeps them (aged, at their last
-- sample) until a whole read again, then LOST_S drops the unseen ones.
T.test("vtraffic: getObjects failing for 3 s or missing a car -> the tracks kept meanwhile, dropped after a whole "
  .. "read without them (0.4.4 P6b 5)", function()
  local game = newGame()
  local F = FT.install(game, {{id = 212, path = {{0, 350, 0}, {0, -400, 0}}, speed = 15, offset = 1.75, len = 4.5,
    wid = 1.8}, {id = 213, path = {{0, 300, 0}, {0, -400, 0}}, speed = 10, offset = 1.75, len = 4.5, wid = 1.8}})
  local mm = game.venv.mapmgr
  local orig = mm.getObjects
  startOwn(game)
  local t0 = game.t
  T.ok(stepUntil(game, function(g) return g.t >= t0 + 1 end, 3000), "1 s of driving")
  local T0 = vown(game).debugState().traffic
  T.ok(T0.tracks[212] ~= nil and T0.tracks[213] ~= nil, "both tracked")
  mm.getObjects = function() error("getObjects failed") end
  t0 = game.t
  T.ok(stepUntil(game, function(g) return g.t >= t0 + 3 end, 3000), "3 s failing")
  local T1 = vown(game).debugState().traffic
  T.eq(T1.readBad, true, "readBad")
  T.ok(T1.tracks[212] ~= nil and T1.tracks[213] ~= nil, "both tracks kept while the reads fail")
  -- a read missing car 213 (one returned car unreadable: a bad read): 213's track kept too
  mm.getObjects = function()
    local out = orig()
    out[213] = {id = 213, active = false, damage = 0, vel = {x = 0, y = 0, z = 0}, isParked = false}
    return out
  end
  t0 = game.t
  T.ok(stepUntil(game, function(g) return g.t >= t0 + 2 end, 3000), "2 s of bad reads")
  local T2 = vown(game).debugState().traffic
  T.ok(T2.tracks[212] ~= nil and T2.tracks[213] ~= nil, "213 kept on the bad reads")
  -- whole reads without 213: dropped after LOST_S
  F.cars[2].gone = true
  mm.getObjects = orig
  t0 = game.t
  T.ok(stepUntil(game, function(g) return g.t >= t0 + 1.5 end, 3000), "1.5 s of whole reads")
  local T3 = vown(game).debugState().traffic
  T.eq(T3.readBad, nil, "valid again")
  T.ok(T3.tracks[212] ~= nil and T3.tracks[213] == nil, "213 dropped once the reads are whole")
end)

-- 0.4.4 P6b item 3: a dimension the lookup did not give is marked (tr.dimsKnown false: the default stands in)
T.test("traffic: a car without a length or width -> tr.dimsKnown false, both given -> true (0.4.4 P6b 3)", function()
  local Tt = TR.new({})
  TR.track(Tt, {{id = 1, pos = {x = 0, y = 10, z = 0}, vel = {x = 0, y = 0, z = 0}, len = 12, wid = 2.5},
    {id = 2, pos = {x = 0, y = 20, z = 0}, vel = {x = 0, y = 0, z = 0}, wid = 2.5},
    {id = 3, pos = {x = 0, y = 30, z = 0}, vel = {x = 0, y = 0, z = 0}, len = 4}}, 1)
  T.eq(Tt.tracks[1].dimsKnown, true, "both read")
  T.eq(Tt.tracks[2].dimsKnown, false, "no length")
  T.eq(Tt.tracks[2].len, TR.DEFAULT_LEN, "the default length")
  T.eq(Tt.tracks[3].dimsKnown, false, "no width")
end)

-- q143 (ge_t 859-874 of beamng_earth_20261213_012516): an oncoming track at 10-13 m/s whose position stood at
-- s = 9.48 for 15 s held a closed corner's wait (VEH.cornerClear) for good: a speed the position does not follow.
local function ghostFeed(S, secs, o)
  o = o or {}
  local now = 100
  for i = 0, math.floor(secs * 10) do
    now = 100 + i * 0.1
    local y = o.moves and (40 - 11 * i * 0.1) or -0.5 -- (the ghost stands at y = -0.5 beside the own car, the log: ds -0.43)
    run(S, {car(212, -1.75, y, 0, -11, {len = 4.5})}, now, straight(), EGO)
  end
  return now
end

T.test("traffic: a reported speed the position does not follow (q143) -> speed 0 and stillFor after STALL_S, "
  .. "moving again -> its speed back", function()
  local S = TR.new({})
  ghostFeed(S, 1.5)
  T.ok(S.tracks[212].speed > 10 and not S.tracks[212].vStall, "1.5 s in: the window has not closed, the speed stands")
  ghostFeed(S, 3)
  local tr = S.tracks[212]
  T.eq(tr.vStall, true, "after STALL_S the track stalls")
  T.eq(tr.speed, 0, "its speed is the observed one")
  T.ok(tr.stillFor > 0.5, "stillFor runs: " .. tostring(tr.stillFor))
  -- a car that really drives (the same 11 m/s) is never flagged
  local S2 = TR.new({})
  ghostFeed(S2, 5, {moves = true})
  T.eq(S2.tracks[212].vStall, nil, "a moving car is no stall")
  T.ok(S2.tracks[212].speed > 10, "its speed stands")
  -- the stalled ghost starts to move: the window after it clears the flag
  local now = 103.1
  for i = 1, 40 do
    now = 103 + i * 0.1
    run(S, {car(212, -1.75, -0.5 - 11 * i * 0.1, 0, -11)}, now, straight(), EGO)
  end
  T.eq(S.tracks[212].vStall, nil, "moving with its speed: no stall again")
  T.ok(S.tracks[212].speed > 10, "its speed is back")
end)

T.test("traffic: a long observation gap is no travel: no stall after it (q143 review)", function()
  local S = TR.new({})
  for i = 0, 5 do run(S, {car(213, -1.75, 0, 0, -5, {len = 4.5})}, 100 + i * 0.1, straight(), EGO) end
  -- 4 s unseen, then 2 m moved at 5 m/s: the gap's 20 m of expected travel must not count
  run(S, {car(213, -1.75, -2, 0, -5, {len = 4.5})}, 104.5, straight(), EGO)
  T.eq(S.tracks[213].vStall, nil, "after the gap: no stall")
  T.ok(S.tracks[213].speed > 4.9, "its reported speed stands: " .. tostring(S.tracks[213].speed))
  for i = 1, 25 do run(S, {car(213, -1.75, -2 - 5 * i * 0.1, 0, -5, {len = 4.5})}, 104.5 + i * 0.1, straight(), EGO) end
  T.eq(S.tracks[213].vStall, nil, "moving with its speed: still no stall")
  T.ok(S.tracks[213].speed > 4.9, "its speed stands")
end)

T.test("traffic: a stalled track is released at the first sample that moves with its speed (q143 review)", function()
  local S = TR.new({})
  ghostFeed(S, 4)
  T.eq(S.tracks[212].vStall, true, "stalled")
  local y0 = -0.5
  run(S, {car(212, -1.75, y0, 0, -11)}, 104.1, straight(), EGO)
  T.eq(S.tracks[212].vStall, true, "still frozen: stalled")
  run(S, {car(212, -1.75, y0 - 1.1, 0, -11)}, 104.2, straight(), EGO)
  T.eq(S.tracks[212].vStall, nil, "the first sample moving with its speed releases the stall")
  T.ok(S.tracks[212].speed > 10, "its speed is back at once: " .. tostring(S.tracks[212].speed))
  T.eq(S.tracks[212].stillFor, 0, "no longer standing")
end)

T.test("traffic: an observation gap keeps a stall unless the position followed the speed (q143 review)", function()
  local S = TR.new({})
  for i = 0, 40 do run(S, {car(212, -1.75, -0.5, 0, -20, {len = 4.5})}, 100 + i * 0.1, straight(), EGO) end
  T.eq(S.tracks[212].vStall, true, "stalled at a reported 20 m/s")
  run(S, {car(212, -1.75, -0.5, 0, -20, {len = 4.5})}, 104.7, straight(), EGO) -- (0.6 s gap, position unchanged)
  T.eq(S.tracks[212].vStall, true, "the gap alone does not drop the stall")
  T.eq(S.tracks[212].speed, 0, "its speed stays the observed one")
  local S2 = TR.new({})
  for i = 0, 40 do run(S2, {car(212, -1.75, -0.5, 0, -20, {len = 4.5})}, 100 + i * 0.1, straight(), EGO) end
  T.eq(S2.tracks[212].vStall, true, "stalled")
  run(S2, {car(212, -1.75, -0.5 - 12, 0, -20, {len = 4.5})}, 104.7, straight(), EGO) -- (moved 20 * 0.6 m)
  T.eq(S2.tracks[212].vStall, nil, "the position followed the speed across the gap: released")
  T.ok(S2.tracks[212].speed > 19, "its speed is back: " .. tostring(S2.tracks[212].speed))
end)

T.test("traffic: a reported speed over a frozen position for 15 s is marked standing within ~2 s (q143 review)", function()
  local S = TR.new({})
  local stalledAt
  for i = 0, 150 do
    local now = 100 + i * 0.1
    run(S, {car(212, -1.75, -0.5, 0, -12, {len = 4.5})}, now, straight(), EGO)
    if S.tracks[212].vStall and not stalledAt then stalledAt = now end
  end
  T.ok(stalledAt ~= nil and stalledAt - 100 <= 2.2, "stalled within ~2 s: " .. tostring(stalledAt))
  T.eq(S.tracks[212].vStall, true, "still stalled after 15 s")
  T.eq(S.tracks[212].speed, 0, "its speed is the observed one")
  T.ok(S.tracks[212].stillFor > 10, "stillFor ran: " .. tostring(S.tracks[212].stillFor))
end)

T.test("traffic: a track kept through a bad read is dropped after KEEP_MAX_S, not kept for good (q143)", function()
  local S = TR.new({})
  TR.track(S, {car(7, 0, 50, 0, 10), car(8, 0, 80, 0, 10)}, 1)
  for i = 1, 90 do TR.track(S, {car(8, 0, 80 + 10 * i * 0.1, 0, 10)}, 1 + i * 0.1, {keep = true}) end
  T.ok(S.tracks[7] == nil, "unseen for 9 s of bad reads: gone")
  local S3 = TR.new({})
  TR.track(S3, {car(7, 0, 50, 0, 10), car(8, 0, 80, 0, 10)}, 1)
  for i = 1, 70 do TR.track(S3, {car(8, 0, 80 + 10 * i * 0.1, 0, 10)}, 1 + i * 0.1, {keep = true}) end
  T.ok(S3.tracks[7] ~= nil, "7 s of bad reads: still kept")
end)

T.test("vown lane corner clear: an oncoming track whose position stands still does not keep the corner closed (q143)",
  function()
  local game = newGame()
  startOwn(game)
  local V, st = vown(game).debugVeh(), vown(game).debugState()
  T.ok(st ~= nil and V ~= nil, "the driver's state")
  if not (st and V) then return end
  st.prof = nil
  local S = TR.new({})
  ghostFeed(S, 1.5)
  st.traffic = S
  T.eq(V.cornerClear(30, 0), false, "a fresh oncoming track at 11 m/s alongside: closed (as before)")
  ghostFeed(S, 3)
  T.eq(S.tracks[212].vStall, true, "stalled")
  io.write(string.format("q143 ghost: class %s ds %s cosPsi %s speed %s\n", tostring(S.tracks[212].class),
    tostring(S.tracks[212].ds), tostring(S.tracks[212].cosPsi), tostring(S.tracks[212].speed)))
  T.eq(V.cornerClear(30, 0), true, "the stalled ghost is a standing car beside the own: clear")
end)
