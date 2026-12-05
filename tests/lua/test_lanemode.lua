-- fearless/lanemode (docs/v0.4-traffic-plan.md 5, 10.6, 10.8; 0.4.0 subtask
-- 10.3 decision 2): the full <-> lane switch and its hold, the triggers and
-- the meeting point, laneSight, meet.narrow and slowCap. A straight road
-- north along x = 0 (one lane each way, hw 3.5), the own driving path in the
-- right lane (x = 1.75), traffic state built with fearless/traffic track /
-- project / classify as fearless_vtraffic does.
local T = require("testlib")
local E = require("env")

local env = E.newEnv({})
local LM = env.require("fearless/lanemode")
local LN = env.require("fearless/line")
local TR = env.require("fearless/traffic")
local P = env.require("fearless/path")
local STY = env.require("fearless/style")

local abs, sqrt = math.abs, math.sqrt
local STYLE = STY.fearless

local function near(a, b, tol, msg)
  T.ok(type(a) == "number" and abs(a - b) <= tol, string.format("%s: %s vs %.4f", msg, tostring(a), b))
end

local CENTRE = {}
for y = -100, 900, 5 do CENTRE[#CENTRE + 1] = {x = 0, y = y, z = 0, hw = 3.5, lf = 1, lb = 1} end
local PATH
do
  local nodes = {}
  for y = -100, 900, 5 do nodes[#nodes + 1] = {x = 1.75, y = y, z = 0, hw = 3.5} end
  PATH = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
end
local S0 = 100 -- the rear axle at y = 0

local function car(id, x, y, vx, vy, o)
  o = o or {}
  local v = sqrt(vx * vx + vy * vy)
  local hx, hy = 0, 1
  if v > 0 then hx, hy = vx / v, vy / v end
  if o.hy then hx, hy = o.hx, o.hy end
  return {id = id, pos = {x = x, y = y, z = 0}, vel = {x = vx, y = vy, z = 0}, dir = {x = hx, y = hy, z = 0},
    len = o.len or 4.5, wid = o.wid or 1.9, parked = o.parked, damage = 0}
end

local function traffic(list)
  local S = TR.new(STYLE)
  TR.track(S, list, 0)
  TR.project(S, CENTRE, {x = 1.75, y = 1.3, z = 0, halfLen = 2.3})
  TR.classify(S)
  return S
end

local function ego(v) return {s = S0, v = v, halfLen = 2.3} end

local function step(L, S, v, now, path)
  return LM.step(L, S, path or PATH, ego(v), STYLE, now)
end

-- The switch ------------------------------------------------------------------------------------

T.test("lanemode: no traffic -> full (an empty state, no state, a fresh L)", function()
  local L = LM.new()
  T.eq(L.mode, "full", "starts full")
  local mode, why, meet = step(L, traffic({}), 25, 0)
  T.eq(mode, "full", "empty -> full")
  T.eq(why, "clear", "why clear")
  T.ok(meet == nil and not L.changed, "no meeting, no change")
  mode, why, meet = LM.step(L, nil, nil, nil, nil, 1)
  T.ok(mode == "full" and why == "clear" and meet == nil, "nil state and arguments -> full")
  mode = LM.step(nil, traffic({}), PATH, ego(25), STYLE, 0)
  T.eq(mode, "full", "nil L -> a fresh one")
end)

T.test("lanemode: an oncoming car 300 m ahead -> lane, meet.s where the two meet", function()
  local S = traffic({car(7, -1.75, 300, 0, -15)})
  local tr = S.tracks[7]
  T.eq(tr.class, "oncoming", "classified oncoming")
  -- at 25 m/s laneSight is 150 m: not yet a trigger
  local L = LM.new()
  T.eq(step(L, S, 25, 0), "full", "300 m beyond the 150 m sight at 25 m/s")
  -- at 55 m/s laneSight is 330 m
  local mode, why, meet = step(L, S, 55, 0)
  T.eq(mode, "lane", "lane")
  T.eq(why, "traffic", "why traffic")
  T.ok(L.changed, "changed on this step")
  T.ok(meet and meet.id == 7 and meet.class == "oncoming", "the meeting is with car 7")
  near(meet.gap, tr.ds, 1e-9, "gap = its ds")
  near(meet.vO, 15, 1e-6, "vO = its speed towards the car")
  local want = tr.ds * 55 / (55 + 15)
  near(meet.ds, want, 1e-9, "meet.ds = ds v / (v + vO)")
  near(meet.s, S0 + want, 1e-9, "meet.s = ego.s + meet.ds on the driving path")
  T.ok(meet.narrow == false, "a 7 m 1+1 path is not narrow")
  near(L.sight, 330, 1e-9, "L.sight")
  step(L, S, 55, 0.1)
  T.ok(not L.changed, "no change on the next step")
end)

T.test("lanemode: a lead car -> lane, the meeting at its rear", function()
  local S = traffic({car(3, 1.75, 60, 0, 10)})
  local tr = S.tracks[3]
  T.eq(tr.class, "lead", "classified lead")
  local mode, why, meet = step(LM.new(), S, 20, 0)
  T.ok(mode == "lane" and why == "traffic", "lane")
  near(meet.ds, tr.ds - 4.5 / 2, 1e-9, "at its rear")
  near(meet.vO, 10, 1e-6, "vO = its forward speed")
  T.eq(meet.len, 4.5, "its length")
end)

T.test("lanemode: a stopped car ahead -> lane; parked, behind and off ones alone -> full", function()
  -- stopped in the own lane (not at the edge: not parked)
  local S = traffic({car(4, 1.75, 80, 0, 0)})
  T.eq(S.tracks[4].class, "stopped", "classified stopped")
  local mode, _, meet = step(LM.new(), S, 20, 0)
  T.eq(mode, "lane", "stopped -> lane")
  near(meet.ds, S.tracks[4].ds - 2.25, 1e-9, "at its rear")
  T.eq(meet.vO, 0, "vO 0")
  -- parked at the right edge
  S = traffic({car(5, 2.7, 80, 0, 0, {parked = true})})
  T.eq(S.tracks[5].class, "parked", "classified parked")
  T.eq(step(LM.new(), S, 20, 0), "full", "parked alone -> full")
  -- behind
  S = traffic({car(6, 1.75, -40, 0, 20)})
  T.eq(S.tracks[6].class, "behind", "classified behind")
  T.eq(step(LM.new(), S, 20, 0), "full", "behind alone -> full")
  -- off the road, driving along it
  S = traffic({car(8, 40, 60, 0, 10)})
  T.eq(S.tracks[8].class, "off", "classified off")
  T.eq(step(LM.new(), S, 20, 0), "full", "off alone -> full")
end)

T.test("lanemode: a crossing car within sight -> lane by its current ds", function()
  local S = traffic({car(9, -12, 50, 10, 0)})
  local tr = S.tracks[9]
  T.eq(tr.class, "crossing", "classified crossing")
  local mode, _, meet = step(LM.new(), S, 20, 0)
  T.eq(mode, "lane", "lane")
  near(meet.ds, tr.ds, 1e-9, "meet.ds = its ds")
end)

T.test("lanemode: 3 s without a trigger -> full, not before", function()
  local L = LM.new()
  T.eq(step(L, traffic({car(7, -1.75, 100, 0, -15)}), 25, 10), "lane", "lane at t 10")
  local empty = traffic({})
  for _, t in ipairs({10.1, 11, 12, 12.9, 12.99}) do
    local mode, why, meet = step(L, empty, 25, t)
    T.eq(mode, "lane", "still lane at t " .. t)
    T.eq(why, "traffic", "why traffic during the hold")
    T.ok(meet == nil and not L.changed, "no meeting during the hold")
  end
  local mode, why = step(L, empty, 25, 13)
  T.ok(mode == "full" and why == "clear" and L.changed, "full at t 13 (3 s), changed")
  -- a trigger during the hold restarts it
  T.eq(step(L, traffic({car(7, -1.75, 100, 0, -15)}), 25, 20), "lane", "lane at t 20")
  step(L, empty, 25, 22)
  T.eq(step(L, traffic({car(7, -1.75, 100, 0, -15)}), 25, 22.5), "lane", "again at t 22.5")
  T.eq(step(L, empty, 25, 25), "lane", "held from t 22.5 at t 25")
  T.eq(step(L, empty, 25, 25.5), "full", "full at t 25.5")
  -- style.laneHold is the hold
  L = LM.new()
  local short = {laneHold = 1}
  for k, v in pairs(STYLE) do if short[k] == nil then short[k] = v end end
  LM.step(L, traffic({car(7, -1.75, 100, 0, -15)}), PATH, ego(25), short, 0)
  T.eq((LM.step(L, empty, PATH, ego(25), short, 0.9)), "lane", "laneHold 1: lane at 0.9 s")
  T.eq((LM.step(L, empty, PATH, ego(25), short, 1)), "full", "laneHold 1: full at 1 s")
end)

T.test("lanemode: laneSight = clamp(laneSightT v, 120, 400)", function()
  near(LM.sight(0, STYLE), 120, 1e-9, "standing: 120")
  near(LM.sight(5, STYLE), 120, 1e-9, "5 m/s: 120")
  near(LM.sight(30, STYLE), 180, 1e-9, "30 m/s: 180")
  near(LM.sight(100, STYLE), 400, 1e-9, "100 m/s: 400")
  near(LM.sight(30), 180, 1e-9, "without a style: fearless")
  -- at the floor: a stopped car at about 115 m triggers, at about 125 m not
  T.eq(step(LM.new(), traffic({car(1, 1.75, 118, 0, 0)}), 5, 0), "lane", "stopped at ~117 m, sight 120")
  T.eq(step(LM.new(), traffic({car(1, 1.75, 127, 0, 0)}), 5, 0), "full", "stopped at ~126 m, sight 120")
  -- at the ceiling: oncoming at about 390 m triggers at 100 m/s, at about 410 m not
  T.eq(step(LM.new(), traffic({car(2, -1.75, 392, 0, -10)}), 100, 0), "lane", "oncoming at ~391 m, sight 400")
  T.eq(step(LM.new(), traffic({car(2, -1.75, 412, 0, -10)}), 100, 0), "full", "oncoming at ~411 m, sight 400")
end)

T.test("lanemode: the nearest meeting wins; one alongside meets now", function()
  -- oncoming at ~200 m closing fast vs a lead at ~90 m: 200 * 25 / 55 = 91 vs 87.5
  local S = traffic({car(1, -1.75, 200, 0, -30), car(2, 1.75, 90, 0, 15)})
  local _, _, meet = step(LM.new(), S, 25, 0)
  T.eq(meet.id, 2, "the lead's meeting is nearer")
  S = traffic({car(1, -1.75, 150, 0, -30), car(2, 1.75, 90, 0, 15)})
  _, _, meet = step(LM.new(), S, 25, 0)
  T.eq(meet.id, 1, "the oncoming car's meeting is nearer")
  -- an oncoming car alongside (its centre 1 m behind the own body's)
  S = traffic({car(3, -1.75, 0.3, 0, -20)})
  T.eq(S.tracks[3].class, "oncoming", "alongside: still oncoming")
  local mode
  mode, _, meet = step(LM.new(), S, 25, 0)
  T.eq(mode, "lane", "lane")
  T.eq(meet.ds, 0, "meets now")
end)

T.test("lanemode: meet.narrow from the driving path's p.narrow within 20 m of the meeting", function()
  local S = traffic({car(4, 1.75, 80, 0, 0)}) -- stopped: meets at its rear, s about 100 + 76.4
  local pts = {}
  for s = 0, 400, 2 do pts[#pts + 1] = {s = s} end
  local path = {pts = pts, n = #pts}
  local function narrowFrom(a, b)
    for _, p in ipairs(pts) do p.narrow = p.s >= a and p.s <= b or nil end
  end
  local _, _, meet = step(LM.new(), S, 20, 0, path)
  T.ok(meet.narrow == false, "no narrow sample")
  local m = meet.s
  narrowFrom(m + 15, m + 40)
  _, _, meet = step(LM.new(), S, 20, 0, path)
  T.ok(meet.narrow == true, "narrow 15 m beyond")
  narrowFrom(m - 30, m - 17)
  _, _, meet = step(LM.new(), S, 20, 0, path)
  T.ok(meet.narrow == true, "narrow 17 m before")
  narrowFrom(m + 25, m + 60)
  _, _, meet = step(LM.new(), S, 20, 0, path)
  T.ok(meet.narrow == false, "narrow only 25 m beyond")
  _, _, meet = step(LM.new(), S, 20, 0, nil)
  T.ok(meet.narrow == false, "no path: not narrow")
end)

T.test("lanemode: a one-sample hw dip (or a missing width's default carried by line's sliding minimum) is no "
  .. "narrow meeting; a real narrow stretch is (0.4.4 P2)", function()
  local S = traffic({car(4, 1.75, 80, 0, 0)})
  local need = 3.03 -- the 28.11. play test's 1+1 road: own 3.3, need 3.03
  local pts = {}
  for s = 0, 400, 2 do pts[#pts + 1] = {s = s, hw = 3.3, hwGiven = true, lf = 1, lb = 1} end
  local path = {pts = pts, n = #pts}
  local _, _, meet = step(LM.new(), S, 20, 0, path)
  local m = meet.s
  -- line's marks: hwE = the sliding minimum over +-15 m (line.NARROW_REACH)
  local function mark(hwAt)
    for _, p in ipairs(pts) do
      p.hw = hwAt(p.s)
      local hwE = p.hw
      for _, q in ipairs(pts) do if math.abs(q.s - p.s) <= 15 then hwE = math.min(hwE, hwAt(q.s)) end end
      p.lhw, p.lown, p.lneed, p.lanes = hwE, hwE, need, "counted"
      p.narrow = hwE < need or nil
    end
  end
  local dipS = 2 * math.floor(m / 2 + 0.5)
  mark(function(s) return s == dipS and 2.62 or 3.3 end)
  local n = 0
  for _, p in ipairs(pts) do if p.narrow then n = n + 1 end end
  T.ok(n >= 10, "line's sliding minimum spreads the dip over the neighbours: " .. n)
  _, _, meet = step(LM.new(), S, 20, 0, path)
  T.ok(meet.narrow == false, "a one-sample dip at the meeting: not narrow")
  -- a missing width (hw -1: the path's default, hwGiven false) beside the meeting
  mark(function(s) return s == dipS + 6 and 2.0 or 3.3 end)
  for _, p in ipairs(pts) do if p.s == dipS + 6 then p.hwGiven, p.narrow = false, nil end end
  _, _, meet = step(LM.new(), S, 20, 0, path)
  T.ok(meet.narrow == false, "a missing width's default carried onto the neighbours: not narrow")
  -- two samples (2 m) in a row narrow by their own hw: a real pinch, narrow
  -- (Codex review of P2, finding 4: it was "too short" by the span test)
  mark(function(s) return (s == dipS or s == dipS + 2) and 2.62 or 3.3 end)
  _, _, meet = step(LM.new(), S, 20, 0, path)
  T.ok(meet.narrow == true, "a 2 m pinch of two samples: narrow")
  -- two single dips 18 m apart: never add up
  mark(function(s) return (s == dipS - 8 or s == dipS + 10) and 2.62 or 3.3 end)
  _, _, meet = step(LM.new(), S, 20, 0, path)
  T.ok(meet.narrow == false, "two single dips 18 m apart: not narrow")
  -- a pinch of two narrow samples with a missing width between them: the
  -- missing one neither counts nor ends the run
  mark(function(s) return (s == dipS or s == dipS + 4) and 2.62 or 3.3 end)
  for _, p in ipairs(pts) do if p.s == dipS + 2 then p.hwGiven = false end end
  _, _, meet = step(LM.new(), S, 20, 0, path)
  T.ok(meet.narrow == true, "two narrow samples around a missing width: narrow")
  for _, p in ipairs(pts) do p.hwGiven = true end
  -- a real narrow stretch: 30 m at hw 2.62 around the meeting, and one 4 m long
  mark(function(s) return math.abs(s - dipS) <= 15 and 2.62 or 3.3 end)
  _, _, meet = step(LM.new(), S, 20, 0, path)
  T.ok(meet.narrow == true, "a 30 m narrow stretch: narrow")
  mark(function(s) return s >= dipS + 10 and s <= dipS + 14 and 2.62 or 3.3 end)
  _, _, meet = step(LM.new(), S, 20, 0, path)
  T.ok(meet.narrow == true, "a 4 m narrow stretch 10 m beyond the meeting: narrow")
  -- narrow by its lane counts (no own lane: own 0 on every sample) stays narrow
  mark(function() return 3.3 end)
  for _, p in ipairs(pts) do p.lown, p.narrow = 0, true end
  _, _, meet = step(LM.new(), S, 20, 0, path)
  T.ok(meet.narrow == true, "no own lane: narrow")
  -- a narrow sample without line's width record (an older path): as marked
  for _, p in ipairs(pts) do p.lown, p.lneed, p.lhw, p.narrow = nil, nil, nil, p.s == dipS or nil end
  _, _, meet = step(LM.new(), S, 20, 0, path)
  T.ok(meet.narrow == true, "no width record: as marked")
end)

T.test("lanemode: a lead 24 m ahead and an oncoming car ~117 m ahead on narrow samples -> meet is the lead's, "
  .. "onc the oncoming car's narrow meeting (0.4.4 P1a)", function()
  local S = traffic({car(5, 1.75, 24 + 2.25 + 1.3, 0, 22), car(6, -1.75, 117 + 1.3, 0, -10)})
  local pts = {}
  for s = 0, 600, 2 do pts[#pts + 1] = {s = s, narrow = true} end
  local L = LM.new()
  local mode, _, meet, onc = step(L, S, 22, 0, {pts = pts, n = #pts})
  T.eq(mode, "lane", "lane")
  T.eq(meet and meet.id, 5, "the lead's meeting is the nearest")
  T.eq(meet and meet.class, "lead", "of class lead")
  T.eq(onc and onc.id, 6, "the oncoming car's meeting returned")
  T.eq(onc and onc.class, "oncoming", "of class oncoming")
  T.ok(onc and onc.narrow == true, "narrow")
  -- 117 m closing at 22 + 10 m/s: met 117 * 22 / 32 ~ 80 m ahead
  near(onc and onc.ds, 117 * 22 / 32, 1.5, "its meeting point")
  near(onc and onc.s, S0 + (onc and onc.ds or 0), 1e-9, "onc.s on the path")
  T.ok(L.meetOnc == onc, "L.meetOnc")
  -- the oncoming car alone: onc is meet itself
  S = traffic({car(6, -1.75, 117 + 1.3, 0, -10)})
  _, _, meet, onc = step(LM.new(), S, 22, 0, {pts = pts, n = #pts})
  T.ok(meet ~= nil and onc == meet, "onc is meet when that is the oncoming car's")
  -- a lead alone: no onc
  S = traffic({car(5, 1.75, 24 + 2.25 + 1.3, 0, 22)})
  _, _, meet, onc = step(LM.new(), S, 22, 0, {pts = pts, n = #pts})
  T.ok(meet ~= nil and onc == nil, "no oncoming car: onc nil")
end)

-- slowCap ---------------------------------------------------------------------------------------

local function slack(h, gap, vO, vc)
  return vc * gap / math.max(vc + vO, 1) - 2 * vc - h / LN.laneSlope(h, vc)
end

-- vc fits and no speed above it (0.02 m/s grid up to v) does
local function largest(h, gap, vO, v, vc, what)
  T.ok(slack(h, gap, vO, vc) >= -1e-6, what .. ": fits at " .. vc)
  for u = vc + 0.02, v, 0.02 do
    if slack(h, gap, vO, u) >= 0 then
      T.ok(false, string.format("%s: %.2f fits above %.3f", what, u, vc))
      return
    end
  end
end

T.test("lanemode: slowCap = the most speed that reaches the lane 2 s before the meeting", function()
  local vc, ok = LM.slowCap(0, 50, 20, 25)
  T.ok(vc == 25 and ok, "no shift: v")
  vc, ok = LM.slowCap(3, 1000, 20, 25)
  T.ok(vc == 25 and ok, "far away: v")
  -- a stopped car 60 m ahead, 3 m to go at 25 m/s: 30.6 + 50 > 60
  T.ok(slack(3, 60, 0, 25) < 0, "25 m/s does not fit")
  vc, ok = LM.slowCap(3, 60, 0, 25)
  T.ok(ok and vc < 25 and vc > 3, "capped: " .. vc)
  largest(3, 60, 0, 25, vc, "stopped 60 m")
  -- an oncoming car 150 m ahead at 20 m/s, 3.5 m to go at 30 m/s
  T.ok(slack(3.5, 150, 20, 30) < 0, "30 m/s does not fit")
  vc, ok = LM.slowCap(3.5, 150, 20, 30)
  T.ok(ok and vc < 30, "capped: " .. vc)
  largest(3.5, 150, 20, 30, vc, "oncoming 150 m")
  print(string.format("lanemode slowCap: stopped 60 m / 3 m at 25 m/s -> %.2f m/s; oncoming 150 m at 20 m/s "
    .. "/ 3.5 m at 30 m/s -> %.2f m/s", LM.slowCap(3, 60, 0, 25), vc))
  -- too near: the floor, not ok
  vc, ok = LM.slowCap(3, 10, 20, 20)
  T.ok(vc == LM.SLOW_MIN and not ok, "too near: the floor 3 m/s, not ok")
  vc, ok = LM.slowCap(3, 10, 20, 2)
  T.ok(vc == 2 and not ok, "slower than the floor: v, not ok")
  -- non-finite inputs stay finite
  vc = LM.slowCap(0 / 0, 1 / 0, -5, 20)
  T.ok(vc == 20, "NaN h: no shift")
  vc = LM.slowCap(3, 0 / 0, 0 / 0, 20)
  T.ok(vc == vc and vc <= 20, "NaN gap / vO: finite " .. vc)
end)

T.test("lanemode: no globals", function()
  T.deepEq(E.leaks(env), {}, "no leaked globals")
end)

T.test("lanemode: an oncoming car that stopped partly over the centre (class stopped, facing us) behind a nearer "
  .. "lead stays onc (Codex review of P1a, finding 5)", function()
  local S = traffic({car(5, 1.75, 24 + 2.25 + 1.3, 0, 22), car(6, 0.3, 60 + 1.3, 0, 0, {hx = 0, hy = -1})})
  T.eq(S.tracks[6].class, "stopped", "the stopped oncoming car's class")
  local pts = {}
  for s = 0, 600, 2 do pts[#pts + 1] = {s = s, narrow = true} end
  local _, _, meet, onc = step(LM.new(), S, 15, 0, {pts = pts, n = #pts})
  T.eq(meet and meet.id, 5, "the lead's meeting is the nearest")
  T.eq(onc and onc.id, 6, "the stopped oncoming car's meeting returned")
  T.eq(onc and onc.class, "stopped", "of class stopped")
  T.ok(onc and onc.narrow == true, "narrow")
  -- a stopped car facing our way (a stopped lead's) is no oncoming meeting
  S = traffic({car(5, 1.75, 24 + 2.25 + 1.3, 0, 22), car(6, 0.3, 60 + 1.3, 0, 0, {hx = 0, hy = 1})})
  _, _, meet, onc = step(LM.new(), S, 15, 0, {pts = pts, n = #pts})
  T.eq(onc, nil, "facing our way: no onc")
end)

-- Codex re-review of P1c, finding 4: the real path builder over route nodes
-- 5 m apart (hw 3.3), line's marks from the built samples' interpolated hw
-- (as the P2 case's mark), path.srcPts = the nodes.
local function nodePath(hwAt, need)
  local nodes = {}
  for y = -100, 900, 5 do nodes[#nodes + 1] = {x = 1.75, y = y, z = 0, hw = hwAt(y)} end
  for _, q in ipairs(hwAt.extra or {}) do
    for i, n in ipairs(nodes) do
      if n.y > q.y then table.insert(nodes, i, {x = 1.75, y = q.y, z = 0, hw = q.hw}) break end
    end
  end
  local path = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
  path.srcPts = nodes
  for _, p in ipairs(path.pts) do
    local hwE = p.hw
    for _, q in ipairs(path.pts) do if abs(q.s - p.s) <= 15 then hwE = math.min(hwE, q.hw) end end
    p.lhw, p.lown, p.lneed, p.lanes = hwE, hwE, need, "counted"
    p.narrow = hwE < need or nil
  end
  return path
end

T.test("lanemode: one route node's hw dip between wider neighbours (two interpolated narrow samples) is no narrow "
  .. "meeting; two narrow nodes or a 6 m run are (Codex re-review of P1c, finding 4)", function()
  local S = traffic({car(4, 1.75, 80, 0, 0)}) -- the meeting at s ~176 (y ~76)
  local need = 2.85
  -- one node at y 75 (s 175) hw 2.70: the samples at s 174 and 176 interpolate to 2.82 < need
  local path = nodePath(setmetatable({}, {__call = function(_, y) return y == 75 and 2.70 or 3.3 end}), need)
  local n = 0
  for _, p in ipairs(path.pts) do
    if p.hw < need then n = n + 1 end
  end
  T.eq(n, 2, "two interpolated narrow samples")
  local _, _, meet = step(LM.new(), S, 20, 0, path)
  T.ok(math.abs(meet.s - 176) < 3, "the meeting at the dip: " .. meet.s)
  T.ok(meet.narrow == false, "one node's dip: not narrow")
  -- (the same samples without srcPts: P1c's run of two samples, narrow)
  path.srcPts = nil
  _, _, meet = step(LM.new(), S, 20, 0, path)
  T.ok(meet.narrow == true, "no route nodes: the sample run alone, narrow")
  -- two narrow nodes 2 m apart (y 75 and 77): a 2 m pinch of two samples carried by two nodes, narrow
  local two = setmetatable({extra = {{y = 77, hw = 2.70}}},
    {__call = function(_, y) return y == 75 and 2.70 or 3.3 end})
  path = nodePath(two, need)
  n = 0
  for _, p in ipairs(path.pts) do if p.hw < need then n = n + 1 end end
  T.eq(n, 2, "two narrow samples")
  _, _, meet = step(LM.new(), S, 20, 0, path)
  T.ok(meet.narrow == true, "two narrow nodes: narrow")
  -- a deep single node (hw 2.0): its interpolated run is >= NARROW_RUN_M long, narrow
  path = nodePath(setmetatable({}, {__call = function(_, y) return y == 75 and 2.0 or 3.3 end}), need)
  _, _, meet = step(LM.new(), S, 20, 0, path)
  T.ok(meet.narrow == true, "a deep dip's 6 m run: narrow")
  -- a real narrow stretch (nodes y 70 .. 85 at 2.62): narrow
  path = nodePath(setmetatable({}, {__call = function(_, y) return (y >= 70 and y <= 85) and 2.62 or 3.3 end}), need)
  _, _, meet = step(LM.new(), S, 20, 0, path)
  T.ok(meet.narrow == true, "a narrow stretch of nodes: narrow")
end)

T.test("lanemode: a lead 20 m, a stopped oncoming car 40 m and a moving one 75 m ahead -> onc is the stopped one, "
  .. "onc.next the moving one's narrow meeting (Codex re-review of P1c, finding 5)", function()
  local S = traffic({car(5, 1.75, 20 + 2.25 + 1.3, 0, 15), car(6, 0.3, 40 + 1.3, 0, 0, {hx = 0, hy = -1}),
    car(7, -1.75, 75 + 1.3, 0, -10)})
  T.eq(S.tracks[6].class, "stopped", "the stopped oncoming car")
  T.eq(S.tracks[7].class, "oncoming", "the moving one")
  local pts = {}
  for s = 0, 600, 2 do pts[#pts + 1] = {s = s, narrow = true} end
  local _, _, meet, onc = step(LM.new(), S, 15, 0, {pts = pts, n = #pts})
  T.eq(meet and meet.id, 5, "the lead's meeting is the nearest")
  T.eq(onc and onc.id, 6, "the stopped one stays onc")
  local nx = onc and onc.next
  T.eq(nx and nx.id, 7, "the moving one as onc.next")
  T.eq(nx and nx.class, "oncoming", "its class")
  T.ok(nx and nx.narrow == true, "narrow")
  T.ok(nx and math.abs(nx.s - (S0 + nx.ds)) < 1e-9 and nx.ds < 75, "its meeting point (after the stopped one's): " .. tostring(nx and nx.ds))
  -- no stopped one: no next
  S = traffic({car(5, 1.75, 20 + 2.25 + 1.3, 0, 15), car(7, -1.75, 75 + 1.3, 0, -10)})
  _, _, meet, onc = step(LM.new(), S, 15, 0, {pts = pts, n = #pts})
  T.eq(onc and onc.id, 7, "the moving one is onc")
  T.eq(onc and onc.next, nil, "no next")
end)

-- Codex review B (P1k item 6): a zero-speed oncoming car (class oncoming, standing on its own side, facing us)
-- nearest hid the moving one behind it (onc.next only for class "stopped"), rhd true and false.
T.test("lanemode: a zero-speed oncoming car standing on its own side hides no moving one behind it: onc.next, "
  .. "rhd true and false (P1k item 6)", function()
  local pts = {}
  for s = 0, 600, 2 do pts[#pts + 1] = {s = s, narrow = true} end
  for _, rhd in ipairs({true, false}) do
    local m = rhd and 1 or -1
    local S = TR.new(STYLE)
    TR.track(S, {car(6, -1.75 * m, 40 + 1.3, 0, 0, {hx = 0, hy = -1}), car(7, -1.75 * m, 75 + 1.3, 0, -10)}, 0)
    TR.project(S, CENTRE, {x = 1.75 * m, y = 1.3, z = 0, halfLen = 2.3}, rhd)
    TR.classify(S)
    -- (the review's case: the class oncoming kept at zero speed)
    S.tracks[6].class, S.tracks[6].speed = "oncoming", 0
    T.eq(S.tracks[7].class, "oncoming", "the moving one")
    local _, _, meet, onc = step(LM.new(), S, 15, 0, {pts = pts, n = #pts})
    local tag = "rhd " .. tostring(rhd) .. ": "
    T.eq(onc and onc.id, 6, tag .. "the standing one is onc (nearest)")
    T.eq(onc and onc.still, true, tag .. "marked still")
    local nx = onc and onc.next
    T.eq(nx and nx.id, 7, tag .. "the moving one as onc.next")
    T.ok(nx and nx.narrow == true and nx.still ~= true, tag .. "narrow, moving")
    T.eq(meet and meet.id, 6, tag .. "the nearest meeting the standing car's")
    -- moving: no next (the nearest moving one is onc itself)
    S.tracks[6].speed = 8
    _, _, meet, onc = step(LM.new(), S, 15, 0, {pts = pts, n = #pts})
    T.eq(onc and onc.next, nil, tag .. "moving: no next")
  end
end)

-- Codex's second re-review (P1g), finding 5: route nodes 5 m apart (hw 3.3)
-- given as a list, line's marks as nodePath's (need 3.2), a stopped car in
-- the own lane (a hand-made track: its meeting at ego.s + ds).
local function routePath(nodes, need)
  local path = P.build(nodes, {smoothIter = 0, smoothZIter = 0})
  path.srcPts = nodes
  for _, p in ipairs(path.pts) do
    local hwE = p.hw
    for _, q in ipairs(path.pts) do if abs(q.s - p.s) <= 15 then hwE = math.min(hwE, q.hw) end end
    p.lhw, p.lown, p.lneed, p.lanes = hwE, hwE, need, "counted"
    p.narrow = hwE < need or nil
  end
  return path
end
local function standing(ds)
  return {tracks = {[4] = {id = 4, class = "stopped", ds = ds, len = 4.5, speed = 0, cosPsi = 1}}}
end

T.test("lanemode: a narrow run cut short by the route's end counts (only the end node narrow, samples 96 / 98 "
  .. "/ 100 m narrow); a single node's dip before the end stays not narrow (P1g, finding 5a)", function()
  local nodes = {}
  for y = 0, 100, 5 do nodes[#nodes + 1] = {x = 1.75, y = y, z = 0, hw = y == 100 and 2.7 or 3.3} end
  local path = routePath(nodes, 3.2)
  local narrow = {}
  for _, p in ipairs(path.pts) do if p.hw < 3.2 then narrow[#narrow + 1] = string.format("%.0f", p.s) end end
  T.eq(table.concat(narrow, " "), "96 98 100", "the narrow samples")
  local _, _, meet = LM.step(LM.new(), standing(85), path, {s = 0, v = 15, halfLen = 2.3}, STYLE, 0)
  T.ok(meet and math.abs(meet.s - 82.75) < 0.5, "the meeting " .. tostring(meet and meet.s))
  T.ok(meet.narrow == true, "the route end's narrow run: narrow")
  -- a dip one node before the end (y 95, hw 3.08: two narrow samples; the end node wide): not narrow
  for _, q in ipairs(nodes) do q.hw = q.y == 95 and 3.08 or 3.3 end
  path = routePath(nodes, 3.2)
  _, _, meet = LM.step(LM.new(), standing(85), path, {s = 0, v = 15, halfLen = 2.3}, STYLE, 0)
  T.ok(meet.narrow == false, "a dip before the end: not narrow")
end)

T.test("lanemode: route nodes on another level (a road stacked above the path) support no narrow run below, "
  .. "and two narrow nodes of the own upper level are matched to it in 3D (P1g, finding 5b)", function()
  -- the driving path: north along x 1.75 (z 0, y -100 .. 100), a turn climbing to z 6, then south along
  -- x -1.25 6 m above the first leg (the upper road's centre x 0.5); hw 2.7 at y 1 and -1 on the upper leg.
  -- The route nodes (srcPts) are the roads' centres: x 0 below, x 0.5 above (1.25 m from the lower path in
  -- plan, 1.75 m from the upper one)
  local nodes, src = {}, {}
  local function add(x, y, z, hw) nodes[#nodes + 1] = {x = x, y = y, z = z, hw = hw or 3.3} end
  for y = -100, 100, 5 do
    add(1.75, y, 0)
    if math.abs(y) <= 30 then src[#src + 1] = {x = 0, y = y, z = 0, hw = 3.3} end
  end
  for y = 105, 130, 5 do add(1.75, y, (y - 100) / 20) end
  for x = 5, 30, 5 do add(1.75 + x, 130, 1.5 + x / 20) end
  for y = 125, 110, -5 do add(31.75, y, 3 + (130 - y) / 20) end
  for x = 25, 5, -5 do add(x - 1.25, 110, 4 + (30 - x) / 12.5) end
  for y = 105, -100, -5 do
    if y == 0 then
      add(-1.25, 2, 6) add(-1.25, 1, 6, 2.7) add(-1.25, -1, 6, 2.7) add(-1.25, -2, 6) -- a 3.7 m run
      src[#src + 1] = {x = 0.5, y = 1, z = 6, hw = 2.7}
      src[#src + 1] = {x = 0.5, y = -1, z = 6, hw = 2.7}
    else
      add(-1.25, y, 6)
      if math.abs(y) <= 30 then src[#src + 1] = {x = 0.5, y = y, z = 6, hw = 3.3} end
    end
  end
  local path = routePath(nodes, 3.2)
  path.srcPts = src
  -- (in plan the upper nodes are nearer the lower path: a 2D projection puts them below)
  T.ok(P.project(path, 0.5, 1).s < 150, "2D: the upper node projects onto the lower leg")
  local up = P.project(path, -1.25, 0, nil, 6)
  T.ok(up.s > 250, "the upper level's s: " .. up.s)
  local _, _, meet = LM.step(LM.new(), standing(100 + 2.25), path, {s = up.s - 100, v = 15, halfLen = 2.3}, STYLE,
    0)
  T.ok(meet and math.abs(meet.s - up.s) < 0.5, "the meeting on the upper level")
  T.ok(meet.narrow == true, "two narrow nodes of the upper level: narrow")
  -- the lower level below them (s 100): its own samples there made narrow by hand (by their own hw, no node
  -- of its own); the upper nodes 6 m above carry nothing
  for _, p in ipairs(path.pts) do
    if math.abs(p.s - 100) <= 1.5 then p.hw, p.narrow, p.lhw, p.lown = 2.7, true, 2.7, 2.7 end
  end
  _, _, meet = LM.step(LM.new(), standing(100 + 2.25), path, {s = 0, v = 15, halfLen = 2.3}, STYLE, 0)
  T.ok(meet and math.abs(meet.s - 100) < 0.5, "the meeting on the lower level")
  T.ok(meet.narrow == false, "the upper level's nodes support nothing below: not narrow")
end)

-- Codex's third review (P1j), item 6a: P1g's route end (narrow samples 96 / 98 / 100 m, the end node narrow), the
-- meeting at 79 m: the search ends at 99 m, the run under way there goes on to the route's end and counts.
T.test("lanemode: a narrow run under way at the search's end goes on beyond it (samples 96 / 98 / 100 m, the "
  .. "search ending at 99 m): narrow (P1j, item 6a)", function()
  local nodes = {}
  for y = 0, 100, 5 do nodes[#nodes + 1] = {x = 1.75, y = y, z = 0, hw = y == 100 and 2.7 or 3.3} end
  local path = routePath(nodes, 3.2)
  local _, _, meet = LM.step(LM.new(), standing(81.25), path, {s = 0, v = 15, halfLen = 2.3}, STYLE, 0)
  T.ok(meet and math.abs(meet.s - 79) < 0.5, "the meeting " .. tostring(meet and meet.s))
  T.ok(meet.narrow == true, "the run beyond the search's end: narrow")
  -- (a run that ends within the search stays as it was: P1g's dip before the end, not narrow)
  for _, q in ipairs(nodes) do q.hw = q.y == 95 and 3.08 or 3.3 end
  path = routePath(nodes, 3.2)
  _, _, meet = LM.step(LM.new(), standing(81.25), path, {s = 0, v = 15, halfLen = 2.3}, STYLE, 0)
  T.ok(meet.narrow == false, "a dip before the end: not narrow")
end)

-- Item 6b: an overpass where the 3D nearest segment is the wrong level: the driving path north along x 1.75 at
-- z 0, a loop climbing to z 2.6, then south along x -1.25 at z 2.6 (3 m beside the lower leg in plan, 2.6 m above
-- it). The upper road's centre nodes lie at x 1.75, z 2.6: 3 m from the own upper line, 2.6 m right above the lower
-- leg (nearer in 3D). Two of them narrow (hw 2.7) around y 0 carry the upper leg's 4 m narrow run.
T.test("lanemode: route nodes 3 m beside the own upper line and 2.6 m above the lower leg are matched to the upper "
  .. "line (the segment nearest within NARROW_DZ in height), their narrow run counts (P1j, item 6b)", function()
  local nodes, src = {}, {}
  local function add(x, y, z, hw) nodes[#nodes + 1] = {x = x, y = y, z = z, hw = hw or 3.3} end
  for y = -100, 100, 5 do add(1.75, y, 0) end
  local loop = {}
  for y = 105, 130, 5 do loop[#loop + 1] = {1.75, y} end
  for x = 5, 30, 5 do loop[#loop + 1] = {1.75 + x, 130} end
  for y = 125, 110, -5 do loop[#loop + 1] = {31.75, y} end
  for x = 25, 5, -5 do loop[#loop + 1] = {x - 1.25, 110} end
  for k, q in ipairs(loop) do add(q[1], q[2], 2.6 * k / #loop) end
  for y = 105, -100, -5 do
    if y == 0 then
      -- (a 4 m run of three samples narrow by their own hw, shorter than NARROW_RUN_M: the nodes must carry it)
      add(-1.25, 2, 2.6, 3.1) add(-1.25, 1, 2.6, 2.7) add(-1.25, -1, 2.6, 2.7) add(-1.25, -2, 2.6, 3.1)
      src[#src + 1] = {x = 1.75, y = 1, z = 2.6, hw = 2.7}
      src[#src + 1] = {x = 1.75, y = -1, z = 2.6, hw = 2.7}
    else
      add(-1.25, y, 2.6)
      if math.abs(y) <= 30 then src[#src + 1] = {x = 1.75, y = y, z = 2.6, hw = 3.3} end
    end
  end
  local path = routePath(nodes, 3.2)
  path.srcPts = src
  -- (the case: the 3D projection of an upper node picks the lower leg)
  T.ok(P.project(path, 1.75, 1, nil, 2.6).s < 150, "3D: the upper node projects onto the lower leg")
  local up = P.project(path, -1.25, 0, nil, 2.6)
  T.ok(up.s > 250, "the upper level's s: " .. up.s)
  local _, _, meet = LM.step(LM.new(), standing(100 + 2.25), path, {s = up.s - 100, v = 15, halfLen = 2.3}, STYLE,
    0)
  T.ok(meet and math.abs(meet.s - up.s) < 0.5, "the meeting on the upper level")
  local run = {}
  for _, p in ipairs(path.pts) do
    if math.abs(p.s - up.s) <= 6 and p.hw < 3.2 then run[#run + 1] = p.s end
  end
  T.ok(#run >= 2 and run[#run] - run[1] < LM.NARROW_RUN_M, "a run shorter than NARROW_RUN_M: " .. #run .. " samples, "
    .. tostring(run[#run] and run[#run] - run[1]) .. " m")
  T.ok(meet.narrow == true, "the upper road's two narrow nodes carry its run: narrow")
end)
