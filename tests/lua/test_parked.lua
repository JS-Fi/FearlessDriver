-- fearless/parked (docs/v0.4-traffic-plan.md 5, 10.4): a parked car ahead as
-- a synthetic cell probe for fearless/evader, pure: a straight road along +x
-- (one lane each way, hw 3.5; lat > 0 = right = y < 0), the route window
-- built from the road's centre, traffic state built with fearless/traffic
-- track / project / classify as fearless_vtraffic does.
local T = require("testlib")
local E = require("env")

local env = E.newEnv({})
local PK = env.require("fearless/parked")
local TR = env.require("fearless/traffic")
local EV = env.require("fearless/evade")
local P = env.require("fearless/path")
local STY = env.require("fearless/style")
local PR = env.require("fearless/probe")

local abs = math.abs
local HW = 3.5
local HALF = 0.925 -- fake_car.lua's half-width

local CENTRE = {}
for x = -50, 600, 5 do CENTRE[#CENTRE + 1] = {x = x, y = 0, z = 0, hw = HW, lf = 1, lb = 1} end
local WIN = P.build(CENTRE, {smoothIter = 0, smoothZIter = 0})
WIN.srcPts = CENTRE
local S0 = 50 -- the rear axle at x = 0
local EGO = {s = S0, front = 3.7}

local function car(id, x, y, o)
  o = o or {}
  local v = o.v or 0
  local dx = o.back and -1 or 1 -- o.back: facing the other way (an oncoming car)
  return {id = id, pos = {x = x, y = y, z = 0}, vel = {x = dx * v, y = 0, z = 0}, dir = {x = dx, y = 0, z = 0},
    len = 4.5, wid = 1.9, parked = o.parked ~= false, damage = 0}
end

local function traffic(list)
  local S = TR.new(STY.fearless)
  TR.track(S, list, 0)
  TR.project(S, CENTRE, {x = 1.4, y = 0, z = 0, halfLen = 2.3})
  TR.classify(S)
  return S
end

-- The evader's candidates of a probe (planBegin: gaps, then candidates on
-- the road's half-width at the near face).
local function candidates(obs)
  local gaps = EV.gaps(obs.probe.cells, {hits = obs.probe.hits})
  return EV.candidates(gaps, {halfWidth = HALF, hw = HW, hwL = HW, hwR = HW, lat0 = 0}), gaps
end

T.test("parked: one parked car on the right -> a probe with a gap on the left that fits", function()
  -- its right side 0.15 m from the edge: d 2.4, body y -3.35 .. -1.45
  local S = traffic({car(7, 60, -2.4)})
  T.eq(S.tracks[7].class, "parked", "class")
  local obs = PK.probe(S, WIN, EGO, {now = 12})
  T.ok(obs, "a probe")
  T.eq(obs.id, "veh:7", "the id") T.eq(obs.track, 7, "the track") T.eq(PK.trackOf(obs.id), 7, "trackOf")
  T.eq(obs.retry, true, "never final") T.eq(obs.src, "traffic", "src") T.eq(obs.t, 12, "the clock")
  local pb = obs.probe
  T.eq(pb.state, "done", "done") T.eq(pb.mapped, true, "mapped") T.eq(pb.own, true, "own")
  T.eq(pb.long, false, "not long")
  -- the faces: x 57.75 .. 62.25 = s 107.75 .. 112.25, padded 0.2
  T.ok(abs(pb.sFront - 107.55) < 1e-6 and abs(pb.sBack - 112.45) < 1e-6, "faces " .. pb.sFront .. " " .. pb.sBack)
  T.ok(abs(obs.d - (107.55 - 53.7)) < 1e-6, "d: own front to the near face")
  T.ok(abs(obs.lat - 2.4) < 1e-6, "lat") T.ok(abs(pb.hits[1] - 2.4) < 1e-6, "the hit at its centre")
  T.eq(#pb.runs, 1, "one run")
  T.ok(abs(pb.runs[1].lo - 1.25) < 1e-6 and abs(pb.runs[1].hi - 3.55) < 1e-6, "the run padded")
  T.eq(pb.cells[1].state, "unk", "unknown beyond the left edge")
  T.eq(pb.cells[#pb.cells].state, "unk", "and the right one")
  T.ok(abs(pb.cells[2].lat + HW) < 1e-9 and abs(pb.cells[#pb.cells - 1].lat - HW) < 1e-9, "cells edge to edge")
  local cands = candidates(obs)
  T.ok(#cands > 0, "a candidate")
  T.ok(cands[1].off < 0 and cands[1].side == "L" and not cands[1].shoulder, "on the left, on the road: "
    .. cands[1].off)
  for _, c in ipairs(cands) do T.ok(c.off < 0, "no candidate on the right") end
end)

T.test("parked: two one after the other -> two ids in order (the first skipped once decided)", function()
  local S = traffic({car(9, 120, -2.4), car(4, 60, 2.4)})
  local a = PK.probe(S, WIN, EGO)
  T.eq(a.id, "veh:4", "the nearer first")
  T.eq(#a.probe.runs, 1, "the second is not on its stretch")
  local b = PK.probe(S, WIN, EGO, {skip = {[a.id] = true}})
  T.eq(b.id, "veh:9", "then the farther one")
  T.ok(b.d > a.d, "farther")
  local c = PK.probe(S, WIN, EGO, {skip = function(id) return id == "veh:4" or id == "veh:9" end})
  T.eq(c, nil, "both skipped: none")
  T.ok(#candidates(a) > 0 and #candidates(b) > 0, "each fits")
  -- by track id as well
  T.eq(PK.probe(S, WIN, EGO, {skip = {[4] = true}}).id, "veh:9", "skip by track id")
end)

T.test("parked: one on each side over the same stretch -> one probe, no gap wide enough", function()
  local S = traffic({car(1, 60, -2.25), car(2, 61, 2.25)})
  T.eq(S.tracks[1].class, "parked", "class 1") T.eq(S.tracks[2].class, "parked", "class 2")
  local obs = PK.probe(S, WIN, EGO)
  T.eq(obs.id, "veh:1", "the nearer near face (x 57.75 vs the left one's 58.75)")
  T.eq(#obs.probe.runs, 2, "both cars block its cells")
  T.deepEq(obs.members, {2, 1}, "members by lat (the left one first)")
  T.ok(abs(obs.probe.sBack - (63.25 + 50 + 0.2)) < 1e-6, "sBack: the farthest far face")
  local cands, gaps = candidates(obs)
  T.eq(#cands, 0, "no gap the car fits: " .. #gaps .. " gaps")
end)

T.test("parked: behind, alongside or beyond the reach -> nil; a stopped car in its lane is no parked car", function()
  T.eq(PK.probe(traffic({car(1, -20, -2.4)}), WIN, EGO), nil, "behind")
  T.eq(PK.probe(traffic({car(1, 3, -2.4)}), WIN, EGO), nil, "alongside: its near face behind the own front")
  T.eq(PK.probe(traffic({car(1, 500, -2.4)}), WIN, EGO), nil, "beyond cons.LOCAL_REACH")
  T.ok(PK.probe(traffic({car(1, 500, -2.4)}), WIN, EGO, {reach = 500}), "within a longer reach")
  local S = traffic({car(1, 60, -1.75, {parked = false})})
  T.eq(S.tracks[1].class, "stopped", "class")
  T.eq(PK.probe(S, WIN, EGO), nil, "stopped in the lane centre: not parked")
  -- a parked car well off the road (beyond the edge) is no obstacle
  S = traffic({car(1, 60, -6.0)})
  T.eq(S.tracks[1].class, "parked", "parked off the road")
  T.eq(PK.probe(S, WIN, EGO), nil, "off the road")
end)

T.test("parked: a parked car that started to move (a lead now) is no probe", function()
  local S = traffic({car(1, 60, -2.4, {parked = true, v = 5})})
  T.ok(S.tracks[1].class ~= "parked", "class " .. tostring(S.tracks[1].class))
  T.eq(PK.probe(S, WIN, EGO), nil, "none")
end)

-- 0.4.2 9b B2 (docs/v0.4.2-meet-plan.md 4.3, 8.2, 8.4) -------------------------------------------

T.test("parked: cells without a shoulder are the road's alone (bit-identical), with one they reach it", function()
  local boxes = {{lo = -1.0, hi = 0.4}, {lo = 3.2, hi = 3.5}}
  local a, b, c = PK.cells(2.8, 2.8, 0.25, boxes), PK.cells(2.8, 2.8, 0.25, boxes, nil),
    PK.cells(2.8, 2.8, 0.25, boxes, {shoulder = 0})
  T.deepEq(b, a, "nil opts") T.deepEq(c, a, "a zero shoulder")
  T.eq(#a, 23 + 1 + 2, "n + 1 cells and one unk beyond each edge")
  T.eq(a[1].state, "unk", "unk beyond the left edge") T.eq(a[#a].state, "unk", "and the right one")
  for i = 2, #a - 1 do T.ok(abs(a[i].lat) <= 2.8 + 1e-9, "on the road: " .. a[i].lat) end
  local w = PK.cells(2.8, 2.8, 0.25, boxes, {shoulder = 1.0})
  local dl = 5.6 / 23
  local k = math.floor(1.0 / dl + 1e-9)
  T.eq(#w, #a + 2 * k, "k cells more on each side: " .. k)
  T.eq(w[1].state, "unk", "unk beyond the left shoulder") T.eq(w[#w].state, "unk", "and the right one")
  T.ok(abs(w[#w].lat - (2.8 + (k + 1) * dl)) < 1e-9, "the unk one spacing past the shoulder's last cell")
  T.ok(abs(w[#w - 1].lat - (2.8 + k * dl)) < 1e-9 and w[#w - 1].lat <= 3.8 + 1e-9, "within the shoulder")
  -- the road's cells unchanged
  for i = 2, #a - 1 do T.deepEq(w[i + k], a[i], "road cell " .. i) end
  local occ, free = 0, 0
  for i = #w - k, #w - 1 do
    if w[i].state == "occ" then occ = occ + 1 elseif w[i].state == "free" then free = free + 1 end
  end
  T.ok(occ > 0 and free > 0, "the right shoulder: free and occupied by a box beyond the edge")
  local cap = PK.cells(2.8, 2.8, 0.25, {}, {shoulder = 99})
  T.ok(cap[#cap - 1].lat <= 2.8 + PR.P_MAX + 1e-9, "at most probe.P_MAX: " .. cap[#cap - 1].lat)
end)

-- The own line in the right lane's centre (lat 1.75 on WIN): its corridor
-- the own half-width + 0.6 each side (fearless_vown's BLOCK_PAD).
local COR = {lo = 1.75 - HALF - 0.6, hi = 1.75 + HALF + 0.6}

local function still(S, id, t)
  S.tracks[id].stillFor = t
  return S
end

T.test("parked: a car standing still 3 s in the own corridor facing the other way is a blocker (class unchanged); "
  .. "facing the own way, beside it, moving, behind, not long enough or without a corridor it is not", function()
  local S = still(traffic({car(1, 60, -1.75, {parked = false, back = true})}), 1, 3)
  T.eq(S.tracks[1].class, "stopped", "stopped in its lane")
  local obs = PK.probe(S, WIN, EGO, {corridor = COR})
  T.ok(obs and obs.id == "veh:1", "a probe for it")
  T.deepEq(obs and obs.members, {1}, "a member")
  T.eq(S.tracks[1].class, "stopped", "the class unchanged")
  T.ok(PK.probe(S, WIN, EGO, {corridor = function() return COR.lo, COR.hi end}), "a corridor function")
  T.eq(PK.probe(S, WIN, EGO), nil, "no corridor: class parked only")
  -- facing the own way: a stopped lead (a queue's last car) is the traffic wait's, not a blocker
  local L = still(traffic({car(1, 60, -1.75, {parked = false})}), 1, 10)
  T.eq(L.tracks[1].class, "stopped", "a stopped lead")
  T.eq(PK.probe(L, WIN, EGO, {corridor = COR, shoulder = PK.MEET_SHOULDER}), nil, "facing the own way")
  T.eq(PK.probe(still(traffic({car(1, 60, -1.75, {parked = false, back = true})}), 1, 2.9), WIN, EGO, {corridor = COR}), nil,
    "2.9 s: not yet")
  -- beside the corridor: in the other lane (its padded box -2.9 .. -0.6 vs 0.225 .. 3.275)
  T.eq(PK.probe(still(traffic({car(1, 60, 1.75, {parked = false, back = true})}), 1, 3), WIN, EGO, {corridor = COR}), nil,
    "beside the corridor")
  -- moving: its stillFor stays 0
  local M = traffic({car(1, 60, -1.75, {parked = false, back = true, v = 5})})
  T.eq(M.tracks[1].stillFor, 0, "a moving car is not still")
  T.eq(PK.probe(M, WIN, EGO, {corridor = COR}), nil, "moving")
  T.eq(PK.probe(still(traffic({car(1, -20, -1.75, {parked = false, back = true})}), 1, 10), WIN, EGO, {corridor = COR}), nil,
    "behind")
  T.eq(PK.probe(still(traffic({car(1, 3, -1.75, {parked = false, back = true})}), 1, 10), WIN, EGO, {corridor = COR}), nil,
    "alongside: its near face behind the own front")
end)

T.test("parked: with a shoulder every tracked car beside the blocker occupies its cells, also one wholly off "
  .. "the road; members stay the blockers", function()
  -- the blocker in the own lane; a moving car beside it on the right shoulder (lat 5.5: body 4.55 .. 6.45)
  local S = still(traffic({car(1, 60, -1.75, {parked = false, back = true}), car(2, 61, -5.5, {parked = false, v = 1})}), 1, 3)
  local function occAt(cells, lat)
    for i = 1, #cells - 1 do
      if cells[i].lat <= lat and cells[i + 1].lat >= lat then
        return cells[i].state == "occ" and cells[i + 1].state == "occ"
      end
    end
    return false
  end
  local road = PK.probe(S, WIN, EGO, {corridor = COR})
  T.ok(road, "a probe without the shoulder")
  T.eq(#road.probe.runs, 1, "the blocker's run alone")
  T.eq(road.probe.cells[#road.probe.cells].state, "unk", "unk beyond the edge")
  T.ok(road.probe.cells[#road.probe.cells].lat < 4, "no shoulder cells")
  local sh = PK.probe(S, WIN, EGO, {corridor = COR, shoulder = 4})
  T.ok(sh, "a probe with the shoulder")
  T.deepEq(sh.members, {1}, "the members: the blocker alone")
  T.eq(#sh.probe.runs, 2, "the other car's run too")
  T.ok(occAt(sh.probe.cells, 5.5), "the off-road car occupies the shoulder")
  T.ok(not occAt(sh.probe.cells, 3.9), "free between")
  T.ok(sh.probe.cells[#sh.probe.cells].lat > 7.4, "the cells reach 4 m beyond the edge")
  T.eq(sh.probe.sBack, road.probe.sBack, "sBack: the members'")
  -- the evader's candidates: the right one on the shoulder now (the road side right of the blocker is 0.55 m)
  local gaps = EV.gaps(sh.probe.cells, {hits = sh.probe.hits})
  local cands = EV.candidates(gaps, {halfWidth = HALF, hw = HW, hwL = HW, hwR = HW, lat0 = 0})
  local right = nil
  for _, c in ipairs(cands) do if c.off > 0 then right = c end end
  T.eq(right, nil, "no right candidate: the other car fills the shoulder beside it")
  local S2 = still(traffic({car(1, 60, -1.75, {parked = false, back = true})}), 1, 3)
  local sh2 = PK.probe(S2, WIN, EGO, {corridor = COR, shoulder = 4})
  cands = EV.candidates(EV.gaps(sh2.probe.cells, {hits = sh2.probe.hits}), {halfWidth = HALF, hw = HW, hwL = HW,
    hwR = HW, lat0 = 0})
  for _, c in ipairs(cands) do if c.off > 0 then right = c end end
  T.ok(right and right.shoulder, "a clear shoulder: a right candidate on it")
  local m = PK.probe(S2, WIN, EGO, {corridor = COR, shoulder = PK.MEET_SHOULDER}).probe.cells
  T.ok(m[#m - 1].lat <= HW + PK.MEET_SHOULDER + 1e-9 and m[#m - 1].lat > HW + PK.MEET_SHOULDER - 0.3,
    "MEET_SHOULDER: the last free cell " .. m[#m - 1].lat)
end)

T.test("parked: a parked car's probe gets no shoulder and no other members (bit-identical to before 9b)", function()
  -- a parked car on the right, a stopped oncoming car beside it in the other lane, a moving car on the shoulder
  local S = still(traffic({car(7, 60, -2.4), car(8, 61, 1.75, {parked = false, back = true}),
    car(9, 61, -5.5, {parked = false, v = 1})}), 8, 5)
  T.eq(S.tracks[7].class, "parked", "parked")
  local plain = PK.probe(S, WIN, EGO, {now = 3})
  local wide = PK.probe(S, WIN, EGO, {now = 3, corridor = {lo = -4, hi = 4}, shoulder = PK.MEET_SHOULDER})
  T.ok(plain and wide, "probes")
  T.deepEq(wide, plain, "identical")
  T.deepEq(wide.members, {7}, "the parked car alone")
end)

-- 0.4.3 C (Earth log 20261126_154044, ge 572-629): a standing queue's last car stood 0.7 m off its lane's
-- centre and turned "parked"; the probe made it an evader obstacle and the pass waited "busy" for good.
T.test("parked: queueSkip - a parked car directly behind a stopped car in the same lane is the queue's (no probe); "
  .. "without queueSkip, before the stopped car or beside its lateral interval it stays the probe", function()
  -- the stopped car in the own lane (lat 1.75, x 57.75 .. 62.25), the parked one behind it at lat 2.4 (x 63.75 ..)
  local S = traffic({car(1, 60, -1.75, {parked = false}), car(7, 66, -2.4)})
  T.eq(S.tracks[1].class, "stopped", "the queue car stopped")
  T.eq(S.tracks[7].class, "parked", "the last one parked")
  T.eq(PK.probe(S, WIN, EGO, {queueSkip = true}), nil, "queueSkip: behind the stopped car, no probe")
  T.eq(PK.probe(S, WIN, EGO, {queueSkip = true, corridor = COR, shoulder = PK.MEET_SHOULDER}), nil,
    "also with the corridor and the shoulder")
  local plain = PK.probe(S, WIN, EGO)
  T.ok(plain and plain.id == "veh:7", "without queueSkip: the probe as before")
  -- at the kerb before the stopped car: it is the probe
  local B = traffic({car(7, 60, -2.4), car(1, 80, -1.75, {parked = false})})
  T.eq(B.tracks[7].class, "parked", "parked before")
  local before = PK.probe(B, WIN, EGO, {queueSkip = true})
  T.ok(before and before.id == "veh:7", "before the queue car: still the probe")
  T.deepEq(before, PK.probe(B, WIN, EGO), "unchanged")
  -- behind it at the other kerb, its body clear of the stopped car's lateral interval: still the probe
  local L = traffic({car(1, 60, -1.75, {parked = false}), car(7, 70, 2.4)})
  T.eq(L.tracks[7].class, "parked", "parked on the left")
  local side = PK.probe(L, WIN, EGO, {queueSkip = true})
  T.ok(side and side.id == "veh:7", "no lateral overlap: still the probe")
end)

T.test("parked: queueSkip - a moving lead does not cover a shoulder-parked car (it stays the probe)", function()
  -- the lead at 15 m/s in the own lane (lat 1.75), a parked car behind it on the right shoulder (lat 4.0):
  -- their padded lat intervals meet by 5 cm, but a moving lead drives on (integration load test, 0.4.3 C)
  local S = traffic({car(1, 60, -1.75, {parked = false, v = 15}), car(7, 66, -4.0)})
  T.eq(S.tracks[1].class, "lead", "a moving lead")
  T.eq(S.tracks[7].class, "parked", "parked on the shoulder")
  local obs = PK.probe(S, WIN, EGO, {queueSkip = true})
  T.ok(obs and obs.id == "veh:7", "still the probe")
  -- the same on the kerb directly behind the lead (lat 2.4)
  local K = traffic({car(1, 60, -1.75, {parked = false, v = 15}), car(7, 66, -2.4)})
  local kerb = PK.probe(K, WIN, EGO, {queueSkip = true})
  T.ok(kerb and kerb.id == "veh:7", "behind a moving lead: still the probe")
end)

-- 0.4.3 fearless mode (docs/briefs/v0.4.3-fearless-standing.md; Earth log 20261126_173830 ge 1566-1619: a wreck
-- facing the own way stood 53 s in the own lane, room beside it): with opts.stuckWait a same-way car standing that
-- long in the corridor is a blocker like a parked car.
T.test("parked: stuckWait - a same-way car standing in the corridor blocks from stuckWait on; before it, without "
  .. "stuckWait, beside the corridor, skipped or behind a queue car it does not", function()
  local SW = STY.fearless.stuckWait
  T.eq(SW, 2, "the fearless style's stuckWait")
  local function stopped(t, o) return still(traffic({car(1, 60, -1.75, o or {parked = false})}), 1, t) end
  local S = stopped(SW - 0.1)
  T.eq(S.tracks[1].class, "stopped", "stopped in the own lane")
  T.eq(PK.probe(S, WIN, EGO, {corridor = COR, stuckWait = SW}), nil, "stillFor < stuckWait: no blocker")
  local B = stopped(SW)
  local obs = PK.probe(B, WIN, EGO, {corridor = COR, stuckWait = SW, shoulder = PK.MEET_SHOULDER})
  T.ok(obs and obs.id == "veh:1", "stillFor >= stuckWait: a blocker")
  T.deepEq(obs and obs.members, {1}, "a member")
  T.eq(B.tracks[1].class, "stopped", "the class unchanged")
  T.ok(obs and obs.probe.cells[#obs.probe.cells - 1].lat > HW + 1, "the shoulder's cells as for 9b's blocker")
  -- without stuckWait as before (the traffic wait's and the pass's)
  T.eq(PK.probe(B, WIN, EGO, {corridor = COR, shoulder = PK.MEET_SHOULDER}), nil, "no stuckWait: none")
  T.eq(PK.probe(stopped(10), WIN, EGO, {corridor = COR}), nil, "no stuckWait, 10 s: none")
  T.eq(PK.probe(B, WIN, EGO, {stuckWait = SW}), nil, "no corridor: none")
  -- the skip set (the pass's ids), as a table and as a function told the branch
  T.eq(PK.probe(B, WIN, EGO, {corridor = COR, stuckWait = SW, skip = {[1] = true}}), nil, "skipped: none")
  local kinds = {}
  T.eq(PK.probe(B, WIN, EGO, {corridor = COR, stuckWait = SW, skip = function(_, tid, kind)
    kinds[tid] = kind
    return true
  end}), nil, "skipped by a function: none")
  T.eq(kinds[1], "same", "the skip told the branch")
  -- a lead below STILL_V counts, a moving one does not
  local L = traffic({car(1, 60, -1.75, {parked = false, v = 0.2})})
  L.tracks[1].stillFor = SW
  T.eq(L.tracks[1].class, "stopped", "slow and own side: stopped")
  T.ok(PK.probe(L, WIN, EGO, {corridor = COR, stuckWait = SW}), "creeping below STILL_V: a blocker")
  local Mv = traffic({car(1, 60, -1.75, {parked = false, v = 5})})
  Mv.tracks[1].stillFor = SW
  T.eq(PK.probe(Mv, WIN, EGO, {corridor = COR, stuckWait = SW}), nil, "a moving lead: none")
  -- beside the corridor (standing in the other lane, facing the own way)
  T.eq(PK.probe(still(traffic({car(1, 60, 1.75, {parked = false})}), 1, SW), WIN, EGO, {corridor = COR,
    stuckWait = SW}), nil, "beside the corridor: none")
  -- a 9b other-way car is unchanged by stuckWait (BLOCK_STILL_S, not stuckWait)
  local O = stopped(SW, {parked = false, back = true})
  T.eq(PK.probe(O, WIN, EGO, {corridor = COR, stuckWait = SW}), nil, "facing the other way 2 s: 9b's 3 s rule")
  local O3 = stopped(3, {parked = false, back = true})
  T.deepEq(PK.probe(O3, WIN, EGO, {corridor = COR, stuckWait = SW}), PK.probe(O3, WIN, EGO, {corridor = COR}),
    "the 9b blocker identical with stuckWait")
  -- a standing car behind a standing queue car (queueSkip): the queue's front car is the nearest, the second one is
  -- covered (no member, reaching it means passing the first)
  local Q = traffic({car(1, 60, -1.75, {parked = false}), car(2, 66, -1.75, {parked = false})})
  still(Q, 1, SW) still(Q, 2, SW)
  local q = PK.probe(Q, WIN, EGO, {corridor = COR, stuckWait = SW, queueSkip = true})
  T.ok(q and q.id == "veh:1", "the queue's front car")
  T.deepEq(q and q.members, {1}, "the one behind is covered")
  T.eq(PK.probe(Q, WIN, EGO, {corridor = COR, stuckWait = SW, queueSkip = true, skip = {[1] = true}}), nil,
    "the front car skipped (the pass's): the covered one is no blocker either")
  -- opts.reachSame: a standing same-way car is decided from farther than reach (before the lead stop's comfort
  -- braking); a parked car still within reach only
  T.eq(PK.probe(B, WIN, EGO, {corridor = COR, stuckWait = SW, reach = 40}), nil, "beyond reach: none")
  local far = PK.probe(B, WIN, EGO, {corridor = COR, stuckWait = SW, reach = 40, reachSame = 80})
  T.ok(far and far.id == "veh:1", "within reachSame: the blocker")
  T.eq(PK.probe(B, WIN, EGO, {corridor = COR, reach = 40, reachSame = 80}), nil, "reachSame without stuckWait: none")
  local P2 = traffic({car(1, 60, -1.75)})
  P2.tracks[1].class = "parked" -- (a parked car in the own lane: its class set, the tracker's classes aside)
  T.ok(PK.probe(P2, WIN, EGO, {corridor = COR, stuckWait = SW, reach = 80}), "a parked car within reach: the blocker")
  T.eq(PK.probe(P2, WIN, EGO, {corridor = COR, stuckWait = SW, reach = 40, reachSame = 80}), nil,
    "a parked car beyond reach: none (reachSame is the same-way car's)")
end)

T.test("parked: a parked nearest with stuckWait keeps its shoulder cells, without it the road's alone", function()
  local S = traffic({car(7, 60, -2.4)})
  T.eq(S.tracks[7].class, "parked", "class")
  local function maxLat(obs)
    local m = -math.huge
    for _, c in ipairs(obs.probe.cells) do m = math.max(m, c.lat) end
    return m
  end
  local a = PK.probe(S, WIN, EGO, {now = 1, stuckWait = 2, shoulder = PK.MEET_SHOULDER})
  local b = PK.probe(S, WIN, EGO, {now = 1, shoulder = PK.MEET_SHOULDER})
  T.ok(a and b, "both probe")
  T.ok(maxLat(a) > HW + 1e-6, "with stuckWait: cells beyond the road: " .. maxLat(a))
  T.ok(maxLat(b) < HW + 1, "without: the road's alone (a margin at most): " .. maxLat(b))
  T.ok(maxLat(a) > maxLat(b) + 1, "the shoulder cells reach farther: " .. maxLat(a) .. " vs " .. maxLat(b))
end)

T.test("parked: trackOf parses only its own ids", function()
  T.eq(PK.trackOf("veh:abc"), "abc", "a string id")
  T.eq(PK.trackOf(12), nil, "a vobstacle number")
  T.eq(PK.trackOf("x:1"), nil, "another prefix")
  T.eq(#E.leaks(env), 0, "no leaked globals")
end)

-- q134: a crashed car standing across the own lane (yawed 35..145 degrees off the route: neither the pass's
-- lead cone nor the oncoming one) stopped for good. Its class is "stopped" and the pass yields it as
-- standing (VEH.passYields), so the probe has to take it as a "same" blocker; before q134 it was nobody's
-- (11.12. 0.4.23 drive: pass skip "standing" for 48 s, no evade probe at all).
T.test("parked: q134 a standing car yawed across the lane is a same-way blocker", function()
  local SW = STY.fearless.stuckWait
  local function yawed(deg, back)
    local a = math.rad(deg)
    local c = car(1, 60, -1.75, {parked = false})
    c.dir = {x = math.cos(a), y = math.sin(a), z = 0}
    local S = still(traffic({c}), 1, SW)
    return S
  end
  for _, deg in ipairs({40, 90, 140, -90}) do
    local S = yawed(deg)
    T.eq(S.tracks[1].class, "stopped", deg .. " deg: stopped")
    local obs = PK.probe(S, WIN, EGO, {corridor = COR, stuckWait = SW, shoulder = PK.MEET_SHOULDER})
    T.ok(obs and obs.id == "veh:1", deg .. " deg: a blocker")
  end
  -- unchanged: a car facing the other way keeps 9b's rule (3 s), a moving one is none
  local O = still(traffic({car(1, 60, -1.75, {parked = false, back = true})}), 1, SW)
  T.eq(PK.probe(O, WIN, EGO, {corridor = COR, stuckWait = SW}), nil, "facing the other way 2 s: 9b's 3 s rule")
end)
