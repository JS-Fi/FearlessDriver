-- fearless/cons: static obstacles as line constraints (docs/v0.3.6-line-plan.md
-- 3.5, 10; 0.3.6 subtask 8.4 part A). The bounds go through path.build's
-- opts.bounds exactly as the own driver builds its window, so the tests see
-- the stage-1 frame the module gets in the game.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local C = require("fearless/cons")
local P = require("fearless/path")
local LN = require("fearless/line")
local EV = require("fearless/evade")
local SP = require("fearless/speed")
local ED = require("fearless/edge")
local PR = require("fearless/probe")
local R = require("fake_rays")

local abs, min, max, sin, cos = math.abs, math.min, math.max, math.sin, math.cos

local CAR = {halfWidth = 0.95, front = 3.6, rear = 1.0}
local TRACK = LN.TRACK_FLOOR
-- the vown window build (PATH_HW, PATH_CORRIDOR, PATH_CORRIDOR_Z)
local BUILD = {hw = 3, corridor = 0.75, corridorZ = 0.35}
-- what the cut keeps between the car's centre and the footprint's edge
local GAP = EV.MARGIN + CAR.halfWidth + TRACK
-- the 0.3.3 road corridor on a road of half-width hw
local function road(hw) return min(hw, LN.HW_MAX) - CAR.halfWidth - LN.EDGE_MARGIN end

-- Raw route nodes every 5 m along +x from x0 to x1 (y = 0, z = 0).
local function straight(x0, x1, hw)
  local pts = {}
  for x = x0, x1, 5 do pts[#pts + 1] = {x = x, y = 0, z = 0, hw = hw or 4} end
  return pts
end

-- Raw route nodes every 5 m on a right-hand arc of radius r from arc length
-- u0 to u1 (starting at the origin heading +x; centre (0, -r)).
local function arc(r, u0, u1, hw)
  local pts = {}
  for u = u0, u1, 5 do
    pts[#pts + 1] = {x = r * sin(u / r), y = -r * (1 - cos(u / r)), z = 0, hw = hw or 4}
  end
  return pts
end

-- The route itself (no smoothing): places obstacles by route s and lat.
local function ref(nodes) return P.build(nodes, {hw = 3, smoothIter = 0, smoothZIter = 0}) end

local function at(rp, s, lat)
  local p = P.pointAt(rp, s)
  return {x = p.x + lat * p.ty, y = p.y - lat * p.tx}
end

-- A constraint: the box [s0, s1] x [l0, l1] on route rp, passed on side.
local function box(rp, side, s0, s1, l0, l1, extra)
  local c = {id = 1, side = side, footprint = {{at(rp, s0, l0), at(rp, s0, l1), at(rp, s1, l1), at(rp, s1, l0)}},
    front = at(rp, s0, (l0 + l1) / 2), back = at(rp, s1, (l0 + l1) / 2), lat = {l = l0, r = l1}}
  for k, v in pairs(extra or {}) do c[k] = v end
  return c
end

-- The window built with the constraints (lineFn nil = centre mode).
local function build(nodes, list, lineFn, opts)
  local fn, res = C.bounds(lineFn, list, CAR, TRACK, opts)
  local o = {bounds = fn}
  for k, v in pairs(BUILD) do o[k] = v end
  return P.build(nodes, o), res
end

-- The line's offset from the raw route never leaves the bounds (blo, bhi
-- of the stage-1 samples are on the path's samples).
local function withinBounds(path, tol)
  for _, p in ipairs(path.pts) do
    if p.dev < p.blo - tol or p.dev > p.bhi + tol then return false, p.s end
  end
  return true
end

-- Projection -----------------------------------------------------------------

T.test("cons: centre mode, a box right of the centre on a straight: the cut, the corridor, the line", function()
  local nodes = straight(0, 600, 4)
  local rp = ref(nodes)
  local c = box(rp, "left", 200, 201, 0.2, 1.4)
  local path, res = build(nodes, {c})
  T.eq(res.ok, true, "applied: " .. tostring(res.why))
  T.eq(path.line.ok, true, "the line solved: " .. tostring(path.line.why))
  local sp = res.info.spans[1]
  T.near(sp.sA, 200 - CAR.front - EV.FACE_GAP, 1e-6, "influence start: front face - front - FACE_GAP")
  T.near(sp.sB, 201 + CAR.rear + EV.FACE_GAP, 1e-6, "influence end: back face + rear + FACE_GAP")
  T.near(sp.cap, 0.2 - GAP, 1e-6, "hi = left edge - MARGIN - halfWidth - track")
  local wide, slopeOk = road(4), true
  for i, p in ipairs(path.pts) do
    if p.s >= sp.sA and p.s <= sp.sB then
      T.near(p.bhi, 0.2 - GAP, 1e-6, "cut at s " .. p.s)
      T.ok(p.dev <= p.bhi + 1e-6, "the line passes left of the box at s " .. p.s)
    end
    if p.s < sp.sA - sp.reach - sp.taper - 1 or p.s > sp.sB + sp.reach + sp.taper + 1 then
      T.near(p.blo, -LN.CENTRE, 1e-12, "centre outside the corridor (lo) at s " .. p.s)
      T.near(p.bhi, LN.CENTRE, 1e-12, "centre outside the corridor (hi) at s " .. p.s)
    end
    if p.s >= sp.sA - 10 and p.s <= sp.sA then
      T.near(p.blo, -wide, 1e-9, "the 0.3.3 road corridor before the obstacle at s " .. p.s)
    end
    local q = path.pts[i - 1]
    if q and not (p.s >= sp.sA - 2 and q.s <= sp.sB + 2) then
      if abs(p.blo - q.blo) > LN.BOUND_SLOPE * (p.s - q.s) + 1e-9 then slopeOk = false end
    end
  end
  T.ok(slopeOk, "the corridor widens by at most BOUND_SLOPE")
  T.ok(withinBounds(path, 1e-6), "the line within the bounds")
  local ok, why, info = C.validate(path, {c}, CAR)
  T.eq(ok, true, "validated: " .. tostring(why))
  T.ok(why.minGap >= EV.MARGIN + TRACK - 0.05, string.format("clearance %.2f m", why.minGap))
  T.eq(info, nil)
end)

T.test("cons: the corridor reaches back to c.from (the car at the decision), never shorter than reach", function()
  local nodes = straight(0, 600, 4)
  local rp = ref(nodes)
  local wide = road(4)
  -- from 100 m: the full width from there to the obstacle, the taper before it
  local c = box(rp, "left", 200, 201, 0.2, 1.4, {from = at(rp, 100, 0.3)})
  local path, res = build(nodes, {c})
  T.eq(res.ok, true, "applied: " .. tostring(res.why))
  local sp = res.info.spans[1]
  T.near(sp.s0, 100, 0.05, "the corridor starts at c.from's place")
  T.ok(sp.s0 < sp.sA - sp.reach - 1, "before influence - reach")
  local full, outside = true, true
  for _, p in ipairs(path.pts) do
    if p.s >= sp.s0 + 0.5 and p.s <= sp.sA - 3 then
      if abs(p.blo + wide) > 1e-9 or abs(p.bhi - wide) > 1e-9 then full = false end
    end
    if p.s < sp.s0 - sp.taper - 1 and (abs(p.blo + LN.CENTRE) > 1e-12 or abs(p.bhi - LN.CENTRE) > 1e-12) then
      outside = false
    end
  end
  T.ok(full, "the 0.3.3 road corridor over all of [from, influence]")
  T.ok(outside, "centre before from - taper")
  T.eq(C.validate(path, {c}, CAR), true, "validated from c.from")
  -- from inside the usual corridor: s0 = sA - reach
  local c2 = box(rp, "left", 200, 201, 0.2, 1.4, {from = at(rp, 180, 0)})
  local _, res2 = build(nodes, {c2})
  local sp2 = res2.info.spans[1]
  T.near(sp2.s0, sp2.sA - sp2.reach, 1e-9, "a later c.from leaves sA - reach")
  -- from before the window: its start
  local c3 = box(rp, "left", 200, 201, 0.2, 1.4, {from = {x = -30, y = 0}})
  local _, res3 = build(nodes, {c3})
  T.near(res3.info.spans[1].s0, 0, 1e-6, "a c.from before the window: the window's start")
  -- no from, a broken from: sA - reach
  for _, f in ipairs({false, {x = 0 / 0, y = 0}}) do
    local c4 = box(rp, "left", 200, 201, 0.2, 1.4, {from = f or nil})
    local _, res4 = build(nodes, {c4})
    local sp4 = res4.info.spans[1]
    T.near(sp4.s0, sp4.sA - sp4.reach, 1e-9, "no usable c.from: sA - reach")
  end
end)

T.test("q135 cons: a pass outside the old width solves and validates on a counted road", function()
  local nodes = straight(0, 200, 7.6)
  local c = box(ref(nodes), "right", 95, 105, -1, 4.3)
  local _, old = build(nodes, {c})
  T.eq(old.ok, false, "unknown counts retain the old corridor")

  for _, p in ipairs(nodes) do p.lf, p.lb = 2, 2 end
  local path, res = build(nodes, {c})
  T.eq(res.ok, true, "the pass fits in the wider corridor")
  T.eq(path.line.ok, true, "the wider line solves")
  T.ok(P.project(path, 100, 0).lat < -5.6, "the pass uses the added width")
  local ok, why = C.validate(path, {c}, CAR)
  T.eq(ok, true, "the swept body stays within the new cap: " .. tostring(why))

  local clipped = C.localPts(nodes, ref(nodes), 100, 50)
  T.near(LN.hwMax(clipped[1]), 7.6, 1e-12, "keep the wider cap at the clipped start")
  T.near(LN.hwMax(clipped[#clipped]), 7.6, 1e-12, "keep the wider cap at the clipped end")
  for _, p in ipairs(nodes) do p.lf, p.lb = 1, 1 end
  clipped = C.localPts(nodes, ref(nodes), 100, 50)
  T.eq(clipped[1].lf, nil, "keep legacy lane entry at a clipped start")
end)

T.test("cons: full mode wraps line.bounds, a right pass mirrors it, line.bounds unchanged outside", function()
  local nodes = straight(0, 600, 4)
  local rp = ref(nodes)
  local c = box(rp, "right", 300, 301.5, -1.4, -0.2)
  local path, res = build(nodes, {c}, LN.bounds("full", CAR))
  T.eq(res.ok, true, "applied: " .. tostring(res.why))
  T.eq(path.line.ok, true, "solved: " .. tostring(path.line.why))
  local sp = res.info.spans[1]
  T.near(sp.cap, -0.2 + GAP, 1e-6, "lo = right edge + MARGIN + halfWidth + track")
  local full = road(4) - LN.track(nil, 0)
  for _, p in ipairs(path.pts) do
    if p.s >= sp.sA and p.s <= sp.sB then T.near(p.blo, -0.2 + GAP, 1e-6, "cut at " .. p.s) end
    if p.s < sp.sA - sp.reach - sp.taper - 1 or p.s > sp.sB + sp.reach + sp.taper + 1 then
      if p.s > 20 and p.s < 580 then
        T.near(p.bhi, full, 1e-9, "line.bounds' full road at " .. p.s)
        T.near(p.blo, -full, 1e-9, "line.bounds' full road at " .. p.s)
      end
    elseif p.s >= sp.sB + 5 and p.s <= sp.sB + 10 then
      T.near(p.bhi, road(4), 1e-9, "the corridor is the 0.3.3 one (no tracking allowance) at " .. p.s)
    end
  end
  T.ok(withinBounds(path, 1e-6), "the line within the bounds")
  T.eq((C.validate(path, {c}, CAR)), true, "validated")
end)

T.test("cons: a bend R 100 and a window shifted by 2 m give the same cut (+-0.05 m)", function()
  local function run(u0)
    local nodes = arc(100, u0, u0 + 450, 4)
    local rp = ref(arc(100, 0, 450, 4))
    -- inside of the right-hand bend (lat > 0), passed on the outside
    local c = box(rp, "left", 150, 151, 0.3, 1.3)
    local path, res = build(nodes, {c})
    return path, res, c
  end
  local pA, rA, c = run(0)
  local pB, rB = run(2)
  T.eq(rA.ok and rB.ok, true, "both applied")
  T.eq(pA.line.ok and pB.line.ok, true, "both solved")
  local a, b = rA.info.spans[1], rB.info.spans[1]
  T.near(a.cap, b.cap, 0.05, string.format("the same cut: %.3f vs %.3f", a.cap, b.cap))
  T.near(a.cap, 0.3 - GAP, 0.05, "the cut from the footprint's left edge")
  T.near(a.sA - b.sA, 2, 0.05, "the influence interval stays in place (start)")
  T.near(a.sB - b.sB, 2, 0.05, "the influence interval stays in place (end)")
  T.ok(withinBounds(pA, 1e-6) and withinBounds(pB, 1e-6), "both lines within their bounds")
  T.eq((C.validate(pA, {c}, CAR)), true, "A validated")
  T.eq((C.validate(pB, {c}, CAR)), true, "B validated")
end)

T.test("cons: a box at the centre is passed on either side; a footprint wider than the road is empty", function()
  local nodes = straight(0, 600, 4)
  local rp = ref(nodes)
  for _, side in ipairs({"left", "right"}) do
    local c = box(rp, side, 250, 251, -0.5, 0.5)
    local path, res = build(nodes, {c})
    T.eq(res.ok and path.line.ok, true, side .. ": solved")
    local ok, why = C.validate(path, {c}, CAR)
    T.eq(ok, true, side .. ": validated " .. tostring(why))
    local p = P.pointAt(path, 250.5)
    local pr = P.project(path, p.x, p.y)
    local dev = path.pts[pr.i].dev
    T.ok(side == "left" and dev <= -0.5 - GAP + 1e-3 or side == "right" and dev >= 0.5 + GAP - 1e-3,
      string.format("%s: the line at the box %.2f", side, dev))
  end
  -- the box leaves less than the car on the left: hi < the corridor's lo
  local c = box(rp, "left", 250, 251, -2, 1.5)
  local path, res = build(nodes, {c})
  T.eq(res.ok, false, "not applied")
  T.eq(res.why, "empty", "empty bounds")
  T.eq(path.line.ok, false, "no line choice")
  T.eq(path.line.why, "bounds", "path.build reports the bounds")
  local pts = P.build(nodes, BUILD).pts
  local ok, why, info = C.apply(pts, nil, nil, {c}, CAR, TRACK)
  T.eq(ok, false) T.eq(why, "empty") T.ok(info.s >= 240 and info.s <= 255, "at the box")
end)

T.test("cons: a footprint off the window is unprojected; bad input", function()
  local nodes = straight(0, 600, 4)
  local rp = ref(straight(-200, 900, 4))
  local pts = P.build(nodes, BUILD).pts
  local cases = {
    {"beyond the window's end", box(rp, "left", 950, 951, 0.2, 1.4)},
    {"before the window's start", box(rp, "left", 160, 161, 0.2, 1.4)}, -- rp starts at x = -200
    {"far from the route", box(rp, "left", 400, 401, 30, 31)},
  }
  for _, case in ipairs(cases) do
    local ok, why = C.apply(pts, nil, nil, {case[2]}, CAR, TRACK)
    T.eq(ok, false, case[1]) T.eq(why, "unprojected", case[1])
  end
  T.eq(select(2, C.apply(pts, nil, nil, {box(rp, "up", 400, 401, 0, 1)}, CAR, TRACK)), "constraint", "bad side")
  T.eq(select(2, C.apply(pts, nil, nil, {}, {halfWidth = 1}, TRACK)), "car", "a car without front/rear")
  T.eq(select(2, C.apply(pts, {}, nil, {}, CAR, TRACK)), "bounds", "lo without hi")
  local ok, lo, hi = C.apply(pts, nil, nil, {}, CAR, TRACK)
  T.eq(ok, true, "no constraints: centre bounds")
  T.near(lo[10], -LN.CENTRE, 0) T.near(hi[10], LN.CENTRE, 0)
end)

T.test("cons: a side the edge map found bad is not widened", function()
  local nodes = straight(0, 600, 4)
  local rp = ref(nodes)
  local c = box(rp, "left", 200, 201, 0.2, 1.4)
  local map = ED.newMap()
  -- the right edge (y < 0) bad around x 180
  ED.record(map, 180, -(4 - LN.EDGE_MARGIN), 0, -1, false, "ditch", 180, "right")
  local path, res = build(nodes, {c}, nil, {edgeMap = map})
  T.eq(res.ok and path.line.ok, true, "solved")
  for _, p in ipairs(path.pts) do
    if p.s >= 175 and p.s <= 185 then
      T.near(p.bhi, LN.CENTRE, 1e-9, "the bad right side stays CENTRE at " .. p.s)
      T.near(p.blo, -road(4), 1e-9, "the left side widens at " .. p.s)
    end
  end
  -- the bad side is the one the car must pass on: no room
  local cr = box(rp, "right", 200, 201, -1.4, -0.2)
  local _, res2 = build(nodes, {cr}, nil, {edgeMap = map})
  T.eq(res2.why, "empty", "passing on the bad side does not fit")
end)

T.test("cons: a shoulder candidate widens to the 0.3.3 limit, an accepted strip holds the line", function()
  local nodes = straight(0, 600, 3)
  local rp = ref(nodes)
  -- a box across the whole road but the right shoulder
  local base = box(rp, "right", 300, 301, -1.5, 1.9)
  local _, res = build(nodes, {base})
  T.eq(res.why, "empty", "on the road it does not fit")
  local c = box(rp, "right", 300, 301, -1.5, 1.9, {shoulder = true})
  local path, res2 = build(nodes, {c})
  T.eq(res2.ok and path.line.ok, true, "over the shoulder: solved " .. tostring(res2.why))
  local shoulderMax = 3 + PR.P_MAX - CAR.halfWidth - EV.MARGIN
  local seen = false
  for _, p in ipairs(path.pts) do
    if p.s >= 290 and p.s <= 295 then
      T.near(p.bhi, shoulderMax, 1e-9, "the shoulder side reaches the cell probe's limit")
      seen = true
    end
  end
  T.ok(seen, "samples checked")
  T.eq(c.kerbProbe, nil, "a side with road room: no kerb chords (PF fix 2)")
  local ok, why, info = C.validate(path, {c}, CAR)
  T.eq(ok, true, "validated with the shoulder allowance: " .. tostring(why) .. " " .. tostring(info and info.lat))
  T.eq((C.validate(path, {base}, CAR)), false, "without the shoulder flag the corners leave the road")
  -- the accepted strip: the solved line over the corridor, in world coordinates
  local strip = {}
  for _, p in ipairs(path.pts) do
    if p.s >= 200 and p.s <= 400 then strip[#strip + 1] = {x = p.x, y = p.y, z = p.z} end
  end
  local cs = box(rp, "right", 300, 301, -1.5, 1.9, {shoulder = true, strip = {pts = strip, side = "right", outer = 1.25}})
  local p2, res3 = build(nodes, {cs})
  T.eq(res3.ok and p2.line.ok, true, "rebuilt with the strip: " .. tostring(res3.why))
  local byS = {}
  for _, p in ipairs(path.pts) do byS[math.floor(p.s + 0.5)] = p.dev end
  for _, p in ipairs(p2.pts) do
    local old = byS[math.floor(p.s + 0.5)]
    if old and p.s >= 230 and p.s <= 370 then
      T.ok(p.bhi <= max(road(3), old + C.STRIP_SLACK) + 1e-6,
        string.format("the shoulder side within the strip at %.0f (%.2f, line %.2f)", p.s, p.bhi, old))
    end
  end
  T.eq((C.validate(p2, {cs}, CAR)), true, "validated on the strip")
end)

-- 0.4.5 PF fix 1 (log _224815_2): a sign on an island nose. The window runs
-- over the nose (route nodes ~19 m apart, hw 1.2 / 1.2 / 2.8 / 1.2 / 3.3);
-- the road room (hw - half - EDGE_MARGIN) is 0 at hw 1.2, so a shoulder
-- candidate's side was never widened (only an edge-map bad side may stay
-- closed): the left pass was "empty" and never ground-probed.
local function noseNodes()
  local hws = {[13] = 1.2, [14] = 1.2, [15] = 2.8, [16] = 1.2, [17] = 3.3}
  local nodes = {}
  for k = 0, 32 do nodes[#nodes + 1] = {x = 19 * k, y = 0, z = 0, hw = hws[k] or 3.3} end
  return nodes
end

T.test("cons: a shoulder candidate past a pole on a narrow island nose widens the side (not bad)", function()
  local nodes = noseNodes()
  local rp = ref(nodes)
  -- a 0.3 m pole at lateral 0.06, 3.7 m after the hw 2.8 node (x 285)
  local s0 = 285 + 3.7
  local base = box(rp, "left", s0 - 0.15, s0 + 0.15, -0.09, 0.21)
  local _, res = build(nodes, {base})
  T.eq(res.why, "empty", "on the narrow road it does not fit: " .. tostring(res.why))
  T.ok(res.info and res.info.i and res.info.s, "the failing sample is reported")
  local c = box(rp, "left", s0 - 0.15, s0 + 0.15, -0.09, 0.21, {shoulder = true})
  local path, res2 = build(nodes, {c})
  T.eq(res2.ok and path.line and path.line.ok, true, "the left shoulder pass solves: " .. tostring(res2.why))
  if not (res2.ok and path.line and path.line.ok) then return end
  local worst = -math.huge
  for _, p in ipairs(path.pts) do
    if p.s >= s0 - CAR.front - EV.FACE_GAP and p.s <= s0 + CAR.rear + EV.FACE_GAP then
      worst = max(worst, p.dev)
    end
  end
  T.ok(worst <= -(0.09 + GAP) + 1e-6, string.format("the line >= %.2f m left of the pole (%.2f)", 0.09 + GAP, worst))
  T.ok(worst <= -1.8 + 1e-6, string.format("the line >= 1.8 m left at the pole (%.2f)", worst))
  T.eq((C.validate(path, {c}, CAR)), true, "validated with the shoulder allowance")
  -- (PF fix 2) the evader's swept probe of the line over flat ground beside the
  -- pole, its low kerb chords included: accepted
  local line = {}
  for _, p in ipairs(path.pts) do
    if p.s >= s0 - 40 and p.s <= s0 + 40 then line[#line + 1] = {x = p.x, y = p.y, z = p.z or 0} end
  end
  local world = R.newWorld()
  R.addPole(world, {x = s0, y = -0.06, r = 0.15, z0 = 0, z1 = 2})
  T.eq(c.kerbProbe, true, "the side opened with no road room asks for the kerb chords")
  local gp = PR.newGround(line, CAR.halfWidth, {rng = function() return 0.5 end, swept = C.SWEPT_PAD, kerb = true})
  local cast = R.caster(world)
  for _ = 1, 1000 do
    if gp.state ~= "probing" then break end
    PR.stepGround(gp, cast, 120)
  end
  local g = PR.groundResult(gp)
  T.eq(g.ok, true, "the swept probe over flat ground passes: " .. tostring(g.reason))
  -- the left edge marked bad by the edge map: the side stays closed
  local map = ED.newMap()
  for x = 200, 380, 5 do
    local hw = P.pointAt(rp, x).hw or 3.3
    ED.record(map, x, hw - LN.EDGE_MARGIN, 0, 1, false, "ditch", x, "left")
  end
  local _, res3 = build(nodes, {c}, nil, {edgeMap = map})
  T.eq(res3.why, "empty", "a bad left edge: still empty (then the stop)")
  T.eq(res3.info and res3.info.bad and res3.info.bad:find("L", 1, true) ~= nil, true,
    "the failing sample reports the bad left side: " .. tostring(res3.info and res3.info.bad))
end)

-- Validation -----------------------------------------------------------------

T.test("cons: validate finds a hit, a corner off the road and an unprojected footprint", function()
  local nodes = straight(0, 600, 4)
  local rp = ref(nodes)
  local c = box(rp, "left", 200, 201, 0.2, 1.4)
  -- the centre line drives through the box
  local centre = P.build(nodes, BUILD)
  local ok, why, info = C.validate(centre, {c}, CAR)
  T.eq(ok, false) T.eq(why, "clear", "the centre line hits the box")
  T.eq(info.id, 1) T.near(info.gap, 0, 1e-9, "touching")
  -- the evasion's line on a road narrower than it was built for
  local path = build(nodes, {c})
  for _, p in ipairs(path.pts) do p.hw = 2 end
  ok, why = C.validate(path, {c}, CAR)
  T.eq(ok, false) T.eq(why, "edge", "corners beyond hw + EDGE_TOL")
  T.eq((C.validate(path, {c}, CAR, {edge = false})), true, "the edge check can be left out")
  ok, why = C.validate(path, {box(ref(straight(0, 900, 4)), "left", 800, 801, 0, 1)}, CAR)
  T.eq(ok, false) T.eq(why, "unprojected", "a footprint beyond the path")
  T.eq((C.validate(path, {}, CAR)), true, "no constraints")
end)

-- q134b: a standstill's escalation (fearless/evader ctx.escalate level 2) lets a shoulder candidate's
-- corners exceed the shoulder allowance by edgeExtra (at most EDGE_EXTRA); a constraint without it,
-- or a corner beyond it, still fails "edge".
T.test("cons: validate's shoulder allowance grows by edgeExtra only (q134b)", function()
  local nodes = straight(0, 600, 4)
  local rp = ref(nodes)
  local function check(dev, extra)
    local c = box(rp, "right", 200, 201, -2, -1.5, {shoulder = true, shoulderMax = 2.45, edgeExtra = extra})
    local path = P.build(nodes, BUILD)
    for _, p in ipairs(path.pts) do p.hw, p.dev = 3, dev end
    return C.validate(path, {c}, CAR)
  end
  -- the right corner at dev + halfWidth: 3.65 against 2.45 + 0.95 + EDGE_TOL = 3.5
  local ok, why = check(2.7, nil)
  T.eq(ok, false) T.eq(why, "edge", "0.15 m over the shoulder allowance: refused")
  local ok2, why2, info2 = check(2.7, C.EDGE_EXTRA)
  T.ok(ok2, "with the escalation's extra: accepted: " .. tostring(why2) .. " " .. tostring(info2 and info2.lat) .. " "
    .. tostring(info2 and info2.allow))
  T.eq(check(3.1, C.EDGE_EXTRA), false, "a corner 0.55 m over is still refused")
  T.near(C.EDGE_EXTRA, 0.4, 1e-9, "the extra is 0.4 m")
end)

-- q134c: an over constraint (a movable static obstacle the car drives over at level 3 of a standstill,
-- fearless/evader over twin) cuts no corridor and is kept no clearance from; its speed cap still holds.
T.test("cons: an over constraint is ignored by apply, validate and cutStart, its vCap stays in caps (q134c)", function()
  local nodes = straight(0, 600, 4)
  local rp = ref(nodes)
  local plain = box(rp, "left", 200, 201, 0.2, 1.4, {vCap = 3})
  local over = box(rp, "left", 200, 201, 0.2, 1.4, {vCap = 3, over = true})
  local centre = P.build(nodes, BUILD)
  -- the centre line drives through the box: refused, unless it is driven over
  local ok, why = C.validate(centre, {plain}, CAR)
  T.eq(ok, false) T.eq(why, "clear", "control: the plain box is hit")
  T.eq((C.validate(centre, {over}, CAR)), true, "an over constraint keeps no clearance")
  -- no cut: the window is built as without any constraint
  local path, res = build(nodes, {over})
  T.eq(res.ok, true, "applied: " .. tostring(res.why))
  T.eq(#res.info.spans, 0, "no corridor")
  for _, p in ipairs(path.pts) do T.near(p.bhi, LN.CENTRE, 1e-12, "no cut at s " .. p.s) end
  local _, resPlain = build(nodes, {plain})
  T.eq(#resPlain.info.spans, 1, "control: the plain constraint cuts")
  -- the anchor's end ignores it too
  T.eq(C.cutStart(nodes, {over}, CAR), nil, "no continuity cut")
  T.ok(C.cutStart(nodes, {plain}, CAR) ~= nil, "control: the plain one has one")
  -- the speed cap stays, over the rear axle's influence interval
  local caps = C.caps(centre, {over}, CAR)
  T.ok(caps ~= nil and #caps == 1, "the over constraint's cap")
  T.near(caps[1][1], 200 - CAR.front - EV.FACE_GAP, 1e-6, "from the influence start")
  T.near(caps[1][2], 201 + CAR.rear + EV.FACE_GAP, 1e-6, "to the influence end")
  T.eq(caps[1][3], 3, "its vCap")
  -- a mixed list: the other constraint still cuts and clears
  local other = box(rp, "left", 300, 301, 0.2, 1.4)
  local _, resMix = build(nodes, {over, other})
  T.eq(#resMix.info.spans, 1, "only the other constraint cuts")
  T.eq((C.validate(centre, {over, other}, CAR)), false, "and keeps its clearance")
  -- a list without an over constraint is passed through as it was
  T.eq(#C.caps(centre, {plain}, CAR), 1, "plain caps unchanged")
end)

-- Speed ----------------------------------------------------------------------

local A_LAT = 8
local POPTS = {aLat = SP.const(A_LAT), aAccel = SP.const(3)}

-- A straight to x0, then a right-hand arc of radius r (nodes every 2 m).
local function bendAfter(x0, r, len)
  local pts = {}
  for x = 0, x0, 2 do pts[#pts + 1] = {x = x, y = 0, z = 0, hw = 4} end
  for u = 2, len, 2 do
    pts[#pts + 1] = {x = x0 + r * sin(u / r), y = -r * (1 - cos(u / r)), z = 0, hw = 4}
  end
  return P.build(pts, {smoothIter = 0, smoothZIter = 0})
end

T.test("cons: feasible = the braking envelope at the car (40 m/s, a 20 m/s bend 80 m vs 140 m ahead)", function()
  -- R 50 at aLat 8: 20 m/s; from 40 m/s at 8 m/s^2: 75 m + 10 m reaction
  local path = bendAfter(300, 50, 200)
  local ok, info = C.feasible(path, POPTS, 300 - 80, 40, 8, C.REACT)
  T.eq(ok, false, string.format("80 m: too late (envelope %.1f m/s)", info.vEnv))
  ok, info = C.feasible(path, POPTS, 300 - 140, 40, 8, C.REACT)
  T.eq(ok, true, string.format("140 m: brakes in time (envelope %.1f m/s)", info.vEnv))
  T.ok(info.margin > 0, "a margin")
  T.eq((C.feasible(path, POPTS, 300 - 95, 40, 8, 0)), true, "95 m without the reaction")
  T.eq((C.feasible(path, POPTS, 300 - 95, 40, 8, 2)), false, "95 m with 2 s of reaction")
  local need = C.brakeNeed(path, POPTS, 300 - 140, 40, 8, C.REACT)
  -- (40^2 - 20^2) / (2 (140 - 10)) = 4.6 m/s^2, plus the bend's own entry
  T.ok(need and need > 4 and need < 6, string.format("the least braking %.2f m/s^2", need or -1))
  T.eq((C.feasible(path, POPTS, 300 - 140, 40, need, C.REACT)), true, "feasible with it")
  T.eq((C.feasible(path, POPTS, 300 - 140, 40, need - 0.1, C.REACT)), false, "not with less")
  T.eq(C.brakeNeed(path, POPTS, 300 - 80, 40, 8, C.REACT), nil, "none at 80 m")
  T.eq((C.feasible(path, POPTS, 0 / 0, 40, 8)), false, "bad input")
end)

-- 0.3.6 review finding 2: a shoulder's braking envelope brakes with its own
-- grip (popts.stopMax, fearless_vown evadePopts), not the road's stopping
-- capability. 100 m straight to the window's end (the profile stops there)
-- at 30 m/s: the road's 7.46 m/s^2 holds with 4.89 needed, the shoulder's
-- 0.8 * 0.95 * 0.55 * 9.81 = 4.10 does not.
T.test("cons: a shoulder's stopMax caps the braking envelope (100 m to the end at 30 m/s)", function()
  local pts = {}
  for x = 0, 100, 2 do pts[#pts + 1] = {x = x, y = 0, z = 0, hw = 4} end
  local path = P.build(pts, {smoothIter = 0, smoothZIter = 0})
  local stopA, shoulder = 0.8 * 0.95 * 9.81, 0.8 * 0.95 * 0.55 * 9.81
  local road = {aLat = SP.const(A_LAT), aAccel = SP.const(3)}
  local off = {aLat = SP.const(A_LAT), aAccel = SP.const(3), stopMax = shoulder}
  T.eq((C.feasible(path, road, 0, 30, stopA, C.REACT)), true, "the road's stopping capability holds")
  local need = C.brakeNeed(path, road, 0, 30, stopA, C.REACT)
  T.ok(need and need > 4.6 and need < 5.2, string.format("the least braking %.3f m/s^2", need or -1))
  T.eq((C.feasible(path, off, 0, 30, stopA, C.REACT)), false, "not with the shoulder's grip")
  T.eq(C.brakeNeed(path, off, 0, 30, stopA, C.REACT), nil, "no braking need within the shoulder's grip")
  T.eq((C.validate(path, {}, CAR, {feasible = {popts = off, sCar = 0, v = 30, stopA = stopA, react = C.REACT}})),
    false, "validate's envelope with it too")
  T.eq((C.feasible(path, off, 0, 25, stopA, C.REACT)), true, "25 m/s fits the shoulder's grip")
  local n25 = C.brakeNeed(path, off, 0, 25, stopA, C.REACT)
  T.ok(n25 and n25 <= shoulder + 1e-9, "its need within the shoulder's grip: " .. tostring(n25))
  T.near(C.stopOf(off, stopA), shoulder, 1e-12, "stopOf: the shoulder's cap")
  T.eq(C.stopOf({stopMax = 20}, stopA), stopA, "stopOf never raises stopA")
  T.eq(C.stopOf(road, stopA), stopA, "no cap on the road")
end)

T.test("cons: feasible on an evasion's line (40 m/s, obstacle 80 m vs 140 m, aLat 2, stopA 8)", function()
  -- the window anchored to the previous (centre) path up to the car, as the
  -- own driver builds it: the line leaves the centre at the car, so a near
  -- obstacle bends it harder. At aLat 8 the 2.2 m offset is too gentle to
  -- bind (envelope 65 m/s at 80 m); aLat 2 (a slippery road) separates them.
  local nodes = straight(0, 800, 4)
  local rp = ref(nodes)
  local prev = P.build(nodes, BUILD)
  local popts = {aLat = SP.const(2), aAccel = SP.const(3)}
  local sCar = 200
  local results = {}
  for _, d in ipairs({80, 140}) do
    local c = box(rp, "left", sCar + d, sCar + d + 1, -0.6, 1.4, {reach = C.rampReach(40)})
    local fn, res = C.bounds(nil, {c}, CAR, TRACK)
    local o = {bounds = fn, anchor = {path = prev, untilS = sCar + 2}}
    for k, v in pairs(BUILD) do o[k] = v end
    local path = P.build(nodes, o)
    T.eq(res.ok and path.line.ok, true, d .. " m: solved " .. tostring(path.line.why))
    local ok, info = C.feasible(path, popts, sCar, 40, 8, C.REACT)
    results[d] = {ok = ok, vEnv = info.vEnv}
    io.write(string.format("cons: obstacle %d m ahead at 40 m/s: envelope %.1f m/s (%s)\n", d, info.vEnv,
      ok and "feasible" or "not feasible"))
  end
  T.eq(results[80].ok, false, "80 m: the way round needs more than stopA 8")
  T.eq(results[140].ok, true, "140 m: the way round fits")
  T.ok(results[80].vEnv < 40 - 2 and results[140].vEnv > 40 + 5, "both clear of the car's speed")
end)

-- 0.3.6 8.4 (g): a new constraint whose cut lies within the continuity
-- anchor (the previous line held under the car) cannot be passed there: the
-- build fails with "anchor", never an unconstrained line; with the anchor
-- ending before the cut (the decision's DECIDE_FREE_S) the same constraint
-- is solved within its bounds.
T.test("cons: (g) a new constraint within the anchor -> no line (anchor); the anchor ending before it -> solved", function()
  local nodes = straight(0, 600, 4)
  local rp = ref(nodes)
  local prev = P.build(nodes, BUILD)
  local sCar = 200
  local c = box(rp, "left", sCar + 30, sCar + 31, -0.6, 1.4, {reach = C.rampReach(20)})
  local function solve(untilS)
    local fn, res = C.bounds(nil, {c}, CAR, TRACK)
    local o = {bounds = fn, anchor = {path = prev, untilS = untilS, fromS = sCar}}
    for k, v in pairs(BUILD) do o[k] = v end
    return P.build(nodes, o), res
  end
  local held, res = solve(sCar + 40)
  T.eq(res.ok, true, "the bounds themselves are fine: " .. tostring(res.why))
  T.eq(held.line and held.line.ok, false, "the anchor over the cut: no line")
  T.eq(held.line and held.line.why, "anchor", "why: " .. tostring(held.line and held.line.why))
  local free = solve(sCar + 5)
  T.eq(free.line and free.line.ok, true, "the anchor before the cut: solved " .. tostring(free.line and free.line.why))
  T.ok(withinBounds(free, 0.02), "within the bounds")
  T.ok(P.project(free, c.front.x, c.front.y).lat > 0, "passed left of the obstacle")
end)

-- 0.3.6 8.4 (h): contradicting bounds (one obstacle passed left, another at
-- the same place passed right) are "empty": the window has no line, so the
-- own driver keeps its validated path or stops (#12), never the free line.
T.test("cons: (h) contradicting constraints at one place -> empty, no line", function()
  local nodes = straight(0, 600, 4)
  local rp = ref(nodes)
  local a = box(rp, "left", 300, 301, -0.3, 0.3, {reach = C.rampReach(20)})
  local b = box(rp, "right", 300, 301, -0.3, 0.3, {id = 2, reach = C.rampReach(20)})
  local path, res = build(nodes, {a, b})
  T.eq(res.ok, false, "the bounds fail")
  T.eq(res.why, "empty", "why: " .. tostring(res.why))
  T.ok(res.info and res.info.s and abs(res.info.s - 300) < 10, "at the obstacles: " .. tostring(res.info and res.info.s))
  T.eq(path.line and path.line.ok, false, "no line")
  local one = build(nodes, {a})
  T.eq(one.line and one.line.ok, true, "either alone is solved")
end)

T.test("cons: passTime integrates the profile, a stop costs time", function()
  local path = P.build(straight(0, 400, 4), {smoothIter = 0, smoothZIter = 0})
  local prof = SP.profile(path, {aLat = SP.const(8), vMax = 20, v0 = 20, sStart = 0})
  T.near(C.passTime(path, prof, 0, 200), 10, 0.01, "200 m at 20 m/s")
  T.near(C.passTime(path, prof, 50, 50), 0, 0, "no distance")
  local stop = SP.profile(path, {aLat = SP.const(8), aBrake = SP.const(4), vMax = 20, v0 = 20, sStart = 0, stopS = 100})
  T.ok(C.passTime(path, stop, 0, 200) > 200, "beyond a stop: the speed floor")
  T.ok(C.passTime(path, prof, 0, 1e6) < 25, "sEnd clamped to the path")
end)

-- Windows --------------------------------------------------------------------

T.test("cons: localPts takes the window's raw points from behind the car to the reach", function()
  local nodes = straight(0, 1000, 4)
  nodes[10].hwGiven = false
  local path = P.build(nodes, BUILD)
  local pts = C.localPts(nodes, path, 300, 400)
  T.near(pts[1].x, 300 - C.LOCAL_BACK, 1e-6, "from LOCAL_BACK behind")
  T.near(pts[#pts].x, 700, 1e-6, "to the reach")
  T.eq(pts[2], nodes[58], "the raw points in between are the window's")
  local lp = P.build(pts, BUILD)
  T.ok(lp and abs(lp.length - 420) < 1e-6, "builds")
  local tail = C.localPts(nodes, path, 900)
  T.near(tail[#tail].x, 1000, 1e-6, "clamped at the window's end")
  T.eq(C.localPts({nodes[1]}, path, 0), nil, "one point")
end)

T.test("cons: passed when the rear bumper is FACE_GAP beyond the footprint", function()
  local rp = ref(straight(0, 600, 4))
  local c = box(rp, "left", 200, 201, 0.2, 1.4)
  local pose = {x = 203.9, y = 1, fx = 1, fy = 0, rear = CAR.rear}
  T.eq(C.passed(c, pose), false, "the rear bumper 1.9 m past the back face")
  pose.x = 204.05
  T.eq(C.passed(c, pose), true, "2.05 m past")
  local post = box(rp, "left", 200, 200, 0.2, 0.4)
  T.eq(C.passed(post, {x = 203.05, y = 0, fx = 1, fy = 0, rear = 1}), true, "faces together: the car's heading")
  T.eq(C.passed(post, {x = 202.9, y = 0, fx = 1, fy = 0, rear = 1}), false, "not yet")
end)

T.test("cons: make builds a constraint from the decision window", function()
  local rp = ref(straight(0, 600, 4))
  local c = C.make(rp, {id = 7, side = "C", sFront = 200, sBack = 201, runs = {{lo = 0.2, hi = 1.4}}, v = 40})
  T.eq(c.id, 7) T.eq(c.side, "left", "away from an obstacle on the right")
  T.near(c.reach, 100, 1e-9, "2.5 s at 40 m/s")
  T.near(c.front.x, 200, 1e-9) T.near(c.front.y, -0.8, 1e-9, "the front face's centre")
  T.eq(#c.footprint, 1) T.eq(c.lat.l, 0.2) T.eq(c.lat.r, 1.4)
  T.eq(C.make(rp, {sFront = 200, sBack = 201, runs = {}}), nil, "no runs")
  T.near(C.rampReach(10), C.RAMP_MIN, 0, "the least reach")
  local fp = C.make(rp, {id = 8, side = "R", sFront = 200, sBack = 201, runs = {{lo = -1.4, hi = -0.2}},
    far = {{lo = 3.4, hi = 3.6}}, v = 20})
  local nodes = straight(0, 600, 4)
  local path, res = build(nodes, {fp})
  T.eq(res.ok and path.line.ok, true, "solved with a far run")
  for _, p in ipairs(path.pts) do
    if p.s >= 196 and p.s <= 203 then T.near(p.bhi, 3.4 - GAP, 1e-6, "the far run cuts hi at " .. p.s) end
  end
end)

-- The swept ground probe (probe.newGround opts.swept) ------------------------

local function runGround(line, world, swept)
  local gp = PR.newGround(line, CAR.halfWidth, {rng = function() return 0.5 end, swept = swept})
  local cast = R.caster(world)
  for _ = 1, 1000 do
    if gp.state ~= "probing" then break end
    PR.stepGround(gp, cast, 120)
  end
  return PR.groundResult(gp), gp
end

T.test("cons: the swept probe covers the car's width + 0.3 m, the default stays the 0.3.3 probe", function()
  local line = {}
  for x = 0, 60, 2 do line[#line + 1] = {x = x, y = 0, z = 0} end
  local flat = R.newWorld()
  local res, gp = runGround(line, flat)
  T.eq(res.ok, true) T.eq(gp.offs, nil, "no swept lines by default")
  local sres, sgp = runGround(line, flat, C.SWEPT_PAD)
  T.eq(sres.ok, true, "a flat road passes")
  T.eq(#sgp.offs, 6, "6 lines across 2.5 m")
  T.near(sgp.offs[1], -(CAR.halfWidth + C.SWEPT_PAD), 1e-12) T.near(sgp.offs[6], CAR.halfWidth + C.SWEPT_PAD, 1e-12)
  -- a narrow ditch just outside the car's right side (lat 1.05 - 1.35)
  local ditch = R.newWorld({ground = function(_, y) return (-y >= 1.05 and -y <= 1.35) and -0.4 or 0 end})
  T.eq(runGround(line, ditch).ok, true, "the five rays miss it")
  local dres = runGround(line, ditch, C.SWEPT_PAD)
  -- (0.4.19: a 0.4 m drop at the outer line is within its slope-grown height
  -- limit, PR.dzMax; the drop from its neighbour line is the step)
  T.eq(dres.ok, false, "the swept lines find it") T.eq(dres.reason, "step")
  local step = R.newWorld({ground = function(_, y) return y > 0.01 and 0.2 or 0 end})
  T.eq(runGround(line, step, C.SWEPT_PAD).reason, "step", "a step between lines")
  T.eq(PR.newGround(line, CAR.halfWidth, {swept = -1}), nil, "a negative pad")
end)

-- The line within the constraints (0.3.6 8.4; replaces 0.3.3's plan, line
-- and stitch tests) -----------------------------------------------------------

-- The car's place (rear axle) and heading on path at s.
local function poseAt(path, s)
  local p = P.pointAt(path, s)
  return p.x, p.y, p.tx, p.ty
end

T.test("cons: a line past a pole and a box on the other side validates, corners >= MARGIN - CLEAR_TOL", function()
  local nodes = straight(0, 600, 4)
  local rp = ref(nodes)
  local pole = box(rp, "left", 200, 200.3, 0.6, 0.9, {id = 1, reach = C.rampReach(20)})
  local crate = box(rp, "right", 300, 302, -1.4, -0.2, {id = 2, reach = C.rampReach(20)})
  local path, res = build(nodes, {pole, crate})
  T.eq(res.ok, true, "applied: " .. tostring(res.why))
  T.eq(path.line.ok, true, "solved: " .. tostring(path.line.why))
  local ok, info = C.validate(path, {pole, crate}, CAR)
  T.eq(ok, true, "validated: " .. tostring(info))
  T.ok(info.minGap >= EV.MARGIN - C.CLEAR_TOL, string.format("clearance %.3f m", info.minGap))
  T.ok(P.project(path, pole.front.x, pole.front.y).lat > 0, "left of the pole")
  T.ok(P.project(path, crate.front.x, crate.front.y).lat < 0, "right of the box")
end)

T.test("cons: the line's peak lateral acceleration at the profile's speed stays within aLat", function()
  local nodes = straight(0, 600, 4)
  local rp = ref(nodes)
  for _, v in ipairs({20, 30, 45}) do
    local c = box(rp, "left", 300, 300.3, -0.15, 0.15, {reach = C.rampReach(v)})
    local path = build(nodes, {c})
    T.eq(path.line.ok, true, "solved at " .. v)
    local prof = SP.profile(path, {aLat = SP.const(4), aBrake = SP.const(8), aAccel = SP.const(3), vMax = v})
    local worst = 0
    for i, p in ipairs(path.pts) do worst = max(worst, prof.v[i] ^ 2 * abs(p.k)) end
    T.ok(worst <= 4 * 1.05, string.format("v %d: %.3f m/s2", v, worst))
  end
end)

T.test("cons: a window shifted 1 m mid-pass, anchored to the driving path: the same line at the car, valid", function()
  local nodes = straight(0, 600, 4)
  local rp = ref(nodes)
  local c = box(rp, "left", 200, 201, -0.6, 1.4, {reach = C.rampReach(20)})
  local prev = build(nodes, {c})
  T.eq(prev.line.ok, true, "the decision's line")
  local shifted = {}
  for i, p in ipairs(nodes) do shifted[i] = {x = p.x, y = p.y + 1, z = 0, hw = p.hw} end
  for _, sCar in ipairs({170, 195}) do
    local fn, res = C.bounds(nil, {c}, CAR, TRACK)
    local o = {bounds = fn, anchor = {path = prev, fromS = sCar, untilS = sCar + 25}}
    for k, v in pairs(BUILD) do o[k] = v end
    local path = P.build(shifted, o)
    T.eq(res.ok, true, "applied at " .. sCar .. ": " .. tostring(res.why))
    T.eq(path.line.ok, true, "solved at " .. sCar .. ": " .. tostring(path.line.why))
    local x, y = poseAt(prev, sCar)
    T.ok(P.project(path, x, y).dist <= 0.05, string.format("at the car (s %d): %.3f m", sCar, P.project(path, x, y).dist))
    local s = P.project(path, x, y).s
    local ok, why = C.validate(path, {c}, CAR, {from = s})
    T.eq(ok, true, "validated from the car at " .. sCar .. ": " .. tostring(why))
  end
end)

T.test("cons: returnEnd = the corridor's end (influence end + reach) on the path; nil off it", function()
  local nodes = straight(0, 600, 4)
  local rp = ref(nodes)
  local c = box(rp, "left", 200, 201, -0.6, 1.4, {reach = 40})
  local path = build(nodes, {c})
  local e = C.returnEnd(c, path, CAR)
  T.ok(e ~= nil, "on the path")
  T.near(P.project(path, e.x, e.y).s, 201 + CAR.rear + EV.FACE_GAP + 40, 0.5, "influence end + reach")
  T.eq(C.returnEnd(box(rp, "left", 700, 701, 0, 1), path, CAR), nil, "beyond the path")
  T.eq(C.returnEnd(c, path, {}), nil, "bad car")
end)

-- A passed constraint while the driving path comes back (0.3.6 8.4 C2b).
local function returning(rp, path, extra)
  local c = box(rp, "left", 200, 201, -0.6, 1.4, extra or {reach = 40})
  c.returning, c.retEnd = true, C.returnEnd(c, path, CAR)
  return c
end

T.test("cons: a returning constraint keeps its corridor without the cut, up to retEnd", function()
  local nodes = straight(0, 600, 4)
  local rp = ref(nodes)
  local active = box(rp, "left", 200, 201, -0.6, 1.4, {reach = 40})
  local drv = build(nodes, {active})
  local c = returning(rp, drv)
  local sEnd = P.project(drv, c.retEnd.x, c.retEnd.y).s
  local later = straight(150, 600, 4) -- the window from behind the car, the obstacle 50 m in
  local path, res = build(later, {c})
  T.eq(res.ok, true, "applied: " .. tostring(res.why))
  T.eq(#res.info.spans, 0, "no cut")
  local wide = road(4)
  for _, p in ipairs(path.pts) do
    local x = 150 + p.s
    if x <= sEnd - 0.5 then T.near(p.blo, -wide, 1e-9, "the corridor at x " .. x) end
    if x > sEnd + 1 and x < sEnd + 10 then T.ok(p.blo > -wide, "tapering after retEnd at x " .. x) end
    if x >= 200 and x <= 205 then T.near(p.bhi, wide, 1e-9, "no cut over the obstacle at x " .. x) end
  end
  T.eq(C.validate(path, {c}, CAR), true, "validated: no clearance check, the corridor's edge holds")
  T.eq(C.cutStart(later, {c}, CAR), nil, "no cut to start a decision's anchor at")
end)

T.test("cons: a returning constraint whose corridor ends before the window drops out", function()
  local nodes = straight(0, 600, 4)
  local rp = ref(nodes)
  local drv = build(nodes, {box(rp, "left", 200, 201, -0.6, 1.4, {reach = 40})})
  local c = returning(rp, drv)
  local path, res = build(straight(300, 600, 4), {c})
  T.eq(res.ok, true, "applied: " .. tostring(res.why))
  for _, p in ipairs(path.pts) do
    T.near(p.blo, -LN.CENTRE, 1e-12, "the line mode's bounds at s " .. p.s)
  end
  T.eq(C.validate(path, {c}, CAR), true, "nothing to validate against")
end)

T.test("cons: (C2b) the way back solved within a returning corridor keeps the line at the car; without it it kinks", function()
  local nodes = straight(0, 600, 4)
  local rp = ref(nodes)
  local c = box(rp, "left", 200, 201, -0.6, 1.4, {reach = 40})
  local drv = build(nodes, {c})
  local sCar = 210 -- just past the pole, the line still out
  local x, y = poseAt(drv, sCar)
  T.ok(abs(P.project(rp, x, y).lat) > 1, "the driving path is still out at the car")
  local ret = returning(rp, drv)
  local function solve(list)
    local fn = C.bounds(nil, list, CAR, TRACK)
    local o = {bounds = fn, anchor = {path = drv, fromS = sCar, untilS = sCar + 25}}
    for k, v in pairs(BUILD) do o[k] = v end
    return P.build(nodes, o)
  end
  local back = solve({ret})
  T.eq(back.line.ok, true, "solved within the corridor")
  T.ok(P.project(back, x, y).dist <= 0.05, string.format("the line at the car: %.3f m", P.project(back, x, y).dist))
  local free = solve({})
  T.ok(P.project(free, x, y).dist > 0.3, string.format("without the corridor: %.3f m off the car", P.project(free, x, y).dist))
end)

T.test("cons: apply follows a narrowing obstacle, a quad per length step (0.3.6 8.5)", function()
  local nodes = straight(0, 600, 4)
  local rp = ref(nodes)
  -- passed on the left; the left edge moves right step by step: -0.5, 0.2, 0.8
  local steps = {{200, 208, -0.5}, {208, 216, 0.2}, {216, 230, 0.8}}
  local quads = {}
  for k, st in ipairs(steps) do
    quads[k] = {at(rp, st[1], st[3]), at(rp, st[1], 1.4), at(rp, st[2], 1.4), at(rp, st[2], st[3])}
  end
  local c = {id = 1, side = "left", footprint = quads, front = at(rp, 200, 0.45), back = at(rp, 230, 1.1),
    lat = {l = -0.5, r = 1.4}}
  local path, res = build(nodes, {c})
  T.eq(res.ok, true, "applied: " .. tostring(res.why))
  T.eq(path.line.ok, true, "the line solved: " .. tostring(path.line.why))
  local sp = res.info.spans[1]
  T.near(sp.sA, 200 - CAR.front - EV.FACE_GAP, 1e-6, "influence start: the first step's front")
  T.near(sp.sB, 230 + CAR.rear + EV.FACE_GAP, 1e-6, "influence end: the last step's back")
  local function bhiAt(s)
    local best
    for _, p in ipairs(path.pts) do
      if not best or abs(p.s - s) < abs(best.s - s) then best = p end
    end
    return best.bhi, best.s
  end
  local b1, s1 = bhiAt(203)
  local b3, s3 = bhiAt(227)
  T.near(b1, -0.5 - GAP, 1e-6, "step 1's edge at s " .. s1)
  T.ok(b3 > b1 + 0.5, string.format("wider at step 3 (s %.1f): %.2f vs %.2f", s3, b3, b1))
  T.ok(b3 <= 0.8 - GAP + 1e-6, "never past step 3's edge")
  for _, p in ipairs(path.pts) do
    for _, st in ipairs(steps) do
      if p.s >= st[1] - CAR.front and p.s <= st[2] + CAR.rear then
        T.ok(p.bhi <= st[3] - GAP + 1e-6, "each step's cut holds at s " .. p.s)
      end
    end
  end
  T.ok(withinBounds(path, 1e-6), "the line within the bounds")
  local ok, why = C.validate(path, {c}, CAR)
  T.eq(ok, true, "validated: " .. tostring(why))
end)

-- 0.4.7 pass-047 6 (Codex M3): an empty survey (every sample without a given width, hwGiven false) accepted the
-- shoulder; nothing surveyed refuses it.
T.test("cons: shoulderGround - an empty survey (every point hwGiven false) -> no shoulder", function()
  local path = ref(straight(0, 200, 3))
  for _, p in ipairs(path.pts) do p.hwGiven = false end
  local ok, why = C.shoulderGround(ED.newMap(), path.pts, 20, 150, 1, 0.5)
  T.eq(ok, false, "refused") T.eq(why, "survey", "survey")
end)
