-- fearless/evade: free space, candidates, the car's corners, the clearance
-- between quads and the footprint (docs/v0.3.3-evasion-plan.md 6). The 0.3.3
-- manoeuvre's tests (plan, line, stitch) gave way to the constraint line's
-- in test_cons.lua (0.3.6 8.4 C2b).
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local P = require("fearless/path")
local EV = require("fearless/evade")

local abs, sqrt, cos, sin = math.abs, math.sqrt, math.cos, math.sin

local HW = 3.5 -- road half-width

local function near(a, b, tol, msg)
  T.ok(type(a) == "number" and abs(a - b) <= tol, string.format("%s: %s vs %s (tol %g)", msg,
    tostring(a), tostring(b), tol))
end

-- Probe cells every 0.15 m over +-(HW + 3); a cell is occupied when its lat
-- lies in one of the objects' [lo, hi] (plus `extra` = {lat = state}).
local function cells(objects, extra)
  local out = {}
  for i = -43, 43 do
    local lat = i * 0.15
    local st = "free"
    for _, o in ipairs(objects or {}) do
      if lat >= o[1] - 1e-9 and lat <= o[2] + 1e-9 then st = "occ" end
    end
    if extra and extra[i] then st = extra[i] end
    out[#out + 1] = {lat = lat, state = st}
  end
  return out
end

local function gapsEq(g, want, msg)
  T.eq(#g, #want, msg .. " count")
  for i = 1, #want do
    near(g[i].lo, want[i][1], 1e-9, msg .. " lo " .. i)
    near(g[i].hi, want[i][2], 1e-9, msg .. " hi " .. i)
  end
end

T.test("evade: gaps around a 0.1 m pole in the middle", function()
  local g, occ = EV.gaps(cells({{-0.05, 0.05}}), {hits = {0}})
  gapsEq(g, {{-6.45, -0.15}, {0.15, 6.45}}, "pole")
  gapsEq(occ, {{0, 0}}, "pole occ")
end)

T.test("evade: a box on the side leaves one big gap and one shoulder-only gap", function()
  local g = EV.gaps(cells({{2.0, 3.2}}))
  gapsEq(g, {{-6.45, 1.95}, {3.3, 6.45}}, "box")
  local c = EV.candidates(g, {halfWidth = 0.95, hw = HW})
  T.eq(#c, 2, "both gaps qualify")
  T.eq(c[1].side, "C", "road candidate keeps the line")
  T.eq(c[1].off, 0, "off 0")
  T.eq(c[1].shoulder, false, "on the road")
  T.eq(c[2].shoulder, true, "shoulder only")
  near(c[2].off, 3.3 + 1.55, 1e-9, "shoulder off")
  near(c[2].pR, 3.3 + 1.55 + 0.95 - HW, 1e-9, "pR")
  T.eq(c[2].pL, 0, "pL")
end)

T.test("evade: two objects at the same s give three gaps", function()
  local g, occ = EV.gaps(cells({{-2.0, -1.4}, {1.0, 1.6}}))
  gapsEq(g, {{-6.45, -2.1}, {-1.35, 0.9}, {1.65, 6.45}}, "three")
  near(g[2].hi - g[2].lo, 2.25, 1e-9, "middle width")
  gapsEq(occ, {{-1.95, -1.5}, {1.05, 1.5}}, "occ runs")
end)

T.test("evade: a wall across the whole road leaves no gap", function()
  local g, occ = EV.gaps(cells({{-10, 10}}))
  T.eq(#g, 0, "no gaps")
  gapsEq(occ, {{-6.45, 6.45}}, "one run")
end)

T.test("evade: an unknown cell splits a free run and is not occupied", function()
  local g, occ = EV.gaps(cells({}, {[0] = "unk"}))
  gapsEq(g, {{-6.45, -0.15}, {0.15, 6.45}}, "split")
  T.eq(#occ, 0, "no occ")
end)

T.test("evade: a confirmed hit inside a free run still blocks it", function()
  local g, occ = EV.gaps(cells({}), {hits = {0.5}})
  gapsEq(g, {{-6.45, 0.35}, {0.65, 6.45}}, "hit")
  gapsEq(occ, {{0.5, 0.5}}, "hit occ")
end)

T.test("evade: occ runs merge hits next to a run and keep lone hits apart", function()
  local _, occ = EV.gaps(cells({{-2.0, -1.4}, {1.0, 1.6}}), {hits = {1.65, 3.0}})
  gapsEq(occ, {{-1.95, -1.5}, {1.05, 1.65}, {3.0, 3.0}}, "runs")
end)

T.test("evade: candidate width is exactly 2 (halfWidth + margin)", function()
  local w = 2 * (0.95 + 0.6)
  T.eq(#EV.candidates({{lo = 0, hi = w}}, {halfWidth = 0.95, hw = HW}), 1, "exact width accepted")
  T.eq(#EV.candidates({{lo = 0, hi = w - 1e-6}}, {halfWidth = 0.95, hw = HW}), 0, "narrower fails")
  T.eq(#EV.candidates({{lo = 0, hi = w}}, {halfWidth = 0.95, hw = HW, margin = 0.7}), 0, "margin")
end)

T.test("evade: the shoulder per side when the offsets' line is off the road's centre (hwL, hwR)", function()
  -- the line 1.2 m left of the centre: 4.7 m of road on its right, 2.3 m on its left
  local g = {{lo = -4, hi = -0.2}, {lo = 0.2, hi = 4}}
  local c = EV.candidates(g, {halfWidth = 0.95, hw = HW - 1.2, hwL = HW - 1.2, hwR = HW + 1.2})
  T.eq(#c, 2)
  for _, x in ipairs(c) do
    if x.off > 0 then
      T.eq(x.shoulder, false, "right: on the road") T.eq(x.pR, 0)
    else
      T.eq(x.shoulder, true, "left: over the shoulder") T.ok(x.pL > 0)
    end
  end
  T.ok(c[1].off > 0, "road before shoulder")
  local sym = EV.candidates(g, {halfWidth = 0.95, hw = HW - 1.2})
  T.eq(sym[1].shoulder and sym[2].shoulder, true, "without them both sides as the nearer edge")
end)

T.test("evade: candidates road first, then smallest |off|, then the right side", function()
  local g = {{lo = -10, hi = -6.9}, {lo = -6.45, hi = -0.15}, {lo = 0.15, hi = 6.45},
    {lo = 0.05, hi = 3.2}, {lo = 5, hi = 9}, {lo = 1.05, hi = 4.15}}
  local c = EV.candidates(g, {halfWidth = 0.95, hw = HW})
  T.eq(#c, 6, "all qualify")
  local want = {1.6, 1.7, -1.7, 2.6, 6.55, -8.45}
  for i = 1, #want do near(c[i].off, want[i], 1e-9, "order " .. i) end
  T.eq(c[2].side, "R", "tie: right first")
  T.eq(c[3].side, "L", "then left")
  T.eq(c[2].pR, 0, "road pR")
  T.eq(c[4].shoulder, true, "2.6 + 0.95 > 3.5 is shoulder")
  near(c[4].pR, 0.05, 1e-9, "pR 0.05")
  near(c[5].pR, 6.55 + 0.95 - HW, 1e-9, "pR far")
  near(c[6].pL, 8.45 + 0.95 - HW, 1e-9, "pL far")
  T.eq(c[6].pR, 0, "left has no pR")
  local l0 = EV.candidates({{lo = -6.45, hi = -0.15}, {lo = 0.15, hi = 6.45}},
    {halfWidth = 0.95, hw = HW, lat0 = -0.5})
  near(l0[1].off, -1.7, 1e-9, "lat0 prefers the near side")
end)

-- A straight window along +x with half-width HW.
local function straight(len, step)
  return P.build({{x = 0, y = 0, z = 0, hw = HW}, {x = len, y = 0, z = 0, hw = HW}}, {step = step})
end

T.test("evade: corners and quadGap", function()
  local c = EV.corners(0, 0, 1, 0, 2, 1, 0.5)
  T.deepEq(c, {{x = 2, y = 0.5}, {x = 2, y = -0.5}, {x = -1, y = -0.5}, {x = -1, y = 0.5}},
    "FL FR RR RL")
  local function sq(x0, y0, x1, y1) return {{x = x0, y = y0}, {x = x1, y = y0}, {x = x1, y = y1},
    {x = x0, y = y1}} end
  local unit = sq(0, 0, 1, 1)
  near(EV.quadGap(unit, sq(3, 0, 4, 1)), 2, 1e-12, "side by side")
  near(EV.quadGap(unit, sq(2, 2, 3, 3)), sqrt(2), 1e-12, "diagonal")
  T.eq(EV.quadGap(unit, sq(0.5, 0.5, 1.5, 1.5)), 0, "overlap")
  T.eq(EV.quadGap(unit, sq(1, 0, 2, 1)), 0, "touching edge")
  T.eq(EV.quadGap(unit, sq(1, 1, 2, 2)), 0, "touching corner")
  local diamond = {{x = 2.5, y = 0.5}, {x = 3, y = 0}, {x = 3.5, y = 0.5}, {x = 3, y = 1}}
  near(EV.quadGap(unit, diamond), 1.5, 1e-12, "rotated")
  local cw = {diamond[4], diamond[3], diamond[2], diamond[1]}
  near(EV.quadGap(cw, unit), 1.5, 1e-12, "clockwise, swapped")
  T.eq(EV.quadGap(sq(0, 0, 10, 10), sq(4, 4, 5, 5)), 0, "containment")
  T.eq(EV.quadGap(sq(4, 4, 5, 5), sq(0, 0, 10, 10)), 0, "containment swapped")
  T.eq(EV.quadGap(sq(-2, -0.1, 2, 0.1), sq(-0.1, -2, 0.1, 2)), 0, "crossing, no vertex inside")
  local seg = {{x = 5, y = 0}, {x = 5, y = 0}, {x = 6, y = 0}, {x = 6, y = 0}}
  near(EV.quadGap(unit, seg), 4, 1e-12, "zero-width quad on the edge's line")
  local car = EV.corners(0, 0, cos(0.3), sin(0.3), 3.6, 1, 0.95)
  local d = EV.quadGap(car, sq(10, -1, 11, 1))
  T.ok(d > 0 and d < 10, "rotated car " .. d)
end)

T.test("evade: footprint maps runs through the window", function()
  local win = straight(100, 2)
  local q = EV.footprint(win, 50, 51.2, {{lo = 0.8, hi = 2.0}})
  T.eq(#q, 1, "one quad")
  near(q[1][1].x, 50, 1e-9, "front") near(q[1][1].y, -0.8, 1e-9, "lo is right = -y")
  near(q[1][3].x, 51.2, 1e-9, "back") near(q[1][3].y, -2.0, 1e-9, "hi")
end)

T.test("evade: footprint of a run with steps -> a quad per step (0.3.6 8.5)", function()
  local win = straight(100, 2)
  local steps = {{sFront = 50, sBack = 58, lo = -0.5, hi = 0.5}, {sFront = 58, sBack = 66, lo = -0.5, hi = 1.5},
    {sFront = 66, sBack = 70, lo = -0.5, hi = 1.5}}
  local q = EV.footprint(win, 50, 70, {{lo = -0.5, hi = 1.5, steps = steps}, {lo = 3, hi = 3.2}})
  T.eq(#q, 4, "three step quads and the plain run's quad")
  for k, st in ipairs(steps) do
    near(q[k][1].x, st.sFront, 1e-9, "front of step " .. k) near(q[k][1].y, -st.lo, 1e-9, "lo of step " .. k)
    near(q[k][3].x, st.sBack, 1e-9, "back of step " .. k) near(q[k][3].y, -st.hi, 1e-9, "hi of step " .. k)
  end
  near(q[4][1].x, 50, 1e-9, "the plain run over the faces") near(q[4][3].x, 70, 1e-9)
  near(q[4][3].y, -3.2, 1e-9)
  local bad = {{sFront = 50, sBack = 58, lo = -0.5, hi = 0.5}, {sFront = 0 / 0, sBack = 66, lo = 0, hi = 1}}
  local q2 = EV.footprint(win, 50, 70, {{lo = -0.5, hi = 1.5, steps = bad}})
  T.eq(#q2, 1, "a non-finite step -> the run's single quad")
  near(q2[1][1].y, 0.5, 1e-9) near(q2[1][3].x, 70, 1e-9) near(q2[1][3].y, -1.5, 1e-9)
end)

T.test("evade: gaps over a long obstacle's union -> chosen by its narrowest place", function()
  -- a run whose steps were [-0.5, 0.5] then [-0.5, 1.5]: the union cells
  local cs = {}
  for i = 0, 100 do
    local lat = -7.5 + 0.15 * i
    cs[#cs + 1] = {lat = lat, state = (lat >= -0.5 and lat <= 1.5) and "occ" or "free"}
  end
  local g = EV.gaps(cs, {pad = 0})
  T.eq(#g, 2, "a gap each side")
  T.ok(g[1].hi < -0.5 + 1e-9, "the left gap ends at the narrow edge: " .. g[1].hi)
  T.ok(g[2].lo > 1.5 - 1e-9, "the right gap starts beyond the widest step: " .. g[2].lo)
end)
