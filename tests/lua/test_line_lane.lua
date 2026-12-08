-- fearless/line: the lane mode's bounds (docs/v0.4-traffic-plan.md 3.8, 10.6,
-- 10.8; 0.4.0 subtask 10.3): the own side by the lanes' divider, the narrow
-- two-way road, one-way and missing lanes as the full road, no width, the
-- floor and the way into the lane (opts.entry).
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local L = require("fearless/line")

local CAR = {halfWidth = 0.95}
local STEP = 2
local EDGE = CAR.halfWidth + L.EDGE_MARGIN + L.TRACK_FLOOR -- the edge side's margin
local DIV = CAR.halfWidth + L.LANE_DIV_MARGIN              -- the divider side's
local NEDGE = CAR.halfWidth + L.NARROW_EDGE_MARGIN + L.TRACK_FLOOR -- a narrow sample's edge side
local NIN = -L.LANE_NARROW_CROSS + CAR.halfWidth           -- a narrow sample's inner bound

-- Path-like samples every STEP m on a straight: hw, lanes lf, lb (lanesAt(s)
-- -> lf, lb overrides), given.
local function samples(len, hw, lf, lb, lanesAt, given)
  local pts = {}
  for i = 0, math.floor(len / STEP) do
    local s = i * STEP
    local f, b = lf, lb
    if lanesAt then f, b = lanesAt(s) end
    pts[#pts + 1] = {s = s, x = s, y = 0, hw = hw, hwGiven = given ~= false, k = 0, dev = 0, lf = f, lb = b}
  end
  return pts
end

local function lane(pts, opts) return L.bounds("lane", CAR, opts)(pts) end
local function full(pts, opts) return L.bounds("full", CAR, opts)(pts) end

-- mid (optional): a floored corridor's middle (eLo, eHi then give its width)
local function allNear(lo, hi, eLo, eHi, what, from, to, mid)
  if mid then eLo, eHi = mid - (eHi - eLo) / 2, mid + (eHi - eLo) / 2 end
  for i = from or 1, to or #lo do
    T.near(lo[i], eLo, 1e-9, what .. ": lo at " .. i)
    T.near(hi[i], eHi, 1e-9, what .. ": hi at " .. i)
  end
end

T.test("line lane: a 1+1 road of 7 m: the right half in right-hand traffic, the left half with rhd", function()
  local lo, hi = lane(samples(300, 3.5, 1, 1))
  allNear(lo, hi, DIV, 3.5 - EDGE, "right-hand traffic")
  T.near(lo[1], 1.25, 1e-12, "0 + 0.95 + 0.3")
  T.near(hi[1], 1.95, 1e-12, "3.5 - 0.95 - 0.4 - 0.2")
  lo, hi = lane(samples(300, 3.5, 1, 1), {rhd = true})
  allNear(lo, hi, -(3.5 - EDGE), -DIV, "left-hand traffic")
  local pts = samples(300, 3.5, 1, 1)
  lane(pts)
  T.near(pts[10].blo, 1.25, 1e-12, "kept on the samples: blo")
  T.near(pts[10].bhi, 1.95, 1e-12, "bhi")
  T.ok(not pts[10].narrow, "not narrow")
end)

T.test("line lane: asymmetric 2+1 and 1+2 roads both ways (the divider is not the centre)", function()
  -- hw 4.5: lanes 3 m wide
  local lo, hi = lane(samples(200, 4.5, 2, 1))
  allNear(lo, hi, -1.5 + DIV, 4.5 - EDGE, "2 own + 1 oncoming, right-hand")
  -- 1 own lane of 3 m: the margins leave 0.2 m, floored to LANE_MIN_W about its middle
  lo, hi = lane(samples(200, 4.5, 1, 2))
  local mid = (1.5 + DIV + 4.5 - EDGE) / 2
  allNear(lo, hi, mid - L.LANE_MIN_W / 2, mid + L.LANE_MIN_W / 2, "1 own + 2 oncoming, right-hand")
  lo, hi = lane(samples(200, 4.5, 2, 1), {rhd = true})
  allNear(lo, hi, -(4.5 - EDGE), 1.5 - DIV, "2 own + 1 oncoming, left-hand")
  lo, hi = lane(samples(200, 4.5, 1, 2), {rhd = true})
  allNear(lo, hi, -mid - L.LANE_MIN_W / 2, -mid + L.LANE_MIN_W / 2, "1 own + 2 oncoming, left-hand")
end)

T.test("line lane: a narrow two-way road: from 0.3 m over the centre to the edge (NARROW_EDGE_MARGIN), marked "
  .. "narrow", function()
  -- one lane for both directions (no own lane)
  local pts = samples(200, 3, 0, 1)
  local lo, hi = lane(pts)
  allNear(lo, hi, NIN, 3 - NEDGE, "lf + lb = 1")
  T.ok(pts[5].narrow, "p.narrow")
  T.ok(not pts[5].blocked, "not blocked")
  lo, hi = lane(samples(200, 3, 0, 1), {rhd = true})
  allNear(lo, hi, -(3 - NEDGE), -NIN, "lf + lb = 1, left-hand")
  -- 1+1 on 5.6 m: the own side 2.8 m fits the lane corridor (1.9 + LANE_DIV_MARGIN + EDGE_MARGIN + TRACK
  -- 0.2 = 2.8): not narrow; on 5 m it does not (the 0.4.2 play test's closed corridor, never narrow before)
  pts = samples(200, 2.8, 1, 1)
  lane(pts)
  T.ok(not pts[5].narrow, "1+1 on 5.6 m is not narrow")
  T.eq(pts[5].lanes, "counted", "counted lanes")
  T.near(pts[5].lneed, 2.8, 1e-9, "the corridor's need")
  pts = samples(200, 2.5, 1, 1)
  lane(pts)
  T.ok(pts[5].narrow, "1+1 on 5 m is narrow: the lane corridor does not fit")
  -- 1+1 on 4.4 m: the own side 2.2 m < 2.3 m: narrow; the corridor (0.25
  -- m) is closed: blocked, floored to LANE_MIN_W for the solver
  pts = samples(200, 2.2, 1, 1)
  lo, hi = lane(pts)
  T.ok(pts[5].narrow, "1+1 on 4.4 m is narrow")
  local a, b = NIN, math.max(2.2 - NEDGE, L.CENTRE)
  T.ok(b - a < L.LANE_MIN_W, "closed")
  T.ok(pts[5].blocked, "blocked")
  -- (0.4.8 N2 fix) closed by its margins alone: blockMargin (vown's narrowRoom fit reads it)
  T.eq(pts[5].blockMargin, true, "a margin-only block: blockMargin")
  local m = (a + b) / 2
  T.near(lo[5], m - L.LANE_MIN_W / 2, 1e-9, "narrow lo")
  T.near(hi[5], m + L.LANE_MIN_W / 2, 1e-9, "narrow hi")
  -- one lane for both directions on 4.6 m: open (0.35 m), not blocked
  pts = samples(200, 2.3, 0, 1)
  lo, hi = lane(pts)
  T.ok(pts[5].narrow and not pts[5].blocked, "0+1 on 4.6 m: narrow, open")
  allNear(lo, hi, NIN, 2.3 - NEDGE, "0+1 on 4.6 m")
  -- the edge probe's cap still applies to the narrow edge
  pts = samples(200, 3, 0, 1)
  lo, hi = lane(pts, {sideLimit = function(ps)
    local l, r = {}, {}
    for i = 1, #ps do l[i], r[i] = L.CENTRE, L.CENTRE end
    return l, r
  end})
  allNear(lo, hi, NIN - 0.0, NIN + L.LANE_MIN_W, "capped at CENTRE: closed, the floor about its middle",
    nil, nil, (NIN + L.CENTRE) / 2)
  T.ok(pts[5].blocked, "capped: blocked")
end)

T.test("line lane: assumeTwoWay -> a road without two-way counts is one lane each way (0.4.2 9b)", function()
  -- hw 2.8 m without counts: the own side 2.8 m < 1.9 + LANE_ASSUME_SPARE (3.0): narrow
  for _, case in ipairs({{nil, nil, "no lanes"}}) do
    local pts = samples(200, 2.8, case[1], case[2])
    local lo, hi = lane(pts, {assumeTwoWay = true})
    T.ok(pts[5].narrow and not pts[5].blocked, case[3] .. ": narrow, open")
    allNear(lo, hi, NIN, 2.8 - NEDGE, case[3] .. " on hw 2.8")
    pts = samples(200, 2.8, case[1], case[2])
    lo, hi = lane(pts, {assumeTwoWay = true, rhd = true})
    allNear(lo, hi, -(2.8 - NEDGE), -NIN, case[3] .. " on hw 2.8, left-hand")
  end
  -- (Codex review m1 of 0.4.7) explicit one-way counts 1+0, 2+0 stay one-way:
  -- no assumed lanes, the bounds as without the assumption
  for _, case in ipairs({{1, 0, "1+0"}, {2, 0, "2+0"}}) do
    local pts = samples(200, 2.8, case[1], case[2])
    local lo, hi = lane(pts, {assumeTwoWay = true})
    local ref = samples(200, 2.8, case[1], case[2])
    local lo0, hi0 = lane(ref)
    T.ok(pts[5].lanes ~= "assumed" and not pts[5].narrow, case[3] .. ": not assumed two-way")
    T.ok(math.abs(lo[5] - lo0[5]) < 1e-9 and math.abs(hi[5] - hi0[5]) < 1e-9, case[3] .. ": the one-way bounds")
  end
  -- hw 3.5 without counts: the own side 3.5 m >= 3.0: a lane from the centre's divider
  local pts = samples(200, 3.5)
  local lo, hi = lane(pts, {assumeTwoWay = true})
  T.ok(not pts[5].narrow, "hw 3.5: not narrow")
  allNear(lo, hi, DIV, 3.5 - EDGE, "hw 3.5 assumed")
  -- the boundary: just below / above 2 halfWidth + LANE_ASSUME_SPARE
  local edgeW = 2 * CAR.halfWidth + L.LANE_ASSUME_SPARE
  pts = samples(100, edgeW - 0.01)
  lane(pts, {assumeTwoWay = true})
  T.ok(pts[5].narrow, "just below: narrow")
  pts = samples(100, edgeW + 0.01)
  lane(pts, {assumeTwoWay = true})
  T.ok(not pts[5].narrow, "just above: not narrow")
  -- counted samples keep their counts and their narrow test bit for bit
  for _, case in ipairs({{3.5, 1, 1}, {2.2, 1, 1}, {4.5, 1, 2}, {3, 0, 1}}) do
    local pa, pb = samples(200, case[1], case[2], case[3]), samples(200, case[1], case[2], case[3])
    local la, ha = lane(pa, {assumeTwoWay = true})
    local lb, hb = lane(pb)
    for i = 1, #pa do
      T.eq(la[i], lb[i], "counted " .. case[1] .. ": lo at " .. i)
      T.eq(ha[i], hb[i], "counted " .. case[1] .. ": hi at " .. i)
      T.eq(pa[i].narrow, pb[i].narrow, "counted " .. case[1] .. ": narrow at " .. i)
    end
  end
  -- no given width: still CENTRE on the driving side
  lo, hi = lane(samples(100, 2.8, nil, nil, nil, false), {assumeTwoWay = true})
  allNear(lo, hi, L.LANE_NOHW_SHIFT - L.CENTRE, L.LANE_NOHW_SHIFT + L.CENTRE, "no width")
end)

T.test("line lane: narrowHug -> a narrow sample's corridor LANE_MIN_W at its edge; wide samples unchanged", function()
  local pts = samples(200, 2.8)
  local lo, hi = lane(pts, {assumeTwoWay = true, narrowHug = true})
  allNear(lo, hi, 2.8 - NEDGE - L.LANE_MIN_W, 2.8 - NEDGE, "hugged")
  T.ok(not pts[5].blocked, "not blocked")
  lo, hi = lane(samples(200, 2.8), {assumeTwoWay = true, narrowHug = true, rhd = true})
  allNear(lo, hi, -(2.8 - NEDGE), -(2.8 - NEDGE - L.LANE_MIN_W), "hugged, left-hand")
  -- a 7 m two-way road is not narrow: no hug
  lo, hi = lane(samples(200, 3.5, 1, 1), {narrowHug = true})
  allNear(lo, hi, DIV, 3.5 - EDGE, "7 m 1+1")
  -- a wide stretch into a narrow one: the hug's inner bound rises ahead at BOUND_SLOPE
  pts = samples(300, 3.5, nil, nil, function(s) if s < 150 then return 1, 1 end return 0, 1 end)
  lo, hi = lane(pts, {narrowHug = true})
  for i = 2, #pts do
    T.ok(lo[i] - lo[i - 1] <= L.BOUND_SLOPE * STEP + 1e-9, "never steeper than BOUND_SLOPE at " .. i)
  end
  T.near(lo[#lo], 3.5 - NEDGE - L.LANE_MIN_W, 1e-9, "the narrow part hugged")
end)

T.test("line lane: the way in never loosens a narrow meeting's inner bound: blocked instead (0.4.2 9b)", function()
  -- hw 2.8 assumed, the car at the centre (d0 0), the meeting's stretch from s 40
  local pts = samples(300, 2.8)
  local e = {sCar = 0, hold = 6, s = 20, meetS = 40, v = 8, d0 = 0}
  local lo = lane(pts, {assumeTwoWay = true, entry = e})
  local blocked = false
  for i, p in ipairs(pts) do
    if p.s > 40 then T.ok(lo[i] >= NIN - 1e-9, "the inner bound holds at " .. p.s) end
    if p.blocked then blocked = true end
  end
  T.ok(not blocked, "a way in that fits: nothing blocked")
  -- the same way in with the meeting's stretch at s 8: the slide is not in
  -- the lane there, those samples are blocked
  pts = samples(300, 2.8)
  e = {sCar = 0, hold = 6, s = 7, meetS = 8, v = 20, d0 = 0}
  lo = lane(pts, {assumeTwoWay = true, entry = e})
  local nB, firstB = 0, nil
  for i, p in ipairs(pts) do
    if p.s > 8 then T.ok(lo[i] >= NIN - 1e-9, "the inner bound holds at " .. p.s) end
    if p.blocked then nB, firstB = nB + 1, firstB or p.s end
  end
  T.ok(nB > 0 and firstB > 8, "the slide's samples in the meeting's stretch blocked: " .. nB .. " from " .. tostring(firstB))
  -- a wide (not narrow) road: the slide loosens as before
  pts = samples(300, 3.5, 1, 1)
  e = {sCar = 0, hold = 6, s = 7, meetS = 8, v = 20, d0 = -1}
  lo = lane(pts, {entry = e})
  T.ok(lo[6] < DIV - 0.1, "a wide road's inner bound loosened by the slide")
end)

T.test("line lane: one-way roads and missing lanes are the full road bit for bit", function()
  for _, case in ipairs({{2, 0, "one-way 2+0"}, {1, 0, "one-way 1+0"}, {nil, nil, "no lanes"}}) do
    local pa, pb = samples(300, 3.5, case[1], case[2]), samples(300, 3.5, case[1], case[2])
    local lo, hi = lane(pa)
    local flo, fhi = full(pb)
    for i = 1, #pa do
      T.eq(lo[i], flo[i], case[3] .. ": lo at " .. i)
      T.eq(hi[i], fhi[i], case[3] .. ": hi at " .. i)
    end
  end
end)

T.test("line lane: one lane of a one-way road, 2 lanes behind the car and 3 from it on: the middle lane stays the middle lane (q115)", function()
  local function mid(sCar)
    local pts = samples(300, 6, nil, nil, function(s) return s < 100 and 2 or 3, 0 end)
    local entry = sCar and {sCar = sCar, s = sCar + 60, v = 30, d0 = 0, prev = function() return 0 end} or nil
    local lo, hi = lane(pts, {lane = {i = 2, n = 3, d = 0}, entry = entry})
    local k = #pts - 5
    return (lo[k] + hi[k]) / 2, hi[k] - lo[k]
  end
  local c, w = mid(120)
  T.near(c, 0, 0.3, "the middle lane's centre, " .. c)
  T.ok(w < 4, "the lane's width, not the road's: " .. w)
end)

T.test("line lane: a one-way lane's way in does not keep the old line on the oncoming side of two-way samples (q115)", function()
  local function bounds(rhd, entry)
    local pts = samples(200, 3.5, 1, 1)
    local lo, hi = lane(pts, {rhd = rhd, lane = {i = 1, n = 2, d = 0}, entry = entry})
    return lo[10], hi[10]
  end
  for _, rhd in ipairs({false, true}) do
    local x = rhd and 2 or -2 -- (the old line, on the oncoming side)
    local lo0, hi0 = bounds(rhd, nil)
    local lo1, hi1 = bounds(rhd, {sCar = 0, hold = 100, s = 160, v = 30, d0 = x, prev = function() return x end})
    T.near(rhd and hi1 or lo1, rhd and hi0 or lo0, 1e-9, "the oncoming side as without the old line, rhd " .. tostring(rhd))
  end
end)

T.test("line lane: no given width -> CENTRE moved LANE_NOHW_SHIFT to the driving side", function()
  local lo, hi = lane(samples(200, 3, 1, 1, nil, false))
  allNear(lo, hi, L.LANE_NOHW_SHIFT - L.CENTRE, L.LANE_NOHW_SHIFT + L.CENTRE, "right-hand")
  lo, hi = lane(samples(200, 3, 1, 1, nil, false), {rhd = true})
  allNear(lo, hi, -L.LANE_NOHW_SHIFT - L.CENTRE, -L.LANE_NOHW_SHIFT + L.CENTRE, "left-hand")
end)

T.test("line lane: one-way into two-way: the lane's bound narrows ahead at BOUND_SLOPE; the floor", function()
  local pts = samples(400, 3.5, nil, nil, function(s) if s < 200 then return 1, 0 end return 1, 1 end)
  local lo, hi = lane(pts)
  T.near(lo[1], -(3.5 - EDGE), 1e-9, "the one-way part: the full road")
  T.near(lo[#lo], DIV, 1e-9, "the two-way part: the lane")
  for i = 2, #pts do
    T.ok(lo[i] - lo[i - 1] <= L.BOUND_SLOPE * STEP + 1e-9, "never steeper than BOUND_SLOPE at " .. i)
    T.ok(hi[i] - lo[i] >= L.LANE_MIN_W - 1e-9, "never narrower than LANE_MIN_W at " .. i)
  end
  T.ok(lo[101] >= DIV - 1e-9, "the lane holds where it begins (s 200): narrowed ahead, not after")
  -- a lane corridor closed by the run's extra edge margin (hw 3, 1+1: own side 3 m, not narrow; 0.5 m off the
  -- right edge) floors at LANE_MIN_W about its middle
  pts = samples(100, 3, 1, 1)
  lo, hi = lane(pts, {edgeExtra = {left = 0, right = 0.5}})
  T.ok(not pts[5].narrow, "not narrow")
  local a, b = DIV, math.max(3 - EDGE - 0.5, L.CENTRE)
  T.ok(a > b, "the margins close the corridor")
  T.near(hi[5] - lo[5], L.LANE_MIN_W, 1e-9, "floored to LANE_MIN_W")
  T.near((hi[5] + lo[5]) / 2, (a + b) / 2, 1e-9, "about the middle")
end)

T.test("line lane: a closed lane corridor's way in is measured against its floor: the car in it needs no shift "
  .. "(0.4.2 play test: lane_slow late at 3 m/s for good)", function()
  -- hw 3, 1+1, 0.5 m extra off the right edge: the divider's bound DIV over the edge's, floored about the middle
  local pts = samples(200, 3, 1, 1)
  local a, b = DIV, 3 - EDGE - 0.5
  local mid = (a + b) / 2
  -- the car 0.05 m right of the floor's middle (the play test's 1.15-1.19 in [1.0, 1.3])
  local e = {sCar = 20, hold = 26, s = 100, v = 10, d0 = mid + 0.05}
  local lo, hi = lane(pts, {entry = e, edgeExtra = {left = 0, right = 0.5}})
  T.ok(a > b, "the margins close the corridor")
  T.near(hi[40] - lo[40], L.LANE_MIN_W, 1e-9, "floored to LANE_MIN_W beyond the entry")
  -- against the floor [mid - LANE_MIN_W / 2, mid + LANE_MIN_W / 2]: 0.05 m; against the crossed bounds it was
  -- (d0 + LANE_MIN_W / 2) - b = 0.35 m, above vown's ENTRY_DONE (LANE_MIN_W / 2 + 0.15): the entry never ended
  T.near(e.h, 0.05, 1e-9, "the shift into the floor corridor")
  T.ok(e.h < L.LANE_MIN_W / 2 + 0.15, "below vown's ENTRY_DONE")
  T.ok(not e.late, "not late")
end)

T.test("line lane: the way into the lane holds the previous line, slides in by the deadline, at most 1:6", function()
  local pts = samples(400, 3.5, 1, 1)
  local e = {sCar = 20, hold = 26, s = 100, v = 20, d0 = -1.5}
  local lo, hi = lane(pts, {entry = e})
  local w = L.LANE_MIN_W / 2
  T.near(e.h, DIV + 1.5 + L.LANE_MIN_W / 2, 1e-9, "the band's shift needed: d0 -> the lane's lo")
  T.ok(not e.late, "in time")
  T.near(e.slope, L.BOUND_SLOPE, 1e-12, "a long way in: the least slope (1:15)")
  T.ok(e.sLane <= e.s + 1e-9, "the lane reached by the deadline: " .. e.sLane)
  for i, p in ipairs(pts) do
    if p.s <= e.hold then T.ok(lo[i] <= -1.5 - w + 1e-9 and hi[i] >= -1.5 + w - 1e-9, "contains the car at " .. p.s) end
    if p.s >= e.sLane then T.near(lo[i], DIV, 1e-9, "the lane beyond sLane at " .. p.s) end
    if i > 1 then T.ok(lo[i] - lo[i - 1] <= L.LANE_SLOPE_MAX * STEP + 1e-9, "at most 1:6 at " .. p.s) end
  end
  -- the previous line (prev) is kept up to hold
  local pts2 = samples(400, 3.5, 1, 1)
  local e2 = {sCar = 20, hold = 40, s = 150, v = 15, d0 = -1.5, prev = function(s) return -1.5 + 0.05 * (s - 20) end}
  lo, hi = lane(pts2, {entry = e2})
  for i, p in ipairs(pts2) do
    if p.s >= 20 and p.s <= 40 then
      local c = -1.5 + 0.05 * (p.s - 20)
      T.ok(lo[i] <= c - w + 1e-9 and hi[i] >= c + w - 1e-9, "contains the previous line at " .. p.s)
    end
  end
  T.near(e2.h, DIV - (-0.5) + L.LANE_MIN_W / 2, 1e-9, "the shift from the previous line's place at hold")
  -- late: a deadline 14 m after hold at 20 m/s needs more than laneSlope
  local pts3 = samples(400, 3.5, 1, 1)
  local e3 = {sCar = 20, hold = 26, s = 40, v = 20, d0 = -1.5}
  lo = lane(pts3, {entry = e3})
  T.ok(e3.late, "late")
  T.near(e3.slope, L.laneSlope(e3.h, 20), 1e-12, "at the steepest allowed")
  T.ok(e3.slope <= L.LANE_SLOPE_MAX, "at most 1:6")
  T.ok(e3.sLane > e3.s, "the lane only after the deadline")
  for i = 2, #pts3 do T.ok(lo[i] - lo[i - 1] <= e3.slope * STEP + 1e-9, "the slide's slope at " .. pts3[i].s) end
  -- already in the lane: nothing to shift
  local e4 = {sCar = 20, hold = 26, s = 60, v = 20, d0 = 1.6}
  lane(samples(400, 3.5, 1, 1), {entry = e4})
  T.eq(e4.h, 0, "no shift in the lane")
  T.ok(not e4.late, "not late")
end)

T.test("line lane: laneSlope is 1:6 up to ~15 m/s, gentler above, never below 1:15", function()
  T.near(L.laneSlope(3, 10), L.LANE_SLOPE_MAX, 1e-12, "10 m/s: 1:6")
  T.ok(L.laneSlope(3, 25) < L.LANE_SLOPE_MAX and L.laneSlope(3, 25) > 1 / 11, "25 m/s ~1:10: " .. L.laneSlope(3, 25))
  T.near(L.laneSlope(0.1, 60), L.BOUND_SLOPE, 1e-12, "never below BOUND_SLOPE")
  T.near(L.laneSlope(3, nil), L.LANE_SLOPE_MAX, 1e-12, "no speed: the cap")
end)

-- 0.4.1: the slide into the lane starts softly (laneEntryLength): the
-- deadline's slope is the one whose soft start + linear part shifts h
-- exactly by the deadline, and on a straight the least-curvature line
-- through the way in asks at most ~6 m/s^2 at 20-45 m/s (0.4.0: a linear
-- slide from hold cornered the bound where the anchored line ends, |k|
-- ~0.01 1/m: 20 m/s^2 at 45 m/s, the profile braked).
T.test("line lane: the way in starts softly; its slope meets the deadline; <= ~6 m/s^2 up to 45 m/s", function()
  local e = {sCar = 20, hold = 26, s = 66, v = 20, d0 = -1.5}
  lane(samples(400, 3.5, 1, 1), {entry = e})
  T.ok(not e.late and e.slope > L.BOUND_SLOPE and e.slope < L.laneSlope(e.h, 20), "between the floor and the cap: "
    .. e.slope)
  T.near(e.sLane, e.s, 1e-9, "the lane reached just at the deadline")
  T.near(L.laneEntryLength(e.h, 20, e.slope), e.s - e.hold, 1e-9, "laneEntryLength agrees")
  local P = require("fearless/path")
  local function route(off)
    local r = {}
    for x = -40, 600, 10 do r[#r + 1] = {x = x, y = -off, z = 0, hw = 3.5, lf = 1, lb = 1} end
    return r
  end
  local opts = {hw = 3, corridor = 0.75, corridorZ = 0.35}
  for _, v in ipairs({20, 30, 45}) do
    for _, d0 in ipairs({0.85, 0, -1.75}) do
      local prev = P.build(route(d0), opts)
      local fromS = 40
      local hold = fromS + math.max(1, v * 0.25)
      local en = {sCar = fromS, s = fromS + 300, v = v, hold = hold, d0 = d0, prev = function() return d0 end}
      local path = P.build(route(0), {hw = 3, corridor = 0.75, corridorZ = 0.35,
        bounds = L.bounds("lane", CAR, {entry = en}), anchor = {path = prev, untilS = hold, fromS = fromS}})
      T.ok(path.line and path.line.ok, "solved")
      local kmax, at = 0, 0
      for _, p in ipairs(path.pts) do
        if p.s > fromS and p.s < fromS + 200 and math.abs(p.k) > kmax then kmax, at = math.abs(p.k), p.s - fromS end
      end
      T.ok(kmax * v * v <= 6, string.format("%d m/s from d0 %.2f: %.2f m/s^2 at +%.0f m (sLane +%.1f)", v, d0,
        kmax * v * v, at, en.sLane - fromS))
    end
  end
end)

-- 0.4.3 5d: the lane mode never leaves the road's own room (line.room: hw - halfWidth - TRACK_LOW, a kerb's
-- lateral where nearer, as the full road's p.rmL, p.rmR).
-- kl, kr (optional): the kerb laterals left, right (one value for every sample); the room computed here, not
-- read from the samples
local function allInRoom(pts, lo, hi, what, kl, kr)
  for i, p in ipairs(pts) do
    local rL, rR = L.room(p, CAR.halfWidth, kl, kr)
    local a, b = -rL, rR
    T.ok(lo[i] >= a - 1e-12 and hi[i] <= b + 1e-12, string.format("%s: [%.3f, %.3f] within the room [%.3f, %.3f] "
      .. "at %d", what, lo[i], hi[i], a, b, i))
  end
end

local function kerbsAll(left, right)
  return function(ps)
    local l, r = {}, {}
    for i = 1, #ps do l[i], r[i] = left, right end
    return l, r
  end
end

T.test("line lane room: a narrow road's meeting without an ok probe is blocked within the room; on a probed "
  .. "shoulder it widens past the hw's room but never past a kerb face", function()
  -- hw 2.6, 1+1 (narrow: road bound 1.3, room 1.55), the oncoming car's inner bound over s 80-120, a 2.5 m
  -- shoulder; sample 51 (s 100) in the stretch
  local room, road, i = 2.6 - CAR.halfWidth - L.TRACK_LOW, 2.6 - NEDGE, 51
  local function run(rhd, inner, extra, kerb)
    local mt = {inner = rhd and -inner or inner, sA = 80, sZ = 120, shoulder = 2.5}
    for k, v in pairs(extra) do mt[k] = v end
    local pts = samples(200, 2.6, 1, 1)
    local o = {rhd = rhd, meet = mt}
    if kerb then o.kerbs = rhd and kerbsAll(kerb, nil) or kerbsAll(nil, kerb) end
    local lo, hi = lane(pts, o)
    -- mirrored to right-hand traffic
    if not rhd then return pts, lo, hi end
    local mlo, mhi = {}, {}
    for j = 1, #lo do mlo[j], mhi[j] = -hi[j], -lo[j] end
    return pts, mlo, mhi
  end
  local function strip(rhd)
    local lat = rhd and -2.6 or 2.6
    return function() return {s = {0, 400}, lat = {lat, lat}} end
  end
  for _, rhd in ipairs({false, true}) do
    local tag = rhd and "rhd " or ""
    -- no candidate, no accepted strip: nothing widened, blocked at the road's bound, within the room
    local pts, lo, hi = run(rhd, 1.9, {})
    allInRoom(pts, lo, hi, tag .. "no probe") -- (the room is symmetric: the mirrored pair checks the same)
    T.ok(pts[i].mneed and pts[i].blocked and not pts[i].mwide, tag .. "no probe: blocked, not widened")
    T.near(hi[i], road, 1e-9, tag .. "no probe: at the road's bound")
    T.near(lo[i], road - L.LANE_MIN_W, 1e-9, tag .. "no probe: LANE_MIN_W wide")
    -- an accepted strip at lat 2.6 (beyond the hw's room 1.55): widened to it + slack, as before 5d
    pts, lo, hi = run(rhd, 1.5, {strip = strip(rhd)})
    T.ok(pts[i].mwide and not pts[i].blocked, tag .. "strip: widened")
    T.near(hi[i], 2.6 + 0.1, 1e-9, tag .. "strip: the strip's line + slack, past the room " .. room)
    -- the candidate (the probe's build): the shoulder's reach
    pts, lo, hi = run(rhd, 1.5, {candidate = true})
    T.near(hi[i], 2.6 + 2.5 - CAR.halfWidth, 1e-9, tag .. "candidate: the shoulder's reach")
    -- a kerb face at 3.0 on the shoulder: never past it (3.0 - halfWidth - TRACK_LOW)
    local kLim = 3.0 - CAR.halfWidth - L.TRACK_LOW
    for _, ex in ipairs({{strip = strip(rhd)}, {candidate = true}}) do
      pts, lo, hi = run(rhd, 1.5, ex, 3.0)
      local what = tag .. (ex.candidate and "candidate" or "strip") .. ", kerb 3.0"
      T.ok(pts[i].mwide, what .. ": widened")
      T.near(hi[i], kLim, 1e-9, what .. ": at the kerb face's limit")
      for j = 1, #hi do T.ok(hi[j] <= kLim + 1e-12, what .. ": never past it at " .. j) end
    end
    -- a kerb at 2.2, inside the hw: no shoulder at all, blocked within the kerb's room
    pts, lo, hi = run(rhd, 1.9, {strip = strip(rhd)}, 2.2)
    local kRoom = 2.2 - CAR.halfWidth - L.TRACK_LOW
    T.ok(pts[i].blocked and not pts[i].mwide, tag .. "kerb 2.2: blocked, not widened")
    for j = 1, #hi do T.ok(hi[j] <= kRoom + 1e-12, tag .. "kerb 2.2: within its room at " .. j) end
  end
end)

T.test("line lane room: a kerb at 1.4 m clamps the lane's bound (kerbs as the full road's)", function()
  local room = 1.4 - CAR.halfWidth - L.TRACK_LOW -- 0.35
  local function kerbAt(left, right)
    return function(ps)
      local l, r = {}, {}
      for i = 1, #ps do l[i], r[i] = left, right end
      return l, r
    end
  end
  -- a 7 m 1+1 road, the kerb on the driving side: the lane [1.25, 1.95] lies beyond it; it collapses at the
  -- kerb's room and floors there (LANE_MIN_W about its middle, cut at the room)
  local pts = samples(200, 3.5, 1, 1)
  local lo, hi = lane(pts, {kerbs = kerbAt(nil, 1.4)})
  allInRoom(pts, lo, hi, "kerb right", nil, 1.4)
  T.near(hi[20], room, 1e-12, "hi: the kerb's room")
  T.near(lo[20], room - L.LANE_MIN_W / 2, 1e-12, "lo: the floor's half below it")
  T.eq(pts[20].rmR, nil, "the room not kept on the lane samples (path's anchor, vown's passage cap read rmL, rmR)")
  -- left-hand traffic, the kerb on the left
  pts = samples(200, 3.5, 1, 1)
  lo, hi = lane(pts, {rhd = true, kerbs = kerbAt(1.4, nil)})
  allInRoom(pts, lo, hi, "kerb left, rhd", 1.4, nil)
  T.near(lo[20], -room, 1e-12, "rhd lo: the kerb's room")
  -- the kerb on the oncoming side binds nothing of the own lane
  lo, hi = lane(samples(200, 3.5, 1, 1), {kerbs = kerbAt(1.4, nil)})
  allNear(lo, hi, DIV, 3.5 - EDGE, "kerb on the oncoming side")
  -- a narrow road (hw 2.6) with the kerb on the driving side: the own corridor closed, blocked
  pts = samples(200, 2.6, 1, 1)
  lo, hi = lane(pts, {kerbs = kerbAt(nil, 1.4)})
  allInRoom(pts, lo, hi, "narrow, kerb right", nil, 1.4)
  T.ok(pts[20].narrow and pts[20].blocked, "narrow and blocked")
  -- (0.4.8 N2 fix) closed by the kerb's hard limit: not a margin-only block
  T.eq(pts[20].blockMargin, nil, "a kerb's hard closure: no blockMargin")
  -- a kerb beyond the bound (2.9 on a 7 m road: room 1.85 < the lane's 1.95) cuts the edge bound to it
  lo, hi = lane(samples(200, 3.5, 1, 1), {kerbs = kerbAt(nil, 2.9)})
  T.near(hi[20], 2.9 - CAR.halfWidth - L.TRACK_LOW, 1e-12, "a farther kerb: hi at its room")
  T.near(lo[20], DIV, 1e-12, "lo unchanged")
end)

T.test("line lane room: the way in (applyEntry) stays within the room", function()
  -- the previous (full road) line at the left room's edge of a 7 m road: its band LANE_MIN_W / 2 beyond it
  local room = 3.5 - CAR.halfWidth - L.TRACK_LOW -- 2.45
  local pts = samples(200, 3.5, 1, 1)
  local e = {sCar = 0, hold = 10, s = 80, v = 15, d0 = -room}
  local lo, hi = lane(pts, {entry = e})
  allInRoom(pts, lo, hi, "entry from the left edge")
  T.near(lo[1], -room, 1e-12, "held at the room's edge, not beyond")
  T.near(lo[#lo], DIV, 1e-12, "in the lane at the end")
  T.ok(e.h > 0 and not e.late, "the shift into the lane as before")
  -- rhd: the previous line at the right edge
  pts = samples(200, 3.5, 1, 1)
  e = {sCar = 0, hold = 10, s = 80, v = 15, d0 = room}
  lo, hi = lane(pts, {rhd = true, entry = e})
  allInRoom(pts, lo, hi, "rhd entry from the right edge")
  T.near(hi[1], room, 1e-12, "rhd: held at the room's edge")
  -- a car beyond the room (a shoulder evasion's line at -3.2): the way in contains the car's own line, not
  -- its band's LANE_MIN_W / 2, and slides back into the room with it
  pts = samples(200, 3.5, 1, 1)
  e = {sCar = 0, hold = 10, s = 80, v = 15, d0 = -3.2}
  lo, hi = lane(pts, {entry = e})
  T.near(lo[1], -3.2, 1e-12, "the car's own line held beyond the room")
  for i = 2, #pts do
    T.ok(lo[i] >= lo[i - 1] - 1e-12, "never wider ahead at " .. i)
    T.ok(lo[i] >= math.min(-room, -3.2) - 1e-12, "never beyond the car's line at " .. i)
  end
  T.near(lo[#lo], DIV, 1e-12, "in the lane at the end")
  -- a kerb face at 3.0 stays a hard limit even then
  pts = samples(200, 3.5, 1, 1)
  e = {sCar = 0, hold = 10, s = 80, v = 15, d0 = -3.2}
  lo = lane(pts, {entry = e, kerbs = function(ps)
    local l = {}
    for i = 1, #ps do l[i] = 3.0 end
    return l, {}
  end})
  T.near(lo[1], -(3.0 - CAR.halfWidth - L.TRACK_LOW), 1e-12, "a kerb face caps the held line")
  -- a narrow road (hw 1.6: room 0.55): the CENTRE floor, the edge's relief and the LANE_MIN_W floor within it
  pts = samples(200, 1.6, 1, 1)
  lo, hi = lane(pts, {entry = {sCar = 0, s = 40, v = 10, d0 = 0}})
  allInRoom(pts, lo, hi, "hw 1.6")
end)

T.test("line lane room: a wide road (bounds far inside the room) is bit for bit as before 5d", function()
  -- a 1+1 road (hw 3.5) with a bend each way and a 2+1 stretch (hw 4.5); the sums of i * lo, i * hi from
  -- the head before 5d (9d45612)
  local function pts()
    local out = {}
    for i = 0, 150 do
      local s = i * 2
      local k = (s > 60 and s < 120) and -1 / 60 or ((s > 180 and s < 220) and 1 / 40 or 0)
      local lf, lb = 1, 1
      if s > 240 then lf, lb = 2, 1 end
      out[#out + 1] = {s = s, x = s, y = 0, hw = s > 240 and 4.5 or 3.5, hwGiven = true, k = k, dev = 0, lf = lf,
        lb = lb}
    end
    return out
  end
  local cases = {
    {"plain", {}, "9165.7333333333336 25170.733333333334"},
    {"rhd", {rhd = true}, "-25170.733333333334 -9165.7333333333336"},
    {"entry", {entry = {sCar = 0, hold = 6, s = 60, v = 15, d0 = 0.2, prev = function(s) return 0.2 + 0.001 * s end}},
      "9109.0704444444455 25170.733333333334"},
    {"hug+assume", {narrowHug = true, assumeTwoWay = true}, "9165.7333333333336 25170.733333333334"},
    {"meet out of window", {meet = {inner = 2, sA = 500, sZ = 600, shoulder = 2}},
      "9165.7333333333336 25170.733333333334"},
    {"edge", {edgeExtra = {left = 0.1, right = 0.2}, trackMin = 0.3}, "9165.7333333333336 21727.933333333331"},
    {"kerbs far", {kerbs = function(ps)
      local l = {}
      for i = 1, #ps do l[i] = 5 end
      return l, l
    end}, "9165.7333333333336 25170.733333333334"},
  }
  for _, c in ipairs(cases) do
    local p = pts()
    local lo, hi = L.bounds("lane", CAR, c[2])(p)
    local a, b = 0, 0
    for i = 1, #p do a, b = a + lo[i] * i, b + hi[i] * i end
    T.eq(string.format("%.17g %.17g", a, b), c[3], c[1])
  end
end)

-- 0.4.3 5d review (Codex, round 1): the anchor's hard limit on lane samples, the slope at a clamp's edge, the
-- way in's allowance only for a car beyond the room and up to sLane, a widened sample's outer bound, blocked on
-- any width, a broken strip profile, kerbs without a given width.

T.test("line lane room: path's anchor never holds the previous lane line past a kerb's limit (p.hlL, p.hlR)",
  function()
  local P = require("fearless/path")
  local function route(off)
    local r = {}
    for x = -40, 400, 10 do r[#r + 1] = {x = x, y = -off, z = 0, hw = 3.5, lf = 1, lb = 1} end
    return r
  end
  local base = {hw = 3, corridor = 0.75, corridorZ = 0.35}
  -- the previous line on the lane's inner bound (DIV 1.25); a kerb at 2.1 on the right from s 30 on: its limit
  -- 2.1 - 0.95 - TRACK_LOW = 1.05 (the lane collapses there)
  local prev = P.build(route(DIV), base)
  local k0, lim = 30, 2.1 - CAR.halfWidth - L.TRACK_LOW
  local kerbs = function(ps)
    local kr = {}
    for i, p in ipairs(ps) do if p.s >= k0 then kr[i] = 2.1 end end
    return {}, kr
  end
  local o = {hw = 3, corridor = 0.75, corridorZ = 0.35, bounds = L.bounds("lane", CAR, {kerbs = kerbs}),
    anchor = {path = prev, untilS = 60, fromS = 20, carS = 20}}
  local path = P.build(route(0), o)
  T.ok(path.line and path.line.ok, "solved: " .. tostring(path.line and path.line.why))
  local worst, at = -1, nil
  for _, p in ipairs(path.pts) do
    if p.s >= k0 and p.s <= 70 and p.dev > worst then worst, at = p.dev, p.s end
  end
  print(string.format("lane anchor: dev max %.3f at s %.1f from the kerb on (limit %.2f)", worst, at or -1, lim))
  T.ok(worst <= lim + 0.05 + 1e-6, string.format("within the limit + ANCHOR_TOL: %.3f at s %.1f", worst, at or -1))
  for _, p in ipairs(path.pts) do
    if p.s >= k0 + 2 then T.near(p.hlR, lim, 1e-9, "the kerb's limit kept as p.hlR at s " .. p.s) end
    T.eq(p.rmR, nil, "no rmR on a lane sample (vown's passage cap) at s " .. p.s)
  end
end)

T.test("line lane room: a kerb's clamp narrows the bounds at BOUND_SLOPE before it, no jump at its edge", function()
  -- the review's case: a 7 m road, a kerb at 1.4 on the right from s 50 (limit 0.35); the lane [1.25, 1.95]
  local function kerbs(ps)
    local kr = {}
    for i, p in ipairs(ps) do if p.s >= 50 then kr[i] = 1.4 end end
    return {}, kr
  end
  local pts = samples(200, 3.5, 1, 1)
  local lo, hi = lane(pts, {kerbs = kerbs})
  local lim = 1.4 - CAR.halfWidth - L.TRACK_LOW
  for i = 2, #pts do
    local ds = pts[i].s - pts[i - 1].s
    T.ok(math.abs(lo[i] - lo[i - 1]) <= L.BOUND_SLOPE * ds + 1e-9, string.format("lo %.3f -> %.3f at s %d",
      lo[i - 1], lo[i], pts[i].s))
    T.ok(math.abs(hi[i] - hi[i - 1]) <= L.BOUND_SLOPE * ds + 1e-9, string.format("hi %.3f -> %.3f at s %d",
      hi[i - 1], hi[i], pts[i].s))
    if pts[i].s >= 50 then T.ok(hi[i] <= lim + 1e-12, "within the kerb's limit at s " .. pts[i].s) end
  end
  T.near(hi[1], 3.5 - EDGE, 1e-12, "far before it the lane as before")
  -- the solved line follows at the slope
  local P = require("fearless/path")
  local r = {}
  for x = 0, 200, 10 do r[#r + 1] = {x = x, y = 0, z = 0, hw = 3.5, lf = 1, lb = 1} end
  local path = P.build(r, {hw = 3, corridor = 0.75, corridorZ = 0.35, bounds = L.bounds("lane", CAR, {kerbs = kerbs})})
  T.ok(path.line and path.line.ok, "solved")
  local q = path.pts
  for i = 2, #q do
    local ds = q[i].s - q[i - 1].s
    T.ok(math.abs(q[i].dev - q[i - 1].dev) <= L.BOUND_SLOPE * ds + 1e-6, string.format("the line %.3f -> %.3f at s "
      .. "%.1f", q[i - 1].dev, q[i].dev, q[i].s))
  end
end)

T.test("line lane room: the way in passes the room only for a car beyond it, never past sLane", function()
  for _, rhd in ipairs({false, true}) do
    local sg = rhd and -1 or 1
    local tag = rhd and "rhd " or ""
    -- the car in the middle (d0 0), its previous line ahead out at 2.3 on a hw 2.6 road (room 1.55)
    local pts = samples(200, 2.6, 1, 1)
    local e = {sCar = 0, hold = 30, s = 80, v = 10, d0 = 0, prev = function(s) return s < 10 and 0 or sg * 2.3 end}
    local lo, hi = lane(pts, {rhd = rhd, entry = e})
    allInRoom(pts, lo, hi, tag .. "the car inside the room")
    -- a car in its lane on a 7 m road narrowing to hw 1.65 (room 0.6) from s 24 on: inside the room, held within it
    pts = samples(200, 3.5, 1, 1)
    for _, p in ipairs(pts) do if p.s >= 24 then p.hw = 1.65 end end
    e = {sCar = 0, hold = 20, s = 40, v = 10, d0 = sg * 1.6, prev = function() return sg * 1.6 end}
    lo, hi = lane(pts, {rhd = rhd, entry = e})
    allInRoom(pts, lo, hi, tag .. "a road narrowing ahead")
    -- a car beyond the room (d0 2.6, room 2.45): its line held, the room again from sLane on (the road narrowed
    -- to hw 1.65 from s 40)
    pts = samples(200, 3.5, 1, 1)
    for _, p in ipairs(pts) do if p.s >= 40 then p.hw = 1.65 end end
    e = {sCar = 0, hold = 10, s = 30, v = 10, d0 = sg * 2.6}
    lo, hi = lane(pts, {rhd = rhd, entry = e})
    T.near(rhd and -lo[1] or hi[1], 2.6, 1e-9, tag .. "beyond the room: the car's own line held")
    local after = {}
    for i, p in ipairs(pts) do if p.s >= e.sLane then after[#after + 1] = i end end
    T.ok(#after > 0 and e.sLane < 40, tag .. "sLane before the narrowing: " .. tostring(e.sLane))
    for _, i in ipairs(after) do
      local rL, rR = L.room(pts[i], CAR.halfWidth)
      T.ok(lo[i] >= -rL - 1e-12 and hi[i] <= rR + 1e-12, string.format("%sfrom sLane on within the room at s %d: "
        .. "[%.3f, %.3f], room %.3f", tag, pts[i].s, lo[i], hi[i], rR))
    end
  end
end)

T.test("line lane room: a car back from the shoulder comes down to a narrower room at the slope, also with h 0",
  function()
  -- the re-review's case: the car at 2.00 (its line held to 38), hw 2.05 (room 1.00) on the narrow part, the road
  -- wide (hw 4) from x 60, so the lane at the deadline (s 120) already takes the held line: h 0, sLane = hold; at
  -- deadline 80 h 0.33 and sLane 43.8, the same cut. The bounds come down at BOUND_SLOPE, never by a step to the room
  -- (3fa4890: 2.00 -> 1.00 at x 40); the solved line follows, rounding the slide's corners by < 1 cm per sample
  -- as on any way in (3fa4890's uncut way in: 0.139 m per 2 m too)
  local P = require("fearless/path")
  for _, rhd in ipairs({false, true}) do
    local sg = rhd and -1 or 1
    local function route(off)
      local r = {}
      for x = 0, 300, 10 do r[#r + 1] = {x = x, y = -off, z = 0, hw = x < 60 and 2.05 or 4.0, lf = 1, lb = 1} end
      return r
    end
    local prev = P.build(route(sg * 2.0), {hw = 3, corridor = 0.75, corridorZ = 0.35})
    for _, deadline in ipairs({120, 80}) do
      local what = string.format("%sdeadline %d", rhd and "rhd " or "", deadline)
      local e = {sCar = 20, hold = 38, s = deadline, v = 10, d0 = sg * 2.0}
      local path = P.build(route(0), {hw = 3, corridor = 0.75, corridorZ = 0.35,
        bounds = L.bounds("lane", CAR, {rhd = rhd, entry = e}), anchor = {path = prev, untilS = 38, fromS = 20, carS = 20}})
      T.ok(path.line and path.line.ok, what .. ": solved: " .. tostring(path.line and path.line.why))
      if deadline == 120 then T.ok(e.h == 0 and e.sLane == 38, what .. ": h 0, sLane at hold") end
      local q, worst = path.pts, 0
      for i = 2, #q do
        if q[i - 1].s >= 20 then
          local ds = q[i].s - q[i - 1].s
          for _, f in ipairs({"blo", "bhi"}) do
            T.ok(math.abs(q[i][f] - q[i - 1][f]) <= L.BOUND_SLOPE * ds + 1e-3, string.format("%s: %s %.3f -> %.3f at "
              .. "s %.1f", what, f, q[i - 1][f], q[i][f], q[i].s))
          end
          worst = math.max(worst, math.abs(q[i].dev - q[i - 1].dev) - L.BOUND_SLOPE * ds)
          T.ok(math.abs(q[i].dev - q[i - 1].dev) <= L.BOUND_SLOPE * ds + 0.01, string.format("%s: the line %.3f -> "
            .. "%.3f at s %.1f", what, q[i - 1].dev, q[i].dev, q[i].s))
        end
      end
      print(string.format("way in to a narrower room, %s: the line's largest change beyond BOUND_SLOPE %.4f m", what,
        worst))
    end
  end
end)

T.test("line lane room: on a widened meeting sample the way in never passes the meeting's outer bound", function()
  -- hw 2.6 1+1 (room 1.55), an accepted strip at lat 1.42: the outer bound 1.42 + SLACK 0.1 = 1.52; the car at
  -- the room's edge (1.55) and just beyond it (1.6), the meeting from its place on
  for _, rhd in ipairs({false, true}) do
    local sg = rhd and -1 or 1
    for _, d0 in ipairs({1.55, 1.6}) do
      local pts = samples(200, 2.6, 1, 1)
      local mt = {inner = sg * 1.5, sA = 0, sZ = 40, shoulder = 2.5,
        strip = function() return {s = {0, 400}, lat = {sg * 1.42, sg * 1.42}} end}
      local e = {sCar = 0, hold = 10, s = 60, v = 10, d0 = sg * d0}
      local lo, hi = lane(pts, {rhd = rhd, meet = mt, entry = e})
      local what = string.format("%sd0 %.2f", rhd and "rhd " or "", d0)
      local wide = 0
      for i, p in ipairs(pts) do
        if p.mwide then
          wide = wide + 1
          local out = rhd and -lo[i] or hi[i]
          T.ok(out <= 1.52 + 1e-9, string.format("%s: within the outer bound at s %d: %.3f", what, p.s, out))
        end
      end
      T.ok(wide > 0, what .. ": widened samples")
    end
  end
end)

T.test("line lane room: a corridor the clamp collapses is blocked on any road width", function()
  -- a 7 m road (not narrow), a kerb at 1.4 on the driving side: the lane [1.25, 1.95] beyond its limit 0.35
  for _, rhd in ipairs({false, true}) do
    local pts = samples(200, 3.5, 1, 1)
    lane(pts, {rhd = rhd, kerbs = rhd and kerbsAll(1.4, nil) or kerbsAll(nil, 1.4)})
    T.ok(not pts[20].narrow and pts[20].blocked, (rhd and "rhd " or "") .. "wide, closed by the kerb: blocked")
    T.eq(pts[20].blockMargin, nil, (rhd and "rhd " or "") .. "a hard closure: no blockMargin (0.4.8 N2 fix)")
  end
  local pts = samples(200, 3.5, 1, 1)
  lane(pts)
  T.ok(not pts[20].blocked, "an open lane: not blocked")
end)

T.test("line lane room: a strip profile with a NaN or missing lateral widens nothing there", function()
  for _, rhd in ipairs({false, true}) do
    for _, lat in ipairs({{0 / 0, 0 / 0}, {}, {2.6, 0 / 0}}) do
      local pts = samples(200, 2.6, 1, 1)
      local mt = {inner = rhd and -1.9 or 1.9, sA = 80, sZ = 120, shoulder = 2.5,
        strip = function() return {s = {0, 400}, lat = lat} end}
      local ok, lo, hi = pcall(lane, pts, {rhd = rhd, meet = mt})
      local what = string.format("%s#lat %d", rhd and "rhd " or "", #lat)
      T.ok(ok, what .. ": no error: " .. tostring(ok or lo))
      if ok then
        T.ok(pts[51].mneed and pts[51].blocked and not pts[51].mwide, what .. ": blocked, not widened")
        allInRoom(pts, lo, hi, what)
      end
    end
  end
end)

T.test("line lane room: a kerb binds a sample without a given width too", function()
  local pts = samples(200, 3.5, 1, 1, nil, false)
  local lo, hi = lane(pts, {kerbs = kerbsAll(nil, 2.1)})
  local lim = 2.1 - CAR.halfWidth - L.TRACK_LOW
  for i = 1, #pts do T.ok(hi[i] <= lim + 1e-12, string.format("within the kerb's limit at %d: %.3f", i, hi[i])) end
  pts = samples(200, 3.5, 1, 1, nil, false)
  lo, hi = lane(pts, {rhd = true, kerbs = kerbsAll(2.1, nil)})
  for i = 1, #pts do T.ok(-lo[i] <= lim + 1e-12, string.format("rhd: within the kerb's limit at %d", i)) end
end)
