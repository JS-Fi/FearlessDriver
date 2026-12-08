-- fearless/window: the own driver's route window cut from the GPS route
-- (docs/v0.3-plan.md 5.1): length, back extension, cut at the length, goal
-- distance, half-widths, spacing and the point cap.
local T = require("testlib")
local E = require("env")

local env = E.newEnv({})
local WIN = env.require("fearless/window")

local abs, sqrt = math.abs, math.sqrt

local function near(a, b, tol, msg)
  T.ok(abs(a - b) <= tol, string.format("%s: %.4f vs %.4f (tol %g)", msg, a, b, tol))
end

-- Straight route north from (0, 0): a point every `step` m up to `len` m.
local function straight(len, step, hw)
  local out = {}
  for d = 0, len, step do out[#out + 1] = {x = 0, y = d, z = 0, hw = hw} end
  return out
end

local function polyLength(pts)
  local s = 0
  for i = 2, #pts do
    local a, b = pts[i - 1], pts[i]
    s = s + sqrt((b.x - a.x) ^ 2 + (b.y - a.y) ^ 2 + (b.z - a.z) ^ 2)
  end
  return s
end

T.test("window: length max(300, v^2/(2*2.5) + v*1 s + 100), at most 2600", function()
  T.eq(WIN.length(0), 300, "standing")
  near(WIN.length(30), 310, 1e-9, "30 m/s")
  near(WIN.length(50), 650, 1e-9, "50 m/s")
  near(WIN.length(100), 2200, 1e-9, "100 m/s")
  T.eq(WIN.length(111), 2600, "capped (2675 m uncapped)")
  T.eq(WIN.length(0 / 0), 300, "NaN speed")
  T.eq(WIN.length(-5), 300, "negative speed")
end)

T.test("window: a long route is cut at len ahead, starts BACK behind, no goal", function()
  local w = WIN.cut(straight(1000, 50, 3.5), 300)
  T.ok(w, "window")
  near(w.pts[1].y, -WIN.BACK, 1e-9, "first point BACK m behind the car's place")
  near(w.pts[2].y, 0, 1e-9, "second point at the car's place")
  near(w.pts[#w.pts].y, 300, 1e-9, "last point exactly len ahead")
  T.eq(w.goalDist, nil, "goal not in the window")
  near(w.length, WIN.BACK + 300, 1e-9, "length")
  near(polyLength(w.pts), w.length, 1e-6, "length is the polyline length")
  for _, p in ipairs(w.pts) do T.eq(p.hw, 3.5, "hw kept") end
end)

T.test("window: a route ending inside the window carries the goal distance from the window start", function()
  local w = WIN.cut(straight(200, 20, 3), 300)
  near(w.pts[#w.pts].y, 200, 1e-9, "ends at the goal")
  near(w.goalDist, WIN.BACK + 200, 1e-9, "goalDist")
  near(w.goalDist, polyLength(w.pts), 1e-6, "goalDist = the window's own length")
end)

T.test("window: a route exactly len long still has its goal; one cm longer does not", function()
  T.ok(WIN.cut(straight(300, 50, 3), 300).goalDist, "exactly len: goal in")
  local r = straight(300, 50, 3)
  r[#r + 1] = {x = 0, y = 300.01, z = 0, hw = 3}
  T.eq(WIN.cut(r, 300).goalDist, nil, "beyond len: goal out")
end)

T.test("window: missing half-widths come from the next point, the last from the previous one", function()
  local r = {{x = 0, y = 0, z = 0}, {x = 0, y = 30, z = 0, hw = 4}, {x = 0, y = 60, z = 0, hw = 2},
    {x = 0, y = 90, z = 0}}
  local w = WIN.cut(r, 300)
  T.eq(w.pts[1].hw, 4, "back point")
  T.eq(w.pts[2].hw, 4, "start point (not a map node)")
  T.eq(w.pts[#w.pts].hw, 2, "end point (not a map node)")
  local none = WIN.cut({{x = 0, y = 0, z = 0}, {x = 0, y = 50, z = 0}}, 300)
  T.eq(none.pts[2].hw, nil, "no half-width anywhere: nil (the car's default)")
end)

T.test("window: hwGiven marks filled-in widths false; the leading fill and given widths stay nil", function()
  local r = {{x = 0, y = 0, z = 0}, {x = 0, y = 30, z = 0, hw = 4}, {x = 0, y = 60, z = 0},
    {x = 0, y = 90, z = 0, hw = 3}, {x = 0, y = 120, z = 0}}
  local w = WIN.cut(r, 300)
  T.eq(#w.pts, 6, "back point + five route points")
  T.eq(w.pts[1].hwGiven, nil, "back point: shares route[1]'s leading fill")
  T.eq(w.pts[2].hw, 4, "leading fill width from the next point")
  T.eq(w.pts[2].hwGiven, nil, "leading fill counts as given (the car's segment)")
  T.eq(w.pts[3].hwGiven, nil, "given width")
  T.eq(w.pts[4].hw, 3, "gap filled from the next point")
  T.eq(w.pts[4].hwGiven, false, "filled gap is not given")
  T.eq(w.pts[5].hwGiven, nil, "given width after the gap")
  T.eq(w.pts[6].hw, 3, "last point filled from the previous point")
  T.eq(w.pts[6].hwGiven, false, "last point fill is not given")
end)

T.test("window: the cut point is given only between two given widths", function()
  local r = {{x = 0, y = 0, z = 0}, {x = 0, y = 30, z = 0, hw = 4}, {x = 0, y = 60, z = 0},
    {x = 0, y = 90, z = 0, hw = 2}}
  local given = WIN.cut(r, 15)
  local c = given.pts[#given.pts]
  near(c.y, 15, 1e-9, "cut 15 m ahead")
  near(c.hw, 4, 1e-9, "leading fill and given: 4 m")
  T.eq(c.hwGiven, nil, "leading fill + given -> given")
  local filled = WIN.cut(r, 45)
  c = filled.pts[#filled.pts]
  near(c.y, 45, 1e-9, "cut 45 m ahead")
  near(c.hw, 3, 1e-9, "interpolated 4 -> 2 (the gap took 2)")
  T.eq(c.hwGiven, false, "given + filled -> not given")
end)

T.test("window: points closer than MIN_SPACING are dropped, the goal point is kept", function()
  local w = WIN.cut(straight(20, 0.5, 3), 300)
  for i = 3, #w.pts - 1 do
    local a, b = w.pts[i - 1], w.pts[i]
    T.ok(b.y - a.y >= WIN.MIN_SPACING - 1e-9, "spacing at point " .. i)
  end
  near(w.pts[#w.pts].y, 20, 1e-9, "goal kept")
  near(w.goalDist, WIN.BACK + 20, 1e-9, "goalDist from the route, not the thinned points")
end)

T.test("window: the back extension follows the first segment at least 0.5 m long", function()
  local r = {{x = 0, y = 0, z = 0, hw = 3}, {x = 0.1, y = 0.1, z = 0, hw = 3}, {x = 100, y = 0, z = 0, hw = 3}}
  local w = WIN.cut(r, 300)
  near(w.pts[1].x, -WIN.BACK, 1e-9, "behind along +x")
  near(w.pts[1].y, 0, 1e-9, "on the line")
end)

T.test("window: slope distances are 3D", function()
  local r = {{x = 0, y = 0, z = 0, hw = 3}, {x = 0, y = 300, z = 40, hw = 3}}
  local w = WIN.cut(r, 200)
  local seg = sqrt(300 * 300 + 40 * 40)
  local last = w.pts[#w.pts]
  near(last.y, 300 * 200 / seg, 1e-6, "cut 200 m along the slope (y)")
  near(last.z, 40 * 200 / seg, 1e-6, "cut 200 m along the slope (z)")
  T.ok(w.pts[1].z < 0, "back extension goes down the slope")
end)

-- Along-route distance of each window point from the car's place (pts[2]).
local function alongs(pts)
  local out, s = {}, 0
  for i = 3, #pts do
    local a, b = pts[i - 1], pts[i]
    s = s + sqrt((b.x - a.x) ^ 2 + (b.y - a.y) ^ 2 + (b.z - a.z) ^ 2)
    out[i] = s
  end
  return out
end

T.test("window: far points are thinned: 1.5 m up to 300 m, >= 5 m beyond, >= 10 m beyond 1 km", function()
  local w = WIN.cut(straight(4000, 1.5, 3), WIN.MAX_LEN)
  local s = alongs(w.pts)
  local near1, mid, far = 0, 0, 0
  for i = 4, #w.pts - 1 do
    local gap = s[i] - s[i - 1]
    if s[i] < 300 then
      T.ok(gap >= WIN.MIN_SPACING - 1e-6 and gap <= 1.5 + 1e-6, "near spacing at " .. s[i] .. ": " .. gap)
      near1 = near1 + 1
    elseif s[i] < 1000 then
      T.ok(gap >= 5 - 1e-6 and gap <= 6 + 1e-6, "mid spacing at " .. s[i] .. ": " .. gap)
      mid = mid + 1
    else
      T.ok(gap >= 10 - 1e-6 and gap <= 11 + 1e-6, "far spacing at " .. s[i] .. ": " .. gap)
      far = far + 1
    end
  end
  T.ok(near1 > 190 and mid > 100 and far > 140, string.format("all bands used: %d %d %d", near1, mid, far))
  T.ok(#w.pts <= WIN.MAX_POINTS, "a 2.6 km window of 1.5 m points fits: " .. #w.pts)
  print(string.format("window: 2.6 km of 1.5 m route points -> %d points", #w.pts))
  near(w.pts[#w.pts].y, WIN.MAX_LEN, 1e-9, "the interpolated end is kept")
  T.eq(w.goalDist, nil, "no goal")
  near(w.length, WIN.BACK + WIN.MAX_LEN, 1e-9, "full length")
  near(polyLength(w.pts), w.length, 1e-6, "length is the polyline length")
end)

T.test("window: a thinned window that reaches the goal keeps the goal point and goalDist", function()
  -- the goal 3.3 m past a far point that thinning would drop
  local r = straight(2000, 1.5, 3)
  r[#r + 1] = {x = 0, y = 2001.7, z = 0, hw = 2}
  local w = WIN.cut(r, WIN.MAX_LEN)
  near(w.pts[#w.pts].y, 2001.7, 1e-9, "goal point kept")
  T.eq(w.pts[#w.pts].hw, 2, "goal hw kept")
  near(w.goalDist, WIN.BACK + 2001.7, 1e-6, "goalDist")
  T.ok(#w.pts < WIN.MAX_POINTS, "within the cap: " .. #w.pts)
  -- the end just past a kept far point: the interpolated end is not thinned
  local w2 = WIN.cut(straight(4000, 1.5, 3), 2000.2)
  near(w2.pts[#w2.pts].y, 2000.2, 1e-9, "the end 0.2 m past a kept point is kept")
  T.eq(w2.goalDist, nil, "no goal")
end)

T.test("window: a dense 2.6 km route (0.5 m points, curves and z) fits MAX_POINTS with thinning", function()
  local r, x, y, th = {}, 0, 0, math.pi / 2
  for i = 0, 6000 do
    r[#r + 1] = {x = x, y = y, z = 20 * math.sin(i / 400), hw = 3.5}
    local k = (i % 2000 < 1000) and 1 / 300 or -1 / 500
    th = th + k * 0.5
    x, y = x + math.cos(th) * 0.5, y + math.sin(th) * 0.5
  end
  local w = WIN.cut(r, WIN.MAX_LEN)
  T.ok(#w.pts <= WIN.MAX_POINTS, "points: " .. #w.pts)
  near(w.length, WIN.BACK + WIN.MAX_LEN, 1e-6, "the full 2.6 km, not cut by the cap")
  T.eq(w.goalDist, nil, "no goal")
end)

T.test("window: the point cap ends the window early without a goal", function()
  local saved = WIN.FAR_SPACING
  WIN.FAR_SPACING = {} -- no thinning: 1.6 m points over 1.5 km exceed the cap
  local w = WIN.cut(straight(5000, 1.6, 3), 1500)
  WIN.FAR_SPACING = saved
  T.ok(#w.pts <= WIN.MAX_POINTS, "at most MAX_POINTS points: " .. #w.pts)
  T.eq(w.goalDist, nil, "no goal")
  near(polyLength(w.pts), w.length, 1e-6, "length matches")
end)

T.test("window: unpack decodes the car command's flat array; point tables pass through", function()
  local pts = WIN.unpack({1.5, -2.25, 3, 4.5, 10, 20, 30, 0, 7, 8})
  T.eq(#pts, 2, "two whole points, the partial third dropped")
  T.deepEq(pts[1], {x = 1.5, y = -2.25, z = 3, hw = 4.5}, "first point")
  T.eq(pts[2].hw, nil, "hw 0 = none")
  T.eq(pts[1].hwGiven, nil, "positive hw = given")
  local filled = WIN.unpack({0, 0, 0, -3.5})
  T.eq(filled[1].hw, 3.5, "negative hw: the width -hw")
  T.eq(filled[1].hwGiven, false, "negative hw: filled in, not given")
  local tables = {{x = 1, y = 2, z = 3}}
  T.eq(WIN.unpack(tables), tables, "point tables as they are")
  T.eq(WIN.unpack(nil), nil, "nil")
  T.eq(#WIN.unpack({}), 0, "empty")
end)

T.test("window: nothing ahead -> nil", function()
  T.eq(WIN.cut(nil, 300), nil, "nil route")
  T.eq(WIN.cut({}, 300), nil, "empty route")
  T.eq(WIN.cut({{x = 0, y = 0, z = 0}}, 300), nil, "one point")
  T.eq(WIN.cut({{x = 0, y = 0, z = 0}, {x = 0, y = 0.2, z = 0}}, 300), nil, "at the goal")
  T.eq(WIN.cut({{x = 0 / 0, y = 0}, {x = 1, y = 1 / 0}}, 300), nil, "non-finite points")
end)

-- WIN.joinBack (0.4.3 5a): the old route north to the node K = (0, 0), then
-- 55 deg to the right; points every 5 m with the old window's own fields.
local KINK = math.rad(55)
local function kinkRoute(y0, len, z)
  local out = {}
  for y = y0, 0, 5 do out[#out + 1] = {x = 0, y = y, z = z or 0, hw = 3.5, lf = 2, lb = 1, junction = y == 0 or nil} end
  for d = 5, len, 5 do out[#out + 1] = {x = d * math.sin(KINK), y = d * math.cos(KINK), z = z or 0, hw = 3.5, lf = 2, lb = 1} end
  return out
end
-- GE's new window: route[1] `at` m past K on the post-kink segment (hw 4)
local function pastKink(at, z, dir)
  dir = dir or KINK
  local r = {}
  for d = at, at + 60, 5 do r[#r + 1] = {x = d * math.sin(dir), y = d * math.cos(dir), z = z or 0, hw = 4} end
  return WIN.cut(r, 300).pts
end

T.test("window: joinBack starts a window past a node kink along the route the car came by (0.4.3 5a)", function()
  local old = WIN.cut(kinkRoute(-60, 80), 300).pts
  local pts = pastKink(2)
  -- GE's back extension runs beside the old road: 8 m behind K it is metres east of it
  T.ok(pts[1].x < -4, string.format("the back extension leaves the road: x %.2f", pts[1].x))
  local out = WIN.joinBack(pts, old)
  T.ok(out ~= pts, "joined")
  local k2 = nil
  for i, p in ipairs(out) do if p == pts[2] then k2 = i break end end
  T.ok(k2 and k2 > 2, "ends at GE's route[1], the rest as GE's")
  T.eq(#out - k2, #pts - 2, "GE's points after route[1] all kept")
  local back = 0
  for i = 2, k2 do
    local a, b = out[i - 1], out[i]
    back = back + sqrt((b.x - a.x) ^ 2 + (b.y - a.y) ^ 2 + (b.z - a.z) ^ 2)
  end
  near(back, WIN.BACK, 0.01, "the arc length behind route[1] stays BACK")
  near(out[1].x, 0, 1e-6, "the start on the old road (x)")
  near(out[1].y, -(WIN.BACK - 2), 1e-6, "the start on the old road (y)")
  local j = nil
  for i = 1, k2 - 1 do
    local p = out[i]
    T.eq(p.hw, 3.5, "the old route's width behind the car")
    T.eq(p.lf, 2, "the old route's lanes forward")
    T.eq(p.lb, 1, "the old route's lanes back")
    if p.junction then j = p end
  end
  T.ok(j and abs(j.x) < 1e-6 and abs(j.y) < 1e-6, "the kink node keeps its junction mark")
  -- a sharp kink (60 deg > JOIN_KINK_DOT's angle) behind route[1]: joined wherever the car is
  T.ok(WIN.joinBack(pts, old, {car = {x = pts[2].x, y = pts[2].y}}) ~= pts, "sharp kink, the car at route[1]: joined")
  T.ok(WIN.joinBack(pts, old, {car = {x = pts[3].x, y = pts[3].y}}) ~= pts, "sharp kink, the car past route[1]: joined")
  -- a gentler kink (kinkDot -1: no kink counts as sharp): joined only while
  -- the old road at the car lies beside GE's back extension
  local g = {kinkDot = -1}
  local function gate(x, y) g.car = {x = x, y = y} return WIN.joinBack(pts, old, g) end
  T.ok(gate(0, -3) ~= pts, "the car on the old road 3 m behind K: joined")
  T.ok(gate(pts[2].x, pts[2].y) == pts, "the car at route[1]: unchanged")
  T.ok(gate(pts[3].x, pts[3].y) == pts, "the car past route[1]: unchanged")
  T.ok(gate(1.5, -3) ~= pts, "the car 1.5 m beside the old road (a line cutting the corner): joined")
  T.ok(gate(0, -0.3) == pts, "the old road at the car within JOIN_CAR of GE's extension: unchanged")
  -- a second join on the same old route gives the same points (no state)
  local again = WIN.joinBack(pts, old)
  T.eq(#again, #out, "pure")
end)

T.test("window: joinBack leaves a parallel route, a turn, a U-turn, another level and no old route alone (0.4.3 5a)", function()
  local old = WIN.cut(kinkRoute(-60, 80), 300).pts
  -- parallel 1 m to the side (VEH.routeFade's case) and 0.3 m (within the corridor)
  for _, off in ipairs({1, 0.3}) do
    local shifted = pastKink(2)
    for _, p in ipairs(shifted) do p.x, p.y = p.x + off * math.cos(KINK), p.y - off * math.sin(KINK) end
    T.ok(WIN.joinBack(shifted, old) == shifted, string.format("a route %.1f m beside the old one: unchanged", off))
  end
  -- route[1] on the old road but the new route turns 90 deg there, or back
  local r = {}
  for d = 0, 60, 5 do r[#r + 1] = {x = d, y = -20, z = 0, hw = 4} end
  local turn = WIN.cut(r, 300).pts
  T.ok(WIN.joinBack(turn, old) == turn, "a 90 deg turn at route[1]: unchanged")
  r = {}
  for d = 0, 60, 5 do r[#r + 1] = {x = 0, y = -20 - d, z = 0, hw = 4} end
  local back = WIN.cut(r, 300).pts
  T.ok(WIN.joinBack(back, old) == back, "a U-turn: unchanged")
  -- a road 8 m above (a bridge on the same line)
  local up = pastKink(2, 8)
  T.ok(WIN.joinBack(up, old) == up, "another level: unchanged")
  -- no old route, an old route not reaching BACK behind route[1]
  local pts = pastKink(2)
  T.ok(WIN.joinBack(pts, nil) == pts, "no old route")
  T.ok(WIN.joinBack(pts, {}) == pts, "an empty old route")
  local short = {{x = 0, y = -3, z = 0}, {x = 0, y = 0, z = 0}, {x = 5 * math.sin(KINK), y = 5 * math.cos(KINK), z = 0}}
  T.ok(WIN.joinBack(pts, short) == pts, "the old route starts 5 m behind route[1]: unchanged")
  T.ok(WIN.joinBack(nil, old) == nil, "no window")
end)

-- the joined window's points up to GE's route[1] (pts[2]) and their arc length
local function backOf(out, pts)
  local k2 = nil
  for i, p in ipairs(out) do if p == pts[2] then k2 = i break end end
  if not k2 then return nil, 0 end
  local part = {}
  for i = 1, k2 do part[i] = out[i] end
  return part, polyLength(part)
end

T.test("window: joinBack joins only the old route's current part, never a loop's return leg (0.4.3 5a)", function()
  -- the old route north along x = 0.1 (0.1 m beside route[1] at the origin),
  -- then round a loop and back through the origin itself heading north-east
  -- (~114 m on: a return leg nearer route[1], within JOIN_AHEAD)
  local old = {}
  for y = -20, 10, 5 do old[#old + 1] = {x = 0.1, y = y, z = 0, hw = 3.5} end
  for _, q in ipairs({{10, 20}, {10, -15}, {-10, -10}, {-5, -5}, {0, 0}, {5, 5}, {10, 10}}) do
    old[#old + 1] = {x = q[1], y = q[2], z = 0, hw = 2, loop = true}
  end
  local r = {}
  for y = 0, 60, 5 do r[#r + 1] = {x = 0, y = y, z = 0, hw = 4} end
  local pts = WIN.cut(r, 300).pts
  local out = WIN.joinBack(pts, old)
  T.ok(out ~= pts, "joined onto the current part")
  local part = backOf(out, pts)
  T.ok(part ~= nil, "ends at GE's route[1]")
  near(out[1].x, 0.1, 1e-6, "the back start on the current part (x)")
  near(out[1].y, -WIN.BACK, 0.01, "the back start on the current part (y)")
  for i = 1, #(part or {}) - 1 do T.ok(not part[i].loop, "no point of the return leg: " .. i) end
  -- the car gate projects the car onto the back part only: the car 1.5 m
  -- west of the current part is nearer the return leg (1.1 m), whose offset
  -- from GE's back extension (2.2 m) would join
  T.ok(WIN.joinBack(pts, old, {car = {x = -1.4, y = -3}}) == pts,
    "the car nearer the return leg: gated on the current part (0.1 m off GE's extension), unchanged")
end)

T.test("window: joinBack keeps a corner or a junction just behind route[1], the back part BACK long (0.4.3 5a)", function()
  local old = WIN.cut(kinkRoute(-60, 80), 300).pts
  -- the kink node K (a 55 deg corner with a junction mark) 1.49 m behind route[1]
  local pts = pastKink(1.49)
  local out = WIN.joinBack(pts, old)
  T.ok(out ~= pts, "joined (1.49 m)")
  local part, arc = backOf(out, pts)
  near(arc, WIN.BACK, 0.01, "1.49 m: the arc length behind route[1] stays BACK")
  local k = nil
  for _, p in ipairs(part or {}) do if abs(p.x) < 1e-6 and abs(p.y) < 1e-6 then k = p end end
  T.ok(k and k.junction, "1.49 m: the corner kept with its junction mark")
  -- K 0.2 m behind route[1] (under JOIN_KEEP_MIN): left out, the start moved back
  pts = pastKink(0.2)
  out = WIN.joinBack(pts, old)
  T.ok(out ~= pts, "joined (0.2 m)")
  part, arc = backOf(out, pts)
  near(arc, WIN.BACK, 0.01, "0.2 m: the arc length behind route[1] stays BACK")
  for i = 1, #(part or {}) - 1 do
    local p = part[i]
    T.ok(sqrt((p.x - pts[2].x) ^ 2 + (p.y - pts[2].y) ^ 2) >= WIN.JOIN_KEEP_MIN, "0.2 m: no point that close: " .. i)
  end
  -- a straight old route: its node 1 m behind route[1] is still left out
  local s = straight(140, 5, 3.5)
  for _, p in ipairs(s) do p.y = p.y - 60 end
  local r = {}
  for y = 1, 61, 5 do r[#r + 1] = {x = 0, y = y, z = 0, hw = 4} end
  pts = WIN.cut(r, 300).pts
  out = WIN.joinBack(pts, s)
  T.ok(out ~= pts, "joined (straight)")
  part, arc = backOf(out, pts)
  near(arc, WIN.BACK, 0.01, "straight: the arc length behind route[1] stays BACK")
  for _, p in ipairs(part or {}) do T.ok(abs(p.y) > 1e-6, "straight: the collinear node 1 m behind left out") end
end)

T.test("window: joinBack's sharp kink counts only behind route[1], not 1 m ahead (0.4.3 5a)", function()
  local old = kinkRoute(-60, 80)
  -- route[1] 1 m before K, the new route on north: K's 55 deg corner is ahead of it
  local r = {}
  for y = -1, 59, 5 do r[#r + 1] = {x = 0, y = y, z = 0, hw = 4} end
  local pts = WIN.cut(r, 300).pts
  T.ok(WIN.joinBack(pts, old, {car = {x = 0, y = -1}}) == pts, "the car at route[1] (the gate rejects): unchanged")
  T.ok(WIN.joinBack(pts, old, {car = {x = 0, y = -4}}) == pts, "the car on the old road 3 m behind: unchanged")
end)

-- 0.4.3 5j-B review round 1 (4, 7): a point GE looked up on the map and found
-- beside no road (fearless/snap nearWidths, hwFrom "graph_none") keeps no
-- width: not the leading fill's (it would count as given), not a
-- neighbour's, and the car fills it neither from its neighbours (fillHoles)
-- nor from its memory (fillFrom). Points without the mark fill as before.
T.test("window: a point beside no road (graph_none) gets no borrowed width: not in cut's fills, not on the wire, not in the car's fills", function()
  local r = {{x = 0, y = 0, z = 0, hwFrom = "graph_none"}, {x = 0, y = 15, z = 0, hwFrom = "graph_none"},
    {x = 0, y = 30, z = 0, hw = 4}, {x = 0, y = 45, z = 0, hwFrom = "graph_none"}, {x = 0, y = 60, z = 0, hw = 4},
    {x = 0, y = 75, z = 0}, {x = 0, y = 90, z = 0, hw = 3}}
  local w = WIN.cut(r, 300)
  T.eq(#w.pts, 8, "back point + seven route points")
  for k, i in ipairs({1, 2, 3, 5}) do
    T.eq(w.pts[i].hw, nil, "no width at window point " .. i .. " (" .. k .. ")")
    T.eq(w.pts[i].hwNone, true, "marked at window point " .. i)
  end
  T.eq(w.pts[4].hw, 4, "a given width stays")
  T.eq(w.pts[7].hw, 3, "an unmarked point fills as before")
  T.eq(w.pts[7].hwGiven, false, "and is not given")
  -- the wire (fearless/main ptsLiteral): hwNone as HW_NONE_LIT, back through unpack
  local flat = {}
  for _, p in ipairs(w.pts) do
    local hw = p.hw and (p.hwGiven == false and -p.hw or p.hw) or (p.hwNone and tonumber(WIN.HW_NONE_LIT)) or 0
    for _, v in ipairs({p.x, p.y, p.z, hw}) do flat[#flat + 1] = v end
  end
  local pts = WIN.unpack(flat)
  T.eq(pts[5].hw, nil, "unpacked: none")
  T.eq(pts[5].hwNone, true, "unpacked: marked")
  T.eq(pts[7].hw, 3, "a filled width unpacked as before")
  T.eq(pts[7].hwGiven, false, "not given")
  T.eq(WIN.fillHoles(pts), 1, "fillHoles: only the unmarked point of the hole")
  T.eq(pts[5].hw, nil, "fillHoles: the marked point keeps none")
  T.eq(pts[7].hwFill, true, "the unmarked one filled")
  local mem = WIN.newMemory()
  WIN.remember(mem, {{x = 0, y = -20, z = 0, hw = 4}, {x = 0, y = 100, z = 0, hw = 4}})
  T.eq(WIN.fillFrom(mem, pts), 0, "fillFrom: the marked points keep none")
  for i = 1, 3 do T.eq(pts[i].hw, nil, "no width at " .. i) end
end)

T.test("window: two junctions thinned into one point keep both junctions' legs, on the wire too (stop-047 P-C1)", function()
  local A = {0, 21.0, 0.24, -0.97, 3.5, -1, 0, 3.5}
  local B = {0, 21.3, 1, 0, 3.5}
  local route = {}
  for y = 0, 40, 5 do route[#route + 1] = {x = 0, y = y, z = 0, hw = 3.5} end
  table.insert(route, 6, {x = 0, y = 21.0, z = 0, hw = 3.5, junction = true, jlegs = A})
  table.insert(route, 7, {x = 0, y = 21.3, z = 0, hw = 3.5, junction = true, jlegs = B})
  -- (route[5] at y 20, the two junctions 1.0 and 1.3 m on: both thinned)
  local w = WIN.cut(route, 100)
  local hit = nil
  for _, p in ipairs(w.pts) do
    if p.junction then
      T.eq(hit, nil, "one junction point")
      hit = p
    end
  end
  T.ok(hit ~= nil and hit.y == 25, "the marks on the next kept point")
  local G = WIN.legGroups(hit.jlegs)
  T.eq(#G, 2, "both junctions' legs")
  T.eq(G[1][2], 21.0, "the first junction's own node")
  T.eq(G[2][2], 21.3, "the second junction's own node")
  local list = WIN.packJunctions(w.pts)
  T.eq(#list, 2, "one wire entry per junction")
  local pts = {}
  for i = 1, #w.pts do pts[i] = {x = w.pts[i].x, y = w.pts[i].y} end
  WIN.unpackJunctions(pts, list)
  local G2 = WIN.legGroups(pts[list[1][1]].jlegs)
  T.eq(#G2, 2, "both after the car's unpack")
  T.eq(#G2[1], #A, "the first junction's legs whole")
  T.eq(#G2[2], #B, "the second junction's legs whole")
  -- (a junction without legs among them: the merged legs unknown)
  route[7] = {x = 0, y = 21.3, z = 0, hw = 3.5, junction = true}
  for _, p in ipairs(WIN.cut(route, 100).pts) do
    if p.junction then T.eq(p.jlegs, nil, "unknown with a legless junction") end
  end
  -- (the first one without legs, the second with: still unknown, stop-047 Q-m1)
  route[6] = {x = 0, y = 21.0, z = 0, hw = 3.5, junction = true}
  route[7] = {x = 0, y = 21.3, z = 0, hw = 3.5, junction = true, jlegs = B}
  local n = 0
  for _, p in ipairs(WIN.cut(route, 100).pts) do
    if p.junction then
      n = n + 1
      T.eq(p.jlegs, nil, "unknown with the first junction legless")
    end
  end
  T.eq(n, 1, "one merged junction point")
  -- (three in one point, the middle one legless: unknown too)
  route[6] = {x = 0, y = 21.0, z = 0, hw = 3.5, junction = true, jlegs = A}
  route[7] = {x = 0, y = 21.3, z = 0, hw = 3.5, junction = true}
  table.insert(route, 8, {x = 0, y = 21.6, z = 0, hw = 3.5, junction = true, jlegs = B})
  for _, p in ipairs(WIN.cut(route, 100).pts) do
    if p.junction then T.eq(p.jlegs, nil, "unknown with the middle junction legless") end
  end
end)

-- (q128) A straight one-way motorway north from (0, 0): spec = {{from_m, lf, hw}, ...}
-- gives each node's lanes of the edge to the next node and its radius.
local function motorway(len, step, spec, lb)
  local out = {}
  for d = 0, len, step do
    local lf, hw = spec[1][2], spec[1][3]
    for _, s in ipairs(spec) do if d >= s[1] then lf, hw = s[2], s[3] end end
    out[#out + 1] = {x = 0, y = d, z = 0, hw = hw, lf = lf, lb = lb or 0}
  end
  return out
end

local function lanesOf(route)
  local t = {}
  for i, p in ipairs(route) do t[i] = tostring(p.lf) end
  return table.concat(t, ",")
end

T.test("window bridgeNarrow: a short narrow edge between two wide ones keeps the wide lanes and width (ge_t 104, ++ + ++)", function()
  -- (the log: edge "++" half width 4, then "+" 2.74, then "++" 3.91)
  local r = motorway(400, 20, {{0, 2, 4}, {40, 1, 2.74}, {110, 2, 3.91}})
  WIN.bridgeNarrow(r)
  for i, p in ipairs(r) do
    T.eq(p.lf, 2, "lanes at " .. i)
    T.ok(p.lb == 0, "still one-way")
    T.ok(p.hw >= 3.91 - 1e-9, "width at " .. i .. ": " .. p.hw)
  end
end)

T.test("window bridgeNarrow: a narrow edge followed by MORE lanes than before it is no dip (2-1-3 comes through unchanged)", function()
  local r = motorway(400, 20, {{0, 2, 4}, {40, 1, 2.74}, {110, 3, 5.5}})
  local before = lanesOf(r)
  WIN.bridgeNarrow(r)
  T.eq(lanesOf(r), before, "lanes")
  T.eq(r[4].hw, 2.74, "the narrow part's width")
end)

T.test("window bridgeNarrow: the narrow edge right at the car is bridged only when the car drove a wide one (a ramp joining a motorway is not)", function()
  local r = motorway(400, 20, {{0, 1, 2.74}, {80, 2, 3.91}})
  r[1].lf, r[1].lb = nil, nil -- (the car's own point: no lanes)
  for _, at in ipairs({false, {lf = 1, lb = 0, hw = 2.74}, {lf = 2, lb = 1, hw = 4}}) do
    WIN.bridgeNarrow(r, {at = at or nil})
    T.eq(r[2].lf, 1, "a ramp's lanes")
    T.eq(r[2].hw, 2.74, "a ramp's width")
  end
  WIN.bridgeNarrow(r, {at = {lf = 2, lb = 0, hw = 4}})
  for i = 2, 4 do T.eq(r[i].lf, 2, "lanes at " .. i) end
  T.ok(r[2].hw >= 3.91 - 1e-9 and r[4].hw >= 3.91 - 1e-9, "width bridged")
end)

T.test("window bridgeNarrow: a real narrowing (a lane ends and stays) comes through unchanged", function()
  local r = motorway(400, 20, {{0, 2, 4}, {200, 1, 2.74}})
  local before = lanesOf(r)
  WIN.bridgeNarrow(r)
  T.eq(lanesOf(r), before, "lanes")
  T.eq(r[#r].hw, 2.74, "width")
  T.eq(r[8].hw, 4, "the wide part is untouched")
end)

T.test("window bridgeNarrow: a narrowing held over more than NARROW_MAX m comes through even when it widens again", function()
  local r = motorway(600, 20, {{0, 2, 4}, {100, 1, 2.74}, {300, 2, 4}})
  local before = lanesOf(r)
  WIN.bridgeNarrow(r)
  T.eq(lanesOf(r), before, "lanes")
  T.eq(r[8].hw, 2.74, "width in the narrow part")
end)

T.test("window bridgeNarrow: a real exit (the ramp is narrow and does not rejoin) is not widened", function()
  -- a ramp: one lane, leaves the carriageway, ends in a different road (two-way)
  local r = motorway(200, 20, {{0, 2, 4}, {60, 1, 2.74}})
  for i = 9, #r do r[i].lf, r[i].lb = 1, 1 end
  local before = lanesOf(r)
  WIN.bridgeNarrow(r)
  T.eq(lanesOf(r), before, "lanes")
  T.eq(r[5].hw, 2.74, "ramp width")
end)

T.test("window bridgeNarrow: never touches a two-way road or changes one-way information", function()
  local r = motorway(400, 20, {{0, 2, 4}, {40, 1, 2.74}, {110, 2, 3.91}}, 1)
  local before = lanesOf(r)
  WIN.bridgeNarrow(r)
  T.eq(lanesOf(r), before, "two-way: lanes")
  T.eq(r[4].hw, 2.74, "two-way: width")
  -- a one-way stretch between two-way ones is no sandwich of one carriageway
  r = motorway(400, 20, {{0, 2, 4}, {40, 1, 2.74}, {110, 2, 3.91}})
  for i = 1, #r do if r[i].y >= 110 or i == 1 then r[i].lb = 1 end end
  before = lanesOf(r)
  WIN.bridgeNarrow(r)
  T.eq(lanesOf(r), before, "mixed: lanes")
  T.eq(r[4].hw, 2.74, "mixed: width")
end)

T.test("window bridgeNarrow: the bridged lanes and widths are the cut window's", function()
  local w = WIN.cut(WIN.bridgeNarrow(motorway(400, 20, {{0, 2, 4}, {40, 1, 2.74}, {110, 2, 3.91}})), 300)
  for i, p in ipairs(w.pts) do
    T.ok(p.lf == 2 and p.hw >= 3.91 - 1e-9, "cut point " .. i .. ": lf " .. tostring(p.lf) .. " hw " .. tostring(p.hw))
  end
end)
