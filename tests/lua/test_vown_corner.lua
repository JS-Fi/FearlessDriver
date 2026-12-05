-- 0.4.3 5c-A (docs/briefs/v0.4.3-corners.md): a sharp junction corner's
-- fillet arc as the frame of the own driver's line (fearless/path
-- opts.cornerArc) and lostControl's heading check against the path's turn
-- (vown VEH.headingLost). Case 2 of docs/briefs/v0.4.3-diag-junction.md: a
-- single route node with a 90 deg kink, hw 3.8 in and 3.3 out.
local T = require("testlib")
local S = require("sim")
local FC = require("fake_car")
local CL = require("chain_lib")
local R = require("fake_rays")
local P = require("fearless/path")
local LN = require("fearless/line")
local PR = require("fearless/profile")

local WIN = CL.WIN
local abs, max, min, sqrt, rad, cos, sin = math.abs, math.max, math.min, math.sqrt, math.rad, math.cos, math.sin

local HALF = 1.12 -- m: the diagnosis' car
local ARC = {inset = HALF + LN.EDGE_MARGIN + LN.TRACK_FLOOR}

-- Route nodes as ge_drive's track: from (0, 0) north, {len} or {r, deg,
-- right, steps, jitter} (steps: the spacings, cycled; jitter: sideways
-- offsets, cycled), hw(s) the half-width at arc length s.
local function nodesOf(segments, hw, step)
  local out, x, y, th, s = {}, 0, 0, math.pi / 2, 0
  local function node(px, py) out[#out + 1] = {x = px, y = py, z = 0, hw = hw(s)} end
  node(0, 0)
  for _, seg in ipairs(segments) do
    local len = seg.len or seg.r * rad(seg.deg)
    local steps, jit = seg.steps, seg.jitter
    local n = steps and 0 or math.max(1, math.ceil(len / (step or 5)))
    local done, j = 0, 0
    while steps and done < len - 1e-6 do
      j = j + 1
      local ds = min(steps[(j - 1) % #steps + 1], len - done)
      local turn = seg.r and (seg.right and -1 or 1) * ds / seg.r or 0
      local mid = th + turn / 2
      x, y, th, s = x + cos(mid) * ds, y + sin(mid) * ds, th + turn, s + ds
      done = done + ds
      local o = jit and jit[(j - 1) % #jit + 1] or 0
      node(x - sin(th) * o, y + cos(th) * o)
    end
    for _ = 1, n do
      local ds = len / n
      local turn = seg.r and (seg.right and -1 or 1) * ds / seg.r or 0
      local mid = th + turn / 2
      x, y, th, s = x + cos(mid) * ds, y + sin(mid) * ds, th + turn, s + ds
      node(x, y)
    end
  end
  return out
end

-- The case 2 corner: north 200 m (map nodes 20 m apart), one node turning
-- 90 deg right at (0, 200), east 250 m; hw 3.8 up to the corner, then 3.3.
local CORNER = {x = 0, y = 200}
local function cornerNodes()
  local out = {}
  for y = 0, 200, 20 do out[#out + 1] = {x = 0, y = y, z = 0, hw = 3.8} end
  for x = 13, 253, 20 do out[#out + 1] = {x = x, y = 200, z = 0, hw = x < 20 and 3.6 or 3.3} end
  return out
end

local function copy(pts)
  local o = {}
  for i, p in ipairs(pts) do o[i] = {x = p.x, y = p.y, z = p.z, hw = p.hw} end
  return o
end

local function fullBuild(nodes, arc)
  local bf = LN.bounds("full", {halfWidth = HALF}, {trackMin = LN.TRACK_FLOOR})
  return P.build(copy(nodes), {hw = 3, corridor = 0.75, corridorZ = 0.35, bounds = bf, cornerArc = arc})
end

local function kMaxNear(path, c, reach)
  local kmax = 0
  for _, p in ipairs(path.pts) do
    if sqrt((p.x - c.x) ^ 2 + (p.y - c.y) ^ 2) < reach then kmax = max(kmax, abs(p.k or 0)) end
  end
  return kmax
end

T.test("corner arc: gentle roads and the R 25 m ring of irregular nodes build bit for bit with and without it", function()
  local w = function() return 4 end
  local roads = {
    {"R 100", nodesOf({{len = 100}, {r = 100, deg = 90, right = true}, {len = 100}}, w)},
    {"R 30", nodesOf({{len = 100}, {r = 30, deg = 120}, {len = 100}}, w)},
    {"R 30, 10 m nodes", nodesOf({{len = 100}, {r = 30, deg = 120}, {len = 100}}, w, 10)},
    {"S R 60", nodesOf({{len = 80}, {r = 60, deg = 60, right = true}, {r = 60, deg = 60}, {len = 80}}, w)},
    {"R 25 irregular ring", nodesOf({{len = 60}, {r = 25, deg = 300,
      steps = {6.6, 4.1, 8.0, 3.8, 7.4, 4.5, 9.4, 5.3, 3.7, 6.7},
      jitter = {0.3, -0.2, 0.1, -0.35, 0.25, 0, -0.15, 0.2, -0.3}}, {len = 300}}, function() return 3.9 end)},
  }
  for _, rd in ipairs(roads) do
    local on, off = fullBuild(rd[2], ARC), fullBuild(rd[2], nil)
    T.ok(on and off and on.line.ok and off.line.ok, rd[1] .. ": both lines built")
    T.ok(on.corners == nil, rd[1] .. ": no corner found")
    local same = on.n == off.n
    for i = 1, min(on.n, off.n) do
      local a, b = on.pts[i], off.pts[i]
      if a.x ~= b.x or a.y ~= b.y or a.z ~= b.z or a.dev ~= b.dev or a.k ~= b.k then same = false break end
    end
    T.ok(same, rd[1] .. ": the same samples bit for bit")
    -- 5c-B: no corner legs either, so line.narrowed and the bounds as before
    T.ok(P.widthMarks(copy(rd[2])) == nil, rd[1] .. ": no width marks")
    local marked = false
    for _, p in ipairs(on.pts) do if p.leg or p.hwN or p.cnr or p.cgeo then marked = true end end
    T.ok(not marked, rd[1] .. ": no sample marked")
  end
end)

T.test("corner arc: a single-node 90 deg corner gets an arc; the line rounds it at R >= 9 m inside its bounds", function()
  local nodes = cornerNodes()
  local on, off = fullBuild(nodes, ARC), fullBuild(nodes, nil)
  T.ok(on.line.ok and off.line.ok, "both lines built")
  T.ok(on.corners and #on.corners == 1, "one corner")
  local c = on.corners[1]
  T.ok(abs(abs(c.th) - rad(90)) < 1e-6 and c.R > 3 and c.R < 8, string.format("its arc R %.2f m", c.R))
  local rOn, rOff = 1 / kMaxNear(on, CORNER, 40), 1 / kMaxNear(off, CORNER, 40)
  print(string.format("    90 deg corner, track %.1f: line R min %.1f m (raw frame %.1f m)", LN.TRACK_FLOOR, rOn, rOff))
  T.ok(rOn >= 9 and rOn > 1.5 * rOff, string.format("line R min %.1f m (raw frame %.1f)", rOn, rOff))
  local worst = 0
  for _, p in ipairs(on.pts) do worst = max(worst, p.blo - p.dev, p.dev - p.bhi) end
  T.ok(worst <= 1e-6, "dev (from the raw route) within the bounds everywhere: " .. worst)
end)

-- GE's windows from car places s0 (BACK m behind them), the back part
-- along the route (as WIN.joinBack keeps it): the frame (a stage-1 line
-- with a vanishing corridor) and its dev must agree where they overlap,
-- also while the window's start clips the arc.
T.test("corner arc: consecutive windows give the same frame and dev within 2 cm at and ahead of the car", function()
  local nodes = cornerNodes()
  local raw = P.build(copy(nodes), {hw = 3, smoothIter = 0, smoothZIter = 0})
  local function window(s, step)
    local at = P.pointAt(raw, max(0, s - WIN.BACK))
    local pts = {{x = at.x, y = at.y, z = 0, hw = at.hw}}
    local acc = 0
    for i = 2, #nodes do
      acc = acc + sqrt((nodes[i].x - nodes[i - 1].x) ^ 2 + (nodes[i].y - nodes[i - 1].y) ^ 2)
      if acc > max(0, s - WIN.BACK) + 0.5 then pts[#pts + 1] = copy({nodes[i]})[1] end
    end
    return P.build(pts, {hw = 3, step = step or 2, corridor = 1e-6, cornerArc = ARC})
  end
  local worstLat, worstDev, clipped = 0, 0, 0
  local prev = window(150, 0.25)
  for s = 152.5, 215, 2.5 do
    local cur = window(s)
    if cur.corners and cur.corners[1].uA <= 1e-9 then clipped = clipped + 1 end
    for _, p in ipairs(cur.pts) do
      local carS = WIN.BACK
      if p.s >= carS and p.s <= carS + 40 then
        local pr = P.project(prev, p.x, p.y)
        if pr.s > 0 and pr.s < prev.length then
          worstLat = max(worstLat, abs(pr.lat))
          local q = prev.pts[pr.i]
          local q2 = prev.pts[min(pr.i + 1, prev.n)]
          local t = q2.s > q.s and (pr.s - q.s) / (q2.s - q.s) or 0
          worstDev = max(worstDev, abs(p.dev - (q.dev + (q2.dev - q.dev) * t)))
        end
      end
    end
    prev = window(s, 0.25)
  end
  print(string.format("    corner windows: frame %.4f m, dev %.4f m apart at most; %d windows clip the arc", worstLat,
    worstDev, clipped))
  T.ok(clipped > 0, "some windows start on the arc")
  T.ok(worstLat <= 0.02 and worstDev <= 0.02, string.format("frame %.4f m, dev %.4f m", worstLat, worstDev))
end)

-- A full-road run through the corner on GE's 0.5 s windows (joined back on
-- the previous window as fearless/main does).
local function drive(nodes, v0)
  local saved = CL.HW
  CL.HW = 3.8
  local raw = P.build(copy(nodes), {hw = 3, smoothIter = 0, smoothZIter = 0})
  local car = {speed = v0, world = R.newWorld(nil)}
  local game = CL.newGame(car)
  CL.start(game, nodes, raw, v0, PR.defaults("test|corner|0", {model = "test", config = "corner", hash = "0"}),
    string.format("line = %q, cap = 0.99", "full"))
  local res = {vmin = math.huge, jump = 0, room = 0, game = game}
  local seq, nextCut, oldPts, lastPath = 1, 0.5, nil, nil
  local cornerS = P.project(raw, CORNER.x, CORNER.y).s
  while game.t < 40 do
    CL.cmd(game, string.format('fearless_vdrive.heartbeat("r1", %d)', game.frame))
    if game.t >= nextCut then
      seq, nextCut = seq + 1, nextCut + 0.5
      local pr = P.project(raw, game.car.x, game.car.y)
      local at = P.pointAt(raw, pr.s)
      local r = {{x = at.x, y = at.y, z = at.z, hw = at.hw}}
      local acc = 0
      for i = 2, #nodes do
        acc = acc + sqrt((nodes[i].x - nodes[i - 1].x) ^ 2 + (nodes[i].y - nodes[i - 1].y) ^ 2)
        if acc > pr.s + 0.5 then r[#r + 1] = nodes[i] end
      end
      local w = WIN.cut(r, WIN.length(FC.speed(game.car)))
      local pts = WIN.joinBack(w.pts, oldPts)
      oldPts = pts
      CL.cmd(game, string.format('fearless_vdrive.setPath("r1", %d, %s, nil)', seq, CL.literal(pts)))
    end
    S.step(game)
    local vown = CL.vown(game)
    local st = vown and vown.debugState()
    if not st then break end
    local plan = vown.plan()
    local carS = P.project(raw, game.car.x, game.car.y).s
    if plan and plan.mode == "drive" and game.t > 1.5 then
      if abs(carS - cornerS) < 40 then res.vmin = min(res.vmin, FC.speed(game.car)) end
      if lastPath and st.path ~= lastPath then
        local a, b = P.project(lastPath, game.car.x, game.car.y), P.project(st.path, game.car.x, game.car.y)
        res.jump = max(res.jump, abs(a.lat - b.lat))
      end
      lastPath = st.path
      -- the line within the road's own room (fearless/line room) at every
      -- frame, at and ahead of the car (behind it the line is held where the
      -- car came by: path anchorLine)
      local ps = P.project(st.path, game.car.x, game.car.y).s
      for _, p in ipairs(st.path.pts) do
        if p.s >= ps then
          local e = max(p.rmL and -p.rmL - p.dev or 0, p.rmR and p.dev - p.rmR or 0)
          if e > res.room then
            res.room = e
            res.roomAt = string.format("t %.2f car s %.1f sample s %.1f (%.1f, %.1f) dev %.2f rmL %s rmR %s blo %.2f bhi %.2f",
              game.t, ps, p.s, p.x, p.y, p.dev, tostring(p.rmL), tostring(p.rmR), p.blo or 0, p.bhi or 0)
          end
        end
      end
    end
    if carS >= raw.length - 60 then break end
  end
  res.s = P.project(raw, game.car.x, game.car.y).s
  res.trail = CL.trail(game)
  res.VEH = CL.vown(game) and CL.vown(game).debugVeh()
  CL.HW = saved
  return res
end

T.test("corner drive: through a single-node 90 deg corner (hw 3.8 in, 3.3 out) at >= 8.0 m/s, on the road, no"
  .. " lost_control, no line jump", function()
  local r = drive(cornerNodes(), 20)
  print(string.format("    90 deg corner drive: v min %.2f m/s, line jump %.3f m, line beyond the room %.3f m, s %.0f",
    r.vmin, r.jump, r.room, r.s))
  print("    worst room at " .. tostring(r.roomAt))
  T.ok(r.s >= 390, "the car drove the road: " .. r.trail)
  T.ok(not r.trail:find("lost_control", 1, true) and not r.trail:find("off_road", 1, true), "no stop: " .. r.trail)
  -- 8.48 m/s before the between-sample envelope, which partly came from the line leaving its bound between
  -- samples; with the envelope ~8.1 (main 6.28).
  T.ok(r.vmin >= 8.0, string.format("v min %.2f m/s in the corner (main 6.28)", r.vmin))
  T.ok(r.jump < 0.1, string.format("no line jump under the car: %.3f m", r.jump))
  T.ok(r.room <= 0.051, string.format("the line inside the road's own room: %.3f m beyond", r.room))
end)

T.test("lost_control: a car on its line at 5 m/s around a raw 90 deg node is not lost; 70 deg off a straight is",
  function()
  local r = drive(cornerNodes(), 20)
  local VEH = r.VEH
  T.ok(VEH and VEH.headingLost, "VEH.headingLost")
  -- the raw route as the driving path (its tangent turns 90 deg at the
  -- node) and case 2's car: 3 m past the node, 0.6 m outside, its heading
  -- still 71 deg off the outgoing leg (57 vs -14 deg)
  local path = P.build(copy(cornerNodes()), {hw = 3, smoothIter = 0, smoothZIter = 0})
  local fx, fy = sin(rad(19)), cos(rad(19))
  local prC = P.project(path, CORNER.x + 3, CORNER.y + 0.6)
  T.ok(fx * prC.tx + fy * prC.ty < cos(rad(60)), "the projection's tangent alone: lost (the false stop)")
  T.ok(not VEH.headingLost(path, prC, fx, fy, 5), "the tangents around the car: not lost")
  -- and on the corner's arc line at every place round it
  local line = fullBuild(cornerNodes(), ARC)
  local lost = 0
  for _, p in ipairs(line.pts) do
    local prL = P.project(line, p.x, p.y)
    if VEH.headingLost(line, prL, p.tx, p.ty, 5) then lost = lost + 1 end
  end
  T.eq(lost, 0, "on the arc line: never lost")
  local pr = P.project(path, 0, 100)
  T.ok(VEH.headingLost(path, pr, sin(rad(70)), cos(rad(70)), 5), "70 deg off the straight: lost")
  T.ok(VEH.headingLost(path, pr, sin(rad(70)), cos(rad(70)), 25), "70 deg off the straight at 25 m/s: lost")
  T.ok(not VEH.headingLost(path, pr, sin(rad(50)), cos(rad(50)), 5), "50 deg off the straight: not lost")
  -- PE 28.11. (pinned, vown unchanged): a window starting at a junction node
  -- 10 m ahead of the car with a 90 deg first leg (the planner had dropped
  -- the car's segment) clamps the car to s = 0, the tangents within reach all
  -- point east: judged lost. fearless_main windowRoute now prepends the car's
  -- place so such a window is not sent (test_ge_route "route head").
  local east = {}
  for x = 0, 100, 10 do east[#east + 1] = {x = x, y = 10, z = 0, hw = 3} end
  local eastPath = P.build(east, {hw = 3, smoothIter = 0, smoothZIter = 0})
  local prE = P.project(eastPath, 0, 0)
  T.ok(prE.s <= 0.01, "the car 10 m before the window's start: clamped to s 0: " .. prE.s)
  T.ok(VEH.headingLost(eastPath, prE, 0, 1, 12), "heading north at a 90 deg first leg: lost")
  local fixed = {{x = 0, y = 0, z = 0}}
  for _, q in ipairs(east) do fixed[#fixed + 1] = q end
  local fixedPath = P.build(fixed, {hw = 3, smoothIter = 0, smoothZIter = 0})
  T.ok(not VEH.headingLost(fixedPath, P.project(fixedPath, 0, 0), 0, 1, 12), "with the car's place first: not lost")
end)

-- 0.4.3 5c-B: a corner's or a junction's legs keep their own widths
-- (fearless/path widthMarks, line.narrowed), no search extra near a corner,
-- the edge query at a corner by either leg's frame.
local E = require("fearless/edge")

local function copyJ(pts)
  local o = {}
  for i, p in ipairs(pts) do o[i] = {x = p.x, y = p.y, z = p.z, hw = p.hw, junction = p.junction} end
  return o
end

-- a build with the width marks off (the code before 5c-B) or on
local function buildMarks(nodes, on, o, arc)
  local wm = P.widthMarks
  if not on then P.widthMarks = function() return nil end end
  local bf = LN.bounds("full", {halfWidth = HALF}, o or {trackMin = LN.TRACK_FLOOR})
  local okCall, path = pcall(P.build, copyJ(nodes), {hw = 3, corridor = 0.75, corridorZ = 0.35, bounds = bf,
    cornerArc = arc})
  P.widthMarks = wm
  assert(okCall, path)
  return path
end

-- the largest step of a bound magnitude along the road beyond BOUND_SLOPE
local function slopeExcess(path)
  local worst = 0
  for i = 2, path.n do
    local a, b = path.pts[i - 1], path.pts[i]
    local ds = b.s - a.s
    worst = max(worst, abs(b.bhi - a.bhi) - LN.BOUND_SLOPE * ds, abs(b.blo - a.blo) - LN.BOUND_SLOPE * ds)
  end
  return worst
end

-- a 90 deg corner as case 1's widths: hw 3.3 in, the corner node and the
-- outgoing road 3.9
local function wideOutNodes()
  local out = {}
  for y = 0, 190, 10 do out[#out + 1] = {x = 0, y = y, z = 0, hw = 3.3} end
  out[#out + 1] = {x = 0, y = 200, z = 0, hw = 3.9}
  for x = 10, 250, 10 do out[#out + 1] = {x = x, y = 200, z = 0, hw = 3.9} end
  return out
end

T.test("corner width: each leg keeps its own hw across a 90 deg corner (3.3 in, 3.9 out), tapered at BOUND_SLOPE,"
  .. " within the room", function()
  local nodes = wideOutNodes()
  for _, arc in ipairs({ARC, false}) do
    local tag = arc and "arc" or "raw frame"
    local old, new = buildMarks(nodes, false, nil, arc or nil), buildMarks(nodes, true, nil, arc or nil)
    T.ok(old.line.ok and new.line.ok, tag .. ": both lines built")
    local hwO, hwN = LN.narrowed(old.pts, LN.NARROW_REACH), LN.narrowed(new.pts, LN.NARROW_REACH)
    local outOk, outOld, inSame, wider, room = true, 0, true, 0, 0
    for i, p in ipairs(new.pts) do
      if p.x >= 10 then
        if hwN[i] ~= 3.9 then outOk = false end
        if p.x <= 15 then outOld = max(outOld, 3.9 - hwO[i]) end
      elseif p.y <= 185 and p.x < 0.5 then
        if hwN[i] ~= 3.3 or hwO[i] ~= 3.3 then inSame = false end
      end
      if p.x >= 5 and p.x <= 15 then wider = max(wider, p.bhi - old.pts[i].bhi, old.pts[i].blo - p.blo) end
      if p.rmL then room = max(room, -p.blo - p.rmL, -p.dev - p.rmL) end
      if p.rmR then room = max(room, p.bhi - p.rmR, p.dev - p.rmR) end
    end
    T.ok(outOk, tag .. ": the outgoing road's samples keep hw 3.9 from 10 m past the node")
    T.ok(outOld >= 0.2, string.format("%s: before 5c-B the incoming 3.3 reached them (%.2f m less)", tag, outOld))
    T.ok(inSame, tag .. ": the incoming road keeps its 3.3 (the corner node's 3.9 never widens it)")
    print(string.format("    %s: the outgoing road's bounds 5-15 m past the node up to %.2f m wider", tag, wider))
    T.ok(wider >= 0.15, string.format("%s: the outgoing road's bounds 5-15 m past the node %.2f m wider", tag, wider))
    -- (along the line's own s, shorter than the stage-1 samples' on the arc's inside)
    T.ok(slopeExcess(new) <= 0.005, string.format("%s: the bounds change at most BOUND_SLOPE along the road (%.4f)",
      tag, slopeExcess(new)))
    T.ok(room <= 1e-9, string.format("%s: bounds and line within the road's own room (%.4f)", tag, room))
  end
end)

T.test("corner width: a junction point on a straight splits the widths; its own large radius never widens one,"
  .. " the narrower road tapered into", function()
  local nodes = {}
  for y = 0, 300, 10 do
    nodes[#nodes + 1] = {x = 0, y = y, z = 0, hw = y < 100 and 3.9 or (y == 100 and 7.5 or 3.3),
      junction = y == 100 or nil}
  end
  local old, new = buildMarks(nodes, false), buildMarks(nodes, true)
  T.ok(old.line.ok and new.line.ok, "both lines built")
  local hwO, hwN = LN.narrowed(old.pts, LN.NARROW_REACH), LN.narrowed(new.pts, LN.NARROW_REACH)
  local maxN, legA, legB, oldA = 0, true, true, 4
  for i, p in ipairs(new.pts) do
    maxN = max(maxN, hwN[i])
    if p.y >= 85 and p.y < 99.9 then
      if hwN[i] ~= 3.9 then legA = false end
      oldA = min(oldA, hwO[i])
    elseif p.y > 100.1 and hwN[i] ~= 3.3 then
      legB = false
    end
  end
  T.ok(maxN <= 3.9, "the junction's hw 7.5 never appears: " .. maxN)
  T.ok(legA and oldA == 3.3, "the 3.9 road keeps its width up to the junction (before: 3.3 from 15 m back)")
  T.ok(legB, "the 3.3 road keeps its 3.3 from the junction on")
  T.ok(slopeExcess(new) <= 0.005, string.format("the bounds taper at BOUND_SLOPE into the narrower road (%.4f)",
    slopeExcess(new)))
  local at = nil
  for _, p in ipairs(new.pts) do if p.y >= 100 and not at then at = p end end
  T.ok(at and at.bhi < 1.6, string.format("at the junction the bound is the narrower road's (%.2f)", at and at.bhi or -1))
end)

T.test("corner width: a one-lane bridge on a straight (no corner, no junction) narrows exactly as before", function()
  local nodes = {}
  for y = 0, 300, 10 do nodes[#nodes + 1] = {x = 0, y = y, z = 0, hw = (y >= 140 and y <= 160) and 1.8 or 3.8} end
  T.ok(P.widthMarks(copyJ(nodes)) == nil, "nothing marked")
  local old, new = buildMarks(nodes, false), buildMarks(nodes, true)
  local same = old.n == new.n
  for i = 1, min(old.n, new.n) do
    local a, b = old.pts[i], new.pts[i]
    if a.x ~= b.x or a.y ~= b.y or a.dev ~= b.dev or a.k ~= b.k or a.blo ~= b.blo or a.bhi ~= b.bhi
      or b.leg ~= nil or b.hwN ~= nil then same = false break end
  end
  T.ok(same, "the same samples and bounds bit for bit")
  local hwE = LN.narrowed(new.pts, LN.NARROW_REACH)
  for i, p in ipairs(new.pts) do
    if abs(p.y - 128) < 1 then T.ok(hwE[i] == 1.8, "the bridge's 1.8 narrows 12 m before it: " .. hwE[i]) end
  end
end)

T.test("corner width: no search extra within ~20 m of a corner (it took the coming turn's apex side), the"
  .. " bend's outside elsewhere as before", function()
  local a1, b1 = E.outsideExtra(0.05, 0.001, 0.65, true)
  local a2, b2 = E.outsideExtra(0.05, 0.001, 0.65)
  T.ok(a1 == 0 and b1 == 0 and a2 == 0.65 and b2 == 0, "outsideExtra: none near a corner")
  local nodes = wideOutNodes()
  local function search(on)
    return {trackMin = LN.TRACK_FLOOR, extraAt = function(p)
      return E.outsideExtra(p.k, 1e-3, 0.65, on and p.cnr or nil) end}
  end
  local none = buildMarks(nodes, true, nil, ARC)
  local old, new = buildMarks(nodes, false, search(false), ARC), buildMarks(nodes, true, search(true), ARC)
  local cut, kept = 0, 0
  for i, p in ipairs(new.pts) do
    local d = sqrt(p.x ^ 2 + (p.y - 200) ^ 2)
    if d <= 20 then
      cut = max(cut, (old.pts[i].blo - none.pts[i].blo), (none.pts[i].bhi - old.pts[i].bhi))
      kept = max(kept, abs(p.blo - none.pts[i].blo), abs(p.bhi - none.pts[i].bhi))
    end
  end
  T.ok(cut >= 0.3, string.format("before: the extra cut the corner's bounds by %.2f m", cut))
  T.ok(kept <= 1e-9, string.format("now within 20 m the bounds are the ones without search (%.4f)", kept))
  local far = buildMarks(nodesOf({{len = 100}, {r = 150, deg = 60}, {len = 100}}, function() return 3.9 end), true,
    search(true))
  local wide = buildMarks(nodesOf({{len = 100}, {r = 150, deg = 60}, {len = 100}}, function() return 3.9 end), true)
  local cutFar = 0
  for i, p in ipairs(far.pts) do
    T.ok(p.cnr == nil, "a gentle bend: no corner mark")
    cutFar = max(cutFar, (p.blo - wide.pts[i].blo), (wide.pts[i].bhi - p.bhi))
  end
  T.ok(cutFar >= 0.3, string.format("an R 150 bend's outside keeps its search extra (%.2f m)", cutFar))
end)

T.test("corner edge: an untested corner side asks either leg's records (case 2's 90 deg node, flat probe); a bad"
  .. " record still caps", function()
  local nodes = cornerNodes()
  local map = E.newMap()
  local cast = function(o, _, len) local d = o.z return (d >= 0 and d < len) and d or len end
  local pr = E.newProbe(copy(nodes), map)
  E.stepProbe(pr, cast, 100000, 0, 0, 1000)
  T.ok(map.n > 100 and map.bad == 0, "the flat road's records all ok: " .. map.n)
  local car = {halfWidth = HALF, track = function() return LN.TRACK_FLOOR end}
  local function build(legs)
    local reach = E.LEG_REACH
    if not legs then E.LEG_REACH = -math.huge end
    local p = buildMarks(nodes, true, {trackMin = LN.TRACK_FLOOR,
      sideLimit = function(ps, hwE) return E.sideLimits(map, ps, hwE, nil, car) end}, ARC)
    E.LEG_REACH = reach
    return p
  end
  local function centred(path)
    local n = 0
    for _, p in ipairs(path.pts) do
      if sqrt((p.x - CORNER.x) ^ 2 + (p.y - CORNER.y) ^ 2) < 25 and (-p.blo <= LN.CENTRE + 1e-9 or p.bhi <= LN.CENTRE + 1e-9) then
        n = n + 1
      end
    end
    return n
  end
  local old, new = build(false), build(true)
  local rOld, rNew = 1 / kMaxNear(old, CORNER, 40), 1 / kMaxNear(new, CORNER, 40)
  print(string.format("    90 deg corner, flat probe: CENTRE samples %d -> %d, line R min %.1f -> %.1f m", centred(old),
    centred(new), rOld, rNew))
  T.ok(centred(old) > 0, "without the legs' frames a side at the corner reads untested (CENTRE)")
  T.ok(centred(new) == 0, "with them none")
  T.ok(rNew > rOld + 1, string.format("the line rounds it wider: R %.1f -> %.1f m", rOld, rNew))
  -- a step record at the inside (right) edge of the incoming road 2 m before the node
  E.record(map, 3.4, 198, 1, 0, false, "step", 0, 1)
  local caps = build(true)
  local capped = false
  for _, p in ipairs(caps.pts) do
    if sqrt((p.x - CORNER.x) ^ 2 + (p.y - CORNER.y) ^ 2) < 4 and p.bhi < new.pts[1].bhi then capped = true end
  end
  local _, r = E.sideLimits(map, caps.pts, nil, nil, car)
  local finiteCap = false
  for i, p in ipairs(caps.pts) do
    if sqrt((p.x - CORNER.x) ^ 2 + (p.y - CORNER.y) ^ 2) < 4 and r[i] < math.huge then finiteCap = true end
  end
  T.ok(finiteCap, "the bad record caps the corner's inside (no ok from the other leg)")
  T.ok(capped, "and the bound there is below the free road's")
end)

T.test("corner edge: the probe over a corner's nodes without widths (BeamNG.Earth's line) marks its legs", function()
  local nodes = copy(cornerNodes())
  for _, p in ipairs(nodes) do p.hw = nil end
  local okCall, pr = pcall(E.newProbe, nodes, E.newMap())
  T.ok(okCall and pr, "a probe: " .. tostring(pr))
  local legs = {}
  for _, p in ipairs(pr.samples) do legs[p.leg or -1] = true end
  T.ok(legs[0] and legs[1], "the two legs marked")
end)

-- 0.4.3 5c review fixes (Codex review of 3b11903..a690eb8).

-- a 90 deg right corner at (0, 200) of hw `hw`: north from y0 (and the
-- extra nodes `ys` on the incoming leg), east 150 m
local function corner90(y0, hw, ys)
  local out = {{x = 0, y = y0, z = 0, hw = hw}}
  for _, y in ipairs(ys or {}) do out[#out + 1] = {x = 0, y = y, z = 0, hw = hw} end
  out[#out + 1] = {x = 0, y = 200, z = 0, hw = hw}
  for x = 20, 160, 20 do out[#out + 1] = {x = x, y = 200, z = 0, hw = hw} end
  return out
end

T.test("corner fix: the anchor's car place is mapped onto the arc's shorter arc length; nothing ahead of the car"
  .. " is held beyond the hard limit", function()
  local nodes = corner90(150, 5)
  local arc = {inset = 1.4}
  local raw = P.build(copy(nodes), {hw = 3, smoothIter = 0, smoothZIter = 0})
  local probe = P.build(copy(nodes), {hw = 3, corridor = 1e-6, cornerArc = arc})
  T.ok(probe.corners and #probe.corners == 1, "one corner")
  local R = probe.corners[1].R
  local sc = P.project(raw, CORNER.x, CORNER.y).s
  -- the car at the arc's end on the raw route: there the arc length runs
  -- R (2 - pi / 2) (3.7 m) behind the raw route's
  local S = sc + R
  -- the previous line 0.6 m inside (right) from 3 m past the node to 1 m
  -- past the car, on the raw route from 2 m past the car on
  local function off(s)
    if s < sc + 1 or s > S + 2 then return 0 end
    if s < sc + 3 then return 0.6 * (s - sc - 1) / 2 end
    if s > S + 1 then return 0.6 * (S + 2 - s) end
    return 0.6
  end
  local pv = {}
  for _, p in ipairs(raw.pts) do
    local d = off(p.s)
    pv[#pv + 1] = {x = p.x + d * p.ty, y = p.y - d * p.tx, z = 0, hw = 5}
  end
  local prev = P.build(pv, {hw = 5, smoothIter = 0, smoothZIter = 0})
  local bf = function(pts)
    local lo, hi = {}, {}
    for i, p in ipairs(pts) do
      p.rmL, p.rmR = 3, 0.1
      lo[i], hi[i] = -2, 0.1
    end
    return lo, hi
  end
  local path = P.build(copy(nodes), {hw = 3, corridor = 0.75, bounds = bf, cornerArc = arc,
    anchor = {path = prev, untilS = S + 30, fromS = S, carS = S}})
  T.ok(path.line and path.line.ok, "the line built: " .. tostring(path.line and path.line.why))
  local worst, at = 0, nil
  for _, p in ipairs(path.pts) do
    local pr = P.project(raw, p.x, p.y)
    if pr.s >= S + 0.2 and p.dev - 0.1 > worst then worst, at = p.dev - 0.1, pr.s - S end
  end
  print(string.format("    anchor on the arc: ahead of the car %.3f m beyond rmR at most (%s m ahead)", worst,
    tostring(at and string.format("%.1f", at))))
  T.ok(worst <= 0.05 + 1e-6, string.format("ahead of the car within rmR + ANCHOR_TOL: %.3f m beyond", worst))
end)

T.test("corner fix: two consecutive junction nodes never take their radii as the road's width", function()
  local nodes = {}
  for _, y in ipairs({0, 10, 18, 20, 40, 42, 50, 60, 80, 100, 120, 140, 160, 180, 200}) do
    local j = y == 20 or y == 40
    nodes[#nodes + 1] = {x = 0, y = y, z = 0, hw = j and 9 or 3.3, junction = j or nil}
  end
  local path = buildMarks(nodes, true)
  T.ok(path.line.ok, "the line built")
  local hwN = LN.narrowed(path.pts, LN.NARROW_REACH)
  local maxN, maxB = 0, 0
  for i, p in ipairs(path.pts) do
    maxN = max(maxN, hwN[i])
    if p.y >= 18 and p.y <= 42 then maxB = max(maxB, p.bhi, -p.blo) end
  end
  print(string.format("    two junction nodes: hw for the bounds %.2f at most, bound %.3f m", maxN, maxB))
  T.ok(maxN <= 3.3 + 1e-9, "the junctions' hw 9 never appears: " .. maxN)
  T.ok(maxB < 1.6, string.format("the bounds between them are the 3.3 road's: %.3f", maxB))
end)

-- GE's windows from car places c (BACK m behind, along the route) at
-- sampling phases off the 2 m step, each anchored on the previous one as
-- vown's anchorFor does: the line at the car must not move.
T.test("corner fix: the line at the car stays put between windows of any sampling phase through a 90 deg corner",
  function()
  local nodes = corner90(0, 3.8, {20, 40, 60, 80, 100, 120, 140, 160, 180})
  local raw = P.build(copy(nodes), {hw = 3, smoothIter = 0, smoothZIter = 0})
  local sc = P.project(raw, CORNER.x, CORNER.y).s
  local bf = LN.bounds("full", {halfWidth = HALF}, {trackMin = LN.TRACK_FLOOR})
  local function window(c)
    local w0 = max(0, c - WIN.BACK)
    local at = P.pointAt(raw, w0)
    local pts = {{x = at.x, y = at.y, z = 0, hw = at.hw}}
    local acc = 0
    for i = 2, #nodes do
      acc = acc + sqrt((nodes[i].x - nodes[i - 1].x) ^ 2 + (nodes[i].y - nodes[i - 1].y) ^ 2)
      if acc > w0 + 0.5 then pts[#pts + 1] = copy({nodes[i]})[1] end
    end
    return pts, c - w0
  end
  local worst, worstAt, fails = 0, nil, 0
  for _, ph in ipairs({0, 0.25, 0.5, 0.75, 1, 1.25, 1.5, 1.75}) do
    local prev = nil
    for c = sc - 30 + ph / 2, sc + 20, 1 do
      local pts, carS = window(c)
      local anchor = prev and {path = prev, untilS = carS + 40, fromS = carS, carS = carS} or nil
      local path = P.build(pts, {hw = 3, corridor = 0.75, corridorZ = 0.35, bounds = bf, cornerArc = ARC,
        anchor = anchor})
      if not (path.line and path.line.ok) then
        fails = fails + 1
      else
        if prev then
          -- the car on the previous line at its place
          local at = P.pointAt(raw, c)
          local q = P.pointAt(prev, P.project(prev, at.x, at.y).s)
          local jump = abs(P.project(path, q.x, q.y).lat)
          if jump > worst then worst, worstAt = jump, string.format("phase %.1f car %.1f m from the node", ph, c - sc) end
        end
        prev = path
      end
    end
  end
  print(string.format("    corner windows: the line moved %.3f m at the car at most (%s); %d lines not built", worst,
    tostring(worstAt), fails))
  T.ok(worst < 0.05, string.format("the line at the car moved %.3f m (%s)", worst, tostring(worstAt)))
end)

T.test("corner fix: the arc's radius does not depend on the window's start or a collinear node near the car",
  function()
  local arc = {inset = 1.4}
  -- hw 5, inset 1.4: c 3.6 m, a single 90 deg node: R = c / (sec 45 deg - 1)
  local want = 3.6 / (math.sqrt(2) - 1)
  local worst, rs = 0, {}
  local function check(name, nodes)
    local path = P.build(nodes, {hw = 3, corridor = 1e-6, cornerArc = arc})
    local R = path.corners and path.corners[1] and path.corners[1].R or 0
    rs[#rs + 1] = string.format("%s %.3f", name, R)
    worst = max(worst, abs(R - want))
  end
  for y0 = 190, 198, 1 do check("start " .. (y0 - 200), corner90(y0, 5)) end
  check("collinear node 5 m before", corner90(170, 5, {195}))
  check("collinear node 3 m before, start -6", corner90(194, 5, {197}))
  print("    corner R: " .. table.concat(rs, ", "))
  T.ok(worst <= 0.001, string.format("R %.3f m everywhere within 1 mm: %s", want, table.concat(rs, ", ")))
end)

-- 0.4.3 5c review fixes, round 2 (Codex re-review of a690eb8..cafb158).

T.test("corner fix: a room narrower than a's swing between the samples never puts the line beyond rmL / rmR",
  function()
  -- kerbs 1.22 m off the route: with halfWidth 1.12 and trackMin 0.2 no room
  -- (rmL = rmR = 0); the envelope's widened pair crossed
  local nodes = {{x = 0, y = 0, z = 0, hw = 3.8}, {x = 0, y = 100, z = 0, hw = 3.8}, {x = 100, y = 100, z = 0, hw = 3.8}}
  local kerbs = function(pts)
    local l, r = {}, {}
    for i = 1, #pts do l[i], r[i] = 1.22, 1.22 end
    return l, r
  end
  local bf = LN.bounds("full", {halfWidth = HALF}, {trackMin = LN.TRACK_FLOOR, kerbs = kerbs})
  local path = P.build(copy(nodes), {hw = 3, corridor = 0.75, bounds = bf, cornerArc = {inset = 1.72}})
  T.ok(path.corners and #path.corners == 1, "one corner")
  T.ok(path.line and path.line.ok, "the line built: " .. tostring(path.line and path.line.why))
  local worst = 0
  for _, p in ipairs(path.pts) do
    worst = max(worst, p.rmL and -p.rmL - p.dev or 0, p.rmR and p.dev - p.rmR or 0)
  end
  print(string.format("    no room at a corner: the line %.3f m beyond rmL / rmR at most", worst))
  T.ok(worst <= 1e-9, string.format("the line within rmL / rmR: %.3f m beyond", worst))
end)

-- GE's windows 1 m apart (half the step) at several start phases, each
-- anchored on the previous one as vown's anchorFor does; the car on the
-- previous line where it passes the car's place on the route, from 30 m
-- before to 40 m after the corner (the arc enters at the window's front and
-- leaves at its back). The window keeps a route node while it lies past the
-- window's start (1e-3 m, cleanInput's merge), as GE's joinBack keeps the
-- old route's points down to EPS past its back part's start. A model dropping
-- the node 0.5 m early (cut's rule for route[1], ahead of the car) cuts the
-- corner with a chord 10 m behind the car and moves the room under the car
-- ~0.2 m: on hw 2 the previous line then lies beyond the room's hard limit
-- and the anchor lets go (0.84 m; 0.4.3 5c review round 3). With the arc's
-- sampling phase from the window's start instead of the arc's end (resample's
-- refs off) 135 deg hw 2 moves 0.25 m.
T.test("corner fix: the line at the car stays put between windows of any start phase through 90, 120 and 135 deg"
  .. " corners (hw 2, 3.8 and 5.5)", function()
  local bf = LN.bounds("full", {halfWidth = HALF}, {trackMin = LN.TRACK_FLOOR})
  local function run(deg, hw)
    local nodes = {}
    for y = 0, 200, 20 do nodes[#nodes + 1] = {x = 0, y = y, z = 0, hw = hw} end
    local dx, dy = sin(rad(deg)), cos(rad(deg))
    for q = 20, 160, 20 do nodes[#nodes + 1] = {x = q * dx, y = 200 + q * dy, z = 0, hw = hw} end
    local raw = P.build(copy(nodes), {hw = 3, smoothIter = 0, smoothZIter = 0})
    local sc = P.project(raw, CORNER.x, CORNER.y).s
    local function window(c)
      local w0 = max(0, c - WIN.BACK)
      local at = P.pointAt(raw, w0)
      local pts = {{x = at.x, y = at.y, z = 0, hw = at.hw}}
      local acc = 0
      for i = 2, #nodes do
        acc = acc + sqrt((nodes[i].x - nodes[i - 1].x) ^ 2 + (nodes[i].y - nodes[i - 1].y) ^ 2)
        if acc > w0 + 1e-3 then pts[#pts + 1] = copy({nodes[i]})[1] end
      end
      return pts, c - w0
    end
    local res = {jump = 0, fails = 0, room = 0}
    for _, ph in ipairs({0, 0.25, 0.5, 0.75, 1, 1.25, 1.5, 1.75}) do
      local prev = nil
      for c = sc - 30 + ph / 2, sc + 40, 1 do
        local pts, carS = window(c)
        local anchor = prev and {path = prev, untilS = carS + 40, fromS = carS, carS = carS} or nil
        local path = P.build(pts, {hw = 3, corridor = 0.75, corridorZ = 0.35, bounds = bf, cornerArc = ARC,
          anchor = anchor})
        if not (path.line and path.line.ok) then
          res.fails = res.fails + 1
        else
          -- at and ahead of the car (behind it the line is held where the
          -- car came by: path anchorLine)
          local ps = P.project(path, P.pointAt(raw, c).x, P.pointAt(raw, c).y).s
          for _, p in ipairs(path.pts) do
            if p.s >= ps then
              res.room = max(res.room, p.rmL and -p.rmL - p.dev or 0, p.rmR and p.dev - p.rmR or 0)
            end
          end
          if prev then
            local q = nil
            for i = 2, prev.n do
              local a, b = prev.pts[i - 1], prev.pts[i]
              local sa, sb = P.project(raw, a.x, a.y).s, P.project(raw, b.x, b.y).s
              if sa <= c and sb > c then
                local t = (c - sa) / (sb - sa)
                q = {x = a.x + (b.x - a.x) * t, y = a.y + (b.y - a.y) * t}
                break
              end
            end
            local jump = q and abs(P.project(path, q.x, q.y).lat) or math.huge
            if jump > res.jump then res.jump, res.at = jump, string.format("phase %.2f car %.1f m", ph, c - sc) end
          end
          prev = path
        end
      end
    end
    return res
  end
  for _, deg in ipairs({90, 120, 135}) do
    for _, hw in ipairs({2, 3.8, 5.5}) do
      local r = run(deg, hw)
      local name = string.format("%d deg hw %.1f", deg, hw)
      print(string.format("    %s: the line moved %.3f m at the car at most (%s); %d lines not built; %.3f m beyond"
        .. " the room", name, r.jump, tostring(r.at), r.fails, r.room))
      T.ok(r.jump < 0.05, string.format("%s: the line at the car moved %.3f m (%s)", name, r.jump, tostring(r.at)))
      T.eq(r.fails, 0, name .. ": every line built")
      T.ok(r.room <= 1e-9, string.format("%s: the line %.3f m beyond the room", name, r.room))
    end
  end
end)

T.test("corner fix: a collinear route point on a corner's leg changes neither the arc's radius nor its cluster",
  function()
  -- two 45 deg nodes 2 m apart: one 90 deg corner (hw 5, inset 1.4)
  local function corner(extra)
    local s2 = sqrt(2)
    local pts = {{x = 0, y = 0}, {x = 0, y = 80}}
    if extra then pts[#pts + 1] = {x = 0, y = 99} end
    for _, q in ipairs({{0, 100}, {s2, 100 + s2}, {50, 100 + s2}}) do pts[#pts + 1] = {x = q[1], y = q[2]} end
    for _, p in ipairs(pts) do p.z, p.hw = 0, 5 end
    local path = P.build(pts, {hw = 3, corridor = 1e-6, cornerArc = {inset = 1.4}})
    return path.corners and #path.corners == 1 and path.corners[1] or {R = 0, th = 0}
  end
  local a, b = corner(false), corner(true)
  print(string.format("    collinear point: R %.3f -> %.3f m, turn %.1f -> %.1f deg", a.R, b.R, math.deg(a.th),
    math.deg(b.th)))
  T.ok(abs(math.deg(a.th)) > 89 and abs(math.deg(a.th)) < 91, "one 90 deg corner")
  T.ok(abs(a.R - b.R) <= 0.001, string.format("R %.3f vs %.3f m", a.R, b.R))
  T.ok(abs(a.th - b.th) <= 1e-6, string.format("turn %.3f vs %.3f deg", math.deg(a.th), math.deg(b.th)))
end)
