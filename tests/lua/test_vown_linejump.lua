-- The own driver's line must not jump while driving (0.4.2 9a): GE's windows
-- over the same road alternate between one with the road's width at every
-- point and one without any (BeamNG.Earth, log 184508), a short hole inside
-- one window, a failed line choice. The car's width memory (fearless/window
-- fillHoles, remember, fillFrom), the kept or car-anchored path after a
-- failed solve (vown buildWindow) and learn's hold after a path jump
-- (fearless/learn JUMP_HOLD_S).
local T = require("testlib")
local E = require("env")
local S = require("sim")
local FC = require("fake_car")
local CL = require("chain_lib")
local R = require("fake_rays")
local P = require("fearless/path")
local PR = require("fearless/profile")
local L = require("fearless/learn")
local FT = require("fake_traffic")

local env = E.newEnv({})
local WIN = env.require("fearless/window")

local abs, max, rad = math.abs, math.max, math.rad
local HW = 4 -- m: an 8 m road, wide enough for the line to cut
local NO_PROBE_CAP = 0.99 -- the limit search off (test_line_track)
-- left and right bends R 150 m: the full-road line cuts them by metres
local ROAD = {{len = 120}, {r = 150, deg = 50, right = true}, {len = 60}, {r = 150, deg = 50}, {len = 80},
  {r = 150, deg = 40, right = true}, {len = 250}}

local function fresh() return PR.defaults("test|jump|0", {model = "test", config = "jump", hash = "0"}) end

local function strip(pts)
  for _, p in ipairs(pts) do p.hw, p.hwGiven = nil, nil end
  return pts
end

-- One full-road run at ~25 m/s on ROAD; GE's window every 0.5 s cut from
-- the car's place, shaped by opts.shape(n, pts, w) (n: the window's number;
-- may change its points). opts.each(game, st) every frame. Returns the
-- largest move of the driving path at the car between two paths (jump),
-- the largest step of the line error at such a change (latStep), the line
-- events, the run's state at the end and the game.
local function drive(opts)
  local saved = CL.HW
  CL.HW = HW
  local nodes = opts.nodes or CL.route(ROAD, 5, 0)
  local raw = P.build(nodes, {hw = HW, smoothIter = 0, smoothZIter = 0})
  local world = R.newWorld(nil)
  local v0 = 25
  local car = {speed = v0, world = world}
  local game = CL.newGame(car)
  if opts.setup then opts.setup(game, nodes) end
  CL.start(game, nodes, raw, v0, fresh(), string.format("line = %q, cap = %s", "full", tostring(NO_PROBE_CAP)))
  local res = {jump = 0, latStep = 0, changes = 0, game = game, vmax = 0, vmin = math.huge, devMax = 0}
  local seq, nextCut, n = 1, 0.5, 0
  local lastPath, lastLat = nil, nil
  while game.t < (opts.maxS or 45) do
    CL.cmd(game, string.format('fearless_vdrive.heartbeat("r1", %d)', game.frame))
    if game.t >= nextCut then
      n, seq, nextCut = n + 1, seq + 1, nextCut + 0.5
      local w = CL.cutAt(nodes, raw, game.car.x, game.car.y, FC.speed(game.car))
      if opts.shape then opts.shape(n, w.pts, w) end
      CL.cmd(game, string.format('fearless_vdrive.setPath("r1", %d, %s, nil)', seq, CL.literal(w.pts)))
    end
    S.step(game)
    local vown = CL.vown(game)
    local st = vown and vown.debugState()
    if not st then break end
    local plan = vown.plan()
    if plan and plan.mode == "drive" and game.t > 1.5 then
      local v = FC.speed(game.car)
      res.vmax, res.vmin = max(res.vmax, v), math.min(res.vmin, v)
      if plan.dev then res.devMax = max(res.devMax, abs(plan.dev)) end
      if lastPath and st.path ~= lastPath then
        local a = P.project(lastPath, game.car.x, game.car.y)
        local b = P.project(st.path, game.car.x, game.car.y)
        res.jump = max(res.jump, abs(a.lat - b.lat))
        res.changes = res.changes + 1
        if lastLat and plan.lat_err then res.latStep = max(res.latStep, abs(plan.lat_err - lastLat)) end
      end
      lastPath, lastLat = st.path, plan.lat_err
    end
    if opts.each then opts.each(game, st) end
    if P.project(raw, game.car.x, game.car.y).s >= raw.length - 60 then break end
  end
  res.st = CL.vown(game) and CL.vown(game).debugState()
  res.lines = {}
  for _, m in ipairs(game.vmsgs) do
    if m.kind == "line" then res.lines[#res.lines + 1] = m end
  end
  res.s = P.project(raw, game.car.x, game.car.y).s
  CL.cmd(game, 'fearless_vdrive.disable("r1", "test")')
  for _ = 1, 3 do S.step(game) end
  CL.HW = saved
  res.trail = CL.trail(game)
  return res
end

local function count(list, why)
  local k = 0
  for _, m in ipairs(list) do if m.why == why then k = k + 1 end end
  return k
end

local function report(tag, r)
  return string.format("%s: jump %.3f m, lat step %.3f m, %d changes, hw_missing %d, solve_fail %d, s %.0f, v %.1f-%.1f, dev max %.2f",
    tag, r.jump, r.latStep, r.changes, count(r.lines, "hw_missing"), count(r.lines, "solve_fail"), r.s, r.vmin, r.vmax,
    r.devMax)
end

T.test("line jump: every other window without widths keeps the line under the car (9a a)", function()
  local r = drive({shape = function(n, pts) if n % 2 == 0 then strip(pts) end end})
  print("    " .. report("(a)", r))
  -- as in 184508 (13 flips to the centre in 857 s): two windows in a row
  -- without widths after six with them, the line out on the road by then
  local r2 = drive({shape = function(n, pts) if n % 8 < 2 then strip(pts) end end})
  print("    " .. report("(a2)", r2))
  T.ok(r2.jump < 0.3, "streaks of two: the driving path at the car moves < 0.3 m: " .. report("a2", r2))
  T.ok(r2.latStep < 0.3, "streaks of two: the line error steps < 0.3 m: " .. report("a2", r2))
  T.eq(count(r2.lines, "hw_missing"), 0, "streaks of two: no line hw_missing")
  T.ok(r.s > 600, "the car drove the road: " .. r.trail)
  T.ok(r.vmax > 20, "at ~25 m/s")
  T.ok(r.jump < 0.3, "the driving path at the car moves < 0.3 m between windows: " .. report("a", r))
  T.ok(r.latStep < 0.3, "the line error steps < 0.3 m at a new path: " .. report("a", r))
  T.eq(count(r.lines, "hw_missing"), 0, "no line hw_missing while the memory covers the car")
end)

T.test("line jump: a 3-point width hole inside one window is filled from its neighbours (9a b)", function()
  local r = drive({shape = function(n, pts)
    if n % 3 == 0 then
      -- the hole a few points ahead of the car's place (pts[2])
      for i = 6, 8 do if pts[i] then pts[i].hw, pts[i].hwGiven = nil, nil end end
    end
  end})
  print("    " .. report("(b)", r))
  T.ok(r.s > 600, "the car drove the road: " .. r.trail)
  T.ok(r.jump < 0.3, "no jump: " .. report("b", r))
  T.ok(r.latStep < 0.3, "no line error step: " .. report("b", r))
  T.eq(count(r.lines, "hw_missing"), 0, "no hw_missing")
end)

T.test("line jump: GE's two window shapes alternate (map nodes with widths, 15 m points without) (9a replay)",
  function()
  -- 184508 at 751-762 s: 11 points all hw, then 26 points all missing over the same road
  local nodes = CL.route(ROAD, 30, 0)
  local nodesB = CL.route(ROAD, 15, 0)
  local rawB = P.build(nodesB, {hw = HW, smoothIter = 0, smoothZIter = 0})
  local gref = nil
  local r = drive({nodes = nodes, shape = function(n, pts)
    if n % 2 == 0 and gref then
      local wb = CL.cutAt(nodesB, rawB, gref.car.x, gref.car.y, FC.speed(gref.car))
      for i = #pts, 1, -1 do pts[i] = nil end
      for i, p in ipairs(wb.pts) do pts[i] = p end
      strip(pts)
    end
  end, each = function(g) gref = g end})
  print("    " .. report("(replay)", r))
  T.ok(r.s > 600, "the car drove the road: " .. r.trail)
  T.ok(r.jump < 0.3, "no jump: " .. report("replay", r))
  T.ok(r.latStep < 0.3, "no line error step: " .. report("replay", r))
  T.eq(count(r.lines, "hw_missing"), 0, "no hw_missing")
end)

-- The line choice fails once mid-drive (the bounds function throws in the
-- window after `at` s); keepMax: VEH.KEEP_MAX (0: the centre at the car).
local function failOnce(at, keepMax)
  local armed, done = false, false
  local seen = {}
  local r = drive({maxS = 18, each = function(g, st)
    if armed then return end
    armed = true
    local vreq = rawget(g.venv, "require")
    local VLN = vreq("fearless/line")
    local real = VLN.bounds
    VLN.bounds = function(...)
      local fn = real(...)
      if g.t >= at and not done then
        done = true
        seen.t = g.t
        return function() error("forced failure") end
      end
      return fn
    end
    if keepMax then CL.vown(g).debugVeh().KEEP_MAX = keepMax end
  end})
  return r, seen
end

T.test("line jump: a failed line choice keeps the driving path, no jump, the run drives on (9a c)", function()
  local r, seen = failOnce(8)
  print("    " .. report("(c keep)", r))
  T.ok(seen.t, "the failure was forced")
  T.ok(r.s > 400, "the run drove on: " .. r.trail)
  T.ok(r.jump < 0.3, "no jump at the failure: " .. report("c", r))
  T.ok(r.latStep < 0.3, "no line error step: " .. report("c", r))
  local keep = nil
  for _, m in ipairs(r.game.vmsgs) do if m.kind == "line_keep" then keep = m end end
  T.ok(keep and keep.n == 1 and keep.kept == 1, "one line_keep event: 1 failure, 1 kept")
  T.eq(count(r.lines, "solve_fail"), 0, "the kept path is no line change")
end)

T.test("line jump: a failed line choice without keeping drives the centre from the car's line (9a c)", function()
  local r, seen = failOnce(8, 0)
  print("    " .. report("(c centre)", r))
  T.ok(seen.t, "the failure was forced")
  T.ok(r.s > 400, "the run drove on: " .. r.trail)
  T.ok(r.jump < 0.3, "no jump at the failure: " .. report("c", r))
  T.ok(r.latStep < 0.3, "no line error step: " .. report("c", r))
  T.eq(count(r.lines, "solve_fail"), 1, "line centre solve_fail once")
end)

-- pts moved d m along their right normal (from the neighbouring points).
local function sideways(pts, d)
  for i, p in ipairs(pts) do
    local a, b = pts[math.max(i - 1, 1)], pts[math.min(i + 1, #pts)]
    local tx, ty = b.x - a.x, b.y - a.y
    local l = math.sqrt(tx * tx + ty * ty)
    if l > 1e-9 then p.x, p.y = p.x + d * ty / l, p.y - d * tx / l end
  end
  return pts
end

-- The largest brake input over the run's driving frames after 1.5 s.
local function brakeWatch()
  local w = {max = 0}
  w.each = function(g)
    local e = rawget(g.venv, "electrics")
    local b = e and e.values and e.values.brake or 0
    if g.t > 1.5 then w.max = max(w.max, b) end
  end
  return w
end

T.test("line jump: GE's route moves 1.5-2.5 m sideways for a few windows (a fallback line) and back, no jump (0.4.2 play test B)",
  function()
  -- BeamNG.Earth's OSRM line (no widths, not on the road) for windows 4-7 of
  -- every 10, 1.5-2.5 m to the right; the map nodes with widths between
  local bw = brakeWatch()
  local r = drive({shape = function(n, pts)
    local m = n % 10
    if m >= 4 and m <= 7 then sideways(strip(pts), 1.5 + (n % 3) * 0.5) end
  end, each = bw.each})
  print("    " .. report("(B)", r) .. string.format(", brake max %.2f", bw.max))
  T.ok(r.s > 600, "the car drove the road: " .. r.trail)
  T.ok(r.jump < 0.3, "the driving path at the car moves < 0.3 m: " .. report("B", r))
  T.ok(r.latStep < 0.3, "the line error steps < 0.3 m: " .. report("B", r))
  T.ok(bw.max < 0.5, string.format("no hard braking: brake max %.2f", bw.max))
  -- (21.3 m/s without the shifts; a fade inside an R 150 bend adds up to
  -- FADE_K to its curvature: about 12 % slower there, never a full brake)
  T.ok(r.vmin > 18, string.format("the speed holds: v min %.1f", r.vmin))
  -- a lasting shift (Earth's line at speed): faded at first, then the new
  -- route within the corridor, never the old one for good
  local fadeD = nil
  local road = P.build(CL.route(ROAD, 5, 0), {hw = HW, smoothIter = 0, smoothZIter = 0})
  bw = brakeWatch()
  local r2 = drive({shape = function(n, pts) if n >= 4 then sideways(strip(pts), 2) end end, each = function(g, st)
    bw.each(g)
    if g.t > 4 and st.win and st.win.srcPts then
      -- the window's route at the car, measured from the road
      local route = P.build(st.win.srcPts, {hw = HW, smoothIter = 0, smoothZIter = 0})
      local at = P.pointAt(route, P.project(route, g.car.x, g.car.y).s)
      fadeD = P.project(road, at.x, at.y).lat -- right-positive
    end
  end})
  print("    " .. report("(B lasting)", r2) .. string.format(", brake max %.2f, route at the car %.2f m right of the road",
    bw.max, fadeD or 0))
  T.ok(r2.s > 600, "the car drove the road: " .. r2.trail)
  T.ok(r2.jump < 0.3, "no jump: " .. report("B lasting", r2))
  T.ok(bw.max < 0.5, string.format("no hard braking: brake max %.2f", bw.max))
  T.ok(fadeD and fadeD > 1.7, string.format("in the end the route is the new one, 2 m right: %.2f", fadeD or 0))
end)

-- A window seam at a node kink (0.4.3 5a, play test 26.11, the roundabout
-- ge 1146-1150): GE's route[1] is the next map node, and every other window
-- starts at the node just past a 55 deg kink instead of at the car's place
-- (Earth's snapped <-> line flips): its first segment's straight extension
-- runs metres beside the car. Without WIN.joinBack the anchored rebuild got
-- a curvature spike at the car and the profile a full brake (5 m/s).
-- plain: without the style's grip prior (gripShare nil), the seam premise
-- with its 0.5 bound. With the prior (0.4.3 5b) the ramp into the real 55 deg
-- corner brakes at the prior's share (ap -5.9 vs -3.9 m/s^2: the pedal 0.33
-- on the plain ramp scales to ~0.50, measured 0.52) with no kink near the
-- car; the seam ratio is the seam check there, the brake bound 0.6 is still
-- far from a seam's full brake.
for _, case in ipairs({{plain = true, brake = 0.5, tag = "plain"}, {plain = false, brake = 0.6, tag = "grip prior"}}) do
  T.test(string.format("line jump: windows starting past a 55 deg node kink, alternating with ones before it: no full"
    .. " brake (0.4.3 5a, %s)", case.tag), function()
    local nodes = CL.route({{len = 200}, {r = 0.05, deg = 55, right = true}, {len = 300}}, 5, 0)
    local function shape(n, pts, w)
      if n % 2 == 1 or #pts < 4 then return end
      -- route[1] = the next node when it lies within 4 m (as GE's snapped route)
      local a, b = pts[2], pts[3]
      if math.sqrt((b.x - a.x) ^ 2 + (b.y - a.y) ^ 2) > 4 then return end
      local r = {}
      for i = 3, #pts do r[#r + 1] = pts[i] end
      local c = WIN.cut(r, WIN.length(25))
      if not c then return end
      for i = #pts, 1, -1 do pts[i] = nil end
      for i, p in ipairs(c.pts) do pts[i] = p end
    end
    local bw = brakeWatch()
    local seam = {ratio = math.huge, vPrev = nil, path = nil, at = 0}
    local r = drive({nodes = nodes, shape = shape, setup = function(game)
      if case.plain then game.venv.require("fearless/style").fearless.gripShare = nil end
    end, each = function(g, st)
      bw.each(g)
      local plan = CL.vown(g).plan()
      if not (plan and plan.mode == "drive" and plan.v and g.t > 1.5) then return end
      if seam.path and st.path ~= seam.path and seam.vPrev and seam.vPrev > 3 then
        local q = plan.v / seam.vPrev
        if q < seam.ratio then seam.ratio, seam.at = q, g.t end
      end
      seam.path, seam.vPrev = st.path, plan.v
    end})
    print("    " .. report("(kink seam, " .. case.tag .. ")", r)
      .. string.format(", brake max %.2f, planned v at a seam >= %.2f x before (t %.1f)", bw.max, seam.ratio, seam.at))
    T.ok(r.s > 400, "the car drove the road: " .. r.trail)
    T.ok(seam.ratio > 0.8, string.format("no speed cliff at a seam: planned v %.2f x the one before", seam.ratio))
    T.ok(bw.max < case.brake, string.format("no full brake: brake max %.2f", bw.max))
    T.ok(r.jump < 0.3, "no line jump at the car: " .. report("kink seam", r))
  end)
end

T.test("line jump: VEH.routeFade fades a parallel sideways route into the old one, never a different route (0.4.2 B)",
  function()
  local cases = {}
  local done = false
  local nodes = CL.route(ROAD, 5, 0)
  local raw = P.build(nodes, {hw = HW, smoothIter = 0, smoothZIter = 0})
  drive({maxS = 6, each = function(g, st)
    if done or g.t < 4 or not st.win then return end
    done = true
    local VEH = CL.vown(g).debugVeh()
    local function cut() return CL.cutAt(nodes, raw, g.car.x, g.car.y, FC.speed(g.car)).pts end
    local function run(tag, pts)
      local before = {}
      for i, p in ipairs(pts) do before[i] = {x = p.x, y = p.y} end
      local out = VEH.routeFade(pts)
      local pr = P.project(P.build(out, {hw = HW, smoothIter = 0, smoothZIter = 0}), g.car.x, g.car.y)
      local moved = 0
      for i, p in ipairs(out) do moved = max(moved, abs(p.x - before[i].x) + abs(p.y - before[i].y)) end
      cases[tag] = {same = out == pts, moved = moved, lat = pr.lat, last = out[#out], lastBefore = before[#before],
        n = #out}
    end
    run("same", cut())
    run("in corridor", sideways(cut(), 0.5))
    run("parallel 2 m", sideways(cut(), 2))
    run("parallel 4.5 m", sideways(cut(), 4.5))
    -- a route that leaves the old one at the car at 30 degrees, 1.5 m to the side
    local turn = cut()
    local c, sn, cs = turn[1], math.sin(rad(30)), math.cos(rad(30))
    for _, p in ipairs(turn) do
      local dx, dy = p.x - c.x, p.y - c.y
      p.x, p.y = c.x + dx * cs - dy * sn, c.y + dx * sn + dy * cs
    end
    run("turn off", sideways(turn, 1.5))
    -- a route on another level 2 m beside: a bridge's deck
    local deck = sideways(cut(), 2)
    for _, p in ipairs(deck) do p.z = p.z + 6 end
    run("other level", deck)
  end})
  T.ok(done, "the run reached the check")
  T.ok(cases.same.same and cases.same.moved == 0, "the same route is not touched")
  T.ok(cases["in corridor"].same, "0.5 m (within the corridor) is not touched")
  local p2 = cases["parallel 2 m"]
  T.ok(not p2.same, "a 2 m parallel route is faded")
  T.ok(abs(p2.lat - cases.same.lat) < 0.3, string.format("at the car it lies on the old route: lat %.2f (unmoved %.2f)",
    p2.lat, cases.same.lat))
  T.eq(p2.n, cases.same.n, "the same points")
  T.near(p2.last.x, p2.lastBefore.x, 1e-9, "its far end is the new route's")
  T.near(p2.last.y, p2.lastBefore.y, 1e-9, "its far end is the new route's (y)")
  T.ok(cases["parallel 4.5 m"].same, "over 4 m: a different route, not faded")
  T.ok(cases["turn off"].same, "not parallel (30 degrees): not faded")
  T.ok(cases["other level"].same, "6 m above: another road, not faded")
end)

-- 0.4.2 review 2: traffic is seen on the line the window is built from. A
-- faded window (VEH.routeFade) lies near the old route while GE's new route
-- is 2 m to the right; traffic projected onto the unfaded route measured an
-- oncoming car ~2 m further left than the lane bounds' frame (the meeting's
-- room need underestimated by as much).
T.test("line jump: a faded route jump -> an oncoming car's d on the window's own frame, the meeting's envelope with it (0.4.2 review 2)",
  function()
  local worst, worstEnv, n, faded, same = 0, 0, 0, 0, 0
  drive({maxS = 14, setup = function(game, nodes)
    local back = {}
    for i = #nodes, 1, -1 do back[#back + 1] = {nodes[i].x, nodes[i].y, nodes[i].z or 0} end
    -- oncoming in the left lane (its own right: offset right-positive along its way)
    FT.install(game, {{id = 701, path = back, s0 = 540, speed = 10, offset = 2, len = 4.5, wid = 1.9}})
  end, shape = function(nw, pts) if nw >= 16 then sideways(strip(pts), 2) end end, each = function(g, st)
    if g.t < 3 or not (st.win and st.win.srcPts and st.traffic and st.traffic.tracks) then return end
    if st.win.srcPts.routeFaded then faded = faded + 1 end
    local tr = st.traffic.tracks[701]
    if not (tr and tr.d and tr.ds and tr.ds > 5 and tr.ds < 60) then return end
    -- the window's frame: its source points as built (no smoothing)
    local frame = P.build(st.win.srcPts, {hw = HW, smoothIter = 0, smoothZIter = 0})
    local lat = P.project(frame, tr.x, tr.y).lat
    local VEH = CL.vown(g).debugVeh()
    local e1 = VEH.meetEnv(tr, nil, 0, 1)
    local saved = tr.d
    tr.d = lat
    local e2 = VEH.meetEnv(tr, nil, 0, 1)
    tr.d = saved
    n = n + 1
    if st.traffic.cpts == st.win.srcPts then same = same + 1 end
    worst = max(worst, abs(saved - lat))
    if type(e1) == "number" and type(e2) == "number" then worstEnv = max(worstEnv, abs(e1 - e2)) end
  end})
  print(string.format("    (review 2) %d frames with the oncoming car ahead (%d on the window's own points), %d faded; "
    .. "d off the window's frame max %.2f m, envelope off %.2f m", n, same, faded, worst, worstEnv))
  T.ok(faded > 0, "the route jump was faded")
  T.ok(n > 20, "the oncoming car was seen ahead: " .. n)
  T.ok(same > n / 2, string.format("traffic is projected onto the window's own points: %d of %d frames", same, n))
  -- (until VT's next round after a new window, 0.1 s, its d is the last
  -- window's: the fade's step, ROUTE_SHIFT_STEP)
  T.ok(worst < 0.3, string.format("its d on the window's frame: off at most %.2f m", worst))
  T.ok(worstEnv < 0.3, string.format("the meeting's envelope on the window's frame: off at most %.2f m", worstEnv))
end)

T.test("line jump: P.shift moves the samples along their normal and keeps dev", function()
  local path = P.build({{x = 0, y = 0, z = 0}, {x = 0, y = 100, z = 0}}, {hw = 3, smoothIter = 0, smoothZIter = 0})
  local sh = P.shift(path, function(s) return s < 50 and 1 or 0 end)
  -- heading north: the right normal is +x
  T.near(sh.pts[1].x, 1, 1e-9, "shifted right")
  T.near(sh.pts[1].dev, 1, 1e-9, "dev grows")
  T.near(sh.pts[#sh.pts].x, 0, 1e-9, "unshifted end")
  T.eq(sh.line, nil, "no line choice")
  T.eq(path.pts[1].x, 0, "the original is untouched")
end)

-- Learn's hold after a path jump (9a d) -------------------------------------------------

local DT = 1 / 60
local ASPHALT = L.contact({{mat = "ASPHALT", load = 4000}, {mat = "ASPHALT", load = 4000},
  {mat = "ASPHALT", load = 4000}, {mat = "ASPHALT", load = 4000}})

local function frame(u, ay, extra)
  local o = {u = u, r = ay / u, steer = 0.2, contact = ASPHALT, src = "own", beta = 0, gear = 3,
    demand = {lat = ay, brake = 0, accel = 0}, limit = {lat = ay, brake = 8, accel = 3}}
  for k, v in pairs(extra or {}) do o[k] = v end
  return o
end

local function feed(s, secs, f, out, t0)
  local nF = math.floor(secs / DT + 0.5)
  for i = 1, nF do
    local o = f((t0 or 0) + i * DT)
    for _, x in ipairs(L.step(s, o, DT)) do out[#out + 1] = x end
  end
  return (t0 or 0) + nF * DT
end

local function losses(out, dir)
  local n = 0
  for _, o in ipairs(out) do if o.kind == "loss" and o.dir == dir then n = n + 1 end end
  return n
end

-- A bend at 20 m/s, 5 m/s^2; a jump (jumpAt, nil = none) then a lateral
-- slide sign (countersteer) from slideAt for slideS. extra: more fields per frame.
local function slideRun(jumpAt, slideAt, slideS, extra)
  local s, out = L.new(), {}
  local t = feed(s, 0.5, function() return frame(20, 5, extra) end, out)
  feed(s, 3, function(tt)
    local ex = {}
    for k, v in pairs(extra or {}) do ex[k] = v end
    if jumpAt and tt >= jumpAt then ex.jumpAge = tt - jumpAt end
    if tt >= slideAt and tt < slideAt + slideS then ex.slide = 0.5 end
    return frame(20, 5, ex)
  end, out, t)
  for _, x in ipairs(L.finish(s)) do out[#out + 1] = x end
  return s, out
end

local function first(out, kind)
  for _, o in ipairs(out) do if o.kind == kind then return o end end
  return nil
end

local function slides(out)
  local list = {}
  for _, o in ipairs(out) do if o.kind == "slide" then list[#list + 1] = o end end
  return list
end

T.test("learn: no lateral loss within the hold after a path jump; the same slide without a jump is one (9a d)", function()
  -- the game AI keeps the loss signs (0.4.2 9c)
  local game = {src = "game_ai"}
  local _, out = slideRun(1.0, 1.2, 0.4, game)
  T.eq(losses(out, "lat"), 0, "a slide 0.2 s after the jump is the path's")
  _, out = slideRun(nil, 1.2, 0.4, game)
  T.eq(losses(out, "lat"), 1, "the same slide without a jump")
  -- a slide that goes on beyond the hold is told then
  _, out = slideRun(0.6, 0.8, 2.2, game)
  T.ok(losses(out, "lat") >= 1, "a slide still on after the hold is told")
end)

T.test("learn: the own AI's slide episode opened under the hold tells the grip nothing, even lost (0.4.2 9c)", function()
  -- a slide that slowed the car 17 % (plan 24 m/s at 20 m/s): cost without a jump
  local slow = {vPlan = 24, lim = "curve"}
  local _, out = slideRun(1.0, 1.2, 0.4, slow)
  T.eq(losses(out, "lat"), 0, "under the hold: no loss")
  local list = slides(out)
  T.eq(#list, 1, "one slide episode in the log")
  T.eq(list[1].held, true, "marked held")
  _, out = slideRun(nil, 1.2, 0.4, slow)
  T.eq(losses(out, "lat"), 1, "the same slide without a jump: one loss")
  T.eq(first(out, "loss").why, "slide_cost")
  -- a controlled slide without a jump: no loss at all
  _, out = slideRun(nil, 1.2, 0.4)
  T.eq(losses(out, "lat"), 0, "a controlled slide")
  T.eq(slides(out)[1].ctl, "ok")
  -- opened under the hold and lasting 2.2 s (over SLIDE_MAX_S): hidden to its end
  _, out = slideRun(0.6, 0.8, 2.2)
  T.eq(losses(out, "lat"), 0, "hidden, even lost")
  list = slides(out)
  T.eq(#list, 1)
  T.eq(list[1].ctl, "lost")
  T.eq(list[1].cause, "dur")
  T.eq(list[1].held, true)
  -- the same without a jump: lost
  _, out = slideRun(nil, 0.8, 2.2)
  T.eq(losses(out, "lat"), 1, "lost without the hold")
  T.eq(first(out, "loss").why, "slide_lost")
  T.eq(first(out, "loss").lost, true)
end)

T.test("learn: the hold counts as skip path_jump; braking is not held (9a d)", function()
  local s, out = L.new(), {}
  feed(s, 0.5, function() return frame(20, 5) end, out)
  feed(s, 1, function() return frame(20, 5, {jumpAge = 0.5}) end, out)
  local skip = L.takeSkip(s)
  T.ok(skip and skip.path_jump and skip.path_jump > 0.5, "skip path_jump counted")
  -- ABS braking under the hold is still a brake loss
  local s2, out2 = L.new(), {}
  local function brk(tt) return {u = 20 - 6 * tt, r = 0, steer = 0, contact = ASPHALT, src = "own", beta = 0, gear = 3,
    abs = tt > 0.5, jumpAge = 0.1, demand = {lat = 0, brake = 6, accel = 0}, limit = {lat = 5, brake = 6, accel = 3}} end
  feed(s2, 1.2, brk, out2)
  T.eq(losses(out2, "brake"), 1, "a brake loss under the hold")
end)

-- The width memory and holes (9a e) -------------------------------------------------------

local function line(n, step, hw, x0)
  local out = {}
  for i = 1, n do out[i] = {x = x0 or 0, y = (i - 1) * step, z = 0, hw = hw} end
  return out
end

T.test("window: fillHoles fills a short hole with the smaller neighbour, not a long one or across a junction (9a e)",
  function()
  local pts = line(10, 5, 4)
  pts[10].hw = 3.5
  for i = 4, 6 do pts[i].hw = nil end
  pts[5].hw, pts[5].hwGiven = 4, false -- cut's neighbour fill
  T.eq(WIN.fillHoles(pts), 3, "three filled")
  T.eq(pts[5].hw, 4, "the smaller of 4 and 4")
  T.eq(pts[5].hwGiven, nil, "given")
  T.eq(pts[5].hwFill, true, "marked filled")
  -- the smaller of two
  pts = line(5, 5, 4)
  pts[5].hw, pts[3].hw = 3, nil
  pts[4].hw = nil
  WIN.fillHoles(pts)
  T.eq(pts[3].hw, 3, "min(4, 3)")
  -- a hole longer than HOLE_MAX stays
  pts = line(20, 5, 4)
  for i = 3, 12 do pts[i].hw = nil end
  T.eq(WIN.fillHoles(pts), 0, "55 m: not filled")
  -- a junction in the hole or at its end
  pts = line(6, 5, 4)
  pts[3].hw, pts[4].hw = nil, nil
  pts[4].junction = true
  T.eq(WIN.fillHoles(pts), 0, "a junction point in the hole")
  pts = line(6, 5, 4)
  pts[3].hw = nil
  pts[4].junction = true
  T.eq(WIN.fillHoles(pts), 0, "a junction point at the hole's end")
  -- no given neighbour before (the window's start) or after
  pts = line(6, 5, 4)
  pts[1].hw, pts[2].hw = nil, nil
  pts[6].hw = nil
  T.eq(WIN.fillHoles(pts), 0, "open ends are not holes")
end)

T.test("window: the width memory fills a window without widths, never across a junction, never wider (9a e)",
  function()
  local mem = WIN.newMemory()
  local a = line(12, 30, 3.8)
  a[7].hw = 2.8
  a[9].junction = true
  WIN.remember(mem, a, 0, 0, 500)
  -- the second shape: points every 15 m, 0.5 m to the side, no widths
  local b = line(23, 15, nil, 0.5)
  for _, p in ipairs(b) do p.hwGiven = false end
  b[2].junction = true
  local nF = WIN.fillFrom(mem, b)
  T.ok(nF > 10, "filled: " .. nF)
  T.eq(b[1].hw, 3.8, "y 0: 3.8")
  T.eq(b[1].hwGiven, nil, "given")
  T.eq(b[2].hw, nil, "a junction point is not filled")
  T.eq(b[12].hw, 2.8, "y 165 lies on the segment 150-180 (min 3.8, 2.8)")
  T.eq(b[13].hw, 2.8, "y 180 = the 2.8 m node")
  -- the segments 210-240 and 240-270 touch the junction node at 240
  T.eq(b[16].hw, nil, "y 225: next to the junction, not filled")
  T.eq(b[18].hw, nil, "y 255: next to the junction, not filled")
  T.eq(b[20].hw, 3.8, "y 285 beyond it")
  -- a point 4 m to the side is not on the road remembered
  local c = {{x = 4, y = 30, z = 0}}
  T.eq(WIN.fillFrom(mem, c), 0, "4 m off: not filled")
  local d = {{x = 0, y = 30, z = 5}}
  T.eq(WIN.fillFrom(mem, d), 0, "5 m above: another road")
  -- filled points are not remembered
  local mem2 = WIN.newMemory()
  WIN.remember(mem2, b, 0, 0, 500)
  T.eq(#mem2.segs, 0, "nothing of a filled window is remembered")
  -- far segments are forgotten
  T.eq(WIN.remember(mem, {}, 0, 10000, 500), 0, "all far from the car")
end)
