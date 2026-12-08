-- fearless/farroute (docs/v0.3.4-topspeed-plan.md 3.9): BeamNG.Earth's full
-- GPS route continues the ~1 km local path, so the own driver's window
-- reaches its full length; the goal only at Earth's real destination; one
-- gpsRoute per routeVersion; the frame check; the join's tolerance,
-- direction and offset; every failure leaves the local route. The GE level:
-- the open end, the route_source log and the top speed on a trimmed path.
local T = require("testlib")
local E = require("env")
local F = require("fake_earth")
local W = require("fake_world")
local S = require("sim")
local FC = require("fake_car")
local H = require("ge_drive")

local env = E.newEnv({})
local FAR = env.require("fearless/farroute")
local WIN = env.require("fearless/window")

local abs, atan2, cos, sin, rad, max, ceil, deg = math.abs, math.atan2, math.cos, math.sin, math.rad, math.max,
  math.ceil, math.deg

local V_TOP = 111

-- World polyline {x, y} from (x, y) heading th (segments {len = m} or {r = m,
-- deg = angle, right = bool}, each with its point step, default 5 m).
local function poly(segs, x, y, th)
  x, y, th = x or 0, y or 0, th or math.pi / 2
  local out = {{x, y}}
  for _, seg in ipairs(segs) do
    local len = seg.len or seg.r * rad(seg.deg)
    local n = max(1, ceil(len / (seg.step or 5)))
    for _ = 1, n do
      local ds = len / n
      local turn = seg.r and (seg.right and -1 or 1) * ds / seg.r or 0
      local mid = th + turn / 2
      x, y, th = x + cos(mid) * ds, y + sin(mid) * ds, th + turn
      out[#out + 1] = {x, y}
    end
  end
  return out
end

-- The local route: points {x, y, z, hw} of a polyline (z = grade * s).
local function localRoute(xy, grade)
  local out, s = {}, 0
  for i, p in ipairs(xy) do
    if i > 1 then s = s + math.sqrt((p[1] - xy[i - 1][1]) ^ 2 + (p[2] - xy[i - 1][2]) ^ 2) end
    out[i] = {x = p[1], y = p[2], z = (grade or 0) * s, hw = 3.5}
  end
  return out
end

-- A straight local route north from (x, y), len m, 5 m points.
local function straight(x, y, len, grade) return localRoute(poly({{len = len}}, x, y), grade) end

-- fearless/main's window: extend, then cut; the local end is not the goal
-- unless localGoal (Earth's distToTarget > 30 m).
local function window(route, v, api, localGoal)
  local len = WIN.length(v)
  local ext, info = FAR.extend(route, len, api, {localGoal = localGoal})
  local open = not (info.source == "earth" and info.goal or info.source ~= "earth" and localGoal)
  return WIN.cut(ext, len, {open = open}), info, ext
end

local function earth(xy, opts)
  local e = F.new(opts)
  if xy then F.setRoute(e, xy) end
  return e
end

-- a. ---------------------------------------------------------------------------------

T.test("farroute: a 1 km local path + Earth's 6 km straight -> a full-length window at 111 m/s, no goal", function()
  FAR.reset()
  local e = earth(poly({{len = 6300, step = 500}}, 0, -300))
  local w, info = window(straight(0, 0, 1000), V_TOP, e.api)
  local want = WIN.length(V_TOP)
  T.eq(info.source, "earth", "source")
  T.eq(info.reason, nil, "no reason")
  T.near(w.length - WIN.BACK, want, want * 0.01, "window length")
  T.eq(w.goalDist, nil, "open end")
  T.near(info.far_m, want - 1000, 0.02 * want, "metres appended")
  T.near(info.join_d, 0, 1e-6, "joined on the line")
  T.eq(info.goal, false, "the destination is beyond the window")
  T.ok(#w.pts <= WIN.MAX_POINTS, "within the point cap")
  for _, p in ipairs(w.pts) do T.near(p.x, 0, 1e-6, "on the line") T.eq(p.hw, 3.5, "hw from the local end") end
end)

T.test("farroute: a curved Earth route (R 1.5 km) continues the local path on its arc", function()
  FAR.reset()
  local segs = {{len = 1500, step = 400}, {r = 1500, deg = 60, right = true, step = 40}, {len = 4000, step = 500}}
  local e = earth(poly(segs, 0, -300))
  -- the car at s = 300 (0, 0); the local path its next 1 km, dense
  local w, info = window(straight(0, 0, 1000), V_TOP, e.api)
  T.eq(info.source, "earth", "source")
  T.near(w.length - WIN.BACK, WIN.length(V_TOP), WIN.length(V_TOP) * 0.01, "window length")
  T.eq(w.goalDist, nil, "open end")
  -- the arc's centre (1500, 1200): the window's points past the straight lie on it
  local worst = 0
  for _, p in ipairs(w.pts) do
    if p.y > 1200 and p.x > 1 then worst = max(worst, abs(math.sqrt((p.x - 1500) ^ 2 + (p.y - 1200) ^ 2) - 1500)) end
  end
  T.ok(worst < 0.5, "on the arc: " .. worst)
  T.ok(w.pts[#w.pts].x > 300, "the window turns right: " .. w.pts[#w.pts].x)
end)

-- b. ---------------------------------------------------------------------------------

T.test("farroute: Earth's route ending 1.5 km ahead -> goalDist is the real destination's distance", function()
  FAR.reset()
  local e = earth(poly({{len = 1800, step = 300}}, 0, -300))
  local w, info = window(straight(0, 0, 1000), V_TOP, e.api)
  T.eq(info.source, "earth", "source")
  T.eq(info.goal, true, "the window holds the destination")
  T.ok(w.goalDist, "goalDist")
  T.near(w.goalDist - WIN.BACK, 1500, 2, "distance to the destination")
  T.near(w.pts[#w.pts].y, 1500, 1e-6, "the last point is the destination")
end)

-- c. (module level; the GE level below) --------------------------------------------------

T.test("farroute: no API -> the local route; open end when the local end is not the goal", function()
  FAR.reset()
  local r = straight(0, 0, 1000)
  local w, info, ext = window(r, V_TOP, nil, false)
  T.eq(info.source, "local", "source")
  T.eq(info.reason, "no_api", "reason")
  T.ok(ext == r, "the same route")
  T.eq(w.goalDist, nil, "open end")
  T.near(w.length, 1000 + WIN.BACK, 1e-6, "the local length")
  local w2 = window(r, V_TOP, nil, true)
  T.near(w2.goalDist, 1000 + WIN.BACK, 1e-6, "the local end as the goal (stock)")
  local w3 = WIN.cut(r, 2600)
  T.near(w3.goalDist, 1000 + WIN.BACK, 1e-6, "cut without opts as before")
end)

-- d. ---------------------------------------------------------------------------------

T.test("farroute: gpsRoute once per routeVersion; a new destination is followed; a mismatch is no_join", function()
  FAR.reset()
  local e = earth(poly({{len = 6300, step = 500}}, 0, -300))
  for i = 0, 19 do
    local w, info = window(straight(0, i * 25, 1000), V_TOP, e.api)
    T.eq(info.source, "earth", "window " .. i)
    T.ok(w.length > 2500, "long window " .. i)
  end
  T.eq(e.calls.gpsRoute, 1, "one gpsRoute in 20 windows")
  T.eq(e.calls.gps, 20, "gps every window")
  -- a new destination: east at the local end
  F.setRoute(e, poly({{len = 1300, step = 500}, {r = 50, deg = 90, right = true, step = 10}, {len = 4000, step = 500}},
    0, -300))
  local w, info = window(straight(0, 0, 1000), V_TOP, e.api)
  T.eq(e.calls.gpsRoute, 2, "fetched for the new version")
  T.eq(info.source, "earth", "source")
  T.eq(info.version, e.routeVersion, "version")
  T.ok(w.pts[#w.pts].x > 1000, "follows the new route east: " .. w.pts[#w.pts].x)
  -- a route somewhere else
  F.setRoute(e, poly({{len = 6000, step = 500}}, 500, -300))
  local r = straight(0, 0, 1000)
  local w2, info2, ext = window(r, V_TOP, e.api)
  T.eq(info2.source, "local", "local")
  T.eq(info2.reason, "no_join", "no_join")
  T.ok(ext == r, "the local route unchanged")
  T.near(w2.length, 1000 + WIN.BACK, 1e-6, "local length")
  -- the route cleared (planning a new one): no_route, asked again next time
  e.points = nil
  e.routeVersion = e.routeVersion + 1
  local _, info3 = window(r, V_TOP, e.api)
  T.eq(info3.reason, "no_route", "no route")
  local n = e.calls.gpsRoute
  window(r, V_TOP, e.api)
  T.eq(e.calls.gpsRoute, n + 1, "a missing route is asked again")
end)

-- e. ---------------------------------------------------------------------------------

T.test("farroute: a shifted frame is reconverted (rebases = 1); invalidate reconverts", function()
  FAR.reset()
  local e = earth(poly({{len = 6300, step = 500}}, 0, -300))
  local _, info = window(straight(0, 0, 1000), V_TOP, e.api)
  T.eq(info.rebases, 0, "no rebase yet")
  F.rebase(e, 1000, -500)
  local gx, gy = F.game(e, 0, 100)
  local w, info2 = window(straight(gx, gy, 1000), V_TOP, e.api)
  T.eq(info2.source, "earth", "source")
  T.eq(info2.rebases, 1, "one rebase")
  T.near(info2.join_d, 0, 1e-6, "joined on the line in the new frame")
  for _, p in ipairs(w.pts) do T.near(p.x, -1000, 1e-6, "new frame x") end
  T.near(w.pts[#w.pts].y, gy + WIN.length(V_TOP), 1, "full length")
  local c0 = e.calls.toGame
  window(straight(gx, gy, 1000), V_TOP, e.api)
  T.eq(e.calls.toGame - c0, 1, "same frame: only the check point")
  FAR.invalidate()
  c0 = e.calls.toGame
  local _, info3 = window(straight(gx, gy, 1000), V_TOP, e.api)
  T.eq(e.calls.toGame - c0, #e.points, "invalidate: every point converted again")
  T.eq(info3.rebases, 1, "not counted as a rebase")
  T.eq(info3.source, "earth", "source")
  FAR.reset()
  local _, info4 = window(straight(gx, gy, 1000), V_TOP, e.api)
  T.eq(info4.rebases, 0, "reset clears the count")
end)

-- f. ---------------------------------------------------------------------------------

local function heading(a, b) return deg(atan2(b.y - a.y, b.x - a.x)) end

T.test("farroute: a 3 m lateral offset is joined and translated without a kink; 40 m is no_join", function()
  FAR.reset()
  local e = earth(poly({{len = 6300, step = 500}}, 3, -300))
  local r = straight(0, 0, 1000)
  local w, info, ext = window(r, V_TOP, e.api)
  T.eq(info.source, "earth", "source")
  T.near(info.join_d, 3, 1e-6, "join distance")
  local E, p = ext[#r], ext[#r + 1]
  T.ok(abs(heading(E, p) - heading(ext[#r - 1], E)) < 2, "first appended segment's heading")
  for _, q in ipairs(w.pts) do T.near(q.x, 0, 1e-6, "translated onto the local line") end
  FAR.reset()
  local e2 = earth(poly({{len = 6300, step = 500}}, 40, -300))
  local _, info2 = window(r, V_TOP, e2.api)
  T.eq(info2.source, "local", "local")
  T.eq(info2.reason, "no_join", "40 m away")
end)

T.test("farroute: a hairpin's opposite leg nearer than the right one -> the right leg is joined", function()
  FAR.reset()
  -- north on x = 15 to y = 1200, a hairpin left, south on x = -5 (5 m from the local end)
  local xy = poly({{len = 1500, step = 300}, {r = 10, deg = 180, step = 2}, {len = 1500, step = 300}}, 15, -300)
  local e = earth(xy)
  local r = straight(0, 0, 1000)
  local _, info, ext = window(r, V_TOP, e.api)
  T.eq(info.source, "earth", "source")
  T.near(info.join_d, 15, 1e-6, "the north leg, 15 m away")
  local p = ext[#r + 1]
  T.ok(p.y > 1000 and abs(p.x) < 1e-6, string.format("continues north: %.1f, %.1f", p.x, p.y))
  -- the same with a straight local end approaching from the south on x = -5: the south leg is wrong
  FAR.reset()
  local back = localRoute(poly({{len = 300}}, -5, 1300, -math.pi / 2))
  local _, info2, ext2 = window(back, V_TOP, e.api)
  T.eq(info2.source, "earth", "source (southbound)")
  T.near(info2.join_d, 0, 0.1, "the south leg itself (the arc's chords: ~3 cm)")
  T.ok(ext2[#back + 1].y < 1000, "continues south")
end)

T.test("farroute: a join 6 km behind the last one is no_join; a new version, rebase or reset joins again", function()
  FAR.reset()
  -- an 8 km straight north from y = -300: the local end at y = 6470 joins at s = 6770
  local xy = poly({{len = 8000, step = 500}}, 0, -300)
  local e = earth(xy)
  local _, info = window(straight(0, 5470, 1000), V_TOP, e.api)
  T.eq(info.source, "earth", "the far join")
  -- Codex's case: a local end whose only near segment is at s = 800 (6 km back)
  local r = straight(0, -500, 1000)
  local _, info2, ext = window(r, V_TOP, e.api)
  T.eq(info2.source, "local", "the driven part is not appended again")
  T.eq(info2.reason, "no_join", "no_join")
  T.ok(ext == r, "the local route unchanged")
  -- still no_join on the same version (the progress is kept)
  local _, info3 = window(r, V_TOP, e.api)
  T.eq(info3.reason, "no_join", "no_join again")
  -- the same geometry under a new routeVersion: no progress, joined
  F.setRoute(e, xy)
  local _, info4 = window(r, V_TOP, e.api)
  T.eq(info4.source, "earth", "a new version joins anywhere")
  -- the progress again, then a rebase (FAR.invalidate) clears it
  window(straight(0, 5470, 1000), V_TOP, e.api)
  T.eq(select(2, window(r, V_TOP, e.api)).reason, "no_join", "progress on the new version")
  FAR.invalidate()
  T.eq(select(2, window(r, V_TOP, e.api)).source, "earth", "a rebase clears the progress")
  window(straight(0, 5470, 1000), V_TOP, e.api)
  FAR.reset()
  T.eq(select(2, window(r, V_TOP, e.api)).source, "earth", "a reset clears it")
end)

T.test("farroute: z continues the local end's grade, clamped to 8 %", function()
  FAR.reset()
  local e = earth(poly({{len = 6300, step = 500}}, 0, -300))
  local r = straight(0, 0, 1000, 0.03)
  local _, _, ext = window(r, V_TOP, e.api)
  local E = r[#r]
  for i = #r + 1, #ext do T.near(ext[i].z, E.z + 0.03 * (ext[i].y - E.y), 1e-6, "grade 3 %") end
  FAR.reset()
  local steep = straight(0, 0, 1000, 0.2)
  local _, _, ext2 = window(steep, V_TOP, e.api)
  local E2 = steep[#steep]
  T.near(ext2[#ext2].z, E2.z + 0.08 * (ext2[#ext2].y - E2.y), 1e-6, "clamped to 8 %")
end)

-- g. ---------------------------------------------------------------------------------

T.test("farroute: throwing calls, garbage, an old or partial API -> the local route with the reason", function()
  local route = poly({{len = 6300, step = 500}}, 0, -300)
  local r = straight(0, 0, 1000)
  local function check(e, reason, what)
    FAR.reset()
    local w, info, ext
    T.noThrow(function() w, info, ext = window(r, V_TOP, e and e.api or e) end, what)
    T.eq(info.source, "local", what .. ": local")
    T.eq(info.reason, reason, what .. ": reason")
    T.ok(ext == r, what .. ": the local route")
    T.near(w.length, 1000 + WIN.BACK, 1e-6, what .. ": local window")
    return info
  end
  for _, name in ipairs({"version", "has", "gps", "gpsRoute", "toGame"}) do
    local e = earth(route)
    e.fail[name] = true
    local info = check(e, "error", name .. " throws")
    T.ok(type(info.err) == "string" and #info.err <= FAR.ERR_LEN, name .. ": short error text")
  end
  -- toGame throwing only after the first window (the frame check)
  FAR.reset()
  local e = earth(route)
  local _, ok1 = window(r, V_TOP, e.api)
  T.eq(ok1.source, "earth", "first window joined")
  e.fail.toGame = true
  local _, bad = window(r, V_TOP, e.api)
  T.eq(bad.reason, "error", "frame check throwing")
  check(nil, "no_api", "no api")
  check(earth(route, {major = 2}), "old_api", "API 2.x")
  check(earth(route, {caps = {routeGeometry = true}}), "old_api", "no transform")
  check(earth(route, {noHas = true}), "old_api", "no has()")
  local noGps = earth(route)
  noGps.noGps = true
  check(noGps, "no_route", "gps() nil")
  check(earth(nil), "no_route", "no route")
  local junk = earth(nil)
  junk.points = {{0 / 0, 1}, "x", {1}, {math.huge, 2}}
  check(junk, "no_route", "garbage points")
  local some = earth(route)
  table.insert(some.points, 3, {0 / 0, 24})
  table.insert(some.points, 5, "x")
  FAR.reset()
  local _, info = window(r, V_TOP, some.api)
  T.eq(info.source, "earth", "bad points are dropped, the rest joined")
  local badGame = earth(route)
  badGame.api.toGame = function() return 0 / 0, 0, 0 end
  check(badGame, "no_route", "toGame non-finite")
  FAR.reset()
  T.noThrow(function() FAR.extend(nil, 2600, e.api) end, "no route table")
  T.noThrow(function() FAR.extend({{x = 0, y = 0, z = 0}}, 2600, earth(route).api) end, "one point")
end)

-- GE level: fearless_main with the fake Earth ---------------------------------------------

-- The path's distToTarget as BeamNG.Earth's addRest leaves it: the rest of
-- the trip added to every point.
local function addRest(game, rest)
  for _, p in ipairs(game.genv.core_groundMarkers.routePlanner.path) do p.distToTarget = p.distToTarget + rest end
end

local function startEvent(game)
  local ev = H.events(game, "ai_start_sent")
  return ev[#ev] and ev[#ev].rec
end

T.test("farroute GE: a 200 m local path whose end is not the goal -> goalDist nil; stock -> as before", function()
  local stock = H.newGame({segments = {{len = 200}}})
  H.main(stock).setObstacles(false, true)
  H.startOwn(stock)
  local s = startEvent(stock)
  T.ok(s and s.goal_dist and abs(s.goal_dist - 210) < 2, "stock goal_dist: " .. tostring(s and s.goal_dist))
  T.eq(s.route_source, "local", "stock source")
  local src = H.events(stock, "route_source")
  T.ok(#src >= 1 and src[1].rec.reason == "no_api", "route_source no_api")
  local game = H.newGame({segments = {{len = 200}}, setup = function(g) addRest(g, 5000) end})
  H.main(game).setObstacles(false, true)
  H.startOwn(game)
  local o = startEvent(game)
  T.eq(o.goal_dist, nil, "open end: no goal_dist")
  T.eq(o.route_source, "local", "source")
  for _, ev in ipairs(H.events(game, "path")) do T.eq(ev.rec.goal_dist, nil, "no window has a goal") end
end)

T.test("farroute GE: a local end that is the goal is kept although Earth's route passes it earlier", function()
  -- Codex's case: Earth's route passes the local end (0, 200) north on its
  -- first leg, loops 3 km and ends there; the nearest join is the first pass.
  local e = earth(poly({{len = 3300, step = 500}, {r = 100, deg = 180, right = true, step = 10},
    {len = 3100, step = 500}, {r = 99.75, deg = 180, right = true, step = 10}, {len = 300, step = 100}}, 0, -300))
  local game = H.newGame({segments = {{len = 200}}, setup = function(g)
    rawset(g.genv, "beamngEarth_api", e.api)
  end})
  H.main(game).setObstacles(false, true)
  H.startOwn(game)
  local s = startEvent(game)
  T.eq(s.route_source, "local", "the local route")
  T.ok(s.goal_dist and abs(s.goal_dist - 210) < 2, "goal_dist at the local end: " .. tostring(s.goal_dist))
  local src = H.events(game, "route_source")
  T.ok(#src >= 1 and src[1].rec.source == "local" and src[1].rec.reason == "goal", "route_source goal: "
    .. tostring(src[1] and src[1].rec.reason))
  T.eq(e.calls.gpsRoute, 1, "Earth's route fetched once")
  local p0 = #H.events(game, "path")
  T.ok(H.stepUntil(game, function(g) return #H.events(g, "path") > p0 + 2 end, 120), "windows keep coming")
  for _, ev in ipairs(H.events(game, "path")) do T.ok(ev.rec.goal_dist, "every window has the goal") end
end)

T.test("farroute: distToTarget 0 with Earth's destination 5 km on (the replan transient) -> Earth's full window", function()
  FAR.reset()
  local e = earth(poly({{len = 6300, step = 500}}, 0, -300))
  local w, info = window(straight(0, 0, 1000), V_TOP, e.api, true)
  T.eq(info.source, "earth", "source")
  T.eq(info.goal, false, "not the destination")
  T.eq(w.goalDist, nil, "no goal")
  T.near(w.length, WIN.length(V_TOP) + WIN.BACK, 1, "full length")
  -- the destination at the local end (within GOAL_NEAR) -> the goal, no join
  FAR.reset()
  local e2 = earth(poly({{len = 1330, step = 500}}, 0, -300))
  local w2, info2 = window(straight(0, 0, 1000), V_TOP, e2.api, true)
  T.eq(info2.source, "local", "source at the destination")
  T.eq(info2.reason, "goal", "reason goal")
  T.near(w2.goalDist, 1000 + WIN.BACK, 1e-6, "the local end as the goal")
  -- no Earth, or Earth failing: distToTarget 0 is the goal as before
  local w3 = window(straight(0, 0, 1000), V_TOP, nil, true)
  T.near(w3.goalDist, 1000 + WIN.BACK, 1e-6, "no API: the goal")
  e.fail.gps = true
  local w4, info4 = window(straight(0, 0, 1000), V_TOP, e.api, true)
  T.eq(info4.reason, "error", "error")
  T.near(w4.goalDist, 1000 + WIN.BACK, 1e-6, "error: the goal")
end)

T.test("farroute: distToTarget 0 with Earth's destination 25 m beside the local end on another road -> earth, the real goal", function()
  -- Earth's route passes the local end northbound, turns back and ends 25 m
  -- aside southbound: near, but 440 m on along the route (not the goal)
  FAR.reset()
  local e = earth(poly({{len = 1500, step = 500}, {r = 12.5, deg = 180, right = true, step = 2}, {len = 200, step = 50}}, 0, -300))
  local w, info = window(straight(0, 0, 1000), V_TOP, e.api, true)
  T.eq(info.source, "earth", "source")
  T.eq(info.goal, true, "the window reaches Earth's destination")
  T.near(w.goalDist, 1000 + 439.2 + WIN.BACK, 3, "the goal at Earth's destination, not the local end")
end)

T.test("farroute GE: distToTarget 0 at a 200 m local end, Earth's route 5 km on -> earth, no goal_dist", function()
  local e = earth(poly({{len = 5500, step = 500}}, 0, -300))
  local game = H.newGame({segments = {{len = 200}}, setup = function(g)
    rawset(g.genv, "beamngEarth_api", e.api)
  end})
  H.main(game).setObstacles(false, true)
  H.startOwn(game)
  local s = startEvent(game)
  T.eq(s.route_source, "earth", "Earth continues the transient end")
  T.eq(s.goal_dist, nil, "no false goal")
  local src = H.events(game, "route_source")
  T.ok(#src >= 1 and src[1].rec.source == "earth", "route_source earth")
end)

T.test("farroute GE: a throwing Earth API -> the local window is still sent, route_source error", function()
  local e = earth(poly({{len = 6300, step = 500}}, 0, -300))
  e.fail.gpsRoute = true
  local game = H.newGame({segments = {{len = 200}}, setup = function(g)
    addRest(g, 5000)
    rawset(g.genv, "beamngEarth_api", e.api)
  end})
  H.main(game).setObstacles(false, true)
  H.startOwn(game)
  local p0 = #H.events(game, "path")
  T.ok(H.stepUntil(game, function(g) return #H.events(g, "path") > p0 + 2 end, 120), "windows keep coming")
  local src = H.events(game, "route_source")
  T.ok(#src >= 1 and src[1].rec.source == "local" and src[1].rec.reason == "error", "route_source error")
  T.eq(startEvent(game).route_source, "local", "start source")
  T.ok(#H.events(game, "route_source") <= 2, "logged on a change only")
end)

-- h. The fast car on a 6 km straight whose local path reaches only ~1 km ahead
-- (BeamNG.Earth), with and without Earth's full route.
local TRIM_M = 1000
local REF_TOP = 114.6 -- m/s: FC.FAST's full-throttle top (test_fake_car.lua)

local function trimmedDrive(withApi)
  local full
  local e = earth(poly({{len = 6200, step = 500}}, 0, -200))
  local game = H.newGame({segments = {{len = 6000}}, car = FC.FAST, setup = function(g)
    if withApi then rawset(g.genv, "beamngEarth_api", e.api) end
  end})
  local gm = game.genv.core_groundMarkers
  full = gm.routePlanner.path
  local function step()
    gm.routePlanner.path = full
    W.trackGpsRoute(game)
    local trimmed, acc = {full[1]}, 0
    for i = 2, #full do
      acc = acc + (full[i].pos - full[i - 1].pos):length()
      trimmed[#trimmed + 1] = full[i]
      if acc >= TRIM_M then break end
    end
    gm.routePlanner.path = trimmed
    S.step(game)
  end
  step()
  H.main(game).setObstacles(false, true)
  H.main(game).toggle()
  local top, earthWin, farMax = 0, 0, 0
  for _ = 1, 60 * 200 do
    step()
    top = max(top, FC.speed(game.car))
    local st = H.geState(game)
    if st == "parked" or st == "manual" then break end
  end
  for _, ev in ipairs(H.events(game, "path")) do
    if ev.rec.route_source == "earth" then
      earthWin = earthWin + 1
      farMax = max(farMax, ev.rec.far_m or 0)
    end
  end
  return top, H.geState(game), earthWin, farMax, e, game
end

T.test("farroute GE: FC.FAST on a 1 km trimmed path reaches >= 95 % of its top only with Earth's route", function()
  local top, state, earthWin, farMax, e, game = trimmedDrive(true)
  local top0, state0, earthWin0 = trimmedDrive(false)
  print(string.format("farroute: trimmed 1 km path, top %.1f m/s with Earth's route (%d earth windows, up to %.0f m"
    .. " appended, %d gpsRoute), %.1f m/s without", top, earthWin, farMax, e.calls.gpsRoute, top0))
  T.eq(state, "parked", "parked at the destination; " .. H.trail(game))
  T.ok(top >= 0.95 * REF_TOP, "with Earth's route: " .. top)
  T.ok(earthWin > 10 and farMax > 1000, "earth windows: " .. earthWin .. ", " .. farMax)
  T.eq(e.calls.gpsRoute, 1, "one gpsRoute")
  T.eq(earthWin0, 0, "no earth windows without the API")
  T.ok(top0 < 0.95 * REF_TOP, "without: " .. top0)
  T.ok(state0 == "parked", "the local run parks too: " .. state0)
end)

-- repair (q110) ------------------------------------------------------------------------

local CAR = {x = 0, y = 0, ux = 0, uy = 1}

-- Is every point of out (from, to) on the polyline xy within tol m?
local function onLine(xy, p, tol)
  local best = math.huge
  for i = 1, #xy - 1 do
    local ax, ay, bx, by = xy[i][1], xy[i][2], xy[i + 1][1], xy[i + 1][2]
    local sx, sy = bx - ax, by - ay
    local t = max(0, math.min(1, ((p.x - ax) * sx + (p.y - ay) * sy) / (sx * sx + sy * sy)))
    best = math.min(best, math.sqrt((ax + sx * t - p.x) ^ 2 + (ay + sy * t - p.y) ^ 2))
  end
  return best <= tol, best
end

local function maxStep(out, i0, i1)
  local m = 0
  for i = i0 + 1, i1 do m = max(m, math.sqrt((out[i].x - out[i - 1].x) ^ 2 + (out[i].y - out[i - 1].y) ^ 2)) end
  return m
end

T.test("repair: a 534 m straight leg beside a curving polyline is replaced by Earth's line and rejoined", function()
  FAR.reset()
  local pl = poly({{len = 100, step = 5}, {r = 600, deg = 52, right = true, step = 5}}, 0, -100)
  local e = earth(pl)
  local far = pl[#pl]
  local route = {{x = 0, y = 0, z = 10, hw = 3}, {x = far[1], y = far[2], z = 20, hw = 3}}
  local out, info = FAR.repair(route, e.api, CAR)
  T.eq(info.fixed, true, "fixed: " .. tostring(info.reason))
  T.eq(info.why, "leg", "why")
  T.near(info.at, 0, 1e-6, "at: the bad leg starts at the car")
  T.eq(info.rejoin, 2, "rejoined at the local end")
  T.ok(out ~= route and #out == info.n + 2, "a new list: " .. #out .. " vs " .. info.n)
  T.eq(info.loc[1], 1, "the start point is the local point 1")
  T.ok(out[1] == route[1] and out[#out] == route[2], "the local tables are kept")
  T.eq(info.loc[#out], 2, "the end point is the local point 2")
  T.eq(info.first, 2, "first")
  T.eq(info.last, #out - 1, "last")
  T.ok(info.n > 45, "Earth points: " .. info.n)
  T.ok(maxStep(out, 1, #out) <= 10.01, "<= 10 m apart: " .. maxStep(out, 1, #out))
  for i = info.first, info.last do
    T.ok(onLine(pl, out[i], 0.05), "on Earth's line")
    T.eq(info.loc[i], nil, "no original point")
    T.ok(info.s[i] and info.s[i] > 100 and info.s[i] < 700, "place s")
    T.ok(out[i].z > 10 and out[i].z < 20, "z between the ends")
    T.eq(out[i].hw, nil, "no hw")
  end
  T.ok(info.s[info.last] > info.s[info.first], "s grows")
  T.eq(info.version, e.routeVersion, "version")
end)

T.test("repair: a straight 1800 m motorway leg, a good local path, no route -> the same table", function()
  FAR.reset()
  local e = earth(poly({{len = 6000, step = 500}}, 0, -300))
  local route = {{x = 0, y = 0, z = 0}, {x = 0, y = 1800, z = 0}}
  local out, info = FAR.repair(route, e.api, CAR)
  T.ok(out == route, "the same table")
  T.eq(info.fixed, false, "not fixed")
  T.eq(info.n, 0, "n")
  T.eq(info.reason, "no_bad", "reason")
  T.near(info.carS, 300, 1e-6, "the car's place")
  local dense = straight(0, 0, 600)
  local out2, info2 = FAR.repair(dense, e.api, CAR)
  T.ok(out2 == dense and info2.reason == "no_bad", "a dense local path along the line")
  local e2 = earth(nil)
  local out3, info3 = FAR.repair(route, e2.api, CAR)
  T.ok(out3 == route and info3.reason == "no_route", "no route: " .. tostring(info3.reason))
end)

T.test("repair: the first point 140 m away on another road -> Earth's line from the car, no rejoin", function()
  FAR.reset()
  local pl = poly({{len = 1500, step = 5}}, 0, -50)
  local e = earth(pl)
  local route = {{x = 130, y = 60, z = 0, hw = 2}, {x = 130, y = 400, z = 0, hw = 2}}
  local out, info = FAR.repair(route, e.api, CAR, {len = 300})
  T.eq(info.fixed, true, "fixed: " .. tostring(info.reason))
  T.eq(info.why, "aside", "why: all of it is on another road")
  T.near(info.at, 0, 1e-6, "at")
  T.eq(info.rejoin, nil, "no rejoin")
  T.eq(info.dropped, 2, "both local points replaced")
  T.eq(info.first, 1, "the run starts the list")
  T.near(out[1].x, 0, 1e-6, "the first point is the car's place on the line")
  T.near(out[1].y, 0, 1e-6, "y")
  T.near(info.s[1], 50, 1e-6, "s")
  T.near(out[#out].y, 300, 1e-6, "Earth's line runs 300 m")
  T.ok(maxStep(out, 1, #out) <= 10.01, "<= 10 m apart")
  for i = 1, #out do T.eq(info.loc[i], nil, "no local point kept") end
  T.eq(info.n, #out, "n")
end)

T.test("repair: the car 30 m off the polyline, no api, an old api -> untouched", function()
  FAR.reset()
  local pl = poly({{len = 1500, step = 5}}, 0, -50)
  local e = earth(pl)
  local route = {{x = 130, y = 60, z = 0}, {x = 130, y = 400, z = 0}}
  local out, info = FAR.repair(route, e.api, {x = 30, y = 0, ux = 0, uy = 1})
  T.ok(out == route and info.reason == "off_route" and info.fixed == false and info.n == 0, "off route: " .. tostring(info.reason))
  local out2, info2 = FAR.repair(route, nil, CAR)
  T.ok(out2 == route and info2.reason == "no_api", "no api")
  local old = earth(pl, {major = 2})
  local out3, info3 = FAR.repair(route, old.api, CAR)
  T.ok(out3 == route and info3.reason == "old_api", "old api")
  local out4, info4 = FAR.repair(route, e.api, {x = 0, y = 0, ux = 1, uy = 0})
  T.ok(out4 == route and info4.reason == "off_route", "the car across the line (direction): " .. tostring(info4.reason))
  e.fail.toGame = true
  FAR.reset()
  local out5, info5 = FAR.repair(route, e.api, CAR)
  T.ok(out5 == route and info5.reason == "error" and info5.err, "an error leaves the route")
end)

-- a route that passes the same place twice, in the same direction
local function loopLine()
  local pl = {}
  local function run(x0, y0, x1, y1)
    local n = math.ceil(math.sqrt((x1 - x0) ^ 2 + (y1 - y0) ^ 2) / 5)
    for i = (#pl == 0) and 0 or 1, n do pl[#pl + 1] = {x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n} end
  end
  run(0, -100, 0, 500)
  run(0, 500, 400, 500)
  run(400, 500, 400, -300)
  run(400, -300, 4, -300)
  run(4, -300, 4, 500)
  return pl
end

T.test("repair: a route passing near itself keeps its own progress; M.extend's joinS is not disturbed", function()
  FAR.reset()
  local pl = loopLine()
  local e = earth(pl)
  local _, i1 = FAR.repair({{x = 0, y = 0, z = 0}, {x = 0, y = 30, z = 0}}, e.api, {x = 0, y = 100, ux = 0, uy = 1})
  T.near(i1.carS, 200, 1, "first pass")
  local _, i2 = FAR.repair({{x = 400, y = 100, z = 0}}, e.api, {x = 400, y = 100, ux = 0, uy = -1})
  T.near(i2.carS, 600 + 400 + 400, 1, "the far side of the loop")
  local bad = {{x = 4, y = 100, z = 0}, {x = 90, y = 140, z = 0}}
  local out, info = FAR.repair(bad, e.api, {x = 4, y = 100, ux = 0, uy = 1})
  T.ok(info.carS > 2500, "the second pass, not the driven first: " .. tostring(info.carS))
  T.eq(info.fixed, true, "fixed: " .. tostring(info.reason))
  -- extend after repair: the same result as extend alone (joinS untouched)
  FAR.reset()
  local e2 = earth(pl)
  local r = {{x = 0, y = 400, z = 0}, {x = 0, y = 460, z = 0}}
  local alone, ia = FAR.extend(r, 600, e2.api)
  FAR.reset()
  FAR.repair({{x = 4, y = 100, z = 0}}, e2.api, {x = 4, y = 100, ux = 0, uy = 1})
  local after, ib = FAR.extend(r, 600, e2.api)
  T.eq(#after, #alone, "extend unchanged by a repair before it")
  T.near(ib.join_d, ia.join_d, 1e-9, "join_d")
end)

T.test("repair: a rebase (new frame) repairs the same way; the frame counter moves", function()
  FAR.reset()
  local pl = poly({{len = 100, step = 5}, {r = 600, deg = 52, right = true, step = 5}}, 0, -100)
  local e = earth(pl)
  local far = pl[#pl]
  local route = {{x = 0, y = 0, z = 0}, {x = far[1], y = far[2], z = 0}}
  local _, a = FAR.repair(route, e.api, CAR)
  F.rebase(e, 500, -200)
  local gx, gy = F.game(e, 0, 0)
  local route2 = {{x = gx, y = gy, z = 0}, {x = far[1] + gx, y = far[2] + gy, z = 0}}
  local out, b = FAR.repair(route2, e.api, {x = gx, y = gy, ux = 0, uy = 1})
  T.eq(b.fixed, true, "fixed after the rebase: " .. tostring(b.reason))
  T.eq(b.n, a.n, "the same number of points")
  T.ok(b.frame > a.frame, "frame moved: " .. a.frame .. " -> " .. b.frame)
  T.near(out[b.first].x, F.game(e, pl[2][1], pl[2][2]), 0.5, "in the new frame")
end)

T.test("repair: a hop to a parallel road 10 m aside is bad from its first point (short legs); 3 m aside is not", function()
  FAR.reset()
  local pl = poly({{len = 1500, step = 5}}, 0, -50)
  local e = earth(pl)
  local route = {}
  for i = 0, 20 do route[#route + 1] = {x = 10, y = i * 15, z = 0, hw = 2} end
  local out, info = FAR.repair(route, e.api, CAR, {len = 250})
  T.eq(info.fixed, true, "fixed: " .. tostring(info.reason))
  T.eq(info.why, "aside", "why")
  T.near(info.at, 0, 1e-6, "at")
  T.eq(info.rejoin, nil, "the parallel road never comes back")
  T.near(out[1].x, 0, 1e-6, "Earth's line from the car")
  T.near(out[#out].y, 250, 1e-6, "for the given length")
  T.ok(maxStep(out, 1, #out) <= 10.01, "<= 10 m apart")
  -- 3 m aside: the same road
  local near = {}
  for i = 0, 20 do near[#near + 1] = {x = 3, y = i * 15, z = 0} end
  local out2, info2 = FAR.repair(near, e.api, CAR)
  T.ok(out2 == near and info2.reason == "no_bad", "3 m aside is left: " .. tostring(info2.reason))
  -- a path starting at the car and drifting aside later: not the aside rule
  local drift = {{x = 0, y = 0, z = 0}}
  for i = 1, 10 do drift[#drift + 1] = {x = i * 1.5, y = i * 15, z = 0} end
  local out3, info3 = FAR.repair(drift, e.api, CAR)
  T.ok(out3 == drift, "a path from the car's own place is not another road: " .. tostring(info3.reason))
  -- no Earth route: the module does nothing (the GE holds the last route instead)
  local out4, info4 = FAR.repair(route, nil, CAR)
  T.ok(out4 == route and info4.reason == "no_api", "no api")
end)

T.test("repair: a hop aside for 150 m that comes back to the line is rejoined", function()
  FAR.reset()
  local pl = poly({{len = 1500, step = 5}}, 0, -50)
  local e = earth(pl)
  local route = {}
  for i = 0, 10 do route[#route + 1] = {x = 10, y = i * 15, z = 0, hw = 2} end
  for i = 11, 20 do route[#route + 1] = {x = 0, y = i * 15, z = 0, hw = 3} end
  local out, info = FAR.repair(route, e.api, CAR)
  T.eq(info.fixed, true, "fixed: " .. tostring(info.reason))
  T.eq(info.why, "aside", "why")
  T.eq(info.rejoin, 12, "the first point within 6 m: " .. tostring(info.rejoin))
  T.eq(info.dropped, 11, "the aside points replaced")
  T.ok(out[#out] == route[#route], "the local tail is kept")
  T.eq(info.loc[#out], #route, "its index")
  T.eq(info.loc[info.last + 1], 12, "the tail starts at the rejoin point")
  for i = info.first, info.last do T.ok(onLine(pl, out[i], 0.05), "on the line") end
  T.ok(maxStep(out, 1, info.last + 1) <= 10.01, "<= 10 m apart: " .. maxStep(out, 1, info.last + 1))
end)

T.test("repair: a bad leg in the middle: the local points before it are kept, the stretch rejoined, the tail kept", function()
  FAR.reset()
  local pl = poly({{len = 100, step = 5}, {r = 600, deg = 52, right = true, step = 5}, {len = 300, step = 5}}, 0, -100)
  local e = earth(pl)
  local route = {{x = 0, y = 0, z = 0, hw = 3}, {x = 0, y = 15, z = 0, hw = 3}, {x = 0, y = 30, z = 0, hw = 3}}
  local a, b = pl[#pl - 60], pl[#pl - 30]
  route[#route + 1] = {x = pl[#pl - 62][1], y = pl[#pl - 62][2], z = 0, hw = 3} -- on the line far on: the leg 30 -> here is bad
  route[#route + 1] = {x = a[1], y = a[2], z = 0, hw = 3}
  route[#route + 1] = {x = b[1], y = b[2], z = 0, hw = 3}
  local out, info = FAR.repair(route, e.api, CAR)
  T.eq(info.fixed, true, "fixed: " .. tostring(info.reason))
  T.eq(info.why, "leg", "why")
  T.near(info.at, 30, 1e-6, "30 m from the car to the leg's start")
  T.eq(info.loc[1], 1, "kept")
  T.eq(info.loc[3], 3, "kept up to the leg's start")
  T.eq(info.first, 4, "the run follows it")
  T.ok(info.rejoin == 4, "rejoined at the local point 4: " .. tostring(info.rejoin))
  T.eq(info.loc[#out], 6, "the tail is kept")
end)

T.test("repair: the first local point on the line but 150 m ahead across a bend -> first_leg, rejoined at once", function()
  FAR.reset()
  local pl = poly({{len = 100, step = 5}, {r = 150, deg = 60, right = true, step = 5}}, 0, -100)
  local e = earth(pl)
  local far = pl[#pl]
  local route = {{x = far[1], y = far[2], z = 5, hw = 3}, {x = far[1] + 20, y = far[2] - 35, z = 5, hw = 3}}
  local out, info = FAR.repair(route, e.api, CAR)
  T.eq(info.fixed, true, "fixed: " .. tostring(info.reason))
  T.eq(info.why, "first_leg", "why")
  T.eq(info.rejoin, 1, "rejoined at point 1")
  T.eq(info.dropped, 0, "no local point replaced")
  T.eq(info.first, 1, "the run leads")
  T.ok(out[#out] == route[2] and info.loc[#out] == 2 and info.loc[info.last + 1] == 1, "the local points follow")
  T.ok(info.n > 14, "points: " .. info.n)
end)

T.test("repair: cost: a 6000-point polyline, a good local path, the car on and off the line", function()
  FAR.reset()
  local pl = poly({{len = 24000, step = 4}}, 0, -300)
  local e = earth(pl)
  local route = straight(0, 0, 1000)
  local routes = {}
  for k = 1, 200 do routes[k] = straight(0, k * 10, 1000) end
  local t0 = os.clock()
  local out
  for k = 1, 200 do out = FAR.repair(routes[k], e.api, {x = 0, y = k * 10, ux = 0, uy = 1}) end
  local dOn = (os.clock() - t0) / 200 * 1000
  t0 = os.clock()
  for _ = 1, 20 do FAR.repair(route, e.api, {x = 60, y = 0, ux = 0, uy = 1}) end
  local dOff = (os.clock() - t0) / 20 * 1000
  print(string.format("farroute repair: %.3f ms a call on the line, %.3f ms with the car off it (6000 points)", dOn, dOff))
  T.ok(out == routes[200], "untouched")
  T.ok(dOn < 2, "on the line: " .. dOn .. " ms")
  T.ok(dOff < 5, "off the line, the full scan: " .. dOff .. " ms")
end)

T.test("repair: the log's four hops on the I-90 (20261207_143727, ge_t 1264-1312) -> repaired from the car, whichever side "
  .. "of the lane Earth's line lies", function()
  -- the windows' first points from the car: {ahead, right} m
  local hops = {
    {{-0.1, 6.9}, {20.8, 9.3}, {55, 13.1}, {89.1, 16.9}, {123.2, 20.7}, {157.3, 24.6}, {191.4, 28.4}},
    {{-0.8, -23.4}, {13.3, -24.9}, {28.2, -26.5}, {43.1, -28.1}, {58, -29.7}, {72.9, -31.3}, {87.8, -32.9}, {102.8, -34.5}},
    {{-12.1, -0.3}, {-11.9, -29}, {-10.8, -62.6}, {-9.6, -96.2}, {-7, -129.4}, {18.7, -126.7}, {35.4, -124.3}},
    {{2.6, -14.7}, {8, -14}, {22.9, -12.2}, {37.8, -10.4}, {52.7, -8.5}, {67.6, -6.7}, {82.5, -4.9}, {97.4, -3.1}, {112.3, -1.2}},
  }
  for h, pts in ipairs(hops) do
    for _, off in ipairs({-3, 0, 3}) do
      FAR.reset()
      local e = earth(poly({{len = 1500, step = 50}}, off, -50))
      local route = {}
      for i, q in ipairs(pts) do route[i] = {x = q[2], y = q[1], z = 0, hw = 2.4} end
      local out, info = FAR.repair(route, e.api, CAR, {len = 300, headDrop = 10})
      T.ok(info.fixed, string.format("hop %d, line %d m right: %s", h, off, tostring(info.reason)))
      T.ok(info.first == 1 and abs(out[1].x - off) < 0.01 and abs(out[5].x - off) < 0.01, "Earth's line from the car")
    end
  end
end)

T.test("repair: headDrop: the planner's first point, the car projected onto the bad leg, goes too; the points lie on a "
  .. "fixed grid", function()
  FAR.reset()
  local pl = poly({{len = 100, step = 5}, {r = 600, deg = 52, right = true, step = 5}}, 0, -100)
  local e = earth(pl)
  local far = pl[#pl]
  local function at(y, opts)
    local t = y / 600
    return FAR.repair({{x = far[1] * t, y = far[2] * t, z = 0}, {x = far[1], y = far[2], z = 0}}, e.api,
      {x = 0.1, y = y, ux = 0, uy = 1}, opts)
  end
  local out, a = at(7, {headDrop = 10})
  T.eq(a.first, 1, "the run starts at the car")
  T.near(out[1].x, 0, 0.1, "on Earth's line")
  T.eq(a.rejoin, 2, "rejoined")
  T.eq(a.dropped, 1, "the first point dropped")
  local _, b = at(7)
  T.eq(b.first, 2, "kept without the option")
  local out3, c = at(12, {headDrop = 10})
  T.near(a.s[3], c.s[2], 1e-9, "the same place in the next window")
  T.ok(abs(out[3].x - out3[2].x) < 1e-9 and abs(out[3].y - out3[2].y) < 1e-9, "the same point")
  T.near(a.s[3] % FAR.FILL_STEP, 0, 1e-9, "on the grid")
  local x, y = FAR.at(a.s[3])
  T.ok(abs(x - out[3].x) < 1e-9 and abs(y - out[3].y) < 1e-9 and FAR.at(1e6) == nil, "FAR.at")
end)

T.test("repair: a good straight leg whose end the route passes again after a loop -> the first pass, untouched", function()
  FAR.reset()
  local e = earth({{3, -100}, {3, 350}, {100, 350}, {100, 250}, {0, 250}, {0, 600}})
  local route = {{x = 0, y = 0, z = 0}, {x = 0, y = 300, z = 0}}
  local out, info = FAR.repair(route, e.api, CAR)
  T.ok(out == route and info.reason == "no_bad", "the later pass is nearer, the first is meant: " .. tostring(info.why))
end)

T.test("repair: the rejoin: not the other carriageway 7 m aside, not a road leaving the line; the road's own known "
  .. "offset is taken", function()
  local pl = poly({{len = 100, step = 5}, {r = 600, deg = 52, right = true, step = 5}, {len = 600, step = 5}}, 0, -100)
  local ux, uy = math.sin(rad(52)), cos(rad(52))
  local b = pl[#pl - 100]
  -- the car and three nodes x0 m beside the line, the bad leg, then nodes every 15 m `off` m left of it, `grow` m more at each
  local function run(x0, off, grow)
    FAR.reset()
    local route = {}
    for i = 0, 2 do route[#route + 1] = {x = x0, y = 15 * i, z = 0} end
    for i = 0, 12 do
      local o = off + grow * i
      route[#route + 1] = {x = b[1] + ux * 15 * i - uy * o, y = b[2] + uy * 15 * i + ux * o, z = 0}
    end
    local _, info = FAR.repair(route, earth(pl).api, {x = x0, y = 0, ux = 0, uy = 1})
    T.eq(info.why, "leg", "the leg is bad: " .. tostring(info.reason))
    return info.rejoin
  end
  T.eq(run(0, 2, 0), 4, "2 m beside the line: rejoined at once")
  T.eq(run(0, 7, 0), nil, "7 m beside it, the car's road on the line: the other carriageway")
  T.eq(run(-7, 7, 0), 4, "the local road lay 7 m left before the bad leg too: its own offset")
  T.eq(run(-7, -7, 0), nil, "the other side")
  T.eq(run(0, 0.5, 3), nil, "a road leaving the line")
end)

T.test("repair: a sharp corner of the polyline is a point of the run, the same in every window", function()
  for _, c in ipairs({150, 151, 155, 159}) do
    FAR.reset()
    local e = earth({{0, -100}, {0, c - 100}, {400, c - 100}})
    local seen = {}
    for w = 0, 1 do
      local y = 7 * w
      local out, info = FAR.repair({{x = 12, y = y, z = 0}, {x = 12, y = y + 300, z = 0}}, e.api,
        {x = 0, y = y, ux = 0, uy = 1}, {len = 200})
      T.ok(info.fixed, "fixed")
      for i = info.first, info.last do
        if abs(info.s[i] - c) < 1e-6 then seen[w] = out[i] elseif i > 1 then T.ok(abs(info.s[i] - c) >= 3, "nothing close") end
      end
      T.ok(seen[w] and abs(seen[w].x) < 1e-6 and abs(seen[w].y - c + 100) < 1e-6, "the corner at s " .. c)
      T.ok(maxStep(out, 1, #out) <= 13.01, "spacing")
    end
  end
end)
