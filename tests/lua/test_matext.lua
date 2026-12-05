-- fearless/matext: the material extent beyond the given width (L3a-2):
-- the run of the route point's own groundmodel on terrain, its wire runs.
local T = require("testlib")
local E = require("env")

local env = E.newEnv({})
local MX = env.require("fearless/matext")
local LN = env.require("fearless/line")

local abs = math.abs

-- a straight north along x = 0 (right normal +x), hw 2.5, 5 points
local function road(hw, given)
  local pts = {}
  for i = 0, 4 do pts[#pts + 1] = {x = 0, y = i * 10, z = 0, hw = hw, hwGiven = given} end
  return pts
end
local function terrain() return true end

T.test("matext: the run of the road's groundmodel out to EXT_MAX, both sides", function()
  T.eq(MX.EXT_MAX, LN.EXT_MAX, "matext's EXT_MAX is line's")
  local pts = road(2.5)
  local n = MX.windowExtents(pts, function() return "asphalt" end, terrain)
  T.eq(n, 5, "every point has an extent")
  T.eq(pts[3].mxL, 2.5 + MX.EXT_MAX, "left to hw + EXT_MAX")
  T.eq(pts[3].mxR, 2.5 + MX.EXT_MAX, "right to hw + EXT_MAX")
end)

T.test("matext: the run breaks at another groundmodel (the last point of the unbroken run)", function()
  local pts = road(2.5)
  -- right: asphalt to 4.0, grass, asphalt again at 5.0 (not joined); left: grass from 2.6
  MX.windowExtents(pts, function(x)
    if x >= 0 then return (x <= 4.0 or x >= 5.0) and "asphalt" or "grass" end
    return -x <= 2.5 and "asphalt" or "grass"
  end, terrain)
  T.eq(pts[2].mxR, 4.0, "right to 4.0")
  T.eq(pts[2].mxL, 2.5, "left: hw's own point only")
  -- hw's own point another groundmodel: none
  local q = road(2.5)
  MX.windowExtents(q, function(x) return abs(x) < 2.0 and "asphalt" or "grass" end, terrain)
  T.eq(q[2].mxR, nil, "no run at hw: none")
end)

T.test("matext: a mesh above the terrain ends the run; a centre on a mesh or without terrain has none", function()
  local pts = road(2.5)
  MX.windowExtents(pts, function() return "asphalt" end, function(x) return x < 3.6 end)
  T.eq(pts[2].mxR, 3.5, "the run ends before the mesh")
  T.eq(pts[2].mxL, 2.5 + MX.EXT_MAX, "the other side's run")
  local m = road(2.5)
  MX.windowExtents(m, function() return "asphalt" end, function() return false end)
  T.eq(m[2].mxL, nil, "a centre on a mesh: none")
  local nt = road(2.5)
  T.eq(MX.windowExtents(nt, function() return nil end, terrain), 0, "no terrain: none")
  T.eq(nt[2].mxR, nil, "no terrain: none")
  local fill = road(2.5, false)
  T.eq(MX.windowExtents(fill, function() return "asphalt" end, terrain), 0, "a filled-in width: none")
end)

T.test("matext: the wire's runs round-trip (steps beyond hw, -1 none); nil without any", function()
  local pts = road(2.5)
  MX.windowExtents(pts, function(x, y) return (y <= 30 or abs(x) <= 3.0) and "asphalt" or "grass" end, terrain)
  local runs = MX.pack(pts)
  T.eq(#runs, 6, "two runs")
  T.eq(runs[1], 3, "3 points of the first")
  T.eq(runs[2], MX.N, "left steps")
  T.eq(runs[5], 1, "1 step after")
  local back = road(2.5)
  MX.unpack(back, load("return " .. MX.literal(pts))())
  for i, p in ipairs(pts) do
    T.eq(back[i].mxL, p.mxL, "mxL " .. i)
    T.eq(back[i].mxR, p.mxR, "mxR " .. i)
  end
  T.eq(MX.literal(road(2.5)), "nil", "no extents: nil")
  local old = road(2.5)
  T.eq(MX.unpack(old, nil), nil, "an older GE: nil")
  T.eq(old[1].mxL, nil, "an older GE: none")
end)

T.test("matext: a grass strip between two points 10 m apart ends both points' extent across it", function()
  T.eq(MX.HW_MAX, LN.HW_MAX, "matext's HW_MAX is line's")
  local pts = road(2.5)
  MX.windowExtents(pts, function(x, y) return (abs(x) <= 2.5 or y < 12 or y > 14) and "asphalt" or "grass" end,
    terrain)
  T.eq(pts[1].mxR, 2.5 + MX.EXT_MAX, "point 1 (its segment clear)")
  T.eq(pts[2].mxR, 2.5, "point 2: the strip after it")
  T.eq(pts[3].mxL, 2.5, "point 3: the strip before it")
  T.eq(pts[4].mxR, 2.5 + MX.EXT_MAX, "point 4 (its segments clear)")
end)

T.test("matext: the bisector at a bend's point is measured too", function()
  local hw = 2.5
  local pts = {{x = 0, y = -10, z = 0, hw = hw}, {x = 0, y = 0, z = 0, hw = hw}, {x = 0, y = 10, z = 0, hw = hw},
    {x = 10, y = 10, z = 0, hw = hw}, {x = 20, y = 10, z = 0, hw = hw}}
  -- grass only in the corner's outer diagonal (north-west of (0, 10))
  MX.windowExtents(pts, function(x, y) return (x < -2.6 and y > 12.6) and "grass" or "asphalt" end, terrain)
  T.eq(pts[3].mxL, 3.5, "the bisector's run ends before the diagonal's grass")
  T.eq(pts[3].mxR, hw + MX.EXT_MAX, "the inner side clear")
  T.eq(pts[2].mxL, hw + MX.EXT_MAX, "the point before: its segments clear")
  T.eq(pts[4].mxL, hw + MX.EXT_MAX, "the point after: its segments clear")
end)

T.test("matext: a bridge centre, the side lookups' start height, an unknown groundmodel", function()
  local starts = {}
  local on = MX.onTerrainWith(function() return 0 end, function(_, _, zs)
    starts[#starts + 1] = zs
    return 0
  end)
  local deck = road(2.5)
  for _, p in ipairs(deck) do p.z = 5 end
  local n, st = MX.windowExtents(deck, function() return "asphalt" end, on)
  T.eq(n, 0, "a route 5 m above the terrain (a deck): none")
  T.eq(st.mesh, 5, "the centres counted off the terrain")
  T.eq(st.on, 0, "no centre on the terrain")
  local low = road(2.5)
  for _, p in ipairs(low) do p.z = 0.8 end
  starts = {}
  MX.windowExtents(low, function() return "asphalt" end, on)
  T.eq(low[2].mxR, 2.5 + MX.EXT_MAX, "0.8 m above the terrain: on it")
  T.eq(starts[1], 0.8 + MX.START_DZ, "the surface searched from the route's height + START_DZ")
  -- an overpass 2 m above the terrain over the side: above the search start of a route on the terrain
  local over = MX.onTerrainWith(function() return 0 end, function(x, _, zs) return (x > 3.2 and zs > 2) and 2 or 0 end)
  local hi = road(2.5)
  for _, p in ipairs(hi) do p.z = 0.9 end
  MX.windowExtents(hi, function() return "asphalt" end, over)
  T.eq(hi[2].mxR, 3.0, "the run ends under the surface found above the terrain")
  -- an unknown groundmodel (false) breaks the run; at the centre: none
  local u = road(2.5)
  MX.windowExtents(u, function(x)
    if abs(x) > 3.2 then return false end
    return "asphalt"
  end, terrain)
  T.eq(u[2].mxR, 3.0, "unknown beyond 3.2: the run ends")
  local c = road(2.5)
  T.eq(MX.windowExtents(c, function() return false end, terrain), 0, "an unknown centre: none")
  -- hw at HW_MAX or a width not given: none
  local wide = road(MX.HW_MAX)
  T.eq(MX.windowExtents(wide, function() return "asphalt" end, terrain), 0, "hw at HW_MAX: none")
end)

T.test("matext: the steps are measured from the wire's rounded hw (the decoded extent never exceeds it)", function()
  local pts = road(2.46)
  MX.windowExtents(pts, function(x) return abs(x) <= 3.48 and "asphalt" or "grass" end, terrain)
  T.eq(pts[2].mxR, 3.0, "from 2.5 (the wire's hw): 3.0, 3.5 is grass")
  local back = road(MX.wireHw(2.46))
  MX.unpack(back, load("return " .. MX.literal(pts))())
  T.ok(back[2].mxR <= 3.48, "decoded within the measured")
  T.eq(back[2].mxR, 3.0, "decoded")
end)

T.test("matext: unpack rejects bad runs whole (nil, no point gets an extent)", function()
  local bad = {
    {{5, 1, 1, 1, 0, 0}, "a total over the point count"},
    {{4, 1, 1}, "a total under the point count"},
    {{5, 1.5, 1}, "a step not an integer"},
    {{5, MX.N + 1, 1}, "a step over N"},
    {{5, -2, 1}, "a step under -1"},
    {{0, 1, 1, 5, 1, 1}, "an empty run"},
    {{5, 1}, "not runs of three"},
    {{}, "no runs"},
    {{5, "1", 1}, "a string"},
  }
  for _, b in ipairs(bad) do
    local pts = road(2.5)
    T.eq(MX.unpack(pts, b[1]), nil, b[2])
    for i, p in ipairs(pts) do T.eq(p.mxL, nil, b[2] .. " " .. i) end
  end
  local ok = road(2.5)
  T.eq(MX.unpack(ok, {2, 1, -1, 3, -1, 0}), ok, "good runs")
  T.eq(ok[2].mxL, 3.0, "good: left")
  T.eq(ok[2].mxR, nil, "good: right none")
  T.eq(ok[5].mxR, 2.5, "good: right at hw")
end)

T.test("matext: a lookup failing mid-window leaves no point with an extent", function()
  local pts = road(2.5)
  local calls = 0
  local n, st, err = MX.safeExtents(pts, function()
    calls = calls + 1
    if calls > 40 then error("lookup") end
    return "asphalt"
  end, terrain)
  T.eq(n, 0, "none")
  T.ok(err ~= nil and st.err ~= nil, "the error")
  for i, p in ipairs(pts) do T.eq(p.mxL or p.mxR, nil, "no partial mx " .. i) end
  T.eq(MX.literal(pts), "nil", "the window's mats: nil")
  local good = road(2.5)
  local m, st2 = MX.safeExtents(good, function() return "asphalt" end, terrain)
  T.eq(m, 5, "no failure: all")
  T.eq(st2.given, 5, "stats: given")
  T.eq(st2.on, 5, "stats: centres on the terrain")
  T.eq(st2.sides, 10, "stats: sides beyond hw")
  T.eq(st2.beyond, MX.EXT_MAX, "stats: the most beyond hw")
  T.eq(st2.gms[1], "asphalt", "stats: the groundmodel")
end)

-- GE's glue (fearless/main materialExtents, fitCall, logMats) over a fake
-- terrain: asphalt (index 0) within |x| <= 3.5, grass (1) beyond, flat at 0
local function geMain(o)
  o = o or {}
  local events = {}
  local mats = {[0] = {getGroundmodelName = function() return "ASPHALT" end},
    [1] = {getGroundmodelName = function() return "GRASS" end}}
  local tb = {
    getMaterialIdxWs = function(_, p) return math.abs(p.x) <= 3.5 and 0 or 1 end,
    getMaterial = function(_, idx) return mats[idx] end,
    getMaterialName = function() return "" end,
  }
  local genv = E.newEnv({
    vec3 = function(x, y, z) return {x = x, y = y, z = z} end,
    scenetree = {findClassObjects = function() return {"tb"} end, findObject = function() return tb end},
    core_terrain = {getTerrainHeight = function() return 0 end},
    be = {getSurfaceHeightBelow = function(_, p)
      if o.fail and p.y > 15 then error("surface") end
      return 0
    end},
    fearless_log = {event = function(name, rec) events[#events + 1] = {name = name, rec = rec} end},
  })
  E.loadExtension(genv, E.GE_DIR, "fearless_main")
  return rawget(genv, "fearless_main"), events
end

T.test("matext: GE's lookups (groundmodel, bridge centre), a failure mid-window, the size fit and the log", function()
  local G = geMain()
  local pts = road(2.5)
  local n, st = G.materialExtents(pts)
  T.eq(n, 5, "every point")
  T.eq(pts[2].mxR, 3.5, "the asphalt's run")
  T.eq(st.gms[1], "ASPHALT", "the groundmodel")
  T.ok(st.ms >= 0, "ms")
  local deck = road(2.5)
  for _, p in ipairs(deck) do p.z = 5 end
  T.eq(G.materialExtents(deck), 0, "a deck 5 m above the terrain: none")
  local F = geMain({fail = true})
  local part = road(2.5)
  local _, fst = F.materialExtents(part)
  T.ok(fst.err ~= nil, "the failure in the stats")
  for i, p in ipairs(part) do T.eq(p.mxL or p.mxR, nil, "no partial mx " .. i) end
  T.eq(F.MX.literal(part), "nil", "the window's mats: nil")
  -- the size fit: mats go first when the command is over WIN.CMD_BYTES
  local WIN = env.require("fearless/window")
  local w = {pts = road(2.5)}
  local pad = WIN.CMD_BYTES - 200
  local function call(j, m) return string.rep("x", pad) .. j .. m end
  local full, cut, dropped = G.fitCall(w, "{5,1,1}", call)
  T.eq(dropped, false, "under the limit: kept")
  T.ok(full:sub(-7) == "{5,1,1}", "the mats in the command")
  local big = "{" .. string.rep("5,1,1,", 60) .. "5,1,1}"
  full, cut, dropped = G.fitCall(w, big, call)
  T.eq(dropped, true, "over the limit: dropped")
  T.eq(full:sub(-3), "nil", "mats nil in the command")
  T.eq(cut, 0, "no junction cut")
  local L, events = geMain()
  local _, s2 = L.materialExtents(road(2.5))
  L.logMats(s2, 7, true)
  T.eq(#events, 1, "one mats event")
  T.eq(events[1].name, "mats", "the event")
  T.eq(events[1].rec.seq, 7, "seq")
  T.eq(events[1].rec.given, 5, "given")
  T.eq(events[1].rec.on, 5, "centres on the terrain")
  T.eq(events[1].rec.sides, 10, "sides")
  T.eq(events[1].rec.beyond, 1.0, "beyond hw")
  T.eq(events[1].rec.gms, "ASPHALT", "gms")
  T.eq(events[1].rec.dropped, true, "dropped")
end)

-- a long straight north along x = 0, points every 5 m from y0
local function longRoad(n, y0)
  local pts = {}
  for i = 0, n - 1 do pts[#pts + 1] = {x = 0, y = y0 + i * 5, z = 0, hw = 2.5} end
  return pts
end
local function asphalt() return "asphalt" end

T.test("matext: the cache across windows (identical: 0 lookups; shifted 50 m: only the new segments)", function()
  local cache = MX.newCache()
  local w1 = longRoad(40, 0)
  local _, s1 = MX.windowExtents(w1, asphalt, terrain, {cache = cache})
  T.ok(s1.lookups > 0, "the first window measures")
  T.eq(s1.cached, 0, "nothing cached yet")
  local w2 = longRoad(40, 0)
  local _, s2 = MX.windowExtents(w2, asphalt, terrain, {cache = cache})
  T.eq(s2.lookups, 0, "an identical window: no lookups")
  for i, p in ipairs(w2) do
    T.eq(p.mxL, w1[i].mxL, "the same mxL " .. i)
    T.eq(p.mxR, w1[i].mxR, "the same mxR " .. i)
  end
  local w3 = longRoad(40, 50)
  local _, s3 = MX.windowExtents(w3, asphalt, terrain, {cache = cache})
  -- 10 new points: 10 new segments (3 sections) and 10 new bisectors (the old last point's included)
  local fresh = MX.windowExtents(longRoad(11, 195), asphalt, terrain)
  T.ok(s3.lookups > 0 and s3.lookups <= 10 * 3 * 15 + 11 * 15, "only the new segments cost: " .. s3.lookups)
  T.ok(s3.lookups < s1.lookups / 3, "a fraction of the first window's")
  T.eq(w3[40].mxR, 2.5 + MX.EXT_MAX, "the new end measured")
  T.ok(fresh > 0, "fresh")
end)

T.test("matext: points beyond RANGE and past the budget get none", function()
  local pts = longRoad(100, 0) -- 495 m
  local n = MX.windowExtents(pts, asphalt, terrain, {range = 300, budget = math.huge})
  T.eq(pts[61].mxR, 2.5 + MX.EXT_MAX, "300 m along: measured")
  T.eq(pts[62].mxR, nil, "beyond RANGE: none")
  T.eq(n, 61, "the points within")
  T.eq(MX.RANGE, 300, "RANGE")
  local b = longRoad(40, 0)
  local cnt, st = MX.windowExtents(b, asphalt, terrain, {budget = 200})
  T.ok(st.cut > 0, "a cut")
  T.eq(cnt + st.cut, 40, "the points measured and cut")
  T.ok(st.lookups < 200 + 4 * 15, "within the budget and one segment")
  T.eq(b[1].mxR, 2.5 + MX.EXT_MAX, "the first point measured")
  T.eq(b[40].mxR, nil, "past the cut: none")
  -- the next window continues from the cache
  local cache = MX.newCache()
  MX.windowExtents(longRoad(40, 0), asphalt, terrain, {cache = cache, budget = 200})
  local c2 = longRoad(40, 0)
  local _, st2 = MX.windowExtents(c2, asphalt, terrain, {cache = cache, budget = 200})
  T.ok(st2.cached > 0, "the cut window's segments served from the cache")
  local k = 0
  for _, p in ipairs(c2) do if p.mxR then k = k + 1 end end
  T.ok(k > cnt, "the next window gets further: " .. k)
end)

T.test("matext: GE's cache serves the next window and is cleared at a map's load and a run's start", function()
  local G, events = geMain()
  G.materialExtents(road(2.5))
  local _, st = G.materialExtents(road(2.5))
  T.eq(st.lookups, 0, "the second window from the cache")
  T.ok(st.cached > 0, "cached")
  G.logMats(st, 2, false)
  T.eq(events[#events].rec.cached, st.cached, "cached in the event")
  T.ok(G.matCache ~= nil, "a cache")
  G.onClientStartMission()
  T.eq(G.matCache, nil, "cleared at a map's load")
end)

T.test("matext: GE's cache is cleared at a run's start", function()
  local W, S = require("fake_world"), require("sim")
  local game = W.gameLikeGE()
  E.loadExtension(game.genv, E.GE_DIR, "fearless_main")
  local G = rawget(game.genv, "fearless_main")
  G.setDriver("game", true)
  S.steps(game, 3)
  local old = G.MX.newCache()
  G.matCache = old
  G.toggle()
  S.steps(game, 3)
  T.ok(G.matCache ~= old, "a new run: the old cache gone")
end)

T.test("matext: the size fit drops the mats when that keeps more junction data (marks without legs)", function()
  local G = geMain()
  local w = {pts = road(2.5)}
  for i, p in ipairs(w.pts) do p.junction, p.jlegs = true, {p.x, p.y, 1, 0, 3, 0, 1, 3 + i} end
  local m = "{5,1,1}"
  -- room for the junctions: 8 bytes with the mats (not even the marks
  -- {1,2,3,4,5}, 11 bytes), 12 without (the marks, no legs)
  local pad = string.rep("x", G.junctionRoom(function(j) return j .. m end) - 8)
  local function call(j, mm) return pad .. j .. mm end
  local full, cut, dropped = G.fitCall(w, m, call)
  T.eq(dropped, true, "the mats dropped for the junction marks")
  T.eq(full, pad .. "{1,2,3,4,5}nil", "the marks listed, mats nil")
  T.eq(cut, 5, "every junction without its legs")
end)

T.test("matext: unpack clears earlier extents when the mats are missing or rejected", function()
  local pts = road(2.5)
  for _, p in ipairs(pts) do p.mxL, p.mxR = 4, 4 end
  T.eq(MX.unpack(pts, nil), nil, "no mats")
  for i, p in ipairs(pts) do T.eq(p.mxL or p.mxR, nil, "cleared (missing) " .. i) end
  for _, p in ipairs(pts) do p.mxL, p.mxR = 4, 4 end
  T.eq(MX.unpack(pts, {4, 1, 1}), nil, "a bad total")
  for i, p in ipairs(pts) do T.eq(p.mxL or p.mxR, nil, "cleared (rejected) " .. i) end
end)

T.test("matext: the cache does not serve a segment of the same 1 cm cells facing another way", function()
  -- asphalt within |x| <= 5 and |y| <= 4 only: a north segment measures
  -- sideways (x) to 5, an east one in the same cells sideways (y) to 4
  local function mat(x, y) return (math.abs(x) <= 5.001 and math.abs(y) <= 4.001) and "asphalt" or "grass" end
  local cache = MX.newCache()
  local a = {{x = 0, y = 0, z = 0, hw = 2.5}, {x = 0, y = 0.004, z = 0, hw = 2.5}}
  MX.windowExtents(a, mat, terrain, {cache = cache})
  local b = {{x = 0, y = 0, z = 0, hw = 2.5}, {x = 0.004, y = 0, z = 0, hw = 2.5}}
  local fresh = {{x = 0, y = 0, z = 0, hw = 2.5}, {x = 0.004, y = 0, z = 0, hw = 2.5}}
  MX.windowExtents(b, mat, terrain, {cache = cache})
  MX.windowExtents(fresh, mat, terrain)
  T.eq(b[1].mxL, fresh[1].mxL, "as measured fresh (left)")
  T.eq(b[1].mxR, fresh[1].mxR, "as measured fresh (right)")
end)

T.test("matext: GE's cache is cleared at an Earth rebase", function()
  local G = geMain()
  G.materialExtents(road(2.5))
  T.ok(G.matCache ~= nil, "a cache")
  G.onBeamNGEarthRebased()
  T.eq(G.matCache, nil, "cleared at a rebase")
end)
