-- (q136) fearless/matext's shoulder extent: a flat grass / gravel / dirt shoulder beside the road (sxL, sxR, beside the
-- material's own extent mxL, mxR), its wire runs (packShoulder / unpackShoulder, GE's smats) and GE's glue.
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
local function grass(x) return abs(x) <= 2.5 and "asphalt" or "GRASS" end

T.test("matext shoulder: grass beside asphalt keeps mx at hw and gives sx hw + EXT_MAX (q136)", function()
  T.eq(MX.EXT_MAX, LN.EXT_MAX, "EXT_MAX unchanged")
  local pts = road(2.5)
  local _, st = MX.windowExtents(pts, grass, terrain)
  T.eq(pts[3].mxL, 2.5, "mx: the paved part")
  T.eq(pts[3].mxR, 2.5, "mx: the paved part, right")
  T.eq(pts[3].sxL, 2.5 + MX.EXT_MAX, "sx left")
  T.eq(pts[3].sxR, 2.5 + MX.EXT_MAX, "sx right")
  T.eq(st.shoulder, 5, "every point has a shoulder")
  for _, gm in ipairs({"GRASS2", "DIRT", "DIRT_DUSTY", "GRAVEL"}) do
    local q = road(2.5)
    MX.windowExtents(q, function(x) return abs(x) <= 2.5 and "asphalt" or gm end, terrain)
    T.eq(q[3].sxR, 2.5 + MX.EXT_MAX, gm .. " is a shoulder")
    T.eq(q[3].mxR, 2.5, gm .. ": mx unchanged")
  end
  -- plain asphalt: sx = mx
  local a = road(2.5)
  local _, st2 = MX.windowExtents(a, function() return "asphalt" end, terrain)
  T.eq(a[3].sxR, a[3].mxR, "sx = mx on plain asphalt")
  T.eq(a[3].sxL, a[3].mxL, "sx = mx on plain asphalt, left")
  T.eq(st2.shoulder, 0, "no point with a shoulder")
end)

T.test("matext shoulder: mud, sand, rock, ice, snow, unknown and lower-case ground are no shoulder (q136)", function()
  for _, gm in ipairs({"MUD", "SAND", "ROCK", "ICE", "SNOW", "grass", "unknown_thing"}) do
    local pts = road(2.5)
    MX.windowExtents(pts, function(x) return abs(x) <= 2.5 and "asphalt" or gm end, terrain)
    T.eq(pts[3].sxR, 2.5, gm .. ": sx = hw")
    T.eq(pts[3].mxR, 2.5, gm .. ": mx = hw")
  end
  -- an unknown groundmodel (false) beside the road
  local u = road(2.5)
  MX.windowExtents(u, function(x) return abs(x) <= 2.5 and "asphalt" or false end, terrain)
  T.eq(u[3].sxR, 2.5, "unknown: no shoulder")
  -- the shoulder run breaks at mud and at a mesh above the terrain
  local pts = road(2.5)
  MX.windowExtents(pts, function(x)
    if abs(x) <= 2.5 then return "asphalt" end
    return abs(x) <= 4.0 and "GRASS" or "MUD"
  end, terrain)
  T.eq(pts[3].sxR, 4.0, "sx stops where the mud starts")
  local m = road(2.5)
  MX.windowExtents(m, grass, function(x) return abs(x) < 4.1 end)
  T.eq(m[3].sxR, 4.0, "a mesh ends the shoulder")
  T.eq(m[3].mxR, 2.5, "mx stays")
end)

T.test("matext shoulder: the lookups are the same loop, at most the per-side cap (q136)", function()
  local calls = 0
  local pts = road(2.5)
  MX.windowExtents(pts, function(x) calls = calls + 1 return grass(x) end, terrain)
  -- per cross-section: the centre and at most N + 1 lookups per side; 4 segments of 10 m (4 sections each at
  -- SECTION 2.5) and the 3 bisectors
  local sections = 4 * 5 + 3
  T.ok(calls <= sections * (1 + 2 * (MX.N + 1)), "bounded by the per-side cap: " .. calls)
  T.eq(pts[3].sxR, 2.5 + MX.EXT_MAX, "the shoulder reached the cap")
end)

T.test("matext shoulder: packShoulder / unpackShoulder round-trip, nil without a shoulder, bad runs rejected (q136)", function()
  local pts = road(2.5)
  MX.windowExtents(pts, function(x, y)
    if abs(x) <= 2.5 then return "asphalt" end
    return y <= 20 and "GRASS" or "MUD"
  end, terrain)
  T.ok(MX.packShoulder(pts) ~= nil, "a shoulder on the first points")
  local back = road(2.5)
  T.eq(MX.unpackShoulder(back, load("return " .. MX.literalShoulder(pts))()), back, "round trip")
  for i, p in ipairs(pts) do
    T.eq(back[i].sxL, p.sxL, "sxL " .. i)
    T.eq(back[i].sxR, p.sxR, "sxR " .. i)
  end
  T.eq(MX.literalShoulder(road(2.5)), "nil", "no extents: nil")
  local plain = road(2.5)
  MX.windowExtents(plain, function() return "asphalt" end, terrain)
  T.eq(MX.packShoulder(plain), nil, "sx = mx everywhere: nothing to send")
  T.eq(MX.literalShoulder(plain), "nil", "and no literal")
  local bad = {
    {{5, 1, 1, 1, 0, 0}, "a total over the point count"},
    {{4, 1, 1}, "a total under the point count"},
    {{5, 1.5, 1}, "a step not an integer"},
    {{5, MX.N + 1, 1}, "a step over N"},
    {{5, -2, 1}, "a step under -1"},
    {{5, MX.WAY, 1}, "a way flag (not carried here)"},
    {{0, 1, 1, 5, 1, 1}, "an empty run"},
    {{5, 1}, "not runs of three"},
    {{}, "no runs"},
    {{5, "1", 1}, "a string"},
  }
  for _, b in ipairs(bad) do
    local q = road(2.5)
    q[1].sxL = 9
    T.eq(MX.unpackShoulder(q, b[1]), nil, b[2])
    for i, p in ipairs(q) do T.eq(p.sxL or p.sxR, nil, b[2] .. " " .. i) end
  end
  local old = road(2.5)
  old[1].sxL = 9
  T.eq(MX.unpackShoulder(old, nil), nil, "an older GE: nil")
  T.eq(old[1].sxL, nil, "an older GE: none")
  local ok = road(2.5)
  T.eq(MX.unpackShoulder(ok, {2, 1, -1, 3, -1, 6}), ok, "good runs")
  T.eq(ok[2].sxL, 3.0, "good: left")
  T.eq(ok[2].sxR, nil, "good: right none")
  T.eq(ok[5].sxR, 2.5 + MX.N * MX.STEP, "good: right to the cap")
  -- a filled-in width gets none
  local fill = road(2.5, false)
  MX.unpackShoulder(fill, {5, 1, 1})
  T.eq(fill[2].sxR, nil, "a width not given: none")
end)

T.test("matext shoulder: a one-way carriageway's room is its own, no shoulder beyond it (q136)", function()
  local pts = {}
  for i = 0, 10 do pts[#pts + 1] = {x = 0, y = i * 10, z = 0, hw = 2.5, lf = 1, lb = 0} end
  local n = MX.windowExtents(pts, grass, terrain, {closest = function() return 100 end, rhd = true, roads = {seg = {}, n = 0}})
  T.ok(n > 0, "measured")
  for i, p in ipairs(pts) do
    T.eq(p.sxL, nil, "no sxL " .. i)
    T.eq(p.sxR, nil, "no sxR " .. i)
  end
end)

-- GE's glue over a fake terrain: asphalt within |x| <= 3.5, grass beyond (as test_matext's geMain)
local function geMain()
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
    be = {getSurfaceHeightBelow = function() return 0 end},
    fearless_log = {event = function(name, rec) events[#events + 1] = {name = name, rec = rec} end},
  })
  E.loadExtension(genv, E.GE_DIR, "fearless_main")
  return rawget(genv, "fearless_main"), events
end

T.test("matext shoulder: GE's smats ride beside the mats or alone, absent without a shoulder (q136)", function()
  local G, events = geMain()
  local w = {pts = road(2.5)}
  local mats, st = G.matsLiteral(w)
  T.ok(mats ~= "nil", "mats")
  T.ok(w.smatsL ~= nil and w.smatsL ~= "nil", "smats: grass beside the asphalt")
  T.eq(st.shoulder, 5, "stats: points with a shoulder")
  local runs = load("return " .. w.smatsL)()
  local back = road(2.5)
  T.eq(MX.unpackShoulder(back, runs), back, "the car reads it")
  T.eq(back[2].sxR, 2.5 + MX.EXT_MAX, "sx at hw + 3.0")
  -- the command's parts
  T.eq(G.smatsArg(mats, w.smatsL, ", "), ", " .. w.smatsL, "positional")
  T.eq(G.smatsArg(mats, w.smatsL, ", smats = "), ", smats = " .. w.smatsL, "keyed")
  T.eq(G.smatsArg(mats, "nil", ", "), "", "no shoulder: nothing")
  T.eq(G.smatsArg(mats, nil, ", "), "", "no shoulder (nil): nothing")
  -- (the smats go on their own: a positional call holds the mats' place, a keyed one needs none)
  T.eq(G.smatsArg("nil", w.smatsL, ", ", true), ", nil, " .. w.smatsL, "no mats, positional: nil in the mats' place")
  T.eq(G.smatsArg(nil, w.smatsL, ", ", true), ", nil, " .. w.smatsL, "no mats (nil), positional")
  T.eq(G.smatsArg("nil", w.smatsL, ", smats = "), ", smats = " .. w.smatsL, "no mats, keyed")
  T.eq(G.smatsArg(mats, w.smatsL, ", ", true), ", " .. w.smatsL, "mats present, positional: no placeholder")
  -- the size fit: the shoulder goes first, then the mats
  local WIN = env.require("fearless/window")
  local pad = WIN.CMD_BYTES - 200
  local function call(j, m, sm) return string.rep("x", pad) .. j .. G.matsArg(m, ",") .. G.smatsArg(m, sm, ",", true) end
  local full, _, dropped, sdropped = G.fitCall(w, "{5,1,1}", call, "{5,1,1}")
  T.eq(dropped, false, "under the limit: mats kept")
  T.eq(sdropped, false, "under the limit: smats kept")
  T.ok(full:sub(-7) == "{5,1,1}", "the smats in the command")
  -- mats alone fit, with the smats the command is over: only the smats are dropped
  local mid = "{" .. string.rep("5,1,1,", 10) .. "5,1,1}"
  local smid = "{" .. string.rep("5,1,1,", 20) .. "5,1,1}"
  full, _, dropped, sdropped = G.fitCall(w, mid, call, smid)
  T.eq(dropped, false, "the mats alone fit: kept")
  T.eq(sdropped, true, "the smats are dropped first")
  T.ok(full:find(mid, 1, true) ~= nil, "the mats are in the command")
  T.ok(not full:find(smid, 1, true), "the smats are not")
  -- the mats are too big alone: both go
  local big = "{" .. string.rep("5,1,1,", 60) .. "5,1,1}"
  full, _, dropped, sdropped = G.fitCall(w, big, call, smid)
  T.eq(dropped, true, "over the limit: mats dropped")
  T.eq(sdropped, true, "and the smats")
  T.ok(not full:find(big, 1, true) and not full:find(smid, 1, true), "neither in the command")
  -- smats alone (no mats): sent, or dropped when over the size
  full, _, dropped, sdropped = G.fitCall(w, "nil", call, "{5,1,1}")
  T.eq(dropped, false, "no mats to drop")
  T.eq(sdropped, false, "smats alone fit")
  T.eq(full:sub(-#(",nil,{5,1,1}")), ",nil,{5,1,1}", "nil in the mats' place, then the smats")
  full, _, _, sdropped = G.fitCall(w, "nil", call, big)
  T.eq(sdropped, true, "smats alone over the limit: dropped")
  -- the log
  local _, s2 = G.materialExtents(road(2.5))
  G.logMats(s2, 3, nil)
  T.eq(events[#events].name, "mats", "the event")
  T.eq(events[#events].rec.sx, 5, "points with sx > mx")
end)

T.test("matext shoulder: smats go out when mx is none on the whole window (hw reaches the grass on both sides) (q136)", function()
  -- the given hw (3.5) already reaches the grass: the own run is the hw alone, the shoulder goes on
  local G = geMain()
  local pts = {}
  for i = 0, 4 do pts[#pts + 1] = {x = 0, y = i * 10, z = 0, hw = 5.0, hwGiven = true} end
  local w = {pts = pts}
  local mats = G.matsLiteral(w)
  T.ok(w.smatsL ~= nil and w.smatsL ~= "nil", "smats: grass beside the asphalt")
  T.ok(MX.packShoulder(pts) ~= nil, "packShoulder: a shoulder where mx has none or at hw")
  local back = {}
  for i = 0, 4 do back[#back + 1] = {x = 0, y = i * 10, z = 0, hw = 5.0, hwGiven = true} end
  T.eq(MX.unpackShoulder(back, load("return " .. w.smatsL)()), back, "the car reads it without mats")
  T.ok(back[3].sxR ~= nil and back[3].sxR > 5.0, "sx beyond hw on the wire")
  T.ok(G.smatsArg(mats, w.smatsL, ", ", true) ~= "", "the command carries the smats")
end)

-- a long straight north along x = 0, a point every 10 m
local function longRoad(n)
  local pts = {}
  for i = 0, n do pts[#pts + 1] = {x = 0, y = i * 10, z = 0, hw = 2.5, hwGiven = true} end
  return pts
end

T.test("matext shoulder: the shoulder's lookups have their own budget, mx is as without (q136)", function()
  local function mud(x) return abs(x) <= 2.5 and "asphalt" or "MUD" end
  local a, b = longRoad(60), longRoad(60)
  local na, sta = MX.windowExtents(a, grass, terrain, {range = 600})
  local nb, stb = MX.windowExtents(b, mud, terrain, {range = 600})
  T.eq(na, nb, "the same points get an mx with and without grass")
  T.eq(sta.lookups, stb.lookups, "the mx lookups are the same")
  T.eq(sta.cut, stb.cut, "the same cut")
  T.eq(sta.given, stb.given, "the same points counted")
  for i = 1, #a do
    T.eq(a[i].mxL, b[i].mxL, "mxL " .. i)
    T.eq(a[i].mxR, b[i].mxR, "mxR " .. i)
  end
  T.ok(sta.slookups > 0, "the shoulder's lookups are counted apart")
  -- a tight own budget cuts mx as before, the shoulder's budget is not shared
  local c, d = longRoad(60), longRoad(60)
  local nc, stc = MX.windowExtents(c, grass, terrain, {range = 600, budget = 200})
  local nd, std = MX.windowExtents(d, mud, terrain, {range = 600, budget = 200})
  T.eq(nc, nd, "the same mx points under a tight budget")
  T.eq(stc.lookups, std.lookups, "the same lookups under a tight budget")
  -- the shoulder budget spent: only the shoulder stops, mx stays; the cut part is measured by the next window
  local cache = MX.newCache()
  local e = longRoad(60)
  local ne, ste = MX.windowExtents(e, grass, terrain, {range = 600, budgetShoulder = 150, cache = cache})
  T.eq(ne, na, "mx unchanged by a spent shoulder budget")
  T.eq(ste.lookups, sta.lookups, "mx lookups unchanged")
  T.ok(ste.slookups <= 150, "the shoulder stops at its own budget")
  T.eq(e[1].sxR, 2.5 + MX.EXT_MAX, "the first points have their shoulder")
  T.ok(e[#e].sxR < 2.5 + MX.EXT_MAX, "the last points have no full shoulder yet")
  local f = longRoad(60)
  for _ = 1, 80 do
    MX.windowExtents(f, grass, terrain, {range = 600, budgetShoulder = 150, cache = cache})
  end
  T.eq(f[#f].sxR, 2.5 + MX.EXT_MAX, "the next windows complete it (the cut sections go on with their shoulder)")
  T.eq(f[#f].mxR, a[#a].mxR, "mx the same")
end)

T.test("matext shoulder: a section the shoulder budget cut keeps its mx part cached; the next window spends no mx budget on it (q136 re-review)", function()
  local function mud(x) return abs(x) <= 2.5 and "asphalt" or "MUD" end
  -- window 1: 40 points under a tiny shoulder budget (grass) and without grass; window 2: 40 further, on a mx budget
  -- that only the new sections fit in
  local function run(mat, shoulderBudget)
    local cache = MX.newCache()
    local w1 = longRoad(40)
    local n1, s1 = MX.windowExtents(w1, mat, terrain, {range = 600, budgetShoulder = shoulderBudget, cache = cache})
    local w2 = longRoad(80)
    local n2, s2 = MX.windowExtents(w2, mat, terrain, {range = 600, budgetShoulder = shoulderBudget, budget = 700, cache = cache})
    return n1, s1, n2, s2, w2
  end
  local gn1, gs1, gn2, gs2, gw2 = run(grass, 20)
  local mn1, ms1, mn2, ms2, mw2 = run(mud, 20)
  T.ok(gs1.slookups > 0 and gs1.slookups <= 20, "the first window's shoulder was cut by its budget")
  T.eq(gn1, mn1, "window 1: the same mx points")
  T.eq(gs1.lookups, ms1.lookups, "window 1: the same mx lookups")
  T.eq(gs2.lookups, ms2.lookups, "window 2: the same mx lookups as without grass")
  T.eq(gn2, mn2, "window 2: the same mx points as without grass")
  T.eq(gs2.cut, ms2.cut, "window 2: the same cut")
  for i = 1, #gw2 do T.eq(gw2[i].mxR, mw2[i].mxR, "mxR " .. i) end
  T.ok(gs2.slookups > 0 and gs2.slookups <= 20, "window 2 goes on with the shoulder alone")
  -- the old windows' cut sections finish within a few windows, and the mx part is untouched
  local cache = MX.newCache()
  local last
  for _ = 1, 80 do
    last = longRoad(40)
    MX.windowExtents(last, grass, terrain, {range = 600, budgetShoulder = 100, cache = cache})
  end
  T.eq(last[#last].sxR, 2.5 + MX.EXT_MAX, "the shoulder is complete in the end")
  T.eq(last[#last].mxR, 2.5, "mx stays the paved part")
end)
