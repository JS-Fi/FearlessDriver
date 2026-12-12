-- (q136) The shoulder room of the near-side pass: a flat grass / gravel / dirt shoulder beside the road
-- (fearless/matext sxL, sxR) is surveyed by fearless/edge (the flat extent out to max(mx, sx)) and read by
-- outerLaterals only with o.shoulder; without it every result is today's. The line's room (roomLaterals, no option)
-- never uses the grass.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end
local T = require("testlib")
local R = require("fake_rays")
local P = require("fearless/path")
local LN = require("fearless/line")
local EDGE = require("fearless/edge")
local MX = require("fearless/matext")

local abs, huge = math.abs, math.huge
local HW = 3.8

-- a straight road north along x = 0 (right normal +x), a point every 10 m
local function straight(len, hw)
  local nodes = {}
  for y = 0, len, 10 do nodes[#nodes + 1] = {x = 0, y = y, z = 0, hw = hw, lf = 1, lb = 1} end
  return nodes
end

local function copy(pts)
  local o = {}
  for i, p in ipairs(pts) do
    o[i] = {x = p.x, y = p.y, z = p.z, hw = p.hw, lf = p.lf, lb = p.lb, mxL = p.mxL, mxR = p.mxR, sxL = p.sxL, sxR = p.sxR}
  end
  return o
end

-- The window's points with GE's material extents (matext windowExtents over mat(|x|, y)), the map the start probe
-- surveys over a world of ground zOf(|x|, y) (and poles), and the path built from the points (the raw route's
-- frame outerLaterals reads). noSx: the points without their shoulder extents (an older GE). map: an existing
-- map the window is surveyed into (a later window).
local function survey(zOf, mat, o)
  o = o or {}
  local nodes = straight(300, o.hw or HW)
  local w = R.newWorld({ground = function(x, y) return zOf(abs(x), y) end})
  for _, p in ipairs(o.poles or {}) do R.addPole(w, p) end
  local map = o.map or EDGE.newMap({outer = true})
  local pts = copy(nodes)
  MX.windowExtents(pts, function(x, y) return mat(abs(x), y) end, function() return true end)
  if o.noSx then for _, p in ipairs(pts) do p.sxL, p.sxR = nil, nil end end
  if o.sx then for _, p in ipairs(pts) do p.sxL, p.sxR = o.sx, o.sx end end -- (the shoulder extent asked, absolute)
  EDGE.probeStart(pts, map, R.caster(w), 0, 0, 0)
  local raw = P.build(copy(pts), {smoothIter = 0, smoothZIter = 0})
  return map, raw.pts, pts
end

local function flat() return 0 end
local function grassBeside(a) return a <= HW and "asphalt" or "GRASS" end

-- the sample nearest y
local function at(pts, y)
  local best, bi = huge, nil
  for i, p in ipairs(pts) do
    if abs(p.y - y) < best then best, bi = abs(p.y - y), i end
  end
  return bi
end

T.test("edge shoulder: flat grass beside the asphalt -> xR reaches hw + 3 with {shoulder = true}, none without (q136)", function()
  local map, pts = survey(flat, grassBeside)
  local i = at(pts, 150)
  T.near(pts[i].mxR, HW, 1e-6, "mx stops at hw")
  T.near(pts[i].sxR, HW + MX.EXT_MAX, 1e-6, "sx reaches hw + EXT_MAX (carried by the path)")
  local sh = EDGE.outerLaterals(map, pts, nil, {shoulder = true})
  T.ok(sh.xR[i] ~= nil and sh.xR[i] >= HW + 2.5, "right: the shoulder room to ~hw + 3: " .. tostring(sh.xR[i]))
  T.ok(sh.xL[i] ~= nil and sh.xL[i] >= HW + 2.5, "left: the same")
  T.ok(sh.xR[i] <= HW + MX.EXT_MAX + 1e-6, "no farther than the shoulder")
  local no = EDGE.outerLaterals(map, pts)
  T.eq(no.xR[i], nil, "without the option: no widening (the material proof is hw)")
  T.eq(no.xL[i], nil, "without the option: none on the left")
  -- the same call with an options table that does not ask for it
  local o2 = EDGE.outerLaterals(map, pts, nil, {reach = 2})
  T.eq(o2.xR[i], nil, "an options table without shoulder: none")
end)

T.test("edge shoulder: without the option every result is the one without any shoulder extent (q136)", function()
  local mapA, ptsA = survey(flat, grassBeside)
  local mapB, ptsB = survey(flat, grassBeside, {noSx = true})
  local a, b = EDGE.outerLaterals(mapA, ptsA), EDGE.outerLaterals(mapB, ptsB)
  for _, k in ipairs({"kL", "kR", "fL", "fR", "xL", "xR", "backL", "backR"}) do
    for i = 1, #ptsA do T.eq(a[k][i], b[k][i], k .. " " .. i) end
  end
  -- the material proof out to hw + 2 (asphalt wider than the given width): today's widening, equal with the option
  local function wide(x) return x <= HW + 2 and "asphalt" or "GRASS" end
  local mapC, ptsC = survey(flat, wide)
  local mapD, ptsD = survey(flat, wide, {noSx = true})
  local c, d = EDGE.outerLaterals(mapC, ptsC), EDGE.outerLaterals(mapD, ptsD)
  local n = 0
  for i = 1, #ptsC do
    T.eq(c.xR[i], d.xR[i], "asphalt wider: xR " .. i)
    T.eq(c.xL[i], d.xL[i], "asphalt wider: xL " .. i)
    if c.xR[i] then n = n + 1 end
  end
  T.ok(n > 0, "the material proof widens as before")
  -- the options table: noFlat still means no extent at all
  local nf = EDGE.outerLaterals(mapA, ptsA, nil, {shoulder = true, noFlat = true})
  for i = 1, #ptsA do T.eq(nf.xR[i], nil, "noFlat: none " .. i) end
end)

T.test("edge shoulder: a ditch, a step down or a kerb beside the road gives no shoulder room (q136)", function()
  local cases = {
    {"a ditch from hw + 1.5", function(a) return a <= HW + 1.5 and 0 or -0.6 end, HW + 1.5},
    {"a step down from hw + 1.5", function(a) return a <= HW + 1.5 and 0 or -0.3 end, HW + 1.5},
  }
  for _, c in ipairs(cases) do
    local map, pts = survey(c[2], grassBeside)
    local i = at(pts, 150)
    local sh = EDGE.outerLaterals(map, pts, nil, {shoulder = true})
    T.ok(sh.xR[i] == nil or sh.xR[i] <= c[3] + 1e-6, c[1] .. ": the room stops at the break: " .. tostring(sh.xR[i]))
    T.ok(sh.xR[i] == nil or sh.xR[i] < HW + 2.0, c[1] .. ": less than the pass needs")
  end
  -- a kerb 0.15 m high at hw + 0.3: a face beyond which nothing is flat room
  local map, pts = survey(function(a) return a >= HW + 0.3 and 0.15 or 0 end, grassBeside)
  local i = at(pts, 150)
  local sh = EDGE.outerLaterals(map, pts, nil, {shoulder = true})
  T.eq(sh.xR[i], nil, "a kerb: no flat extent")
  T.eq(sh.fR[i], nil, "a kerb: no flat record either")
  -- a ditch right at the edge (bad base record)
  local m2, p2 = survey(function(a) return a >= HW + 0.3 and -0.6 or 0 end, grassBeside)
  local sh2 = EDGE.outerLaterals(m2, p2, nil, {shoulder = true})
  T.eq(sh2.xR[at(p2, 150)], nil, "a ditch at the edge: none")
end)

T.test("edge shoulder: a pole on the shoulder caps the room near it, the clear stretch keeps it (q136)", function()
  local map, pts = survey(flat, grassBeside, {poles = {{x = HW + 2.0, y = 150, r = 0.2, z0 = 0, z1 = 3}}})
  local near, far = at(pts, 150), at(pts, 60)
  local sh = EDGE.outerLaterals(map, pts, nil, {shoulder = true})
  T.ok(sh.xR[far] ~= nil and sh.xR[far] >= HW + 2.5, "far from the pole: the shoulder room: " .. tostring(sh.xR[far]))
  T.ok(sh.xR[near] == nil or sh.xR[near] < HW + 2.0, "at the pole: capped inside it: " .. tostring(sh.xR[near]))
end)

T.test("edge shoulder: mud and sand beside the road give no sx, so no shoulder room (q136)", function()
  for _, gm in ipairs({"MUD", "SAND", "ROCK"}) do
    local map, pts = survey(flat, function(a) return a <= HW and "asphalt" or gm end)
    local i = at(pts, 150)
    T.eq(pts[i].sxR, pts[i].mxR, gm .. ": sx = mx")
    T.eq(EDGE.outerLaterals(map, pts, nil, {shoulder = true}).xR[i], nil, gm .. ": no room")
  end
end)

T.test("edge shoulder: a window without sx (an older GE, a rejected smats) widens as before even with the option (q136)", function()
  local map, pts = survey(flat, grassBeside, {noSx = true})
  local i = at(pts, 150)
  T.eq(EDGE.outerLaterals(map, pts, nil, {shoulder = true}).xR[i], nil, "no sx: none")
  -- a sample of the window without sx (the cap is unproven there): no widening around it
  local map2, pts2 = survey(flat, grassBeside)
  local j = at(pts2, 150)
  pts2[j].sxR, pts2[j].mxR = nil, nil
  T.eq(EDGE.outerLaterals(map2, pts2, nil, {shoulder = true}).xR[j], nil, "a sample without any extent: none")
end)

T.test("edge shoulder: the line's room and bounds never use the grass (roomLaterals has no shoulder) (q136)", function()
  local half = 1.0
  local function bounds(map, pts)
    local car = {halfWidth = half, track = function() return LN.TRACK_FLOOR end}
    local o = {trackMin = LN.TRACK_FLOOR, kerbs = function(ps) return EDGE.roomLaterals(map, ps) end,
      sideLimit = function(ps, hwE) return EDGE.sideLimits(map, ps, hwE, nil, car) end}
    return P.build(copy(pts), {hw = 3, corridor = 0.75, corridorZ = 0.35, bounds = LN.bounds("full", {halfWidth = half}, o)})
  end
  local mapA, ptsA, winA = survey(flat, grassBeside)
  local mapB, ptsB, winB = survey(flat, grassBeside, {noSx = true})
  T.ok(winA[at(winA, 150)].sxR ~= nil, "the window carries sx")
  local a, b = bounds(mapA, winA), bounds(mapB, winB)
  T.eq(#a.pts, #b.pts, "the same samples")
  local rooms = 0
  for i, p in ipairs(a.pts) do
    T.eq(p.bhi, b.pts[i].bhi, "bhi " .. i)
    T.eq(p.blo, b.pts[i].blo, "blo " .. i)
    if p.rmL0 or p.rmR0 then rooms = rooms + 1 end
    T.eq(p.rmR0, b.pts[i].rmR0, "rmR0 " .. i)
    T.eq(p.rmL0, b.pts[i].rmL0, "rmL0 " .. i)
  end
  T.eq(rooms, 0, "no sample widened onto the grass")
  -- and the room itself: roomLaterals' outer part is today's
  local _, _, oa = EDGE.roomLaterals(mapA, ptsA)
  local _, _, ob = EDGE.roomLaterals(mapB, ptsB)
  for i = 1, #ptsA do
    T.eq(oa.xR[i], ob.xR[i], "xR " .. i)
    T.eq(oa.xL[i], ob.xL[i], "xL " .. i)
  end
end)

-- asphalt out to hw + 2.0 (wider than the given width), grass beyond
local function wideAsphalt(a) return a <= HW + 2.0 and "asphalt" or "GRASS" end

T.test("edge shoulder: a pole between mx and sx never narrows the normal line (ext is the material's alone) (q136)", function()
  for _, px in ipairs({HW + 2.2, HW + 2.45, HW + 2.7}) do
    local poles = {{x = px, y = 150, r = 0.2, z0 = 0, z1 = 3}}
    local mapA, ptsA = survey(flat, wideAsphalt, {poles = poles})
    local mapB, ptsB = survey(flat, wideAsphalt, {poles = poles, noSx = true})
    local a, b = EDGE.outerLaterals(mapA, ptsA), EDGE.outerLaterals(mapB, ptsB)
    local widened = 0
    for i = 1, #ptsA do
      T.eq(a.xR[i], b.xR[i], "pole at " .. px .. ": xR " .. i)
      T.eq(a.xL[i], b.xL[i], "pole at " .. px .. ": xL " .. i)
      if a.xR[i] then widened = widened + 1 end
    end
    T.ok(widened > 0, "the material proof widens")
    local i = at(ptsA, 150)
    T.near(a.xR[i], HW + 2.0, 1e-6, "pole at " .. px .. ": the normal xR is the asphalt proof, not the pole's cap")
    -- the shoulder room is capped by the pole, never under the material's
    local sh = EDGE.outerLaterals(mapA, ptsA, nil, {shoulder = true})
    T.ok(sh.xR[i] ~= nil and sh.xR[i] >= a.xR[i] - 1e-9, "pole at " .. px .. ": the shoulder room is no less than the normal's")
    T.ok(sh.xR[at(ptsA, 60)] >= HW + 2.5, "far from the pole: the shoulder room reaches the grass")
  end
end)

T.test("edge shoulder: a later window with sx re-surveys a place a window without it left short (q136)", function()
  local map = EDGE.newMap({outer = true})
  local _, ptsA = survey(flat, grassBeside, {noSx = true, map = map})
  local i = at(ptsA, 150)
  T.eq(EDGE.outerLaterals(map, ptsA, nil, {shoulder = true}).xR[i], nil, "the first window: no shoulder room")
  -- the same road, now with its shoulder extents
  local _, ptsB = survey(flat, grassBeside, {map = map})
  local sh = EDGE.outerLaterals(map, ptsB, nil, {shoulder = true})
  T.ok(sh.xR[at(ptsB, 150)] ~= nil and sh.xR[at(ptsB, 150)] >= HW + 2.5, "the later window: the shoulder room: " .. tostring(sh.xR[at(ptsB, 150)]))
  T.eq(EDGE.outerLaterals(map, ptsB).xR[at(ptsB, 150)], nil, "the normal room unchanged")
  -- a third window: known, no new survey
  local ver = map.outer.ver
  survey(flat, grassBeside, {map = map})
  T.eq(map.outer.ver, ver, "the survey is known now: nothing new")
  -- a window whose material proof (mx) was the whole survey before: the shoulder extends it
  local m2 = EDGE.newMap({outer = true})
  survey(flat, wideAsphalt, {noSx = true, map = m2})
  local _, p2 = survey(flat, wideAsphalt, {map = m2})
  local j = at(p2, 150)
  T.near(EDGE.outerLaterals(m2, p2).xR[j], HW + 2.0, 1e-6, "mx's proof alone as before")
  local s2 = EDGE.outerLaterals(m2, p2, nil, {shoulder = true})
  T.ok(s2.xR[j] ~= nil and s2.xR[j] >= HW + 2.5, "the shoulder beyond the mx's survey: " .. tostring(s2.xR[j]))
end)

-- the shoulder room at y 150 of a map surveyed with the given shoulder extents in turn (absolute laterals from the
-- centre), the last survey's points
local function roomAfter(sxs, zOf, mat, o)
  local map, pts = EDGE.newMap({outer = true}), nil
  for _, sx in ipairs(sxs) do
    o = o or {}
    o.map, o.sx = map, sx
    local _, p = survey(zOf or flat, mat or grassBeside, o)
    pts = p
  end
  local i = at(pts, 150)
  return EDGE.outerLaterals(map, pts, nil, {shoulder = true}).xR[i], map
end

T.test("edge shoulder: a later sx one step beyond the surveyed limit is surveyed again, as a fresh map (q136 re-review)", function()
  local fresh = roomAfter({HW + 1.7})
  local again = roomAfter({HW + 1.2, HW + 1.7})
  T.ok(fresh ~= nil and again ~= nil)
  T.near(again, fresh, 1e-9, "5.0 then 5.5 equals 5.5 alone")
  T.ok(again >= HW + 1.5 - 1e-9, "the room reaches the second survey's aim: " .. tostring(again))
  -- the same sx again is known: no endless re-survey
  local _, map = roomAfter({HW + 1.7})
  local ver = map.outer.ver
  survey(flat, grassBeside, {map = map, sx = HW + 1.7})
  T.eq(map.outer.ver, ver, "the same aim again: nothing new")
  survey(flat, grassBeside, {map = map, sx = HW + 1.2})
  T.eq(map.outer.ver, ver, "a nearer aim: nothing new")
end)

T.test("edge shoulder: a survey that ended only at its aim (the step grid) is no break for a later, longer one (q136 re-review)", function()
  local fresh = roomAfter({HW + 3.2})
  local again = roomAfter({HW + 1.95, HW + 3.2})
  T.ok(fresh ~= nil and again ~= nil)
  T.near(again, fresh, 1e-9, "5.75 then 7.0 equals 7.0 alone")
  T.ok(again > HW + 2.9, "the room is not held at the first survey's last grid point: " .. tostring(again))
  -- the control: a real break (a step down at hw + 1.5) still wins the merge whichever came first
  local step = function(a) return a <= HW + 1.5 and 0 or -0.3 end
  local r1 = roomAfter({HW + 1.95, HW + 3.2}, step)
  local r2 = roomAfter({HW + 3.2, HW + 1.95}, step)
  T.ok(r1 == nil or r1 <= HW + 1.5 + 1e-6, "a real break first: the room stops at it: " .. tostring(r1))
  T.ok(r2 == nil or r2 <= HW + 1.5 + 1e-6, "a real break later: the same: " .. tostring(r2))
end)
