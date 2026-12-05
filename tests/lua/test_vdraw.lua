-- fearless_vdraw's driving-line view (menu "Driving line"): the road
-- edges, the lane, the candidate lines and the status text drawn from a
-- fake own-driver state into a recording debugDrawProxy; and the vown
-- debug records it reads (st.dbg) change no planned value.
local COMMON = "mod/fearless_driver/lua/common/?.lua;"
if not package.path:find(COMMON, 1, true) then package.path = COMMON .. package.path end

local T = require("testlib")
local E = require("env")
local W = require("fake_world")
local S = require("sim")
local R = require("fake_rays")
local P = require("fearless/path")
local EDGE = require("fearless/edge")

local abs = math.abs

-- A proxy recording every call; opts.noText / opts.noLine leave those out.
-- Any other draw call (a filled shape: drawSquarePrism, drawCylinder, ...)
-- is recorded by its name in d.other.
local function recorder(opts)
  opts = opts or {}
  local d = {lines = {}, spheres = {}, texts = {}, other = {}, calls = 0}
  d.proxy = {drawSphere = function(_, r, pos, col)
    d.calls = d.calls + 1
    d.spheres[#d.spheres + 1] = {r = r, pos = pos, col = col}
  end}
  if not opts.noLine then
    d.proxy.drawLine = function(_, a, b, col)
      d.calls = d.calls + 1
      d.lines[#d.lines + 1] = {a = a, b = b, col = col}
    end
  end
  if not opts.noText then
    d.proxy.drawText = function(_, pos, col, txt)
      d.calls = d.calls + 1
      d.texts[#d.texts + 1] = {pos = pos, col = col, txt = txt}
    end
  end
  setmetatable(d.proxy, {__index = function(_, k)
    if k == "drawLine" or k == "drawText" then return nil end
    return function()
      d.calls = d.calls + 1
      d.other[#d.other + 1] = tostring(k)
    end
  end})
  return d
end

local function rgb(col) return col[1], col[2], col[3] end

local function isRgb(col, r, g, b)
  local cr, cg, cb = rgb(col)
  return cr == r and cg == g and cb == b
end

local function reddish(col)
  local r, g, b = rgb(col)
  return r >= 150 and g <= 110 and b <= 170 and r > g
end

-- Lines whose both ends lie at x (within 1e-6) with colour (r, g, b).
local function linesAt(d, x, r, g, b)
  local n = 0
  for _, l in ipairs(d.lines) do
    if abs(l.a.x - x) < 1e-6 and abs(l.b.x - x) < 1e-6 and isRgb(l.col, r, g, b) then n = n + 1 end
  end
  return n
end

local function linesColoured(d, r, g, b)
  local n = 0
  for _, l in ipairs(d.lines) do if isRgb(l.col, r, g, b) then n = n + 1 end end
  return n
end

local function textWith(d, pattern)
  for _, t in ipairs(d.texts) do
    if tostring(t.txt):find(pattern, 1, true) then return t end
  end
  return nil
end

-- A 300 m straight north from (0, 0); bounds -2.5 / +2.0 from the raw route.
local function straightPath()
  local pts = {}
  for y = 0, 300, 5 do pts[#pts + 1] = {x = 0, y = y, z = 0, hw = 3.5} end
  local path = P.build(pts, {})
  for _, p in ipairs(path.pts) do p.blo, p.bhi, p.dev = -2.5, 2.0, 0 end
  return path
end

-- The vdraw extension in its own vehicle VM with a fake car at (0, 20)
-- driving 15 m/s north, the own driver's state own and the scan's
-- confirmed obstacles (a list, changed in place by the tests; its field
-- scan: the scan's state, whose path the game AI's view draws).
local function setup(own, obstacles)
  local errors = {}
  local car = {pos = {x = 0, y = 20, z = 0}, vel = {x = 0, y = 15, z = 0}}
  local o = {
    getPosition = function() return car.pos end,
    getVelocity = function() return car.vel end,
  }
  local veh = {waitReason = function() return "narrow" end}
  obstacles = obstacles or {}
  local env = E.newEnv({
    obj = o,
    vec3 = function(x, y, z) return {x = x, y = y, z = z} end,
    log = function(level, _, msg) if level == "E" then errors[#errors + 1] = msg end end,
    fearless_vown = {debugState = function() return own end, debugVeh = function() return veh end},
    fearless_vobstacle = {debugState = function() return obstacles.scan end, confirmed = function() return obstacles end},
  })
  local VD = E.loadExtension(env, E.VEHICLE_DIR, "fearless_vdraw")
  VD.setEnabled(true)
  local function draw(opts)
    local d = recorder(opts)
    o.debugDrawProxy = d.proxy
    VD.onDebugDraw()
    T.eq(#errors, 0, "no draw error: " .. tostring(errors[1]))
    return d
  end
  return {VD = VD, draw = draw, obj = o, veh = veh, obstacles = obstacles}
end

local function baseOwn()
  local map = EDGE.newMap()
  EDGE.record(map, 3, 50, 1, 0, true, nil, 50, "R")          -- right edge drivable
  EDGE.record(map, -3, 60, -1, 0, false, "ditch", 60, "L")   -- left ditch
  EDGE.record(map, -3, 80, -1, 0, false, "no_ground", 80, "L")
  EDGE.record(map, 3, 290, 1, 0, false, "kerb", 290, "R")    -- beyond AHEAD_M of the car
  return {path = straightPath(), t = 10, rhd = false, plan = {v = 20, lim = "curve"}, edgeMap = map,
    traffic = {tracks = {}}}
end

T.test("vdraw: the line's bounds and the edge records (ok green, bad red with its reason)", function()
  local own = baseOwn()
  local d = setup(own).draw()
  T.ok(linesAt(d, -2.5, 200, 200, 200) >= 40, "the left bound along the window: " .. linesAt(d, -2.5, 200, 200, 200))
  T.ok(linesAt(d, 2.0, 200, 200, 200) >= 40, "the right bound along the window")
  local edges = {}
  for _, s in ipairs(d.spheres) do if s.r == 0.15 then edges[#edges + 1] = s end end
  T.eq(#edges, 3, "the three records within reach (the far kerb not drawn)")
  for _, s in ipairs(edges) do
    if s.pos.x > 0 then
      T.ok(isRgb(s.col, 0, 220, 0), "the probed drivable edge green")
      T.near(s.pos.y, 50, 1e-9, "at its record")
    else
      T.ok(reddish(s.col), "a bad edge red: " .. table.concat({rgb(s.col)}, ","))
    end
  end
  local ditch, ng = textWith(d, "ditch"), textWith(d, "no_ground")
  T.ok(ditch and ng, "the bad edges' reasons as text")
  T.ok(ditch and reddish(ditch.col) and ditch.pos.x == -3 and ditch.pos.y == 60, "the ditch text at its record")
  T.eq(textWith(d, "kerb"), nil, "no text for the record beyond reach")
  T.ok(not isRgb(edges[1].col, 0, 0, 0), "coloured")
end)

T.test("vdraw: the lane corridor and the divider only in the lane mode", function()
  local own = baseOwn()
  for _, p in ipairs(own.path.pts) do p.lf, p.lb, p.lhw, p.lanes = 1, 1, 3.5, "counted" end
  local V = setup(own)
  local full = V.draw()
  T.eq(linesColoured(full, 0, 160, 255), 0, "full mode: no lane corridor")
  T.eq(linesColoured(full, 255, 220, 0), 0, "full mode: no divider")
  own.path.lineMode = "lane"
  for _, p in ipairs(own.path.pts) do p.blo, p.bhi = 0.9, 2.0 end
  local lane = V.draw()
  T.ok(linesAt(lane, 0.9, 0, 160, 255) >= 40 and linesAt(lane, 2.0, 0, 160, 255) >= 40,
    "lane mode: the own lane's corridor in blue")
  T.ok(linesAt(lane, 0, 255, 220, 0) >= 40, "lane mode: the divider at the road's centre in yellow")
  T.eq(linesColoured(lane, 200, 200, 200), 0, "lane mode: the corridor replaces the full bounds")
  T.ok(linesColoured(lane, 120, 120, 120) >= 40 and linesColoured(full, 120, 120, 120) >= 40,
    "the road's own edges (+-hw) beside the corridor in both modes")
  -- left-hand traffic, two lanes own way and one oncoming on a 10.5 m road
  own.rhd = true
  for _, p in ipairs(own.path.pts) do p.lf, p.lb, p.lhw = 2, 1, 5.25 end
  local rhd = V.draw()
  -- (fearless/lanes divider: rhd -> hw - lb * w, w = 2 hw / 3 = 3.5)
  T.ok(linesAt(rhd, 1.75, 255, 220, 0) >= 40, "the divider from the lane counts and the driving side")
end)

T.test("vdraw: a rejected candidate red with its reason, gone after its hold; a committed one stays green", function()
  local own = baseOwn()
  local meetLine = {{x = 1, y = 60, z = 0}, {x = 2, y = 80, z = 0}, {x = 1, y = 100, z = 0}}
  local evLine = {}
  for i = 0, 200 do evLine[#evLine + 1] = {x = -1, y = 30 + i * 0.5, z = 0} end
  own.dbg = {meet = {t = 9, ok = false, reason = "height", id = 7, line = meetLine},
    evade = {t = 9, ok = true, reason = "go", id = "o1", line = evLine},
    pass = {t = 9.5, ok = false, reason = "gain", id = 42}}
  own.traffic.tracks[42] = {x = 0, y = 70, z = 0, class = "lead"}
  own.ev = {rec = {id = "o1"}}
  local V = setup(own)
  local d = V.draw()
  T.eq(linesColoured(d, 255, 0, 0), 2, "the rejected meeting's line red")
  local mt = textWith(d, "meet: height")
  T.ok(mt and isRgb(mt.col, 255, 0, 0), "its reason as red text")
  T.ok(mt and mt.pos.y == 80, "near the line (its middle)")
  local green = linesColoured(d, 0, 255, 0)
  T.ok(green >= 40 and green <= 61, "the committed evade green, thinned to <= 60 segments: " .. green)
  T.ok(textWith(d, "evade: go"), "the committed evade's text")
  local pt = textWith(d, "pass: gain")
  T.ok(pt and pt.pos.y == 70, "a pass refusal without a line: its text over the passed car")
  own.t = 11.6
  local later = V.draw()
  T.eq(linesColoured(later, 255, 0, 0), 0, "the rejected line gone after its hold")
  T.eq(textWith(later, "meet: height"), nil, "and its text")
  T.eq(textWith(later, "pass: gain"), nil, "the pass refusal gone too")
  T.ok(linesColoured(later, 0, 255, 0) >= 40, "the evade still committed: still green")
  own.ev.rec = nil
  local done = V.draw()
  T.eq(linesColoured(done, 0, 255, 0), 0, "the evade gone once no longer committed and past its hold")
end)

T.test("vdraw: the status text over the own car (limiter, speeds, wait)", function()
  local own = baseOwn()
  local V = setup(own)
  local d = V.draw()
  local st = textWith(d, "lim curve")
  T.ok(st, "the limiter")
  T.ok(st and st.txt:find("72 / 54 km/h", 1, true), "planned / actual km/h: " .. tostring(st and st.txt))
  T.ok(st and st.pos.y == 20 and st.pos.z > 2, "over the own car")
  own.plan = {v = 0, lim = "vehicle", veh_id = 42}
  own.trafficWait = {id = 42, by = 42}
  own.narrowStop = {id = 42, bind = true}
  own.crossStop = {id = 9, stopS = 40}
  local w = V.draw()
  local txt = textWith(w, "lim vehicle 42")
  T.ok(txt, "the vehicle limiter with its id: " .. tostring(w.texts[1] and w.texts[1].txt))
  T.ok(txt and txt.txt:find("wait narrow 42", 1, true), "the wait and its reason")
  T.ok(txt and txt.txt:find("narrow 42, cross yield 9", 1, true), "the narrow stop and the crossing yield")
  own.plan.lim, own.plan.v = "none", 30
  own.trafficWait, own.narrowStop, own.crossStop = nil, nil, nil
  local free = V.draw()
  T.ok(textWith(free, "lim none | 108 / 54 km/h"), "nothing binds, no wait")
  -- (0.4.3 L3: the lane's meeting cap and the bodies' gap)
  own.plan.lim, own.plan.mcap, own.plan.mgap = "lane", 21.44, 0.46
  T.ok(textWith(V.draw(), "lim lane cap 77 gap 0.46 | 108 / 54 km/h"), "the lane limiter with its meeting cap")
  -- (0.4.3 C1: a narrow road's passage cap and its clearance)
  own.plan.lim, own.plan.mcap, own.plan.mgap, own.plan.pcap, own.plan.pgap = "passage", nil, nil, 11, 0.45
  T.ok(textWith(V.draw(), "lim passage cap 40 gap 0.45 | 108 / 54 km/h"), "the passage limiter with its cap")
  own.plan.lim, own.plan.pcap, own.plan.pgap = "none", nil, nil
  local noText = V.draw({noText = true})
  local big = 0
  for _, s in ipairs(noText.spheres) do if s.r == 0.45 then big = big + 1 end end
  T.eq(big, 1, "no text support: the status as a ball")
  local noLine = V.draw({noLine = true, noText = true})
  T.eq(#noLine.lines, 0, "no line support: no lines")
end)

-- 5g (0.4.3): the limiter and the confirmed obstacles -------------------------------------------

local function spheresOf(d, r, cr, cg, cb)
  local out = {}
  for _, s in ipairs(d.spheres) do
    if abs(s.r - r) < 1e-9 and (cr == nil or isRgb(s.col, cr, cg, cb)) then out[#out + 1] = s end
  end
  return out
end

-- Texts drawn at (x, y) other than the status text.
local function textsAt(d, x, y)
  local out = {}
  for _, t in ipairs(d.texts) do
    if abs(t.pos.x - x) < 1e-6 and abs(t.pos.y - y) < 1e-6 then out[#out + 1] = t end
  end
  return out
end

-- Three tracked cars: 42 the lead (0, 60), 9 crossing (10, 70), 7 oncoming (-3, 90).
local function trafficOwn()
  local own = baseOwn()
  own.traffic.tracks = {[42] = {x = 0, y = 60, z = 0, class = "lead", len = 4.4, wid = 1.8},
    [9] = {x = 10, y = 70, z = 0, class = "crossing", len = 4.5, wid = 1.9, v = 5, byaw = math.pi},
    [7] = {x = -3, y = 90, z = 0, class = "oncoming"}}
  return own
end

-- The one limiter text (white, TEXT_LIFT_M over its car) or nil, and the white box's line count.
local function limiterAt(d, tr)
  local ts = textsAt(d, tr.x, tr.y)
  local t = #ts == 1 and ts[1] or nil
  local white = 0
  for _, l in ipairs(d.lines) do
    if isRgb(l.col, 255, 255, 255) and (l.a.x - tr.x) ^ 2 + (l.a.y - tr.y) ^ 2 < 16 then white = white + 1 end
  end
  return t, white
end

T.test("vdraw: the limiting car highlighted with its reason (lead, crossing, wait, meet); other cars no text", function()
  local own = trafficOwn()
  local tr = own.traffic.tracks
  own.plan = {v = 10, lim = "vehicle", veh_id = 42, veh_vl = 11.67}
  local V = setup(own)
  local d = V.draw()
  local t, white = limiterAt(d, tr[42])
  T.ok(t and t.txt == "lead 42 km/h", "the lead's reason over it: " .. tostring(t and t.txt))
  T.ok(t and isRgb(t.col, 255, 255, 255) and abs(t.pos.z - 2) < 1e-9, "white, TEXT_LIFT_M over the car")
  T.eq(white, 4, "a second box of white lines around the lead")
  local outer = 0
  for _, l in ipairs(d.lines) do
    if isRgb(l.col, 255, 255, 255) and abs(abs(l.a.x) - 2.5) < 1e-6 then outer = outer + 1 end
  end
  T.ok(outer >= 2, "the white box LIM_PAD larger than the body (2.2 + 0.3)")
  T.eq(linesColoured(d, 255, 140, 0), 4, "the lead's class box stays")
  T.eq(#textsAt(d, 10, 70) + #textsAt(d, -3, 90), 0, "the other cars without text")
  T.eq(#textsAt(d, 0, 20), 1, "the status text over the own car stays")
  -- a pass over the limiting car: its state text above the limiter's
  own.pass = {plan = {id = 42}}
  local pd = V.draw()
  local pt, lt = textWith(pd, "pass 42 start"), textWith(pd, "lead 42 km/h")
  T.ok(pt and lt and pt.pos.z > lt.pos.z + 0.5, "the pass text over the limiter's on the same car")
  own.pass = nil
  -- the crossing car whose stop binds
  own.limName, own.crossStop = {cross = true}, {id = 9, stopS = 40}
  t, white = limiterAt(V.draw(), tr[9])
  T.ok(t and t.txt == "crossing", "the crossing car: " .. tostring(t and t.txt))
  T.eq(white, 4, "its white box")
  T.eq(#textsAt(V.draw(), 0, 60), 0, "the lead no longer limits: no text")
  -- the traffic wait's car: its reason, else its class
  own.limName, own.crossStop = nil, nil
  own.trafficWait = {id = 7, by = 7}
  t = limiterAt(V.draw(), tr[7])
  T.ok(t and t.txt == "wait narrow", "the wait's reason: " .. tostring(t and t.txt))
  V.veh.waitReason = function() return nil end
  t = limiterAt(V.draw(), tr[7])
  T.ok(t and t.txt == "wait oncoming", "no reason: the waited car's class: " .. tostring(t and t.txt))
  -- a narrow meeting's stop (not yet waiting)
  own.trafficWait, own.narrowStop, own.plan.veh_id = nil, {id = 7, bind = true}, 7
  t = limiterAt(V.draw(), tr[7])
  T.ok(t and t.txt == "meet narrow", "the narrow meeting: " .. tostring(t and t.txt))
  -- a meeting's lane cap
  own.narrowStop, own.plan = nil, {v = 21, lim = "lane", mcap = 21.44, mgap = 0.46}
  own.meetCap = {id = 7, v = 21.44, gap = 0.46}
  t, white = limiterAt(V.draw(), tr[7])
  T.ok(t and t.txt == "meet 77 km/h", "the met car with the meeting cap: " .. tostring(t and t.txt))
  T.eq(white, 4, "its white box")
  -- no text support: the limiter's text as a white ball
  local nt = V.draw({noText = true})
  local balls = 0
  for _, s in ipairs(spheresOf(nt, 0.5, 255, 255, 255)) do
    if s.pos.x == -3 and s.pos.y == 90 then balls = balls + 1 end
  end
  T.eq(balls, 1, "no text support: the limiter's reason as a ball over it")
  -- a curve limit has no object: no highlight
  own.meetCap, own.plan = nil, {v = 20, lim = "curve", veh_id = 42, veh_vl = 11}
  local c = V.draw()
  T.eq(linesColoured(c, 255, 255, 255), 0, "a curve limit: no white box")
  T.eq(#textsAt(c, 0, 60) + #textsAt(c, 10, 70) + #textsAt(c, -3, 90), 0, "and no text over any car")
  T.eq(V.VD.limiter(own), nil, "no limiter object")
  for _, lim in ipairs({"lane", "passage", "end", "window", "reach", "vmax", "none"}) do
    own.plan.lim = lim
    T.eq(V.VD.limiter(own), nil, lim .. ": no limiter object")
  end
end)

T.test("vdraw: confirmed obstacles within 100 m as small balls at ground height; the limiting one bigger", function()
  local own = baseOwn()
  local obstacles = {
    {id = 1, s = 50, x = 1, y = 50, z = 0.5, h = 0.5},      -- 30 m ahead
    {id = 2, s = 110, x = -1, y = 110, z = 1.3, h = 0.3},   -- 90 m ahead, on a rise
    {id = 3, s = 125, x = 0, y = 125, z = 0.4, h = 0.4},    -- 105 m: beyond the reach
    {id = 4, s = 10, x = 0, y = 10, z = 0.3, h = 0.3},      -- behind the car
  }
  local V = setup(own, obstacles)
  local d = V.draw()
  local small = spheresOf(d, 0.2, 200, 0, 200)
  T.eq(#small, 3, "the three within 100 m (not the one at 105 m)")
  local at = {}
  for _, s in ipairs(small) do at[s.pos.y] = s.pos.z end
  T.ok(at[50] == 0 and at[110] == 1 and at[10] == 0, "at their ground height, not lifted: "
    .. tostring(at[50]) .. " " .. tostring(at[110]) .. " " .. tostring(at[10]))
  T.eq(at[125], nil, "none beyond the reach")
  T.eq(#spheresOf(d, 0.45), 0, "no limiting obstacle under a curve limit")
  T.eq(#spheresOf(d, 0.8), 0, "the old big nearest ball is gone")
  -- the obstacle stop binds: its ball bigger and brighter with its distance
  own.plan = {v = 8, lim = "obstacle"}
  own.obstacle = {id = 1, s = 50, d = 27.6, x = 1, y = 50, z = 0.5, h = 0.5, hits = 3}
  local o = V.draw()
  local big = spheresOf(o, 0.45, 255, 120, 255)
  T.eq(#big, 1, "the limiting obstacle's bigger, brighter ball")
  T.ok(big[1] and big[1].pos.x == 1 and big[1].pos.y == 50 and big[1].pos.z == 0, "at its ground place")
  T.eq(#spheresOf(o, 0.2, 200, 0, 200), 2, "the others stay small (the limiting one not twice)")
  local t = textWith(o, "obstacle 28 m")
  T.ok(t and t.pos.x == 1 and t.pos.y == 50 and abs(t.pos.z - 2) < 1e-9, "its reason TEXT_LIFT_M over it")
  T.eq(V.VD.limiter(own).txt, "obstacle 28 m", "the limiter's text")
  local nt = V.draw({noText = true})
  local fb = 0
  for _, s in ipairs(spheresOf(nt, 0.5, 255, 255, 255)) do if s.pos.y == 50 then fb = fb + 1 end end
  T.eq(fb, 1, "no text support: the obstacle's reason as a ball")
  -- the game AI (no own driver) draws the obstacles too, without a limiter
  local G2 = setup(nil, obstacles)
  T.eq(#G2.draw().spheres, 0, "without a path nothing is drawn")
  obstacles.scan = {path = straightPath()}
  local g = G2.draw()
  T.eq(#spheresOf(g, 0.2, 200, 0, 200), 3, "the game AI's view: the same small balls")
  T.eq(#spheresOf(g, 0.45), 0, "and no limiter")
end)

T.test("vdraw: the confirmed obstacles capped at OBST_MAX, the nearest first", function()
  local own = baseOwn()
  local obstacles = {}
  for i = 60, 1, -1 do obstacles[#obstacles + 1] = {id = i, x = 2, y = 20 + i, z = 0, h = 0} end
  local d = setup(own, obstacles).draw()
  local small = spheresOf(d, 0.2, 200, 0, 200)
  T.eq(#small, 40, "at most 40")
  local far = 0
  for _, s in ipairs(small) do far = math.max(far, s.pos.y) end
  T.eq(far, 60, "the nearest 40 (y 21 ... 60)")
end)

T.test("vdraw: no filled shapes, balls only as small markers", function()
  local own = trafficOwn()
  own.plan = {v = 8, lim = "obstacle"}
  own.obstacle = {id = 1, d = 27.6, x = 1, y = 50, z = 0.5, h = 0.5}
  own.crossStop = {id = 9, stopS = 40}
  own.pass = {plan = {id = 42}}
  own.dbg = {meet = {t = 9.5, ok = false, reason = "height", id = 7, line = {{x = 1, y = 60, z = 0}, {x = 1, y = 90, z = 0}}}}
  local obstacles = {{id = 1, x = 1, y = 50, z = 0.5, h = 0.5}, {id = 2, x = 0, y = 70, z = 0, h = 0}}
  local d = setup(own, obstacles).draw()
  T.eq(#d.other, 0, "no other draw call: " .. table.concat(d.other, ","))
  local rmax = 0
  for _, s in ipairs(d.spheres) do rmax = math.max(rmax, s.r) end
  T.ok(#d.spheres > 0 and rmax <= 0.7, "balls at most 0.7 m: " .. rmax)
end)

T.test("vobstacle.confirmed: the confirmed, unexpired clusters as copies; pending ones not", function()
  local env = E.newEnv({obj = {}, vec3 = function(x, y, z) return {x = x, y = y, z = z} end, log = function() end})
  local VO = E.loadExtension(env, E.VEHICLE_DIR, "fearless_vobstacle")
  T.deepEq(VO.confirmed(), {}, "no run: empty")
  VO.begin("r1", nil, {})
  local st = VO.debugState()
  st.clock = 10
  st.tr.clusters = {
    {id = 1, s = 40, lat = 0, h = 0.5, x = 0, y = 40, z = 0.5, last = 9.8, confirmed = true, hits = 3, times = {}},
    {id = 2, s = 60, lat = 0, h = 0.5, x = 0, y = 60, z = 0.5, last = 10, confirmed = false, hits = 1, times = {}},
    {id = 3, s = 80, lat = 0, h = 0.5, x = 0, y = 80, z = 0.5, last = 8, confirmed = true, hits = 3, times = {}},
  }
  local list = VO.confirmed()
  T.eq(#list, 1, "only the confirmed one not expired")
  T.deepEq(list[1], {id = 1, s = 40, x = 0, y = 40, z = 0.5, h = 0.5}, "its place and ray height")
  list[1].x = 99
  T.eq(st.tr.clusters[1].x, 0, "a copy: the tracker is not touched")
end)

T.test("vdraw: the toggle off draws nothing", function()
  local own = baseOwn()
  own.dbg = {meet = {t = 9.5, ok = false, reason = "height", id = 7, line = {{x = 1, y = 60, z = 0}, {x = 1, y = 90, z = 0}}}}
  local V = setup(own)
  T.ok(V.draw().calls > 0, "on: drawn")
  V.VD.setEnabled(false)
  T.eq(V.draw().calls, 0, "off: no proxy call")
end)

-- 6. The vown debug writes change no planned value ---------------------------------------------

-- Lua literal for a command string.
local function lit(v)
  local t = type(v)
  if t == "table" then
    local out = {}
    for k, x in pairs(v) do out[#out + 1] = "[" .. lit(k) .. "]=" .. lit(x) end
    return "{" .. table.concat(out, ",") .. "}"
  elseif t == "string" then return string.format("%q", v)
  elseif t == "number" then return string.format("%.17g", v) end
  return tostring(v)
end

-- test_vown_evade #1's pole case for maxS s; draw: vdraw on, drawn every
-- frame. Returns the per-frame trace of the plan and the car, the last
-- state and the draw totals.
local function poleRun(draw, maxS)
  math.randomseed(1)
  local world = R.newWorld()
  R.addPole(world, {x = 0, y = 200, r = 0.15, z0 = 0, z1 = 1.5})
  local game = W.gameLikeGE({car = {world = world, speed = 20}})
  rawset(game.genv, "fearless_main", {onVehicleMessage = function() end})
  E.loadExtension(game.venv, E.VEHICLE_DIR, "fearless_vdrive")
  local pts = {}
  for y = 0, 500, 5 do pts[#pts + 1] = {x = 0, y = y, z = 0, hw = 3.5} end
  -- (the sim swaps the queue every frame)
  local function cmd(code) game.vehQueue[#game.vehQueue + 1] = code end
  cmd(string.format("fearless_vdrive.start(%q, {}, {driver = %q, path = %s})", "r1", "own",
    lit({seq = 1, pts = pts, goalDist = 500})))
  local VD, VO = rawget(game.venv, "fearless_vdraw"), nil
  local d = recorder()
  local trace, green, red, started, missed = {}, 0, 0, nil, 0
  while game.t < maxS do
    cmd(string.format("fearless_vdrive.heartbeat(%q, %d)", "r1", game.frame))
    S.step(game)
    VO = VO or rawget(game.venv, "fearless_vown")
    local st = VO and VO.debugState()
    local p = st and st.plan
    local e = st and st.dbg and st.dbg.evade
    if e and e.ok then started = started or e end
    if p then
      trace[#trace + 1] = string.format("%.17g %.17g %s %.17g %.17g %.17g", p.v, p.k, tostring(p.lim), game.car.x,
        game.car.y, game.car.th)
    end
    if draw and VD then
      VD.setEnabled(true)
      rawget(game.venv, "obj").debugDrawProxy = d.proxy
      VD.onDebugDraw()
      green, red = green + linesColoured(d, 0, 255, 0), red + linesColoured(d, 255, 0, 0)
      -- (the status is drawn last: a frame without it failed to draw)
      if p and not textWith(d, "lim ") then missed = missed + 1 end
      d.lines, d.spheres, d.texts = {}, {}, {}
    end
  end
  return trace, started, {calls = d.calls, green = green, red = red, y = game.car.y, missed = missed}
end

T.test("vdraw: vown's debug records are only written: the plan with and without drawing is the same", function()
  local plain = poleRun(false, 22)
  local drawn, ev, n = poleRun(true, 22)
  T.ok(#plain > 400, "a run's plan: " .. #plain)
  T.eq(#drawn, #plain, "as many planned frames")
  local first = nil
  for i = 1, #plain do
    if plain[i] ~= drawn[i] then first = i break end
  end
  T.eq(first, nil, "every planned value and the car's place the same: " .. tostring(first and plain[first])
    .. " / " .. tostring(first and drawn[first]))
  T.ok(ev and type(ev.line) == "table" and #ev.line >= 2, "the committed evade recorded with its line (car at y "
    .. n.y .. ")")
  T.ok(n.calls > 0 and n.green > 0, "and drawn green: " .. n.green)
  T.eq(n.missed, 0, "every frame drawn to its status text")
  -- vown itself never reads st.dbg back: only VEH.dbgCand writes it
  local f = assert(io.open(E.VEHICLE_DIR .. "/fearless/vown.lua", "r"))
  local src = f:read("*a")
  f:close()
  local uses = {}
  for ln in src:gmatch("[^\n]*st%.dbg[^\n]*") do
    local code = ln:match("^%s*(.-)%s*$")
    if code:sub(1, 2) ~= "--" then uses[#uses + 1] = code end
  end
  T.deepEq(uses, {"st.dbg = st.dbg or {}", "st.dbg[kind] = {t = st.t, ok = ok == true, reason = reason, id = id, line = line}"},
    "st.dbg only written")
end)
