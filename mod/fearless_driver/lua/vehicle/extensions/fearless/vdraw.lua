-- fearless_vdraw: draws the route the car follows (menu "Driving line",
-- docs/v0.3-plan.md 2; obj.debugDrawProxy in the car's onDebugDraw hook like
-- the game AI's aiDebugDraw.lua). Display only: it reads the drivers' state
-- and changes nothing.
--   * The own driver: its route window from the car onward, each point
--     coloured by the planned speed (red slow, green fast), the profile's
--     end (goal, window end or obstacle stop) as a big red ball.
--   * The game AI: the route window GE sends for the obstacle scan (grey).
--   * Both: every confirmed obstacle (fearless_vobstacle confirmed, not the
--     pending hits) within OBST_REACH m of the car (straight line on the
--     ground plane), nearest first and at most OBST_MAX, as a small magenta
--     ball at its ground height (the hit's height less its ray's).
--   * The own driver's limiter (M.limiter, from the state the status text
--     reads): the car that limits the speed now (plan.lim "vehicle": the
--     crossing car whose stop binds, the traffic wait's car or the car
--     ahead; plan.lim "lane" with a meeting cap: the met car) gets a second,
--     larger white box of lines and a short white text over it ("crossing",
--     "wait <reason>", "meet narrow", "lead <v> km/h", "meet <cap> km/h");
--     the obstacle whose stop binds (plan.lim "obstacle") a bigger, brighter
--     ball with "obstacle <d> m". Other limits (curve, lane caps without a
--     meeting, passage, end, window, reach, vmax) have no object: nothing.
--   * The own driver's traffic (0.4.0 10.6): every tracked car as a box of
--     lines coloured by its class (lead orange, oncoming red, crossing
--     yellow, parked blue, others grey) without text, a crossing car's prediction
--     0...CROSS_T s as a line, the crossing stop (where the own front stops
--     for a crossing car) as a yellow ball and the pass's state as text over
--     the passed car while a pass is active (a white ball when the proxy
--     cannot draw text; over the limiter's text when it is the same car).
--   * The own driver's road edges (the safe / unsafe shoulder view): the
--     left and right bounds the line solver gives the car's centre on the
--     driving path within AHEAD_M (light grey lines; in the lane mode the
--     own lane's corridor in blue and the divider the lane bounds assume
--     in yellow), and the edge probe's map records near them (fearless/
--     edge; at most EDGE_MAX): a probed edge point drivable ("ok") as a
--     green ball, a bad one in red shades by its reason (no_ground red,
--     ditch orange, kerb pink, step dark red, others red) with the reason
--     as text (at most EDGE_TEXT_MAX). An edge never probed has no record
--     and no ball: the probe stops at the road's bound and does not look
--     beyond it.
--   * The own driver's latest candidate of each kind (evade, meet, pass:
--     vown's st.dbg): its line green when accepted or committed, red when
--     rejected, with "<kind>: <reason>" as text; drawn CAND_HOLD s after the
--     decision (a committed one as long as it drives).
--   * A status text over the own car: what limits the speed now (plan.lim,
--     with the car's id when it is a vehicle), the planned and the actual
--     speed in km/h and what the car waits for (a traffic wait and its
--     reason, the guard, a narrow meeting's stop, a crossing car yielded
--     to). The route's kind (snapped / line) is GE's and not shown.
-- Every text is a ball of its colour when the proxy cannot draw text, and
-- no line is drawn when it cannot draw lines. Only lines, texts and small
-- balls (drawSphere markers): no filled shapes.
-- GE switches it on and off (fearless_main: at every start and when the
-- setting changes); it draws nothing while no run has a path.
local P = require("fearless/path")
local SP = require("fearless/speed")
local TR = require("fearless/traffic")
local EDGE = require("fearless/edge")
local LANES = require("fearless/lanes")

local M = {}

local AHEAD_M = 200          -- drawn this far ahead of the car
local STEP_M = 4
local LIFT_M = 0.3           -- above the path's height (the route nodes' z)
local FAST_MS = 35           -- planned speed drawn fully green
local POINT_R, END_R = 0.2, 0.6
local OBST_R, OBST_REACH, OBST_MAX = 0.2, 100, 40 -- confirmed obstacles: ball, reach (m), count
local OBST_RGB, LIM_OBST_RGB = {200, 0, 200}, {255, 120, 255}
local LIM_OBST_R = 0.45      -- the limiting obstacle's ball
local LIM_RGB = {255, 255, 255}
local LIM_PAD = 0.3          -- the limiting car's second box this much wider and longer each side
local LIM_R = 0.5            -- the limiter's text as a ball without text support
local PASS_LIFT = 0.6        -- the pass text this much higher when the passed car is the limiter
local CROSS_R, PASS_R = 0.7, 0.5
local PRED_DT = 0.5          -- s between a crossing car's drawn prediction points
local TEXT_LIFT_M = 2        -- the pass text this high over the passed car
local CLASS_RGB = {lead = {255, 140, 0}, oncoming = {255, 40, 40}, crossing = {255, 230, 0}, parked = {60, 120, 255}}
local OTHER_RGB = {170, 170, 170}
local BOUND_RGB, LANE_RGB, DIV_RGB = {200, 200, 200}, {0, 160, 255}, {255, 220, 0}
local ROAD_RGB = {120, 120, 120} -- the road's own edges (+-hw), faint
local EDGE_R = 0.15
local EDGE_MAX = 80          -- edge records drawn at most
local EDGE_TEXT_MAX = 8      -- of them with their reason as text
local EDGE_OK_RGB = {0, 220, 0}
local EDGE_BAD_RGB = {no_ground = {255, 0, 0}, ditch = {255, 110, 0}, kerb = {255, 0, 170}, step = {150, 0, 0}}
local EDGE_OTHER_RGB = {255, 40, 40}
local CAND_HOLD = 2          -- s a candidate stays drawn after its decision
local CAND_SEGS = 60         -- a candidate line's segments at most
local CAND_R = 0.4
local CAND_OK_RGB, CAND_BAD_RGB = {0, 255, 0}, {255, 0, 0}
local STATUS_LIFT_M = 2.5    -- the status text this high over the own car
local STATUS_R = 0.45
local KMH = 3.6

local on = false

local function G(name) return rawget(_G, name) end

local function num(x) return type(x) == "number" and x == x and x > -math.huge and x < math.huge end

local function state(name)
  local m = G(name)
  local ok, s = pcall(function() return m and m.debugState and m.debugState() end)
  return ok and type(s) == "table" and s or nil
end

local function rgba(r, g, b, a)
  local c = G("color")
  if type(c) == "function" then return c(r, g, b, a) end
  return {r, g, b, a}
end

local function ball(proxy, r, x, y, z, col)
  proxy:drawSphere(r, G("vec3")(x, y, z + LIFT_M), col)
end

local function has(proxy, name)
  local ok, f = pcall(function() return proxy[name] end)
  return ok and f ~= nil
end

-- A small ball exactly at (x, y, z) (an obstacle at its ground height).
local function mark(proxy, r, x, y, z, col)
  proxy:drawSphere(r, G("vec3")(x, y, z), col)
end

local function line(proxy, a, b, col)
  local V = G("vec3")
  proxy:drawLine(V(a[1], a[2], a[3] + LIFT_M), V(b[1], b[2], b[3] + LIFT_M), col)
end

-- A tracked car's body {x, y, z, yaw, hl, hw} as four lines.
local function box(proxy, b, col)
  local c, s = math.cos(b.yaw), math.sin(b.yaw)
  local pts = {}
  for i, k in ipairs({{1, 1}, {1, -1}, {-1, -1}, {-1, 1}}) do
    local lx, ly = k[1] * b.hl, k[2] * b.hw
    pts[i] = {b.x + c * lx - s * ly, b.y + s * lx + c * ly, b.z}
  end
  for i = 1, 4 do line(proxy, pts[i], pts[i % 4 + 1], col) end
end

local function rgbCol(rgb, a) return rgba(rgb[1], rgb[2], rgb[3], a or 255) end

-- A text at (x, y, z), or a ball of radius r in its colour without text support.
local function text(proxy, x, y, z, col, txt, r)
  if has(proxy, "drawText") then
    proxy:drawText(G("vec3")(x, y, z), col, txt)
  else
    ball(proxy, r, x, y, z, col)
  end
end

-- The world point off (m, right-positive, from the raw route as the
-- bounds are) at path sample p, which lies dev off the raw route along the
-- right normal (ty, -tx).
local function sideAt(p, off)
  local d = off - (num(p.dev) and p.dev or 0)
  return {p.x + d * p.ty, p.y - d * p.tx, p.z or 0}
end

-- The divider (an offset from the raw route) the lane bounds assumed at p
-- (fearless/line laneBounds: its lane counts and narrowed half-width), or nil.
local function dividerAt(p, rhd)
  if not num(p.lhw) then return nil end
  if p.lanes == "assumed" then return LANES.divider(1, 1, p.lhw, rhd) end
  return LANES.divider(p.lf, p.lb, p.lhw, rhd)
end

-- The driving path's samples from about index i0 between s0 and s1, one
-- every STEP_M at least.
local function samples(path, i0, s0, s1)
  local out, last = {}, -math.huge
  local pts = path.pts
  for i = math.max(1, (i0 or 1) - 1), path.n or #pts do
    local p = pts[i]
    if p.s > s1 then break end
    if p.s >= s0 - STEP_M and p.s - last >= STEP_M and num(p.tx) and num(p.ty) then
      out[#out + 1] = p
      last = p.s
    end
  end
  return out
end

-- The line's bounds on the samples (the lane mode: the lane's corridor and
-- its divider): the car centre's corridor, inset from the road by the
-- half-width and the margins; the road's own edges (+-hw from the raw
-- route, 0.4.7 d2 fix 7) faint beside it, so the drawing shows the road too.
local function drawBounds(proxy, own, list)
  local lane = own.path.lineMode == "lane"
  local col = rgbCol(lane and LANE_RGB or BOUND_RGB, 220)
  local edge = rgbCol(ROAD_RGB, 110)
  local div = rgbCol(DIV_RGB, 230)
  local rhd = own.rhd == true
  for i = 2, #list do
    local a, b = list[i - 1], list[i]
    if num(a.hw) and num(b.hw) then
      line(proxy, sideAt(a, -a.hw), sideAt(b, -b.hw), edge)
      line(proxy, sideAt(a, a.hw), sideAt(b, b.hw), edge)
    end
    if num(a.blo) and num(a.bhi) and num(b.blo) and num(b.bhi) then
      line(proxy, sideAt(a, a.blo), sideAt(b, b.blo), col)
      line(proxy, sideAt(a, a.bhi), sideAt(b, b.bhi), col)
    end
    if lane then
      local da, db = dividerAt(a, rhd), dividerAt(b, rhd)
      if da and db then line(proxy, sideAt(a, da), sideAt(b, db), div) end
    end
  end
end

-- The edge probe's records near the samples (fearless/edge's map), within
-- AHEAD_M of the car.
local function drawEdges(proxy, own, list, pos)
  local map = own.edgeMap
  if type(map) ~= "table" or type(map.cells) ~= "table" or (map.n or 0) == 0 then return end
  local seen, n, texts, lastS = {}, 0, 0, -math.huge
  local reach2 = AHEAD_M * AHEAD_M
  local canText = has(proxy, "drawText")
  for _, p in ipairs(list) do
    if p.s - lastS >= EDGE.CELL then
      lastS = p.s
      EDGE.around(map, p.x, p.y, function(r)
        if seen[r] or (r.x - pos.x) ^ 2 + (r.y - pos.y) ^ 2 > reach2 then return false end
        seen[r], n = true, n + 1
        local col = rgbCol(r.ok and EDGE_OK_RGB or EDGE_BAD_RGB[r.reason] or EDGE_OTHER_RGB)
        ball(proxy, EDGE_R, r.x, r.y, p.z or 0, col)
        if not r.ok and canText and texts < EDGE_TEXT_MAX then
          texts = texts + 1
          proxy:drawText(G("vec3")(r.x, r.y, (p.z or 0) + 1), col, tostring(r.reason or "bad"))
        end
        return n >= EDGE_MAX
      end)
      if n >= EDGE_MAX then return end
    end
  end
end

-- Whether candidate c (of kind) still drives: the evader's committed record
-- or the accepted meeting strip.
local function committed(own, kind, c)
  if not c.ok then return false end
  if kind == "meet" then
    local ml = own.meetLane
    return type(ml) == "table" and ml.id == c.id and ml.state == "ok"
  end
  local rec = own.ev and own.ev.rec
  return type(rec) == "table" and rec.id == c.id
end

local CAND_KINDS = {"evade", "meet", "pass"}

-- A candidate's line (at most CAND_SEGS segments); returns its middle point or nil.
local function candLine(proxy, pts, col)
  if type(pts) ~= "table" or #pts < 2 then return nil end
  if has(proxy, "drawLine") then
    local stride = math.max(1, math.ceil((#pts - 1) / CAND_SEGS))
    local prev = nil
    for i = 1, #pts, stride do
      local q = {pts[i].x, pts[i].y, pts[i].z or 0}
      if prev then line(proxy, prev, q, col) end
      prev = q
    end
    local e = pts[#pts]
    if (#pts - 1) % stride ~= 0 then line(proxy, prev, {e.x, e.y, e.z or 0}, col) end
  end
  local mid = pts[math.floor((#pts + 1) / 2)]
  return {mid.x, mid.y, mid.z or 0}
end

-- The latest candidate of each kind (vown's st.dbg).
local function drawCandidates(proxy, own, pos)
  local dbg, t = own.dbg, own.t
  if type(dbg) ~= "table" or not num(t) then return end
  local tracks = own.traffic and own.traffic.tracks
  for _, kind in ipairs(CAND_KINDS) do
    local c = dbg[kind]
    if type(c) == "table" and num(c.t) and (t - c.t <= CAND_HOLD or committed(own, kind, c)) then
      local col = rgbCol(c.ok and CAND_OK_RGB or CAND_BAD_RGB)
      local at = candLine(proxy, c.line, col)
      local tr = not at and type(tracks) == "table" and c.id ~= nil and tracks[c.id]
      if tr and num(tr.x) and num(tr.y) and num(tr.z) then at = {tr.x, tr.y, tr.z} end
      local ob = own.obstacle
      if not at and kind == "evade" and ob and num(ob.x) and num(ob.y) and num(ob.z) then at = {ob.x, ob.y, ob.z} end
      at = at or {pos.x, pos.y, (pos.z or 0) + 1}
      text(proxy, at[1], at[2], at[3] + TEXT_LIFT_M, col, kind .. ": " .. tostring(c.reason or (c.ok and "ok" or "no")),
        CAND_R)
    end
  end
end

-- Why the own car waits for car id (vown's VEH.waitReason) or nil.
local function waitReason(id)
  local m = G("fearless_vown")
  local ok, why = pcall(function() return m.debugVeh().waitReason(id) end)
  return ok and why or nil
end

-- What the own car waits for, or nil.
local function waitText(own)
  local w, vb, ns, cs = own.trafficWait, own.vehBrake, own.narrowStop, own.crossStop
  local parts = {}
  if type(w) == "table" then
    local by = w.by or w.id
    parts[#parts + 1] = "wait " .. tostring(waitReason(by) or "car") .. " " .. tostring(by)
  end
  if type(vb) == "table" then parts[#parts + 1] = "guard " .. tostring(vb.action or "brake") .. " " .. tostring(vb.id) end
  if type(ns) == "table" and ns.bind then parts[#parts + 1] = "narrow " .. tostring(ns.id) end
  if type(cs) == "table" and cs.id ~= nil then parts[#parts + 1] = "cross yield " .. tostring(cs.id) end
  return #parts > 0 and table.concat(parts, ", ") or nil
end

-- The car plan.lim "vehicle" names: the crossing car when its stop binds
-- the profile's end, the traffic wait's car, else the car ahead.
local function vehicleId(own, p)
  local ln, cs, w = own.limName, own.crossStop, own.trafficWait
  return ln and ln.cross and cs and cs.id or w and w.by or p.veh_id
end

local function kmh(v) return math.floor(v * KMH + 0.5) end

-- What limits the own car now and has an object to show, or nil: {id, txt}
-- for a tracked car (id: its traffic track's) or {obstacle, txt} for the
-- obstacle whose stop binds; txt is the short reason drawn over it.
function M.limiter(own)
  local p = type(own) == "table" and own.plan
  if type(p) ~= "table" then return nil end
  if p.lim == "vehicle" then
    local id = vehicleId(own, p)
    if id == nil then return nil end
    local ln, cs, w, ns = own.limName, own.crossStop, own.trafficWait, own.narrowStop
    local txt
    if ln and ln.cross and type(cs) == "table" and cs.id == id then
      txt = "crossing"
    elseif type(w) == "table" and w.by == id then
      local tracks = own.traffic and own.traffic.tracks
      local tr = type(tracks) == "table" and tracks[id]
      txt = "wait " .. tostring(waitReason(id) or type(tr) == "table" and tr.class or "car")
    elseif type(ns) == "table" and ns.bind and ns.id == id then
      txt = "meet narrow"
    else
      txt = num(p.veh_vl) and string.format("lead %d km/h", kmh(p.veh_vl)) or "lead"
    end
    return {id = id, txt = txt}
  end
  local mc = own.meetCap
  if p.lim == "lane" and num(p.mcap) and type(mc) == "table" and mc.id ~= nil then
    return {id = mc.id, txt = string.format("meet %d km/h", kmh(p.mcap))}
  end
  local ob = own.obstacle
  if p.lim == "obstacle" and type(ob) == "table" and num(ob.x) and num(ob.y) and num(ob.z) then
    return {obstacle = ob, txt = num(ob.d) and string.format("obstacle %d m", math.floor(ob.d + 0.5)) or "obstacle"}
  end
  return nil
end

-- The own driver's status line (speed: the car's, m/s): the limiter (the
-- lane's with its meeting cap and the bodies' gap, plan.mcap / mgap; a
-- narrow road's passage cap and its clearance, plan.pcap / pgap),
-- planned / actual speed, the wait; nil without a plan.
function M.statusText(own, speed)
  local p = type(own) == "table" and own.plan
  if type(p) ~= "table" then return nil end
  local lim = tostring(p.lim or "none")
  if p.lim == "vehicle" then
    local id = vehicleId(own, p)
    if id ~= nil then lim = lim .. " " .. tostring(id) end
  elseif p.lim == "lane" and num(p.mcap) then
    lim = string.format("%s cap %d", lim, math.floor(p.mcap * KMH + 0.5))
    if num(p.mgap) then lim = string.format("%s gap %.2f", lim, p.mgap) end
  elseif p.lim == "passage" and num(p.pcap) then
    lim = string.format("%s cap %d", lim, math.floor(p.pcap * KMH + 0.5))
    if num(p.pgap) then lim = string.format("%s gap %.2f", lim, p.pgap) end
  end
  local txt = string.format("lim %s | %d / %d km/h", lim, math.floor((num(p.v) and p.v or 0) * KMH + 0.5),
    math.floor((num(speed) and speed or 0) * KMH + 0.5))
  local wt = waitText(own)
  return wt and txt .. " | " .. wt or txt
end

local function drawStatus(proxy, own, o, pos)
  local ok, vel = pcall(function() return o:getVelocity() end)
  local speed = ok and vel and num(vel.x) and num(vel.y) and math.sqrt(vel.x * vel.x + vel.y * vel.y) or nil
  local txt = M.statusText(own, speed)
  if txt then text(proxy, pos.x, pos.y, (pos.z or 0) + STATUS_LIFT_M, rgba(255, 255, 255, 255), txt, STATUS_R) end
end

-- A track with a place, or nil.
local function placed(tr)
  return type(tr) == "table" and num(tr.x) and num(tr.y) and num(tr.z) and tr or nil
end

-- The own driver's traffic: tracked cars (the limiter's emphasised, with
-- its reason), crossing predictions, the crossing stop and the pass's state.
local function drawTraffic(proxy, own, lim)
  local T = own.traffic
  local tracks = type(T) == "table" and T.tracks
  local lines = has(proxy, "drawLine")
  local limId = lim and lim.id
  local white = rgbCol(LIM_RGB)
  if type(tracks) == "table" and lines then
    for id, tr in pairs(tracks) do
      if num(tr.x) and num(tr.y) and num(tr.z) then
        local rgb = CLASS_RGB[tr.class] or OTHER_RGB
        local col = rgba(rgb[1], rgb[2], rgb[3], 230)
        local b = {x = tr.x, y = tr.y, z = tr.z, yaw = tr.byaw or 0, hl = (tr.len or TR.DEFAULT_LEN) / 2,
          hw = (tr.wid or TR.DEFAULT_WID) / 2}
        box(proxy, b, col)
        if limId ~= nil and id == limId then
          b.hl, b.hw = b.hl + LIM_PAD, b.hw + LIM_PAD
          box(proxy, b, white)
        end
        if tr.class == "crossing" then
          local prev = {tr.x, tr.y, tr.z}
          for t = PRED_DT, TR.CROSS_T + 1e-9, PRED_DT do
            local p = TR.predict(T, tr, t)
            if not (num(p.x) and num(p.y) and num(p.z)) then break end
            local q = {p.x, p.y, p.z}
            line(proxy, prev, q, col)
            prev = q
          end
        end
      end
    end
  end
  local cs, path = own.crossStop, own.path
  if cs and num(cs.stopS) and path then
    local front = own.dims and num(own.dims.front) and own.dims.front or 0
    local p = P.pointAt(path, math.min(cs.stopS + front, path.length))
    ball(proxy, CROSS_R, p.x, p.y, p.z, rgba(255, 230, 0, 255))
  end
  local lt = limId ~= nil and type(tracks) == "table" and placed(tracks[limId]) or nil
  if lt then text(proxy, lt.x, lt.y, lt.z + TEXT_LIFT_M, white, lim.txt, LIM_R) end
  local ps = own.pass
  local tr = ps and ps.plan and type(tracks) == "table" and placed(tracks[ps.plan.id])
  if tr then
    local txt = "pass " .. tostring(ps.plan.id) .. (ps.done and " done" or ps.crossed and " out" or " start")
    text(proxy, tr.x, tr.y, tr.z + TEXT_LIFT_M + (tr == lt and PASS_LIFT or 0), rgba(255, 255, 255, 255), txt, PASS_R)
  end
end

-- An obstacle's ground height: the hit's height less its ray's (h).
local function groundZ(ob) return ob.z - (num(ob.h) and ob.h or 0) end

-- Every confirmed obstacle within OBST_REACH of the car (nearest first, at
-- most OBST_MAX) as a small ball at its ground height; the limiting one
-- (limOb, the own driver's obstacle stop) bigger and brighter with its reason.
local function drawObstacles(proxy, pos, limOb, limTxt)
  local m = G("fearless_vobstacle")
  local ok, list = pcall(function() return m and m.confirmed and m.confirmed() end)
  local near, reach2 = {}, OBST_REACH * OBST_REACH
  for _, cl in ipairs(ok and type(list) == "table" and list or {}) do
    if type(cl) == "table" and num(cl.x) and num(cl.y) and num(cl.z) then
      local d2 = (cl.x - pos.x) ^ 2 + (cl.y - pos.y) ^ 2
      -- (the limiting one is drawn below: the same cluster, where vown last saw it)
      local isLim = limOb and cl.id == limOb.id and (cl.x - limOb.x) ^ 2 + (cl.y - limOb.y) ^ 2 < 4
      if d2 <= reach2 and not isLim then near[#near + 1] = {d2 = d2, cl = cl} end
    end
  end
  table.sort(near, function(a, b) return a.d2 < b.d2 end)
  local col = rgbCol(OBST_RGB, 230)
  for i = 1, math.min(#near, OBST_MAX) do
    local cl = near[i].cl
    mark(proxy, OBST_R, cl.x, cl.y, groundZ(cl), col)
  end
  if limOb then
    local z = groundZ(limOb)
    mark(proxy, LIM_OBST_R, limOb.x, limOb.y, z, rgbCol(LIM_OBST_RGB))
    text(proxy, limOb.x, limOb.y, z + TEXT_LIFT_M, rgbCol(LIM_RGB), limTxt, LIM_R)
  end
end

local function draw()
  local own = state("fearless_vown")
  local scan = state("fearless_vobstacle")
  local path, prof, hint = own and own.path, own and own.path and own.prof, own and own.hint
  if not path then path, hint = scan and scan.path, scan and scan.hint end
  local o = G("obj")
  if not path or not o then return end
  local pos = o:getPosition()
  if not (pos and num(pos.x) and num(pos.y)) then return end
  local proxy = o.debugDrawProxy
  local pr = P.project(path, pos.x, pos.y, hint, pos.z)
  local last = math.min(pr.s + AHEAD_M, prof and prof.endS or path.length, path.length)
  local grey = rgba(160, 160, 160, 200)
  for s = pr.s, last, STEP_M do
    local p = P.pointAt(path, s)
    local col = grey
    if prof then
      local t = math.min(1, math.max(0, SP.at(path, prof, s) / FAST_MS))
      col = rgba(math.floor(255 * (1 - t)), math.floor(255 * t), 0, 220)
    end
    ball(proxy, POINT_R, p.x, p.y, p.z, col)
  end
  if prof and prof.endS <= pr.s + AHEAD_M and prof.endS <= path.length then
    local p = P.pointAt(path, prof.endS)
    ball(proxy, END_R, p.x, p.y, p.z, rgba(255, 0, 0, 255))
  end
  local lim = own and M.limiter(own)
  drawObstacles(proxy, pos, lim and lim.obstacle, lim and lim.txt)
  if own then
    drawTraffic(proxy, own, lim)
    if own.path == path then
      local list = samples(path, pr.i, pr.s, pr.s + AHEAD_M)
      if has(proxy, "drawLine") then drawBounds(proxy, own, list) end
      drawEdges(proxy, own, list, pos)
    end
    drawCandidates(proxy, own, pos)
    drawStatus(proxy, own, o, pos)
  end
end

function M.setEnabled(value) on = value == true end

function M.isEnabled() return on end

local errorLogged = false
function M.onDebugDraw()
  if not on then return end
  local drive = G("fearless_vdrive")
  local cost = drive and drive.cost
  if cost then cost:start("draw") end
  local ok, err = pcall(draw)
  if cost then cost:stop("draw") end
  if not ok and not errorLogged then
    errorLogged = true
    local log = G("log")
    if type(log) == "function" then pcall(log, "E", "fearless", "driving line draw failed: " .. tostring(err)) end
  end
end

return M
